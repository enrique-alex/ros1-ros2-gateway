function sim = mock_ned_local(varargin)
%MOCK_NED_LOCAL Simulateur ROS 2 local du Niryo Ned + Passerelle dans MATLAB (zéro robot / zéro Docker).
%
%   sim = mock_ned_local('RateHz', 50)
%   ...
%   sim.stop();
%
%   Publie :
%     - /joint_states            (sensor_msgs/JointState, Reliable/Volatile) à RateHz (défaut 50 Hz)
%     - /tf_static               (tf2_msgs/TFMessage, Reliable/TransientLocal)
%     - /tf                      (tf2_msgs/TFMessage, Reliable/Volatile)
%     - /gateway/watchdog_state  (std_msgs/String JSON, Reliable/TransientLocal, 4 Hz)
%     - /gateway/heartbeat       (std_msgs/Header, BestEffort, 4 Hz)
%     - /gateway/heartbeat_echo  (std_msgs/Header, BestEffort, écho monotone RTT)
%     - /gateway/ned/status_json (std_msgs/String JSON, Reliable/TransientLocal, 1 Hz)
%   Souscrit à :
%     - /niryo_robot_follow_joint_trajectory_controller/command (trajectory_msgs/JointTrajectory)
%     - /joint_trajectory_controller/command                    (trajectory_msgs/JointTrajectory)
%     - /gateway/matlab_heartbeat                               (std_msgs/Header)
%   Expose les services Couche 2 simulés :
%     - /gateway/ned/stop          (std_srvs/Trigger)
%     - /gateway/ned/calibrate     (std_srvs/Trigger)
%     - /gateway/ned/learning_mode (std_srvs/SetBool)

    p = inputParser;
    addParameter(p, 'RateHz', 50, @(x) isnumeric(x) && isreal(x) && isscalar(x) && isfinite(x) && x > 0 && x <= 200);
    addParameter(p, 'NodeName', '/mock_niryo_ned_local', @(x) ischar(x) || isstring(x));
    addParameter(p, 'JointNames', {'joint_1'; 'joint_2'; 'joint_3'; 'joint_4'; 'joint_5'; 'joint_6'}, ...
        @(x) (iscellstr(x) || isstring(x)) && ~isempty(x));
    addParameter(p, 'InitialPositions', [], @(x) isempty(x) || (isnumeric(x) && isreal(x) && all(isfinite(x(:)))));
    addParameter(p, 'IdleWave', true, @(x) islogical(x) || isnumeric(x));
    addParameter(p, 'EnableGatewayMock', true, @(x) islogical(x) || isnumeric(x));
    addParameter(p, 'ServoTauSec', 0.030, @(x) isnumeric(x) && isreal(x) && isscalar(x) && isfinite(x) && x >= 0 && x <= 0.5);
    parse(p, varargin{:});

    rateHz = double(p.Results.RateHz);
    nodeName = char(p.Results.NodeName);
    jointNames = cellstr(string(p.Results.JointNames(:)));
    nJoints = numel(jointNames);
    initPosArg = p.Results.InitialPositions;
    idleWaveInit = logical(p.Results.IdleWave);
    enableGwMock = logical(p.Results.EnableGatewayMock);
    servoTauSec = double(p.Results.ServoTauSec);

    staleTimers = timerfind('Name', 'MockNedLocalTimer');
    if ~isempty(staleTimers)
        stop(staleTimers);
        delete(staleTimers);
    end

    node = [];
    jointPub = [];
    tfPub = [];
    tfStaticPub = [];
    wdPub = [];
    gwHbPub = [];
    hbEchoPub = [];
    nedStatusPub = [];
    subNed = [];
    subGen = [];
    subMatlabHb = [];
    srvStop = [];
    srvCalibrate = [];
    srvLearning = [];
    pubTimer = [];

    qBase = zeros(nJoints, 1);
    if ~isempty(initPosArg)
        nCopyInit = min(nJoints, numel(initPosArg));
        qBase(1:nCopyInit) = double(initPosArg(1:nCopyInit));
    end

    state = struct();
    state.t0 = tic;
    state.unixT0 = posixtime(datetime('now', 'TimeZone', 'UTC'));
    state.lastTickSec = 0.0;
    state.qHome = qBase;
    state.q = qBase;
    state.dq = zeros(nJoints, 1);
    state.qRef = qBase;
    state.idleWave = idleWaveInit;
    state.hasTarget = false;
    state.isMultiPoint = false;
    state.qStart = qBase;
    state.qTarget = qBase;
    state.trajTimes = [];
    state.trajPositions = [];
    state.moveStart = 0.0;
    state.moveDuration = 1.0;
    state.tickCount = 0;
    state.stopped = false;
    state.pausedTelemetry = false;
    state.learningMode = false;
    state.estopLatched = false;
    state.robotStatusCode = 6; % STANDBY
    state.robotMessage = 'Mock Niryo Ned ready (local simulation)';
    state.lastMatlabHbSec = NaN;
    state.lastJointPubSec = 0.0;
    state.watchdogOverride = '';

    try
        node = ros2node(nodeName);

        jointPub = ros2publisher(node, '/joint_states', 'sensor_msgs/JointState', ...
            'Reliability', 'reliable', 'Durability', 'volatile', 'History', 'keeplast', 'Depth', 10);

        tfPub = ros2publisher(node, '/tf', 'tf2_msgs/TFMessage', ...
            'Reliability', 'reliable', 'Durability', 'volatile', 'History', 'keeplast', 'Depth', 20);

        tfStaticPub = ros2publisher(node, '/tf_static', 'tf2_msgs/TFMessage', ...
            'Reliability', 'reliable', 'Durability', 'transientlocal', 'History', 'keeplast', 'Depth', 10);

        staticTfMsg = ros2message('tf2_msgs/TFMessage');
        ts = ros2message('geometry_msgs/TransformStamped');
        ts.header.frame_id = 'world';
        ts.child_frame_id = 'base_link';
        ts.transform.rotation.w = 1.0;
        staticTfMsg.transforms = ts;
        send(tfStaticPub, staticTfMsg);

        subNed = ros2subscriber(node, '/niryo_robot_follow_joint_trajectory_controller/command', ...
            'trajectory_msgs/JointTrajectory', @onTrajectoryCmd, ...
            'Reliability', 'reliable', 'Durability', 'volatile', 'History', 'keeplast', 'Depth', 5);
        subGen = ros2subscriber(node, '/joint_trajectory_controller/command', ...
            'trajectory_msgs/JointTrajectory', @onTrajectoryCmd, ...
            'Reliability', 'reliable', 'Durability', 'volatile', 'History', 'keeplast', 'Depth', 5);

        if enableGwMock
            wdPub = ros2publisher(node, '/gateway/watchdog_state', 'std_msgs/String', ...
                'Reliability', 'reliable', 'Durability', 'transientlocal', 'History', 'keeplast', 'Depth', 1);
            gwHbPub = ros2publisher(node, '/gateway/heartbeat', 'std_msgs/Header', ...
                'Reliability', 'besteffort', 'Durability', 'volatile', 'History', 'keeplast', 'Depth', 5);
            hbEchoPub = ros2publisher(node, '/gateway/heartbeat_echo', 'std_msgs/Header', ...
                'Reliability', 'besteffort', 'Durability', 'volatile', 'History', 'keeplast', 'Depth', 5);
            nedStatusPub = ros2publisher(node, '/gateway/ned/status_json', 'std_msgs/String', ...
                'Reliability', 'reliable', 'Durability', 'transientlocal', 'History', 'keeplast', 'Depth', 1);
            subMatlabHb = ros2subscriber(node, '/gateway/matlab_heartbeat', ...
                'std_msgs/Header', @onMatlabHeartbeat, ...
                'Reliability', 'besteffort', 'Durability', 'volatile', 'History', 'keeplast', 'Depth', 5);

            srvStop = ros2svcserver(node, '/gateway/ned/stop', 'std_srvs/Trigger', @onStopSrv);
            srvCalibrate = ros2svcserver(node, '/gateway/ned/calibrate', 'std_srvs/Trigger', @onCalibrateSrv);
            srvLearning = ros2svcserver(node, '/gateway/ned/learning_mode', 'std_srvs/SetBool', @onLearningSrv);
        end

        jsMsg = ros2message('sensor_msgs/JointState');
        jsMsg.name = jointNames;
        jsMsg.effort = zeros(nJoints, 1);

        dynTfMsg = ros2message('tf2_msgs/TFMessage');
        dynTs = ros2message('geometry_msgs/TransformStamped');
        dynTs.header.frame_id = 'base_link';
        dynTs.child_frame_id = 'shoulder_link';
        dynTs.transform.translation.z = 0.1065;
        dynTs.transform.rotation.w = 1.0;
        dynTfMsg.transforms = dynTs;

        wdMsg = ros2message('std_msgs/String');
        gwHbMsg = ros2message('std_msgs/Header');
        echoMsg = ros2message('std_msgs/Header');
        nedStatusMsg = ros2message('std_msgs/String');

        period = round(1.0 / rateHz, 3);
        wdEveryTicks = max(1, round(rateHz / 4.0));
        statusEveryTicks = max(1, round(rateHz / 1.0));

        pubTimer = timer( ...
            'Name', 'MockNedLocalTimer', ...
            'ExecutionMode', 'fixedRate', ...
            'BusyMode', 'drop', ...
            'Period', max(0.005, period), ...
            'TimerFcn', @onTimerTick, ...
            'ErrorFcn', @(~, evt) fprintf(2, '[mock_ned_local][TimerError] %s\n', evt.Data.message));
        start(pubTimer);
    catch initEx
        releaseResources();
        rethrow(initEx);
    end

    fprintf('[mock_ned_local] Démarré sur ROS_DOMAIN_ID=%s à %.1f Hz (/joint_states, /tf, /tf_static%s).\n', ...
        getenv('ROS_DOMAIN_ID'), rateHz, ternaryStr(enableGwMock, ' + passerelle simulée', ''));

    sim = struct();
    sim.node = node;
    sim.jointPub = jointPub;
    sim.tfPub = tfPub;
    sim.tfStaticPub = tfStaticPub;
    sim.subNed = subNed;
    sim.subGen = subGen;
    sim.timer = pubTimer;
    sim.getPositions = @getPositions;
    sim.setDirectPositions = @setDirectPositions;
    sim.setIdleWave = @setIdleWave;
    sim.setTelemetryPaused = @setTelemetryPaused;
    sim.setWatchdogOverride = @setWatchdogOverride;
    sim.emergencyStop = @triggerLocalStop;
    sim.stop = @stopMock;

    function q = getPositions()
        q = state.q;
    end

    function setDirectPositions(qVec)
        qCol = double(qVec(:));
        if numel(qCol) == nJoints && all(isfinite(qCol))
            state.hasTarget = false;
            state.isMultiPoint = false;
            state.idleWave = false;
            state.q = qCol;
            state.qRef = qCol;
            state.dq = zeros(nJoints, 1);
        end
    end

    function setIdleWave(flag)
        state.idleWave = logical(flag);
    end

    function setTelemetryPaused(flag)
        wasPaused = state.pausedTelemetry;
        state.pausedTelemetry = logical(flag);
        if wasPaused && ~state.pausedTelemetry
            nowResume = toc(state.t0);
            state.lastJointPubSec = nowResume;
            state.lastMatlabHbSec = nowResume;
            if enableGwMock && ~isempty(wdPub) && isvalid(wdPub)
                snap = struct( ...
                    'state', 'OK', ...
                    'reason', 'Liens nominaux (reprise flux)', ...
                    'joint_age_sec', 0.0, ...
                    'matlab_age_sec', 0.0, ...
                    'timeout_sec', 1.5, ...
                    'timestamp_unix', round(state.unixT0 + nowResume, 3));
                wdMsg.data = sanitizeAscii(jsonencode(snap));
                send(wdPub, wdMsg);
            end
            publishNedStatusNow();
        end
    end

    function setWatchdogOverride(modeStr)
        state.watchdogOverride = char(string(modeStr));
    end

    function triggerLocalStop()
        state.hasTarget = false;
        state.isMultiPoint = false;
        state.idleWave = false;
        state.dq = zeros(nJoints, 1);
        state.qRef = state.q;
        state.robotStatusCode = 6;
        state.robotMessage = 'Emergency stop executed (/gateway/ned/stop)';
        publishNedStatusNow();
    end

    function resp = onStopSrv(~, resp)
        triggerLocalStop();
        resp.success = true;
        resp.message = 'Mock Ned stopped immediately.';
    end

    function resp = onCalibrateSrv(~, resp)
        state.estopLatched = false;
        state.learningMode = false;
        state.robotStatusCode = 6;
        state.robotMessage = 'Auto calibration simulated OK';
        publishNedStatusNow();
        resp.success = true;
        resp.message = 'Calibration simulated OK';
    end

    function resp = onLearningSrv(req, resp)
        state.learningMode = logical(req.data);
        if state.learningMode
            state.hasTarget = false;
            state.idleWave = false;
            state.dq = zeros(nJoints, 1);
            state.robotStatusCode = 5; % LEARNING_MODE
            state.robotMessage = 'Motor torque released (Learning Mode ON)';
        else
            state.robotStatusCode = 6; % STANDBY
            state.robotMessage = 'Motor torque active (Standby)';
        end
        publishNedStatusNow();
        resp.success = true;
        resp.message = sprintf('Learning mode = %d', state.learningMode);
    end

    function onMatlabHeartbeat(msg)
        if state.stopped
            return;
        end
        state.lastMatlabHbSec = toc(state.t0);
        if ~isempty(hbEchoPub) && isvalid(hbEchoPub) && ~state.pausedTelemetry
            echoMsg.stamp = msg.stamp;
            echoMsg.frame_id = computeWatchdogStateName(state.lastMatlabHbSec);
            send(hbEchoPub, echoMsg);
        end
    end

    function onTrajectoryCmd(msg)
        if state.stopped || isempty(msg.points)
            return;
        end
        state.learningMode = false;
        nowSec = toc(state.t0);
        nPts = numel(msg.points);

        if nPts == 1
            pt1 = msg.points(1);
            target = mapPointPositions(pt1.positions, msg.joint_names, state.q);
            dur = double(pt1.time_from_start.sec) + double(pt1.time_from_start.nanosec) * 1e-9;
            state.qStart = state.q;
            state.qTarget = target;
            state.moveStart = nowSec;
            state.moveDuration = max(0.05, dur);
            state.isMultiPoint = false;
            state.hasTarget = true;
            state.robotStatusCode = 7; % MOVING
            state.robotMessage = sprintf('Executing trajectory (%.2fs)', state.moveDuration);
            fprintf('[mock_ned_local] Commande trajectoire reçue (durée=%.2fs) : [%s] rad\n', ...
                state.moveDuration, num2str(target', '%.2f '));
        else
            tVec = zeros(1, nPts + 1);
            qMat = zeros(nJoints, nPts + 1);
            tVec(1) = 0.0;
            qMat(:, 1) = state.q;
            prevT = 0.0;
            for pIdx = 1:nPts
                ptk = msg.points(pIdx);
                tk = double(ptk.time_from_start.sec) + double(ptk.time_from_start.nanosec) * 1e-9;
                tk = max(prevT + 1e-4, tk);
                tVec(pIdx + 1) = tk;
                qMat(:, pIdx + 1) = mapPointPositions(ptk.positions, msg.joint_names, qMat(:, pIdx));
                prevT = tk;
            end
            state.trajTimes = tVec;
            state.trajPositions = qMat;
            state.qStart = state.q;
            state.qTarget = qMat(:, end);
            state.moveStart = nowSec;
            state.moveDuration = max(0.05, tVec(end));
            state.isMultiPoint = true;
            state.hasTarget = true;
            state.robotStatusCode = 7; % MOVING
            state.robotMessage = sprintf('Executing multi-point trajectory (%d pts, %.2fs)', nPts, state.moveDuration);
            fprintf('[mock_ned_local] Trajectoire %d points reçue (durée=%.2fs) -> [%s] rad\n', ...
                nPts, state.moveDuration, num2str(state.qTarget', '%.2f '));
        end
    end

    function target = mapPointPositions(rawPositions, msgNames, fallbackQ)
        target = fallbackQ;
        if ~isempty(msgNames)
            for k = 1:numel(msgNames)
                idx = find(strcmp(jointNames, msgNames{k}), 1);
                if ~isempty(idx) && k <= numel(rawPositions)
                    target(idx) = double(rawPositions(k));
                end
            end
        elseif numel(rawPositions) == nJoints
            target = double(rawPositions(:));
        end
    end

    function onTimerTick(~, ~)
        try
            onTimerTickInner();
        catch tickEx
            fprintf(2, '[mock_ned_local][TickRecoverable] %s\n', tickEx.message);
        end
    end

    function onTimerTickInner()
        if state.stopped || isempty(jointPub) || ~isvalid(jointPub) || isempty(tfPub) || ~isvalid(tfPub)
            return;
        end
        nowSec = toc(state.t0);
        if state.tickCount > 0 && (nowSec - state.lastTickSec) < 0.25 * period
            return;
        end
        dt = max(1e-3, nowSec - state.lastTickSec);
        state.lastTickSec = nowSec;

        if state.hasTarget
            elapsed = max(0.0, nowSec - state.moveStart);
            if ~state.isMultiPoint
                alpha = min(1.0, elapsed / state.moveDuration);
                smooth = 0.5 * (1.0 - cos(pi * alpha));
                if alpha < 1.0
                    dsmooth = (0.5 * pi / state.moveDuration) * sin(pi * alpha);
                else
                    dsmooth = 0.0;
                    state.robotStatusCode = 6;
                    state.robotMessage = 'Cible atteinte (Standby)';
                end
                qDesNow = state.qStart + smooth * (state.qTarget - state.qStart);
                dqDesNow = dsmooth * (state.qTarget - state.qStart);
            else
                if elapsed >= state.moveDuration
                    qDesNow = state.trajPositions(:, end);
                    dqDesNow = zeros(nJoints, 1);
                    state.robotStatusCode = 6;
                    state.robotMessage = 'Trajectory completed (Standby)';
                else
                    qDesNow = interp1(state.trajTimes, state.trajPositions', elapsed, 'linear')';
                    qNext = interp1(state.trajTimes, state.trajPositions', min(state.moveDuration, elapsed + 0.01), 'linear')';
                    dqDesNow = (qNext - qDesNow) / 0.01;
                end
            end

            if servoTauSec > 0 && state.isMultiPoint
                alphaServo = dt / (servoTauSec + dt);
                qPrev = state.q;
                state.q = qPrev + alphaServo * (qDesNow - qPrev);
                state.dq = (state.q - qPrev) / dt;
            else
                state.q = qDesNow;
                state.dq = dqDesNow;
            end
            state.qRef = qDesNow;
        elseif state.idleWave && ~state.learningMode
            phases = (0:(nJoints - 1))' * 0.45;
            baseAmp = [0.35; 0.20; 0.25; 0.30; 0.20; 0.40];
            if nJoints <= numel(baseAmp)
                amp = baseAmp(1:nJoints);
            else
                amp = 0.25 * ones(nJoints, 1);
            end
            omega = 0.7;
            state.q = state.qHome + amp .* sin(omega * nowSec + phases);
            state.dq = amp .* omega .* cos(omega * nowSec + phases);
            state.qRef = state.q;
        else
            state.dq = zeros(nJoints, 1);
        end

        state.tickCount = state.tickCount + 1;

        if ~state.pausedTelemetry
            [secPart, nsecPart] = splitRosTime(nowSec);
            jsMsg.header.stamp.sec = secPart;
            jsMsg.header.stamp.nanosec = nsecPart;
            jsMsg.header.frame_id = 'base_link';
            jsMsg.position = state.q;
            jsMsg.velocity = state.dq;
            send(jointPub, jsMsg);
            state.lastJointPubSec = nowSec;

            if mod(state.tickCount, 25) == 0
                halfYaw = 0.5 * state.q(1);
                dynTfMsg.transforms(1).header.stamp.sec = secPart;
                dynTfMsg.transforms(1).header.stamp.nanosec = nsecPart;
                dynTfMsg.transforms(1).transform.rotation.z = sin(halfYaw);
                dynTfMsg.transforms(1).transform.rotation.w = cos(halfYaw);
                send(tfPub, dynTfMsg);
            end
        end

        if enableGwMock
            if mod(state.tickCount, wdEveryTicks) == 0 && ~isempty(wdPub) && isvalid(wdPub)
                wdState = computeWatchdogStateName(nowSec);
                jointAge = max(0.0, nowSec - state.lastJointPubSec);
                if isnan(state.lastMatlabHbSec)
                    matlabAgeVal = [];
                else
                    matlabAgeVal = round(max(0.0, nowSec - state.lastMatlabHbSec), 3);
                end
                snap = struct( ...
                    'state', wdState, ...
                    'reason', watchdogReason(wdState, jointAge), ...
                    'joint_age_sec', round(jointAge, 3), ...
                    'matlab_age_sec', matlabAgeVal, ...
                    'timeout_sec', 1.5, ...
                    'timestamp_unix', round(state.unixT0 + nowSec, 3));
                wdMsg.data = sanitizeAscii(jsonencode(snap));
                send(wdPub, wdMsg);

                if ~state.pausedTelemetry && ~isempty(gwHbPub) && isvalid(gwHbPub)
                    [hbSec, hbNsec] = splitRosTime(nowSec);
                    gwHbMsg.stamp.sec = hbSec;
                    gwHbMsg.stamp.nanosec = hbNsec;
                    gwHbMsg.frame_id = wdState;
                    send(gwHbPub, gwHbMsg);
                end
            end

            if mod(state.tickCount, statusEveryTicks) == 0
                publishNedStatusNow();
            end
        end
    end

    function wdState = computeWatchdogStateName(nowSec)
        if ~isempty(state.watchdogOverride)
            wdState = state.watchdogOverride;
            return;
        end
        jointAge = max(0.0, nowSec - state.lastJointPubSec);
        if jointAge > 1.5
            wdState = 'FAILSAFE';
        elseif ~isnan(state.lastMatlabHbSec) && (nowSec - state.lastMatlabHbSec) > 1.5
            wdState = 'DEGRADED';
        else
            wdState = 'OK';
        end
    end

    function r = watchdogReason(wdState, jointAge)
        switch wdState
            case 'FAILSAFE'
                r = sprintf('Perte flux /joint_states (%.2fs > 1.50s)', jointAge);
            case 'DEGRADED'
                r = 'Perte heartbeat client MATLAB (> 1.50s)';
            otherwise
                r = 'Liens nominaux (simulation locale)';
        end
    end

    function publishNedStatusNow()
        if ~enableGwMock || isempty(nedStatusPub) || ~isvalid(nedStatusPub)
            return;
        end
        lbl = statusLabelFromCode(state.robotStatusCode);
        st = struct( ...
            'timestamp_unix', round(state.unixT0 + toc(state.t0), 3), ...
            'robot_status', state.robotStatusCode, ...
            'robot_status_label', lbl, ...
            'robot_message', state.robotMessage, ...
            'out_of_bounds', false, ...
            'rpi_overheating', false, ...
            'is_healthy', state.robotStatusCode >= 5 && state.robotStatusCode ~= 13, ...
            'source_fresh', ~state.pausedTelemetry);
        nedStatusMsg.data = sanitizeAscii(jsonencode(st));
        send(nedStatusPub, nedStatusMsg);
    end

    function releaseResources()
        if ~isempty(pubTimer) && isvalid(pubTimer)
            stop(pubTimer);
            delete(pubTimer);
        end
        safeDeleteHandle(srvStop);
        safeDeleteHandle(srvCalibrate);
        safeDeleteHandle(srvLearning);
        safeDeleteHandle(subMatlabHb);
        safeDeleteHandle(subNed);
        safeDeleteHandle(subGen);
        safeDeleteHandle(nedStatusPub);
        safeDeleteHandle(hbEchoPub);
        safeDeleteHandle(gwHbPub);
        safeDeleteHandle(wdPub);
        safeDeleteHandle(jointPub);
        safeDeleteHandle(tfPub);
        safeDeleteHandle(tfStaticPub);
        safeDeleteHandle(node);
        srvStop = [];
        srvCalibrate = [];
        srvLearning = [];
        subMatlabHb = [];
        subNed = [];
        subGen = [];
        nedStatusPub = [];
        hbEchoPub = [];
        gwHbPub = [];
        wdPub = [];
        jointPub = [];
        tfPub = [];
        tfStaticPub = [];
        node = [];
    end

    function stopMock()
        if state.stopped
            return;
        end
        state.stopped = true;
        releaseResources();
        fprintf('[mock_ned_local] Arrêté proprement.\n');
    end
end

function lbl = statusLabelFromCode(code)
    switch code
        case 5
            lbl = 'LEARNING_MODE';
        case 6
            lbl = 'STANDBY';
        case 7
            lbl = 'MOVING';
        case 13
            lbl = 'ESTOP';
        otherwise
            lbl = 'UNKNOWN';
    end
end

function out = ternaryStr(cond, a, b)
    if cond
        out = a;
    else
        out = b;
    end
end

function safeDeleteHandle(h)
    if ~isempty(h) && isa(h, 'handle') && isvalid(h)
        delete(h);
    end
end

function s = sanitizeAscii(rawStr)
    c = char(rawStr);
    c(double(c) > 127) = '?';
    s = c;
end

function [secPart, nsecPart] = splitRosTime(totalSec)
    s = floor(totalSec);
    ns = round((totalSec - s) * 1e9);
    if ns >= 1e9
        s = s + 1;
        ns = 0;
    end
    secPart = int32(s);
    nsecPart = uint32(max(0, ns));
end
