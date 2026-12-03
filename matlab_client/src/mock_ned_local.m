function sim = mock_ned_local(varargin)
%MOCK_NED_LOCAL Simulateur ROS 2 local du Niryo Ned dans MATLAB (zéro robot / zéro Docker).
%
%   sim = mock_ned_local('RateHz', 50)
%   ...
%   sim.stop();
%
%   Publie :
%     - /joint_states (sensor_msgs/JointState, Reliable/Volatile) à RateHz (défaut 50 Hz)
%     - /tf_static    (tf2_msgs/TFMessage, Reliable/TransientLocal)
%     - /tf           (tf2_msgs/TFMessage, Reliable/Volatile)
%   Souscrit à :
%     - /niryo_robot_follow_joint_trajectory_controller/command (trajectory_msgs/JointTrajectory)
%     - /joint_trajectory_controller/command                    (trajectory_msgs/JointTrajectory)

    p = inputParser;
    addParameter(p, 'RateHz', 50, @(x) isnumeric(x) && isreal(x) && isscalar(x) && isfinite(x) && x > 0 && x <= 200);
    addParameter(p, 'NodeName', '/mock_niryo_ned_local', @(x) ischar(x) || isstring(x));
    addParameter(p, 'IdleWave', true, @(x) islogical(x) || isnumeric(x));
    parse(p, varargin{:});

    rateHz = double(p.Results.RateHz);
    nodeName = char(p.Results.NodeName);
    idleWave = logical(p.Results.IdleWave);

    % Nettoyer d'éventuels timers orphelins d'une exécution précédente interrompue
    staleTimers = timerfind('Name', 'MockNedLocalTimer');
    if ~isempty(staleTimers)
        stop(staleTimers);
        delete(staleTimers);
    end

    jointNames = {'joint_1'; 'joint_2'; 'joint_3'; 'joint_4'; 'joint_5'; 'joint_6'};
    node = [];
    jointPub = [];
    tfPub = [];
    tfStaticPub = [];
    subNed = [];
    subGen = [];
    pubTimer = [];

    % État interne partagé entre callbacks et timer
    state = struct();
    state.t0 = tic;
    state.q = zeros(6, 1);
    state.dq = zeros(6, 1);
    state.hasTarget = false;
    state.qStart = zeros(6, 1);
    state.qTarget = zeros(6, 1);
    state.moveStart = 0.0;
    state.moveDuration = 1.0;
    state.tickCount = 0;
    state.stopped = false;

    try
        node = ros2node(nodeName);

        jointPub = ros2publisher(node, '/joint_states', 'sensor_msgs/JointState', ...
            'Reliability', 'reliable', 'Durability', 'volatile', 'History', 'keeplast', 'Depth', 10);

        tfPub = ros2publisher(node, '/tf', 'tf2_msgs/TFMessage', ...
            'Reliability', 'reliable', 'Durability', 'volatile', 'History', 'keeplast', 'Depth', 20);

        tfStaticPub = ros2publisher(node, '/tf_static', 'tf2_msgs/TFMessage', ...
            'Reliability', 'reliable', 'Durability', 'transientlocal', 'History', 'keeplast', 'Depth', 10);

        % Publier une transformée statique world -> base_link (Transient Local)
        staticTfMsg = ros2message('tf2_msgs/TFMessage');
        ts = ros2message('geometry_msgs/TransformStamped');
        ts.header.frame_id = 'world';
        ts.child_frame_id = 'base_link';
        ts.transform.rotation.w = 1.0;
        staticTfMsg.transforms = ts;
        send(tfStaticPub, staticTfMsg);

        % Abonnements trajectoire (Niryo Ned + topic générique)
        subNed = ros2subscriber(node, '/niryo_robot_follow_joint_trajectory_controller/command', ...
            'trajectory_msgs/JointTrajectory', @onTrajectoryCmd, ...
            'Reliability', 'reliable', 'Durability', 'volatile', 'History', 'keeplast', 'Depth', 5);
        subGen = ros2subscriber(node, '/joint_trajectory_controller/command', ...
            'trajectory_msgs/JointTrajectory', @onTrajectoryCmd, ...
            'Reliability', 'reliable', 'Durability', 'volatile', 'History', 'keeplast', 'Depth', 5);

        jsMsg = ros2message('sensor_msgs/JointState');
        jsMsg.name = jointNames;
        jsMsg.effort = zeros(6, 1);

        dynTfMsg = ros2message('tf2_msgs/TFMessage');
        dynTs = ros2message('geometry_msgs/TransformStamped');
        dynTs.header.frame_id = 'base_link';
        dynTs.child_frame_id = 'shoulder_link';
        dynTs.transform.translation.z = 0.1065;
        dynTs.transform.rotation.w = 1.0;
        dynTfMsg.transforms = dynTs;

        period = round(1.0 / rateHz, 4);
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

    fprintf('[mock_ned_local] Démarré sur ROS_DOMAIN_ID=%s à %.1f Hz (/joint_states, /tf, /tf_static).\n', ...
        getenv('ROS_DOMAIN_ID'), rateHz);

    sim = struct();
    sim.node = node;
    sim.jointPub = jointPub;
    sim.tfPub = tfPub;
    sim.tfStaticPub = tfStaticPub;
    sim.subNed = subNed;
    sim.subGen = subGen;
    sim.timer = pubTimer;
    sim.getPositions = @getPositions;
    sim.stop = @stopMock;

    function q = getPositions()
        q = state.q;
    end

    function onTrajectoryCmd(msg)
        if state.stopped || isempty(msg.points)
            return;
        end
        lastPt = msg.points(end);
        nowSec = toc(state.t0);
        target = state.q;
        if ~isempty(msg.joint_names)
            for k = 1:numel(msg.joint_names)
                idx = find(strcmp(jointNames, msg.joint_names{k}), 1);
                if ~isempty(idx) && k <= numel(lastPt.positions)
                    target(idx) = double(lastPt.positions(k));
                end
            end
        elseif numel(lastPt.positions) == 6
            target = double(lastPt.positions(:));
        end
        dur = double(lastPt.time_from_start.sec) + double(lastPt.time_from_start.nanosec) * 1e-9;
        state.qStart = state.q;
        state.qTarget = target;
        state.moveStart = nowSec;
        state.moveDuration = max(0.1, dur);
        state.hasTarget = true;
        fprintf('[mock_ned_local] Commande trajectoire reçue (durée=%.2fs) : [%s] rad\n', ...
            state.moveDuration, num2str(target', '%.2f '));
    end

    function onTimerTick(~, ~)
        if state.stopped || isempty(jointPub) || ~isvalid(jointPub) || isempty(tfPub) || ~isvalid(tfPub)
            return;
        end
        nowSec = toc(state.t0);
        if state.hasTarget
            elapsed = max(0.0, nowSec - state.moveStart);
            alpha = min(1.0, elapsed / state.moveDuration);
            smooth = 0.5 * (1.0 - cos(pi * alpha));
            if alpha < 1.0
                dsmooth = (0.5 * pi / state.moveDuration) * sin(pi * alpha);
            else
                dsmooth = 0.0;
            end
            state.q = state.qStart + smooth * (state.qTarget - state.qStart);
            state.dq = dsmooth * (state.qTarget - state.qStart);
        elseif idleWave
            phases = (0:5)' * 0.45;
            amp = [0.35; 0.20; 0.25; 0.30; 0.20; 0.40];
            omega = 0.7;
            state.q = amp .* sin(omega * nowSec + phases);
            state.dq = amp .* omega .* cos(omega * nowSec + phases);
        end

        [secPart, nsecPart] = splitRosTime(nowSec);
        jsMsg.header.stamp.sec = secPart;
        jsMsg.header.stamp.nanosec = nsecPart;
        jsMsg.header.frame_id = 'base_link';
        jsMsg.position = state.q;
        jsMsg.velocity = state.dq;
        send(jointPub, jsMsg);

        state.tickCount = state.tickCount + 1;
        if mod(state.tickCount, 2) == 0
            halfYaw = 0.5 * state.q(1);
            dynTfMsg.transforms(1).header.stamp.sec = secPart;
            dynTfMsg.transforms(1).header.stamp.nanosec = nsecPart;
            dynTfMsg.transforms(1).transform.rotation.z = sin(halfYaw);
            dynTfMsg.transforms(1).transform.rotation.w = cos(halfYaw);
            send(tfPub, dynTfMsg);
        end
    end

    function releaseResources()
        if ~isempty(pubTimer) && isvalid(pubTimer)
            stop(pubTimer);
            delete(pubTimer);
        end
        % Libération explicite des handles DDS (même si sim reste dans le workspace appelant)
        safeDeleteHandle(subNed);
        safeDeleteHandle(subGen);
        safeDeleteHandle(jointPub);
        safeDeleteHandle(tfPub);
        safeDeleteHandle(tfStaticPub);
        safeDeleteHandle(node);
        subNed = [];
        subGen = [];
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

function safeDeleteHandle(h)
    if ~isempty(h) && isa(h, 'handle') && isvalid(h)
        delete(h);
    end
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
