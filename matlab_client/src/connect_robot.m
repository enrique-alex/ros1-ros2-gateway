function conn = connect_robot(varargin)
%CONNECT_ROBOT Découvre la passerelle ROS 2, valide les QoS et active le heartbeat Watchdog.
%
%   conn = connect_robot()
%   conn = connect_robot('TimeoutSec', 5.0, 'CmdTopic', '/niryo_robot_follow_joint_trajectory_controller/command')
%   conn = connect_robot('JointCallback', @cb, 'WaitForFirstMessage', false)
%
%   Vérifie explicitement :
%     1. La visibilité réseau des topics attendus sur le ROS_DOMAIN_ID courant.
%     2. La réception d'un message /joint_states (prouve la compatibilité QoS), en mode
%        bloquant (CLI) ou asynchrone par callbacks (NedTwin UI, zéro receive() bloquant).
%     3. La préparation d'un publisher trajectory_msgs/JointTrajectory (Reliable) et des
%        clients de services Couche 2 (/gateway/ned/stop, /calibrate, /learning_mode).
%     4. L'émission d'un heartbeat /gateway/matlab_heartbeat (2 Hz, BestEffort) et
%        l'écoute de /gateway/watchdog_state, /gateway/heartbeat et /gateway/heartbeat_echo.

    p = inputParser;
    addParameter(p, 'NodeName', '/matlab_gateway_client', @(x) ischar(x) || isstring(x));
    addParameter(p, 'JointTopic', '/joint_states', @(x) ischar(x) || isstring(x));
    addParameter(p, 'CmdTopic', '/niryo_robot_follow_joint_trajectory_controller/command', @(x) ischar(x) || isstring(x));
    addParameter(p, 'TimeoutSec', 5.0, @(x) isnumeric(x) && isreal(x) && isscalar(x) && isfinite(x) && x > 0);
    addParameter(p, 'EnableHeartbeat', true, @(x) islogical(x) || isnumeric(x));
    addParameter(p, 'HeartbeatHz', 2.0, @(x) isnumeric(x) && isreal(x) && isscalar(x) && isfinite(x) && x > 0 && x <= 20);
    addParameter(p, 'WaitForFirstMessage', true, @(x) islogical(x) || isnumeric(x));
    addParameter(p, 'EnableServices', true, @(x) islogical(x) || isnumeric(x));
    addParameter(p, 'EnableNedStatus', true, @(x) islogical(x) || isnumeric(x));
    addParameter(p, 'JointCallback', [], @(x) isempty(x) || isa(x, 'function_handle'));
    addParameter(p, 'WatchdogCallback', [], @(x) isempty(x) || isa(x, 'function_handle'));
    addParameter(p, 'GatewayHeartbeatCallback', [], @(x) isempty(x) || isa(x, 'function_handle'));
    addParameter(p, 'HeartbeatEchoCallback', [], @(x) isempty(x) || isa(x, 'function_handle'));
    addParameter(p, 'NedStatusCallback', [], @(x) isempty(x) || isa(x, 'function_handle'));
    parse(p, varargin{:});

    nodeName = char(p.Results.NodeName);
    jointTopic = char(p.Results.JointTopic);
    cmdTopic = char(p.Results.CmdTopic);
    timeoutSec = double(p.Results.TimeoutSec);
    enableHb = logical(p.Results.EnableHeartbeat);
    hbHz = double(p.Results.HeartbeatHz);
    waitFirst = logical(p.Results.WaitForFirstMessage);
    enableServices = logical(p.Results.EnableServices);
    enableNedStatus = logical(p.Results.EnableNedStatus);
    jointCb = p.Results.JointCallback;
    watchdogCb = p.Results.WatchdogCallback;
    gwHbCb = p.Results.GatewayHeartbeatCallback;
    hbEchoCb = p.Results.HeartbeatEchoCallback;
    nedStatusCb = p.Results.NedStatusCallback;

    fprintf('[connect_robot] Création nœud %s (ROS_DOMAIN_ID=%s, RMW=%s)...\n', ...
        nodeName, getenv('ROS_DOMAIN_ID'), getenv('RMW_IMPLEMENTATION'));
    node = [];
    jointSub = [];
    tfStaticSub = [];
    watchdogSub = [];
    gwHbSub = [];
    hbEchoSub = [];
    nedStatusSub = [];
    trajPub = [];
    hbPub = [];
    hbTimer = [];
    stopClient = [];
    calibrateClient = [];
    learningModeClient = [];
    hbT0 = tic;
    isClosed = false;

    try
        node = ros2node(nodeName);

        % Abonnement /joint_states aligné sur bridge_topics.yaml (Reliable / Volatile / KeepLast 10)
        if isempty(jointCb)
            jointSub = ros2subscriber(node, jointTopic, 'sensor_msgs/JointState', ...
                'Reliability', 'reliable', 'Durability', 'volatile', 'History', 'keeplast', 'Depth', 10);
        else
            jointSub = ros2subscriber(node, jointTopic, 'sensor_msgs/JointState', jointCb, ...
                'Reliability', 'reliable', 'Durability', 'volatile', 'History', 'keeplast', 'Depth', 10);
        end

        % Abonnement optionnel /tf_static (Transient Local impératif)
        tfStaticSub = ros2subscriber(node, '/tf_static', 'tf2_msgs/TFMessage', ...
            'Reliability', 'reliable', 'Durability', 'transientlocal', 'History', 'keeplast', 'Depth', 10);

        % Abonnements Watchdog passerelle (REQ-SAFE-02)
        if isempty(watchdogCb)
            watchdogSub = ros2subscriber(node, '/gateway/watchdog_state', 'std_msgs/String', ...
                'Reliability', 'reliable', 'Durability', 'transientlocal', 'History', 'keeplast', 'Depth', 5);
        else
            watchdogSub = ros2subscriber(node, '/gateway/watchdog_state', 'std_msgs/String', watchdogCb, ...
                'Reliability', 'reliable', 'Durability', 'transientlocal', 'History', 'keeplast', 'Depth', 5);
        end

        if isempty(gwHbCb)
            gwHbSub = ros2subscriber(node, '/gateway/heartbeat', 'std_msgs/Header', ...
                'Reliability', 'besteffort', 'Durability', 'volatile', 'History', 'keeplast', 'Depth', 5);
        else
            gwHbSub = ros2subscriber(node, '/gateway/heartbeat', 'std_msgs/Header', gwHbCb, ...
                'Reliability', 'besteffort', 'Durability', 'volatile', 'History', 'keeplast', 'Depth', 5);
        end

        if ~isempty(hbEchoCb)
            hbEchoSub = ros2subscriber(node, '/gateway/heartbeat_echo', 'std_msgs/Header', hbEchoCb, ...
                'Reliability', 'besteffort', 'Durability', 'volatile', 'History', 'keeplast', 'Depth', 5);
        end

        if enableNedStatus
            if isempty(nedStatusCb)
                nedStatusSub = ros2subscriber(node, '/gateway/ned/status_json', 'std_msgs/String', ...
                    'Reliability', 'reliable', 'Durability', 'transientlocal', 'History', 'keeplast', 'Depth', 5);
            else
                nedStatusSub = ros2subscriber(node, '/gateway/ned/status_json', 'std_msgs/String', nedStatusCb, ...
                    'Reliability', 'reliable', 'Durability', 'transientlocal', 'History', 'keeplast', 'Depth', 5);
            end
        end

        % Publisher commande trajectoire (Reliable)
        trajPub = ros2publisher(node, cmdTopic, 'trajectory_msgs/JointTrajectory', ...
            'Reliability', 'reliable', 'Durability', 'volatile', 'History', 'keeplast', 'Depth', 5);

        % Clients de services Couche 2 pré-instanciés (zéro délai de découverte lors d'un arrêt d'urgence)
        if enableServices
            stopClient = ros2svcclient(node, '/gateway/ned/stop', 'std_srvs/Trigger');
            calibrateClient = ros2svcclient(node, '/gateway/ned/calibrate', 'std_srvs/Trigger');
            learningModeClient = ros2svcclient(node, '/gateway/ned/learning_mode', 'std_srvs/SetBool');
        end

        jointNames = {};
        if waitFirst
            fprintf('[connect_robot] Attente premier message %s (timeout=%.1fs)...\n', jointTopic, timeoutSec);
            try
                if isempty(jointCb)
                    firstMsg = receive(jointSub, timeoutSec);
                else
                    tWait = tic;
                    while isempty(jointSub.LatestMessage) && toc(tWait) < timeoutSec
                        pause(0.02);
                    end
                    firstMsg = jointSub.LatestMessage;
                    if isempty(firstMsg)
                        error('connect_robot:Timeout', 'Aucun message reçu sur %s en %.1fs.', jointTopic, timeoutSec);
                    end
                end
            catch ex
                try
                    topics = ros2('topic', 'list');
                catch
                    topics = {};
                end
                fprintf(2, '[connect_robot][ERROR] Aucun message reçu sur %s en %.1fs.\n', jointTopic, timeoutSec);
                fprintf(2, '  Topics visibles (%d) : %s\n', numel(topics), strjoin(topics', ', '));
                fprintf(2, '  Causes probables : QoS incompatible (BestEffort vs Reliable), pare-feu Windows, ou FASTRTPS_DEFAULT_PROFILES_FILE absent.\n');
                rethrow(ex);
            end
            jointNames = firstMsg.name;
            fprintf('[connect_robot][OK] Connecté ! %d articulations détectées : %s\n', ...
                numel(jointNames), strjoin(jointNames', ', '));
        else
            firstMsg = jointSub.LatestMessage;
            if ~isempty(firstMsg)
                jointNames = firstMsg.name;
            end
        end

        % Lecture de /tf_static (non-bloquante si WaitForFirstMessage=false)
        lastTfStatic = tfStaticSub.LatestMessage;
        if isempty(lastTfStatic) && waitFirst
            try
                lastTfStatic = receive(tfStaticSub, min(1.5, timeoutSec));
            catch
                lastTfStatic = tfStaticSub.LatestMessage;
            end
        end

        % Heartbeat MATLAB -> RPi Watchdog (/gateway/matlab_heartbeat, BestEffort)
        if enableHb
            staleHb = timerfind('Name', 'MatlabGatewayHeartbeatTimer');
            if ~isempty(staleHb)
                stop(staleHb);
                delete(staleHb);
            end
            hbPub = ros2publisher(node, '/gateway/matlab_heartbeat', 'std_msgs/Header', ...
                'Reliability', 'besteffort', 'Durability', 'volatile', 'History', 'keeplast', 'Depth', 5);
            hbMsg = ros2message('std_msgs/Header');
            hbMsg.frame_id = 'matlab_client';
            hbTimer = timer( ...
                'Name', 'MatlabGatewayHeartbeatTimer', ...
                'ExecutionMode', 'fixedRate', ...
                'BusyMode', 'drop', ...
                'Period', max(0.05, round(1.0 / hbHz, 3)), ...
                'TimerFcn', @onHeartbeatTick, ...
                'ErrorFcn', @(~, evt) fprintf(2, '[connect_robot][HeartbeatError] %s\n', evt.Data.message));
            start(hbTimer);
        end
    catch initEx
        releaseResources();
        rethrow(initEx);
    end

    conn = struct();
    conn.node = node;
    conn.jointSub = jointSub;
    conn.hasJointCallback = ~isempty(jointCb);
    conn.tfStaticSub = tfStaticSub;
    conn.watchdogSub = watchdogSub;
    conn.gatewayHeartbeatSub = gwHbSub;
    conn.heartbeatEchoSub = hbEchoSub;
    conn.nedStatusSub = nedStatusSub;
    conn.matlabHeartbeatPub = hbPub;
    conn.heartbeatTimer = hbTimer;
    conn.trajPub = trajPub;
    conn.stopClient = stopClient;
    conn.calibrateClient = calibrateClient;
    conn.learningModeClient = learningModeClient;
    conn.jointTopic = jointTopic;
    conn.cmdTopic = cmdTopic;
    conn.jointNames = jointNames;
    conn.lastJointState = firstMsg;
    conn.lastTfStatic = lastTfStatic;
    conn.isConnected = ~isempty(firstMsg) || ~waitFirst;
    conn.getHeartbeatMonoSec = @() toc(hbT0);
    conn.getWatchdogState = @getWatchdogState;
    conn.getNedStatus = @getNedStatus;
    conn.callStop = @callStopService;
    conn.callCalibrate = @callCalibrateService;
    conn.callLearningMode = @callLearningModeService;
    conn.close = @closeConnection;

    function onHeartbeatTick(~, ~)
        if isClosed || isempty(hbPub) || (isa(hbPub, 'handle') && ~isvalid(hbPub))
            return;
        end
        elapsed = toc(hbT0);
        s = floor(elapsed);
        ns = round((elapsed - s) * 1e9);
        if ns >= 1e9
            s = s + 1;
            ns = 0;
        end
        hbMsg.stamp.sec = int32(s);
        hbMsg.stamp.nanosec = uint32(max(0, ns));
        send(hbPub, hbMsg);
    end

    function stateStruct = getWatchdogState()
        if isClosed || isempty(watchdogSub) || (isa(watchdogSub, 'handle') && ~isvalid(watchdogSub))
            stateStruct = struct('state', 'CLOSED', 'raw', '');
            return;
        end
        latest = watchdogSub.LatestMessage;
        if isempty(latest) || isempty(latest.data)
            stateStruct = struct('state', 'UNAVAILABLE', 'raw', '');
            return;
        end
        try
            stateStruct = jsondecode(char(latest.data));
        catch
            stateStruct = struct('state', 'PARSE_ERROR', 'raw', char(latest.data));
        end
    end

    function statusStruct = getNedStatus()
        if isClosed || isempty(nedStatusSub) || (isa(nedStatusSub, 'handle') && ~isvalid(nedStatusSub))
            statusStruct = struct('robot_status_label', 'CLOSED', 'is_healthy', false, 'source_fresh', false);
            return;
        end
        latest = nedStatusSub.LatestMessage;
        if isempty(latest) || isempty(latest.data)
            statusStruct = struct('robot_status_label', 'UNAVAILABLE', 'is_healthy', false, 'source_fresh', false);
            return;
        end
        try
            statusStruct = jsondecode(char(latest.data));
        catch
            statusStruct = struct('robot_status_label', 'PARSE_ERROR', 'is_healthy', false, 'source_fresh', false);
        end
    end

    function [ok, msgTxt] = callStopService(callTimeoutSec)
        if nargin < 1 || isempty(callTimeoutSec)
            callTimeoutSec = 1.5;
        end
        [ok, msgTxt] = invokeTriggerClient(stopClient, '/gateway/ned/stop', callTimeoutSec);
    end

    function [ok, msgTxt] = callCalibrateService(callTimeoutSec)
        if nargin < 1 || isempty(callTimeoutSec)
            callTimeoutSec = 10.0;
        end
        [ok, msgTxt] = invokeTriggerClient(calibrateClient, '/gateway/ned/calibrate', callTimeoutSec);
    end

    function [ok, msgTxt] = callLearningModeService(enableFlag, callTimeoutSec)
        if nargin < 2 || isempty(callTimeoutSec)
            callTimeoutSec = 3.0;
        end
        if isClosed || isempty(learningModeClient) || ~isvalid(learningModeClient)
            ok = false;
            msgTxt = 'Client /gateway/ned/learning_mode fermé ou indisponible.';
            return;
        end
        if ~isServerAvailable(learningModeClient)
            ok = false;
            msgTxt = 'Service /gateway/ned/learning_mode non détecté sur le réseau ROS 2.';
            return;
        end
        try
            req = ros2message(learningModeClient);
            req.data = logical(enableFlag);
            resp = call(learningModeClient, req, 'Timeout', double(callTimeoutSec));
            ok = logical(resp.success);
            msgTxt = char(resp.message);
        catch srvEx
            ok = false;
            msgTxt = sprintf('Échec appel /gateway/ned/learning_mode : %s', srvEx.message);
        end
    end

    function [ok, msgTxt] = invokeTriggerClient(cli, srvName, callTimeoutSec)
        if isClosed || isempty(cli) || ~isvalid(cli)
            ok = false;
            msgTxt = sprintf('Client %s fermé ou indisponible.', srvName);
            return;
        end
        if ~isServerAvailable(cli)
            ok = false;
            msgTxt = sprintf('Service %s non disponible (façade Couche 2 absente ou hors ligne).', srvName);
            return;
        end
        try
            req = ros2message(cli);
            resp = call(cli, req, 'Timeout', double(callTimeoutSec));
            ok = logical(resp.success);
            msgTxt = char(resp.message);
        catch srvEx
            ok = false;
            msgTxt = sprintf('Erreur service %s : %s', srvName, srvEx.message);
        end
    end

    function releaseResources()
        if ~isempty(hbTimer) && isvalid(hbTimer)
            stop(hbTimer);
            delete(hbTimer);
        end
        safeDeleteHandle(stopClient);
        safeDeleteHandle(calibrateClient);
        safeDeleteHandle(learningModeClient);
        safeDeleteHandle(jointSub);
        safeDeleteHandle(tfStaticSub);
        safeDeleteHandle(watchdogSub);
        safeDeleteHandle(gwHbSub);
        safeDeleteHandle(hbEchoSub);
        safeDeleteHandle(nedStatusSub);
        safeDeleteHandle(hbPub);
        safeDeleteHandle(trajPub);
        safeDeleteHandle(node);
        stopClient = [];
        calibrateClient = [];
        learningModeClient = [];
        jointSub = [];
        tfStaticSub = [];
        watchdogSub = [];
        gwHbSub = [];
        hbEchoSub = [];
        nedStatusSub = [];
        hbPub = [];
        trajPub = [];
        node = [];
    end

    function closeConnection()
        if isClosed
            return;
        end
        isClosed = true;
        releaseResources();
        fprintf('[connect_robot] Connexion ROS 2 fermée proprement.\n');
    end
end

function safeDeleteHandle(h)
    if ~isempty(h) && isa(h, 'handle') && isvalid(h)
        delete(h);
    end
end
