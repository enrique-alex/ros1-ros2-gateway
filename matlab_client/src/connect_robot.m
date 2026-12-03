function conn = connect_robot(varargin)
%CONNECT_ROBOT Découvre la passerelle ROS 2, valide les QoS et active le heartbeat Watchdog.
%
%   conn = connect_robot()
%   conn = connect_robot('TimeoutSec', 5.0, 'CmdTopic', '/niryo_robot_follow_joint_trajectory_controller/command')
%
%   Vérifie explicitement :
%     1. La visibilité réseau des topics attendus sur le ROS_DOMAIN_ID courant.
%     2. La réception réelle d'un message /joint_states (prouve la compatibilité QoS).
%     3. La préparation d'un publisher trajectory_msgs/JointTrajectory (Reliable).
%     4. L'émission d'un heartbeat /gateway/matlab_heartbeat (2 Hz, BestEffort) et
%        l'écoute de /gateway/watchdog_state pour satisfaire REQ-SAFE-02 (coupure < 1,5 s).

    p = inputParser;
    addParameter(p, 'NodeName', '/matlab_gateway_client', @(x) ischar(x) || isstring(x));
    addParameter(p, 'JointTopic', '/joint_states', @(x) ischar(x) || isstring(x));
    addParameter(p, 'CmdTopic', '/niryo_robot_follow_joint_trajectory_controller/command', @(x) ischar(x) || isstring(x));
    addParameter(p, 'TimeoutSec', 5.0, @(x) isnumeric(x) && isreal(x) && isscalar(x) && isfinite(x) && x > 0);
    addParameter(p, 'EnableHeartbeat', true, @(x) islogical(x) || isnumeric(x));
    addParameter(p, 'HeartbeatHz', 2.0, @(x) isnumeric(x) && isreal(x) && isscalar(x) && isfinite(x) && x > 0 && x <= 20);
    parse(p, varargin{:});

    nodeName = char(p.Results.NodeName);
    jointTopic = char(p.Results.JointTopic);
    cmdTopic = char(p.Results.CmdTopic);
    timeoutSec = double(p.Results.TimeoutSec);
    enableHb = logical(p.Results.EnableHeartbeat);
    hbHz = double(p.Results.HeartbeatHz);

    fprintf('[connect_robot] Création nœud %s (ROS_DOMAIN_ID=%s, RMW=%s)...\n', ...
        nodeName, getenv('ROS_DOMAIN_ID'), getenv('RMW_IMPLEMENTATION'));
    node = [];
    jointSub = [];
    tfStaticSub = [];
    watchdogSub = [];
    gwHbSub = [];
    trajPub = [];
    hbPub = [];
    hbTimer = [];
    hbT0 = tic;
    isClosed = false;

    try
        node = ros2node(nodeName);

        % Abonnement avec QoS alignée sur bridge_topics.yaml (Reliable / Volatile / KeepLast 10)
        jointSub = ros2subscriber(node, jointTopic, 'sensor_msgs/JointState', ...
            'Reliability', 'reliable', 'Durability', 'volatile', 'History', 'keeplast', 'Depth', 10);

        % Abonnement optionnel /tf_static (Transient Local impératif)
        tfStaticSub = ros2subscriber(node, '/tf_static', 'tf2_msgs/TFMessage', ...
            'Reliability', 'reliable', 'Durability', 'transientlocal', 'History', 'keeplast', 'Depth', 10);

        % Abonnements Watchdog passerelle (REQ-SAFE-02)
        watchdogSub = ros2subscriber(node, '/gateway/watchdog_state', 'std_msgs/String', ...
            'Reliability', 'reliable', 'Durability', 'transientlocal', 'History', 'keeplast', 'Depth', 1);
        gwHbSub = ros2subscriber(node, '/gateway/heartbeat', 'std_msgs/Header', ...
            'Reliability', 'besteffort', 'Durability', 'volatile', 'History', 'keeplast', 'Depth', 5);

        % Publisher commande trajectoire (Reliable)
        trajPub = ros2publisher(node, cmdTopic, 'trajectory_msgs/JointTrajectory', ...
            'Reliability', 'reliable', 'Durability', 'volatile', 'History', 'keeplast', 'Depth', 5);

        fprintf('[connect_robot] Attente premier message %s (timeout=%.1fs)...\n', jointTopic, timeoutSec);
        try
            firstMsg = receive(jointSub, timeoutSec);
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

        % Lecture non-bloquante de /tf_static (TransientLocal arrive dès la création du subscriber)
        lastTfStatic = tfStaticSub.LatestMessage;
        if isempty(lastTfStatic)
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
                'Period', max(0.05, round(1.0 / hbHz, 4)), ...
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
    conn.tfStaticSub = tfStaticSub;
    conn.watchdogSub = watchdogSub;
    conn.gatewayHeartbeatSub = gwHbSub;
    conn.matlabHeartbeatPub = hbPub;
    conn.heartbeatTimer = hbTimer;
    conn.trajPub = trajPub;
    conn.jointTopic = jointTopic;
    conn.cmdTopic = cmdTopic;
    conn.jointNames = jointNames;
    conn.lastJointState = firstMsg;
    conn.lastTfStatic = lastTfStatic;
    conn.isConnected = true;
    conn.getWatchdogState = @getWatchdogState;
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

    function releaseResources()
        if ~isempty(hbTimer) && isvalid(hbTimer)
            stop(hbTimer);
            delete(hbTimer);
        end
        % Libération explicite des handles DDS (même si conn reste dans le workspace appelant)
        safeDeleteHandle(jointSub);
        safeDeleteHandle(tfStaticSub);
        safeDeleteHandle(watchdogSub);
        safeDeleteHandle(gwHbSub);
        safeDeleteHandle(hbPub);
        safeDeleteHandle(trajPub);
        safeDeleteHandle(node);
        jointSub = [];
        tfStaticSub = [];
        watchdogSub = [];
        gwHbSub = [];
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
