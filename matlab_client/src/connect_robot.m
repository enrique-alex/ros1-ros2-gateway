function conn = connect_robot(varargin)
%CONNECT_ROBOT Découvre la passerelle ROS 2 et valide l'alignement QoS sur /joint_states.
%
%   conn = connect_robot()
%   conn = connect_robot('TimeoutSec', 5.0, 'CmdTopic', '/niryo_robot_follow_joint_trajectory_controller/command')
%
%   Vérifie explicitement :
%     1. La visibilité réseau des topics attendus sur le ROS_DOMAIN_ID courant.
%     2. La réception réelle d'un message /joint_states (prouve la compatibilité QoS).
%     3. La préparation d'un publisher trajectory_msgs/JointTrajectory (Reliable).

    p = inputParser;
    addParameter(p, 'NodeName', '/matlab_gateway_client', @(x) ischar(x) || isstring(x));
    addParameter(p, 'JointTopic', '/joint_states', @(x) ischar(x) || isstring(x));
    addParameter(p, 'CmdTopic', '/niryo_robot_follow_joint_trajectory_controller/command', @(x) ischar(x) || isstring(x));
    addParameter(p, 'TimeoutSec', 5.0, @(x) isnumeric(x) && isscalar(x) && x > 0);
    parse(p, varargin{:});

    nodeName = char(p.Results.NodeName);
    jointTopic = char(p.Results.JointTopic);
    cmdTopic = char(p.Results.CmdTopic);
    timeoutSec = double(p.Results.TimeoutSec);

    fprintf('[connect_robot] Création nœud %s (ROS_DOMAIN_ID=%s, RMW=%s)...\n', ...
        nodeName, getenv('ROS_DOMAIN_ID'), getenv('RMW_IMPLEMENTATION'));
    node = ros2node(nodeName);

    % Abonnement avec QoS alignée sur bridge_topics.yaml (Reliable / Volatile / KeepLast 10)
    jointSub = ros2subscriber(node, jointTopic, 'sensor_msgs/JointState', ...
        'Reliability', 'reliable', 'Durability', 'volatile', 'History', 'keeplast', 'Depth', 10);

    % Abonnement optionnel /tf_static (Transient Local impératif)
    tfStaticSub = ros2subscriber(node, '/tf_static', 'tf2_msgs/TFMessage', ...
        'Reliability', 'reliable', 'Durability', 'transientlocal', 'History', 'keeplast', 'Depth', 10);

    % Publisher commande trajectoire (Reliable)
    trajPub = ros2publisher(node, cmdTopic, 'trajectory_msgs/JointTrajectory', ...
        'Reliability', 'reliable', 'Durability', 'volatile', 'History', 'keeplast', 'Depth', 5);

    fprintf('[connect_robot] Attente premier message %s (timeout=%.1fs)...\n', jointTopic, timeoutSec);
    try
        firstMsg = receive(jointSub, timeoutSec);
    catch ex
        topics = ros2('topic', 'list');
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

    conn = struct();
    conn.node = node;
    conn.jointSub = jointSub;
    conn.tfStaticSub = tfStaticSub;
    conn.trajPub = trajPub;
    conn.jointTopic = jointTopic;
    conn.cmdTopic = cmdTopic;
    conn.jointNames = jointNames;
    conn.lastJointState = firstMsg;
    conn.lastTfStatic = lastTfStatic;
    conn.isConnected = true;
    conn.close = @closeConnection;

    function closeConnection()
        clear jointSub tfStaticSub trajPub node;
        fprintf('[connect_robot] Connexion ROS 2 fermée proprement.\n');
    end
end
