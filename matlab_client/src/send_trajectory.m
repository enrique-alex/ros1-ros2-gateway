function report = send_trajectory(targetPositionsRad, varargin)
%SEND_TRAJECTORY Valide et publie une consigne trajectory_msgs/JointTrajectory sécurisée.
%
%   report = send_trajectory([0, -0.3, 0.4, 0, -0.5, 0], 'DurationSec', 3.0)
%   report = send_trajectory([0, 0, 0, 0, 0, 0], 'Connection', conn, 'DryRun', true)
%   report = send_trajectory([0.2, -0.1, 0.3, 0.0], 'JointNames', {'axis_1','axis_2','axis_3','axis_4'}, ...
%       'JointLimitsRad', [-pi pi; -pi pi; -pi pi; -pi pi], 'CmdTopic', '/joint_trajectory_controller/command')
%
%   Garde-fous sécurité (REQ-SAFE-01) :
%     - Rejette toute valeur non numérique, complexe, NaN, Inf ou dimension incompatible.
%     - Vérifie l'enveloppe articulaire conservatrice commune Ned 1 & Ned 2 (source ned_ros)
%       avec marge de sécurité (défaut 2 deg), ou les limites personnalisées pour tout autre robot.
%     - Vérifie la vitesse articulaire moyenne max (défaut 1.2 rad/s) en alignant par nom d'axe.

    defaultJointNames = {'joint_1'; 'joint_2'; 'joint_3'; 'joint_4'; 'joint_5'; 'joint_6'};
    defaultCmdTopic = '/niryo_robot_follow_joint_trajectory_controller/command';

    p = inputParser;
    addRequired(p, 'targetPositionsRad');
    addParameter(p, 'Connection', [], @(x) isempty(x) || isstruct(x));
    addParameter(p, 'DurationSec', 3.0, @(x) isnumeric(x) && isreal(x) && isscalar(x) && isfinite(x) && x >= 0.5);
    addParameter(p, 'SafetyMarginDeg', 2.0, @(x) isnumeric(x) && isreal(x) && isscalar(x) && isfinite(x) && x >= 0);
    addParameter(p, 'MaxVelRadPerSec', 1.2, @(x) isnumeric(x) && isreal(x) && isscalar(x) && isfinite(x) && x > 0);
    addParameter(p, 'CmdTopic', defaultCmdTopic, @(x) (ischar(x) || isstring(x)) && strlength(string(x)) > 0);
    addParameter(p, 'JointNames', defaultJointNames, @(x) (iscellstr(x) || isstring(x)) && ~isempty(x));
    addParameter(p, 'JointLimitsRad', [], @(x) isempty(x) || (isnumeric(x) && isreal(x) && size(x, 2) == 2 && all(isfinite(x(:)))));
    addParameter(p, 'DiscoveryWaitSec', 1.3, @(x) isnumeric(x) && isreal(x) && isscalar(x) && isfinite(x) && x >= 0);
    addParameter(p, 'DryRun', false, @(x) islogical(x) || isnumeric(x));
    parse(p, targetPositionsRad, varargin{:});

    qTarget = p.Results.targetPositionsRad;
    conn = p.Results.Connection;
    durationSec = double(p.Results.DurationSec);
    marginRad = deg2rad(double(p.Results.SafetyMarginDeg));
    maxVel = double(p.Results.MaxVelRadPerSec);
    cmdTopicExplicit = ~any(strcmp(p.UsingDefaults, 'CmdTopic'));
    cmdTopic = char(p.Results.CmdTopic);
    jointNames = cellstr(string(p.Results.JointNames(:)));
    customLimits = p.Results.JointLimitsRad;
    discoveryWaitSec = double(p.Results.DiscoveryWaitSec);
    dryRun = logical(p.Results.DryRun);

    nJoints = numel(jointNames);

    % Résoudre le topic cible de façon cohérente entre DryRun=true et DryRun=false
    if ~isempty(conn) && ~cmdTopicExplicit && isfield(conn, 'cmdTopic') && ~isempty(conn.cmdTopic)
        cmdTopic = char(conn.cmdTopic);
    end

    % 1. Validation stricte de type, réalité, dimension et finitude
    if ~isnumeric(qTarget) || ~isreal(qTarget) || isempty(qTarget) || numel(qTarget) ~= nJoints || any(~isfinite(qTarget))
        error('send_trajectory:InvalidTarget', ...
            'targetPositionsRad doit être un vecteur numérique réel fini de %d angles (rad).', nJoints);
    end
    qTarget = double(qTarget(:));

    % 2. Enveloppe articulaire sécurisée
    if isempty(customLimits)
        if nJoints ~= 6
            error('send_trajectory:MissingLimits', ...
                'JointLimitsRad (Nx2) est requis lorsque JointNames ne comporte pas 6 axes Niryo Ned.');
        end
        % Intersection conservatrice Ned 1 & Ned 2 relevée dans ned_ros
        limitsLowDeg  = [-170.00; -105.00; -76.78; -119.75; -110.01; -144.96];
        limitsHighDeg = [ 170.00;   34.96;  85.50;  119.75;   60.17;  144.96];
        limitsLowRad  = deg2rad(limitsLowDeg) + marginRad;
        limitsHighRad = deg2rad(limitsHighDeg) - marginRad;
    else
        if size(customLimits, 1) ~= nJoints || any(customLimits(:, 1) >= customLimits(:, 2))
            error('send_trajectory:InvalidLimits', ...
                'JointLimitsRad doit être une matrice %dx2 avec borne_basse < borne_haute.', nJoints);
        end
        limitsLowRad  = double(customLimits(:, 1)) + marginRad;
        limitsHighRad = double(customLimits(:, 2)) - marginRad;
    end

    if any(limitsLowRad >= limitsHighRad)
        error('send_trajectory:InvalidMargin', ...
            'SafetyMarginDeg (%.2f deg) est trop grand par rapport à la course articulaire.', ...
            rad2deg(marginRad));
    end

    for i = 1:nJoints
        if qTarget(i) < limitsLowRad(i) || qTarget(i) > limitsHighRad(i)
            error('send_trajectory:JointLimitExceeded', ...
                '%s hors limites sécurisées : %.3f rad (autorisé [%.3f, %.3f] rad).', ...
                jointNames{i}, qTarget(i), limitsLowRad(i), limitsHighRad(i));
        end
    end

    % 3. Contrôle vitesse articulaire (aligné par nom d'axe si disponible)
    if ~isempty(conn) && isfield(conn, 'jointSub') && isValidRosHandle(conn.jointSub)
        try
            curMsg = receive(conn.jointSub, 1.0);
            [qCur, matchedMask] = extractCurrentPositions(curMsg, jointNames);
            if any(matchedMask)
                reqVel = abs(qTarget(matchedMask) - qCur(matchedMask)) / durationSec;
                matchedIdx = find(matchedMask);
                [peakVel, relIdx] = max(reqVel);
                if peakVel > maxVel
                    peakIdx = matchedIdx(relIdx);
                    error('send_trajectory:VelocityLimitExceeded', ...
                        'Vitesse moyenne trop élevée sur %s : %.2f rad/s > %.2f rad/s. Augmenter DurationSec.', ...
                        jointNames{peakIdx}, peakVel, maxVel);
                end
            end
        catch ex
            if startsWith(ex.identifier, 'send_trajectory:')
                rethrow(ex);
            end
            warning('send_trajectory:NoCurrentState', 'Impossible de lire /joint_states avant envoi (%s).', ex.message);
        end
    end

    % 4. Construction du message ROS 2 standard trajectory_msgs/JointTrajectory
    % Note : header.stamp laissé à 0 -> exécution immédiate standard sous ros_control
    trajMsg = ros2message('trajectory_msgs/JointTrajectory');
    trajMsg.joint_names = jointNames;

    pt = ros2message('trajectory_msgs/JointTrajectoryPoint');
    pt.positions = qTarget;
    pt.velocities = zeros(nJoints, 1);
    secPart = floor(durationSec);
    nsecPart = round((durationSec - secPart) * 1e9);
    if nsecPart >= 1e9
        secPart = secPart + 1;
        nsecPart = 0;
    end
    pt.time_from_start.sec = int32(secPart);
    pt.time_from_start.nanosec = uint32(max(0, nsecPart));
    trajMsg.points = pt;

    sent = false;
    if ~dryRun
        if ~isempty(conn) && isfield(conn, 'node') && ~isempty(conn.node) && isa(conn.node, 'handle') && ~isvalid(conn.node)
            error('send_trajectory:ClosedConnection', ...
                'La connexion ROS 2 fournie (conn) a déjà été fermée.');
        end
        reuseConnPub = ~isempty(conn) && isfield(conn, 'trajPub') && isValidRosHandle(conn.trajPub) ...
            && isfield(conn, 'cmdTopic') && strcmp(char(conn.cmdTopic), cmdTopic);
        if reuseConnPub
            trajPub = conn.trajPub;
            send(trajPub, trajMsg);
        elseif ~isempty(conn) && isfield(conn, 'node') && isValidRosHandle(conn.node)
            % Topic explicitement différent de conn.cmdTopic -> publisher dédié sur le nœud existant
            tmpPub = ros2publisher(conn.node, cmdTopic, 'trajectory_msgs/JointTrajectory', ...
                'Reliability', 'reliable', 'Durability', 'volatile', 'History', 'keeplast', 'Depth', 5);
            pubGuard = onCleanup(@() safeDeleteHandle(tmpPub));
            pause(min(0.5, discoveryWaitSec));
            send(tmpPub, trajMsg);
            pause(0.15);
            clear pubGuard;
        else
            tmpNode = ros2node('/matlab_trajectory_sender');
            nodeGuard = onCleanup(@() safeDeleteHandle(tmpNode));
            tmpPub = ros2publisher(tmpNode, cmdTopic, 'trajectory_msgs/JointTrajectory', ...
                'Reliability', 'reliable', 'Durability', 'volatile', 'History', 'keeplast', 'Depth', 5);
            pubGuard = onCleanup(@() safeDeleteHandle(tmpPub));
            % Attendre le cycle SPDP/SEDP Unicast (> leaseAnnouncement=1s) avant d'émettre
            pause(discoveryWaitSec);
            send(tmpPub, trajMsg);
            pause(0.20);
            clear pubGuard nodeGuard;
        end
        sent = true;
        fprintf('[send_trajectory][OK] Trajectoire publiée sur %s (durée=%.2fs) : [%s] rad\n', ...
            cmdTopic, durationSec, num2str(qTarget', '%.3f '));
    else
        fprintf('[send_trajectory][DryRun] Validation sécurité PASS (non publiée, cible=%s).\n', cmdTopic);
    end

    report = struct( ...
        'Sent', sent, ...
        'ValidationPassed', true, ...
        'TargetPositionsRad', qTarget, ...
        'JointNames', {jointNames}, ...
        'DurationSec', durationSec, ...
        'Topic', cmdTopic);
end

function [qCur, mask] = extractCurrentPositions(msg, jointNames)
    n = numel(jointNames);
    qCur = zeros(n, 1);
    mask = false(n, 1);
    rawPos = double(msg.position(:));
    if ~isempty(msg.name) && numel(msg.name) == numel(rawPos)
        for k = 1:n
            idx = find(strcmp(msg.name, jointNames{k}), 1);
            if ~isempty(idx)
                qCur(k) = rawPos(idx);
                mask(k) = true;
            end
        end
        if any(mask)
            return;
        end
    end
    if numel(rawPos) >= n
        qCur = rawPos(1:n);
        mask(:) = true;
    end
end

function tf = isValidRosHandle(h)
    tf = ~isempty(h) && (~isa(h, 'handle') || isvalid(h));
end

function safeDeleteHandle(h)
    if ~isempty(h) && isa(h, 'handle') && isvalid(h)
        delete(h);
    end
end
