function report = send_trajectory(targetPositionsRad, varargin)
%SEND_TRAJECTORY Valide et publie une consigne trajectory_msgs/JointTrajectory sécurisée.
%
%   report = send_trajectory([0, -0.3, 0.4, 0, -0.5, 0], 'DurationSec', 3.0)
%   report = send_trajectory([0, 0, 0, 0, 0, 0], 'Connection', conn, 'DryRun', true)
%
%   Garde-fous sécurité (REQ-SAFE-01) :
%     - Rejette toute valeur non numérique, NaN, Inf ou dimension != 6.
%     - Vérifie l'enveloppe articulaire conservatrice commune Ned 1 & Ned 2 (source ned_ros)
%       avec marge de sécurité (défaut 2 deg).
%     - Vérifie la vitesse articulaire moyenne max (défaut 1.2 rad/s) si état courant disponible.

    p = inputParser;
    addRequired(p, 'targetPositionsRad');
    addParameter(p, 'Connection', [], @(x) isempty(x) || isstruct(x));
    addParameter(p, 'DurationSec', 3.0, @(x) isnumeric(x) && isscalar(x) && x >= 0.5);
    addParameter(p, 'SafetyMarginDeg', 2.0, @(x) isnumeric(x) && isscalar(x) && x >= 0);
    addParameter(p, 'MaxVelRadPerSec', 1.2, @(x) isnumeric(x) && isscalar(x) && x > 0);
    addParameter(p, 'CmdTopic', '/niryo_robot_follow_joint_trajectory_controller/command', @(x) ischar(x) || isstring(x));
    addParameter(p, 'DryRun', false, @(x) islogical(x) || isnumeric(x));
    parse(p, targetPositionsRad, varargin{:});

    qTarget = p.Results.targetPositionsRad;
    conn = p.Results.Connection;
    durationSec = double(p.Results.DurationSec);
    marginRad = deg2rad(double(p.Results.SafetyMarginDeg));
    maxVel = double(p.Results.MaxVelRadPerSec);
    cmdTopic = char(p.Results.CmdTopic);
    dryRun = logical(p.Results.DryRun);

    % 1. Validation stricte de type, dimension et finitude
    if ~isnumeric(qTarget) || isempty(qTarget) || numel(qTarget) ~= 6 || any(~isfinite(qTarget))
        error('send_trajectory:InvalidTarget', ...
            'targetPositionsRad doit être un vecteur numérique fini de 6 angles (rad).');
    end
    qTarget = double(qTarget(:));

    % 2. Enveloppe conservatrice (intersection Ned 1 & Ned 2 relevée dans ned_ros)
    limitsLowDeg  = [-170.00; -105.00; -76.78; -119.75; -110.01; -144.96];
    limitsHighDeg = [ 170.00;   34.96;  85.50;  119.75;   60.17;  144.96];
    limitsLowRad  = deg2rad(limitsLowDeg) + marginRad;
    limitsHighRad = deg2rad(limitsHighDeg) - marginRad;

    for i = 1:6
        if qTarget(i) < limitsLowRad(i) || qTarget(i) > limitsHighRad(i)
            error('send_trajectory:JointLimitExceeded', ...
                'joint_%d hors limites sécurisées : %.3f rad (autorisé [%.3f, %.3f] rad).', ...
                i, qTarget(i), limitsLowRad(i), limitsHighRad(i));
        end
    end

    % 3. Contrôle vitesse articulaire si connexion disponible
    if ~isempty(conn) && isfield(conn, 'jointSub') && ~isempty(conn.jointSub)
        try
            curMsg = receive(conn.jointSub, 1.0);
            if numel(curMsg.position) >= 6
                qCur = double(curMsg.position(1:6));
                reqVel = abs(qTarget - qCur(:)) / durationSec;
                [peakVel, peakIdx] = max(reqVel);
                if peakVel > maxVel
                    error('send_trajectory:VelocityLimitExceeded', ...
                        'Vitesse moyenne trop élevée sur joint_%d : %.2f rad/s > %.2f rad/s. Augmenter DurationSec.', ...
                        peakIdx, peakVel, maxVel);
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
    trajMsg = ros2message('trajectory_msgs/JointTrajectory');
    trajMsg.joint_names = {'joint_1'; 'joint_2'; 'joint_3'; 'joint_4'; 'joint_5'; 'joint_6'};

    pt = ros2message('trajectory_msgs/JointTrajectoryPoint');
    pt.positions = qTarget;
    pt.velocities = zeros(6, 1);
    secPart = floor(durationSec);
    nsecPart = uint32(round((durationSec - secPart) * 1e9));
    pt.time_from_start.sec = int32(secPart);
    pt.time_from_start.nanosec = nsecPart;
    trajMsg.points = pt;

    sent = false;
    if ~dryRun
        ownsPub = isempty(conn);
        if ownsPub
            tmpNode = ros2node('/matlab_trajectory_sender');
            trajPub = ros2publisher(tmpNode, cmdTopic, 'trajectory_msgs/JointTrajectory', ...
                'Reliability', 'reliable', 'Durability', 'volatile', 'History', 'keeplast', 'Depth', 5);
            pause(0.25); % Laisser le temps à la découverte DDS
        else
            trajPub = conn.trajPub;
            cmdTopic = conn.cmdTopic;
        end
        send(trajPub, trajMsg);
        sent = true;
        fprintf('[send_trajectory][OK] Trajectoire publiée sur %s (durée=%.2fs) : [%s] rad\n', ...
            cmdTopic, durationSec, num2str(qTarget', '%.3f '));
        if ownsPub
            pause(0.15);
            clear trajPub tmpNode;
        end
    else
        fprintf('[send_trajectory][DryRun] Validation sécurité PASS (non publiée).\n');
    end

    report = struct( ...
        'Sent', sent, ...
        'ValidationPassed', true, ...
        'TargetPositionsRad', qTarget, ...
        'DurationSec', durationSec, ...
        'Topic', cmdTopic);
end
