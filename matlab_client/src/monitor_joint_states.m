function summary = monitor_joint_states(varargin)
%MONITOR_JOINT_STATES Supervision temps réel /joint_states + jumeau cinématique 3D.
%
%   summary = monitor_joint_states('DurationSec', 15)
%   summary = monitor_joint_states('Connection', conn, 'DurationSec', 10, 'Headless', true)
%
%   Double mode d'affichage 3D :
%     - Si Robotics System Toolbox (importrobot) est installée : charge le modèle STL
%       local (si synchronisé via sync_urdf_from_refs.ps1) sinon matlab_client/urdf/niryo_ned.urdf.
%     - Sinon (robots génériques hors 6 axes ou sans Robotics System Toolbox) : calcule la cinématique directe 3D exacte en
%       pur MATLAB à partir des transformations URDF du Niryo Ned + courbes 6 axes.

    p = inputParser;
    addParameter(p, 'Connection', [], @(x) isempty(x) || isstruct(x));
    addParameter(p, 'DurationSec', 10.0, @(x) isnumeric(x) && isreal(x) && isscalar(x) && isfinite(x) && x > 0);
    addParameter(p, 'TimeoutSec', 2.0, @(x) isnumeric(x) && isreal(x) && isscalar(x) && isfinite(x) && x > 0);
    addParameter(p, 'Headless', false, @(x) islogical(x) || isnumeric(x));
    addParameter(p, 'JointNames', {'joint_1'; 'joint_2'; 'joint_3'; 'joint_4'; 'joint_5'; 'joint_6'}, ...
        @(x) iscellstr(x) || isstring(x));
    addParameter(p, 'MaxGuiFps', 10.0, @(x) isnumeric(x) && isreal(x) && isscalar(x) && isfinite(x) && x > 0);
    parse(p, varargin{:});

    conn = p.Results.Connection;
    durationSec = double(p.Results.DurationSec);
    timeoutSec = double(p.Results.TimeoutSec);
    headless = logical(p.Results.Headless);
    expectedJoints = cellstr(string(p.Results.JointNames(:)));
    minDrawPeriod = 1.0 / double(p.Results.MaxGuiFps);

    ownsConn = isempty(conn);
    if ownsConn
        conn = connect_robot('TimeoutSec', max(3.0, timeoutSec));
        cleanupConn = onCleanup(@() conn.close());
    elseif ~isfield(conn, 'jointSub') || isempty(conn.jointSub) || (isa(conn.jointSub, 'handle') && ~isvalid(conn.jointSub))
        error('monitor_joint_states:ClosedConnection', ...
            'La connexion ROS 2 fournie (conn) est invalide ou a déjà été fermée.');
    end

    useRst = (exist('importrobot', 'file') == 2 || exist('importrobot', 'file') == 6);
    urdfDir = fullfile(fileparts(fileparts(mfilename('fullpath'))), 'urdf');
    stlUrdfPath = fullfile(urdfDir, 'meshes', 'ned', 'niryo_ned_stl.urdf');
    baseUrdfPath = fullfile(urdfDir, 'niryo_ned.urdf');
    urdfPath = baseUrdfPath;
    if isfile(stlUrdfPath)
        urdfPath = stlUrdfPath;
    end

    robotModel = [];
    if useRst && isfile(urdfPath) && numel(expectedJoints) == 6
        try
            robotModel = importrobot(urdfPath, 'DataFormat', 'column');
        catch
            useRst = false;
        end
    else
        useRst = false;
    end

    % Initialisation graphique COMPLÈTE + flush drawnow AVANT la boucle receive()
    % (évite le blocage initial de la file graphique CEF/R2026b pendant receive)
    fig = [];
    nPlot = min(6, numel(expectedJoints));
    if ~headless
        fig = figure('Name', 'ros1-ros2-gateway — Supervision Temps Réel', ...
            'Color', 'w', 'Position', [100 100 1120 520]);
        ax3d = subplot(1, 2, 1, 'Parent', fig);
        axPlot = subplot(1, 2, 2, 'Parent', fig);
        hold(axPlot, 'on');
        grid(axPlot, 'on');
        xlabel(axPlot, 'Temps (s)');
        ylabel(axPlot, 'Angle articulaire (deg)');
        title(axPlot, sprintf('Positions /joint\\_states (%d axes)', nPlot));
        colors = lines(nPlot);
        hLines = gobjects(nPlot, 1);
        for j = 1:nPlot
            hLines(j) = animatedline(axPlot, 'Color', colors(j, :), 'LineWidth', 1.4, ...
                'DisplayName', strrep(expectedJoints{j}, '_', '\_'));
        end
        legend(axPlot, 'Location', 'northeast');

        if useRst
            show(robotModel, zeros(6, 1), 'Parent', ax3d, ...
                'PreservePlot', false, 'FastUpdate', true, 'Frames', 'off');
            axis(ax3d, [-0.55 0.55 -0.55 0.55 0 0.65]);
            view(ax3d, 135, 25);
            title(ax3d, 'Jumeau 3D URDF (Robotics System Toolbox)');
            % Warm-up FastUpdate (initialise les hgtransform avant la boucle temps réel)
            drawnow;
            show(robotModel, zeros(6, 1), 'Parent', ax3d, ...
                'PreservePlot', false, 'FastUpdate', true, 'Frames', 'off');
        else
            pts0 = computeNedForwardKinematics(zeros(6, 1));
            hArm = plot3(ax3d, pts0(1, :), pts0(2, :), pts0(3, :), '-o', ...
                'LineWidth', 3.0, 'MarkerSize', 6, 'Color', [0.05 0.25 0.55], ...
                'MarkerFaceColor', [0.85 0.42 0.15]);
            grid(ax3d, 'on');
            axis(ax3d, [-0.55 0.55 -0.55 0.55 0 0.65]);
            view(ax3d, 135, 25);
            xlabel(ax3d, 'X (m)'); ylabel(ax3d, 'Y (m)'); zlabel(ax3d, 'Z (m)');
            title(ax3d, 'Jumeau 3D Cinématique (Pur MATLAB — URDF Ned)');
        end
        drawnow;
    end

    tStart = tic;
    tLastDraw = tic;
    sampleCount = 0;
    lastQ = zeros(6, 1);
    lastTcp = [0; 0; 0];

    fprintf('[monitor_joint_states] Supervision active pendant %.1fs (mode=%s, 3D=%s)...\n', ...
        durationSec, ternary(headless, 'headless', 'GUI'), ternary(useRst, 'importrobot', 'FK pur MATLAB'));

    while toc(tStart) < durationSec
        if ~headless && ~ishandle(fig)
            break;
        end
        try
            msg = receive(conn.jointSub, timeoutSec);
        catch
            if isa(conn.jointSub, 'handle') && ~isvalid(conn.jointSub)
                error('monitor_joint_states:ClosedConnection', ...
                    'La connexion ROS 2 (conn.jointSub) a été fermée pendant la supervision.');
            end
            warning('monitor_joint_states:Timeout', 'Aucun /joint_states reçu depuis %.1fs.', timeoutSec);
            continue;
        end

        tRel = toc(tStart);
        sampleCount = sampleCount + 1;
        q = extractOrderedPositions(msg, expectedJoints);
        q6 = zeros(6, 1);
        q6(1:min(6, numel(q))) = q(1:min(6, numel(q)));
        lastQ = q6;
        pts = computeNedForwardKinematics(q6);
        lastTcp = pts(:, end);

        if ~headless && toc(tLastDraw) >= minDrawPeriod
            qDeg = rad2deg(q(1:nPlot));
            for j = 1:nPlot
                addpoints(hLines(j), tRel, qDeg(j));
            end
            if useRst
                show(robotModel, q6, 'Parent', ax3d, ...
                    'PreservePlot', false, 'FastUpdate', true, 'Frames', 'off');
            else
                set(hArm, 'XData', pts(1, :), 'YData', pts(2, :), 'ZData', pts(3, :));
            end
            drawnow limitrate;
            tLastDraw = tic;
        end
    end

    elapsed = toc(tStart);
    summary = struct( ...
        'SampleCount', sampleCount, ...
        'ElapsedSec', elapsed, ...
        'MeanRateHz', sampleCount / max(elapsed, eps), ...
        'LastJointRad', lastQ, ...
        'LastTcpMeters', lastTcp, ...
        'UsedRoboticsSystemToolbox', useRst, ...
        'UrdfPath', urdfPath);

    fprintf('[monitor_joint_states] Terminé : %d échantillons (%.1f Hz), TCP=[%.3f, %.3f, %.3f] m.\n', ...
        summary.SampleCount, summary.MeanRateHz, lastTcp(1), lastTcp(2), lastTcp(3));
end

function q = extractOrderedPositions(msg, expectedJoints)
    nExp = numel(expectedJoints);
    q = zeros(nExp, 1);
    rawPos = double(msg.position(:));
    if ~isempty(msg.name) && numel(msg.name) == numel(rawPos)
        matched = 0;
        for k = 1:nExp
            idx = find(strcmp(msg.name, expectedJoints{k}), 1);
            if ~isempty(idx)
                q(k) = rawPos(idx);
                matched = matched + 1;
            end
        end
        if matched > 0
            return;
        end
    end
    % Fallback positionnel pour robots ROS 1 génériques utilisant d'autres noms d'axes
    nCopy = min(nExp, numel(rawPos));
    q(1:nCopy) = rawPos(1:nCopy);
end

function pts = computeNedForwardKinematics(q)
%COMPUTENEDFORWARDKINEMATICS Cinématique directe 3D exacte dérivée de niryo_ned.urdf.
%   Retourne une matrice 3x8 des origines [base, j1, j2, j3, j4, j5, j6, tool].
    joints = { ...
        [0,      0,       0.1065], [0,      0,       0      ], q(1); ...
        [0,      0,       0.0650], [pi/2,  -pi/2,    0      ], q(2); ...
        [0.221, -0.012,   0     ], [0,      0,      -pi/2   ], q(3); ...
        [0.047,  0.0325,  0     ], [0,      pi/2,    0      ], q(4); ...
        [0,      0,       0.1880], [pi,    -pi/2,    pi     ], q(5); ...
        [0.0197, 0.00925, 0     ], [0,      pi/2,    0      ], q(6); ...
        [0,      0,       0.0215], [-pi/2, -pi/2,    0      ], 0.0   ...
    };

    T = eye(4);
    pts = zeros(3, size(joints, 1) + 1);
    pts(:, 1) = [0; 0; 0];
    for k = 1:size(joints, 1)
        xyz = joints{k, 1};
        rpy = joints{k, 2};
        ang = joints{k, 3};
        T = T * makeTransform(xyz, rpy) * rotZ(ang);
        pts(:, k + 1) = T(1:3, 4);
    end
end

function T = makeTransform(xyz, rpy)
    cr = cos(rpy(1)); sr = sin(rpy(1));
    cp = cos(rpy(2)); sp = sin(rpy(2));
    cy = cos(rpy(3)); sy = sin(rpy(3));
    Rx = [1 0 0; 0 cr -sr; 0 sr cr];
    Ry = [cp 0 sp; 0 1 0; -sp 0 cp];
    Rz = [cy -sy 0; sy cy 0; 0 0 1];
    T = eye(4);
    T(1:3, 1:3) = Rz * Ry * Rx;
    T(1:3, 4) = xyz(:);
end

function T = rotZ(theta)
    c = cos(theta); s = sin(theta);
    T = [c -s 0 0; s c 0 0; 0 0 1 0; 0 0 0 1];
end

function out = ternary(cond, a, b)
    if cond
        out = a;
    else
        out = b;
    end
end
