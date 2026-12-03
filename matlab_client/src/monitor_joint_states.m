function summary = monitor_joint_states(varargin)
%MONITOR_JOINT_STATES Supervision temps réel /joint_states + jumeau cinématique 3D.
%
%   summary = monitor_joint_states('DurationSec', 15)
%   summary = monitor_joint_states('Connection', conn, 'DurationSec', 10, 'Headless', true)
%
%   Double mode d'affichage 3D :
%     - Si Robotics System Toolbox (importrobot) est installée : charge matlab_client/urdf/niryo_ned.urdf.
%     - Sinon (cas vérifié sur ce poste R2026b) : calcule la cinématique directe 3D exacte
%       en pur MATLAB à partir des transformations URDF du Niryo Ned + courbes 6 axes.

    p = inputParser;
    addParameter(p, 'Connection', [], @(x) isempty(x) || isstruct(x));
    addParameter(p, 'DurationSec', 10.0, @(x) isnumeric(x) && isscalar(x) && x > 0);
    addParameter(p, 'TimeoutSec', 2.0, @(x) isnumeric(x) && isscalar(x) && x > 0);
    addParameter(p, 'Headless', false, @(x) islogical(x) || isnumeric(x));
    parse(p, varargin{:});

    conn = p.Results.Connection;
    durationSec = double(p.Results.DurationSec);
    timeoutSec = double(p.Results.TimeoutSec);
    headless = logical(p.Results.Headless);

    ownsConn = isempty(conn);
    if ownsConn
        conn = connect_robot('TimeoutSec', max(3.0, timeoutSec));
        cleanupConn = onCleanup(@() conn.close()); %#ok<NASGU>
    end

    useRst = (exist('importrobot', 'file') == 2 || exist('importrobot', 'file') == 6);
    urdfPath = fullfile(fileparts(fileparts(mfilename('fullpath'))), 'urdf', 'niryo_ned.urdf');
    robotModel = [];
    if useRst && isfile(urdfPath)
        try
            robotModel = importrobot(urdfPath, 'DataFormat', 'column');
        catch
            useRst = false;
        end
    else
        useRst = false;
    end

    % Initialisation graphique uniquement hors mode headless
    fig = [];
    if ~headless
        fig = figure('Name', 'ros1-ros2-gateway — Supervision Temps Réel', ...
            'Color', 'w', 'Position', [100 100 1120 520]);
        ax3d = subplot(1, 2, 1, 'Parent', fig);
        axPlot = subplot(1, 2, 2, 'Parent', fig);
        hold(axPlot, 'on');
        grid(axPlot, 'on');
        xlabel(axPlot, 'Temps (s)');
        ylabel(axPlot, 'Angle articulaire (deg)');
        title(axPlot, 'Positions /joint\_states (6 axes)');
        colors = lines(6);
        hLines = gobjects(6, 1);
        for j = 1:6
            hLines(j) = animatedline(axPlot, 'Color', colors(j, :), 'LineWidth', 1.4, ...
                'DisplayName', sprintf('joint_%d', j));
        end
        legend(axPlot, 'Location', 'northeast');

        if ~useRst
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
    end

    tStart = tic;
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
            warning('monitor_joint_states:Timeout', 'Aucun /joint_states reçu depuis %.1fs.', timeoutSec);
            continue;
        end

        tRel = toc(tStart);
        sampleCount = sampleCount + 1;
        q = double(msg.position(:));
        if numel(q) < 6
            q = [q; zeros(6 - numel(q), 1)];
        else
            q = q(1:6);
        end
        lastQ = q;
        pts = computeNedForwardKinematics(q);
        lastTcp = pts(:, end);

        if ~headless && mod(sampleCount, 2) == 0
            qDeg = rad2deg(q);
            for j = 1:6
                addpoints(hLines(j), tRel, qDeg(j));
            end
            if useRst
                show(robotModel, q, 'Parent', ax3d, 'PreservePlot', false, 'FastUpdate', true);
            else
                set(hArm, 'XData', pts(1, :), 'YData', pts(2, :), 'ZData', pts(3, :));
            end
            drawnow limitrate;
        end
    end

    elapsed = toc(tStart);
    summary = struct( ...
        'SampleCount', sampleCount, ...
        'ElapsedSec', elapsed, ...
        'MeanRateHz', sampleCount / max(elapsed, eps), ...
        'LastJointRad', lastQ, ...
        'LastTcpMeters', lastTcp, ...
        'UsedRoboticsSystemToolbox', useRst);

    fprintf('[monitor_joint_states] Terminé : %d échantillons (%.1f Hz), TCP=[%.3f, %.3f, %.3f] m.\n', ...
        summary.SampleCount, summary.MeanRateHz, lastTcp(1), lastTcp(2), lastTcp(3));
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
