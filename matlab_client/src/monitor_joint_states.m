function summary = monitor_joint_states(varargin)
%MONITOR_JOINT_STATES Façade rétrocompatible de supervision /joint_states (console ou jumeau 3D).
%
%   summary = monitor_joint_states('DurationSec', 15)
%   summary = monitor_joint_states('Connection', conn, 'DurationSec', 10, 'Headless', true)
%   summary = monitor_joint_states('DurationSec', 15, 'Model', 'ned2')
%
%   Rétrocompatible à 100 % avec les scripts et tests existants (TEST-03, TEST-08, TEST-10),
%   tout en s'appuyant sur le nouveau noyau +nedtwin/ (RobotModelSpec + SceneRenderer STL)
%   lorsque Robotics System Toolbox est disponible, avec repli cinématique pur MATLAB
%   pour les robots génériques hors 6 axes.

    p = inputParser;
    addParameter(p, 'Connection', [], @(x) isempty(x) || isstruct(x));
    addParameter(p, 'DurationSec', 10.0, @(x) isnumeric(x) && isreal(x) && isscalar(x) && isfinite(x) && x > 0);
    addParameter(p, 'TimeoutSec', 2.0, @(x) isnumeric(x) && isreal(x) && isscalar(x) && isfinite(x) && x > 0);
    addParameter(p, 'Headless', false, @(x) islogical(x) || isnumeric(x));
    addParameter(p, 'Model', 'ned', @(x) ischar(x) || isstring(x));
    addParameter(p, 'UrdfPath', '', @(x) ischar(x) || isstring(x));
    addParameter(p, 'JointNames', {'joint_1'; 'joint_2'; 'joint_3'; 'joint_4'; 'joint_5'; 'joint_6'}, ...
        @(x) iscellstr(x) || isstring(x));
    addParameter(p, 'MaxGuiFps', 25.0, @(x) isnumeric(x) && isreal(x) && isscalar(x) && isfinite(x) && x > 0);
    parse(p, varargin{:});

    conn = p.Results.Connection;
    durationSec = double(p.Results.DurationSec);
    timeoutSec = double(p.Results.TimeoutSec);
    headless = logical(p.Results.Headless);
    modelKey = lower(char(strtrim(string(p.Results.Model))));
    customUrdfPath = char(strtrim(string(p.Results.UrdfPath)));
    expectedJoints = cellstr(string(p.Results.JointNames(:)));
    minDrawPeriod = 1.0 / double(p.Results.MaxGuiFps);

    matlabClientDir = fileparts(fileparts(mfilename('fullpath')));
    if isempty(which('nedtwin.RobotModelSpec'))
        addpath(matlabClientDir);
    end

    ownsConn = isempty(conn);
    if ownsConn
        conn = connect_robot('TimeoutSec', max(3.0, timeoutSec));
        cleanupConn = onCleanup(@() conn.close()); %#ok<NASGU>
    elseif ~isfield(conn, 'jointSub') || isempty(conn.jointSub) || (isa(conn.jointSub, 'handle') && ~isvalid(conn.jointSub))
        error('monitor_joint_states:ClosedConnection', ...
            'La connexion ROS 2 fournie (conn) est invalide ou a déjà été fermée.');
    end

    useRst = (exist('importrobot', 'file') == 2 || exist('importrobot', 'file') == 6) ...
        && ((numel(expectedJoints) == 6 && ismember(modelKey, {'ned', 'ned2', 'ur5e'})) ...
            || (strcmp(modelKey, 'custom') && ~isempty(customUrdfPath)));

    spec = [];
    urdfPath = fullfile(matlabClientDir, 'urdf', 'niryo_ned.urdf');
    if useRst
        try
            spec = nedtwin.RobotModelSpec.load(modelKey, 'UrdfPath', customUrdfPath, 'RosJointNames', expectedJoints);
            urdfPath = spec.UrdfPath;
        catch
            useRst = false;
        end
    end

    uif = [];
    renderer = [];
    nPlot = min(6, numel(expectedJoints));
    if ~headless
        uif = uifigure('Name', 'ros1-ros2-gateway | Supervision Temps Réel (Façade NedTwin)', ...
            'Color', [0.06 0.08 0.11], 'Position', [100 100 1160 540]);
        gridLay = uigridlayout(uif, [1, 2], 'ColumnWidth', {'1.15x', '1x'}, ...
            'BackgroundColor', [0.06 0.08 0.11], 'Padding', [8 8 8 8]);
        ax3d = uiaxes(gridLay);
        axPlot = uiaxes(gridLay);
        axPlot.Color = [0.08 0.10 0.14];
        axPlot.XColor = [0.75 0.82 0.90];
        axPlot.YColor = [0.75 0.82 0.90];
        hold(axPlot, 'on');
        grid(axPlot, 'on');
        xlabel(axPlot, 'Temps (s)');
        ylabel(axPlot, 'Angle articulaire (deg)');
        title(axPlot, sprintf('Positions /joint\\_states (%d axes)', nPlot), 'Color', 'w');
        colors = lines(nPlot);
        hLines = gobjects(nPlot, 1);
        for j = 1:nPlot
            hLines(j) = animatedline(axPlot, 'Color', colors(j, :), 'LineWidth', 1.4, ...
                'DisplayName', strrep(expectedJoints{j}, '_', '\_'));
        end
        lgd = legend(axPlot, 'Location', 'northeast');
        lgd.TextColor = 'w';
        lgd.Color = [0.10 0.13 0.18];

        if useRst && ~isempty(spec)
            renderer = nedtwin.SceneRenderer(ax3d, spec);
        else
            pts0 = computeNedForwardKinematics(zeros(6, 1));
            hArm = plot3(ax3d, pts0(1, :), pts0(2, :), pts0(3, :), '-o', ...
                'LineWidth', 3.0, 'MarkerSize', 6, 'Color', [0.19 0.66 0.87], ...
                'MarkerFaceColor', [0.95 0.52 0.15]);
            grid(ax3d, 'on');
            axis(ax3d, [-0.55 0.55 -0.55 0.55 0 0.65]);
            view(ax3d, 135, 25);
            xlabel(ax3d, 'X (m)'); ylabel(ax3d, 'Y (m)'); zlabel(ax3d, 'Z (m)');
            title(ax3d, 'Jumeau 3D Cinématique (Pur MATLAB, Générique)', 'Color', 'w');
        end
        drawnow;
    end

    tStart = tic;
    tLastDraw = tic;
    sampleCount = 0;
    lastQ = zeros(6, 1);
    lastTcp = [0; 0; 0];
    hasSubCb = isfield(conn, 'hasJointCallback') && logical(conn.hasJointCallback);
    lastSeenStamp = -1.0;

    fprintf('[monitor_joint_states] Supervision active pendant %.1fs (mode=%s, 3D=%s)...\n', ...
        durationSec, ternary(headless, 'headless', 'GUI'), ternary(useRst, 'NedTwin STL', 'FK pur MATLAB'));

    while toc(tStart) < durationSec
        if ~headless && (isempty(uif) || ~isgraphics(uif))
            break;
        end

        msg = [];
        if hasSubCb
            tWait = tic;
            while toc(tWait) < timeoutSec
                cand = conn.jointSub.LatestMessage;
                if ~isempty(cand)
                    st = double(cand.header.stamp.sec) + 1e-9 * double(cand.header.stamp.nanosec);
                    if st ~= lastSeenStamp || lastSeenStamp < 0
                        msg = cand;
                        lastSeenStamp = st;
                        break;
                    end
                end
                pause(0.01);
            end
            if isempty(msg)
                warning('monitor_joint_states:Timeout', 'Aucun nouveau /joint_states depuis %.1fs.', timeoutSec);
                continue;
            end
        else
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
        end

        tRel = toc(tStart);
        sampleCount = sampleCount + 1;
        q = extractOrderedPositions(msg, expectedJoints);
        q6 = zeros(6, 1);
        q6(1:min(6, numel(q))) = q(1:min(6, numel(q)));
        lastQ = q6;

        if useRst && ~isempty(spec)
            qModel = q(1:min(spec.NumJoints, numel(q)));
            if numel(qModel) < spec.NumJoints
                qModel(end+1:spec.NumJoints, 1) = 0;
            end
            [~, lastTcp] = spec.forwardKinematics(qModel);
            pts = [];
        else
            pts = computeNedForwardKinematics(q6);
            lastTcp = pts(:, end);
        end

        if ~headless && toc(tLastDraw) >= minDrawPeriod
            qDeg = rad2deg(q(1:nPlot));
            for j = 1:nPlot
                addpoints(hLines(j), tRel, qDeg(j));
            end
            if useRst && ~isempty(renderer)
                renderer.updateRealPose(qModel, false);
            else
                set(hArm, 'XData', pts(1, :), 'YData', pts(2, :), 'ZData', pts(3, :));
            end
            drawnow limitrate;
            tLastDraw = tic;
        end
    end

    if ~headless && ~isempty(uif) && isgraphics(uif)
        delete(uif);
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
    nCopy = min(nExp, numel(rawPos));
    q(1:nCopy) = rawPos(1:nCopy);
end

function pts = computeNedForwardKinematics(q)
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
