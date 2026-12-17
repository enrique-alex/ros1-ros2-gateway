function res = verify_test08_generic_rpi_hw(varargin)
%VERIFY_TEST08_GENERIC_RPI_HW Mesure TEST-08 sur RPi 4 ARM64 avec simulateur ROS 1 4 axes sans code Niryo.
%
%   Exige que simulation_validation/docker-compose.sim.yml tourne sur la RPi 4 avec
%   JOINT_NAMES=axis_1,axis_2,axis_3,axis_4 (zéro conteneur Niryo actif).
%   Vérifie /joint_states (4 axes), /gateway/watchdog_state=OK, l'envoi d'une trajectoire
%   sécurisée sur /joint_trajectory_controller/command et la convergence renvoyée par la Pi.

    p = inputParser;
    addParameter(p, 'RpiIP', '192.168.10.2', @(x) ischar(x) || isstring(x));
    addParameter(p, 'LocalIP', '192.168.10.10', @(x) ischar(x) || isstring(x));
    addParameter(p, 'DomainID', 42, @(x) isnumeric(x) && isscalar(x));
    addParameter(p, 'TargetRad', [0.45; -0.35; 0.50; -0.20], @(x) isnumeric(x) && numel(x) == 4);
    addParameter(p, 'MoveDurationSec', 2.5, @(x) isnumeric(x) && isscalar(x) && x >= 0.8);
    addParameter(p, 'SaveCsv', true, @(x) islogical(x) || isnumeric(x));
    parse(p, varargin{:});

    rpiIp = char(strtrim(string(p.Results.RpiIP)));
    localIp = char(strtrim(string(p.Results.LocalIP)));
    domainId = double(p.Results.DomainID);
    qTarget4 = double(p.Results.TargetRad(:));
    moveDurSec = double(p.Results.MoveDurationSec);
    saveCsv = logical(p.Results.SaveCsv);

    testsDir = fileparts(mfilename('fullpath'));
    matlabClientDir = fileparts(testsDir);
    repoRoot = fileparts(matlabClientDir);
    addpath(matlabClientDir);
    addpath(fullfile(matlabClientDir, 'src'));
    addpath(fullfile(matlabClientDir, 'config'));

    urdf4Path = fullfile(matlabClientDir, 'urdf', 'generic_4dof_arm.urdf');
    rosAxes4 = {'axis_1'; 'axis_2'; 'axis_3'; 'axis_4'};
    cmdTopic4 = '/joint_trajectory_controller/command';
    spec4 = nedtwin.RobotModelSpec.load('custom', 'UrdfPath', urdf4Path, 'RosJointNames', rosAxes4);

    setup_ros2_env('Mode', 'rpi', 'DomainID', domainId, 'RpiIP', rpiIp, 'LocalIP', localIp);

    buf = nedtwin.StateBuffer(spec4, 4000);
    health = nedtwin.GatewayHealth('live');

    conn = connect_robot( ...
        'NodeName', '/nedtwin_test08_4dof_hw', ...
        'CmdTopic', cmdTopic4, ...
        'HeartbeatHz', 2.0, ...
        'WaitForFirstMessage', false, ...
        'EnableServices', false, ...
        'EnableNedStatus', false, ...
        'JointCallback', @(msg) buf.pushJointState(msg), ...
        'WatchdogCallback', @(msg) health.onWatchdogMsg(msg), ...
        'GatewayHeartbeatCallback', @(msg) health.onGatewayHeartbeatMsg(msg));
    connGuard = onCleanup(@() conn.close());

    fprintf('[TEST-08] Attente flux 4 axes (%s) depuis RPi 4 %s...\n', strjoin(rosAxes4, ','), rpiIp);
    tWait = tic;
    while toc(tWait) < 12.0
        stats = buf.computeStreamStats(2.0, 50.0);
        if buf.Count >= 40 && stats.AgeSec < 0.3 && strcmp(health.WatchdogState, 'OK')
            break;
        end
        pause(0.05);
    end

    statsPre = buf.computeStreamStats(2.0, 50.0);
    if buf.Count < 20 || statsPre.AgeSec > 0.5
        error('verify_test08_generic_rpi_hw:NoStream', ...
            'Flux 4 DDL non reçu depuis RPi 4 (Count=%d, Age=%.2fs, WD=%s).', ...
            buf.Count, statsPre.AgeSec, health.WatchdogState);
    end

    snap0 = buf.latestSnapshot();
    gate = nedtwin.SafetyGate(spec4);
    gate.BlockOnSingularity = false;
    planner = nedtwin.TrajectoryPlanner(spec4, gate);
    plan = planner.planJointTrajectory(snap0.QReal, qTarget4, moveDurSec, 'trapezoidal', 50);
    if ~plan.Verdict.IsAllowed
        error('verify_test08_generic_rpi_hw:SafetyRefused', ...
            'Plan 4 DDL refusé par SafetyGate : %s', plan.Verdict.SummaryFr);
    end

    rep = planner.executePlan(plan, conn, buf, false);
    if ~rep.Sent
        error('verify_test08_generic_rpi_hw:SendFailed', 'Échec envoi trajectoire 4 DDL.');
    end

    fprintf('[TEST-08] Trajectoire 4 DDL envoyée vers %s (%.1f s), attente convergence...\n', cmdTopic4, moveDurSec);
    pause(moveDurSec + 1.5);

    statsPost = buf.computeStreamStats(4.0, 50.0);
    snapEnd = buf.latestSnapshot();
    errVecRad = snapEnd.QReal - qTarget4;
    maxAbsErrRad = max(abs(errVecRad));
    maxAbsErrDeg = rad2deg(maxAbsErrRad);

    csvPath = '';
    if saveCsv
        benchDir = fullfile(repoRoot, 'benchmarks');
        if ~isfolder(benchDir), mkdir(benchDir); end
        stamp = char(datetime('now', 'Format', 'yyyyMMdd_HHmmss'));
        csvPath = fullfile(benchDir, sprintf('%s_test08_generic_4dof_rpi4.csv', stamp));
        fid = fopen(csvPath, 'w', 'n', 'UTF-8');
        fileGuard = onCleanup(@() fclose(fid));
        fprintf(fid, 'rpi_ip,robot_axes,cmd_topic,rate_hz,jitter_std_ms,drop_pct,wd_state,target_rad,final_rad,max_err_rad,max_err_deg\n');
        fprintf(fid, '%s,"%s",%s,%.2f,%.3f,%.2f,%s,"%s","%s",%.5f,%.3f\n', ...
            rpiIp, strjoin(rosAxes4, ';'), cmdTopic4, statsPost.RateHz, statsPost.JitterStdMs, ...
            statsPost.DropPct, health.WatchdogState, ...
            num2str(qTarget4', '%.4f '), num2str(snapEnd.QReal', '%.4f '), ...
            maxAbsErrRad, maxAbsErrDeg);
        clear fileGuard;
    end

    res = struct( ...
        'RateHz', statsPost.RateHz, ...
        'JitterStdMs', statsPost.JitterStdMs, ...
        'DropPct', statsPost.DropPct, ...
        'WatchdogState', health.WatchdogState, ...
        'TargetRad', qTarget4, ...
        'FinalRad', snapEnd.QReal, ...
        'MaxErrRad', maxAbsErrRad, ...
        'MaxErrDeg', maxAbsErrDeg, ...
        'CsvPath', csvPath);

    fprintf('[TEST-08] Bilan 4 axes RPi 4 : %.2f Hz | Gigue %.2f ms | WD=%s | Err max=%.4f rad (%.2f deg) | CSV=%s\n', ...
        statsPost.RateHz, statsPost.JitterStdMs, health.WatchdogState, maxAbsErrRad, maxAbsErrDeg, csvPath);
end
