function res = verify_test07_failsafe_hw(varargin)
%VERIFY_TEST07_FAILSAFE_HW Mesure TEST-07 (coupure RJ45, FAILSAFE <= 1,5 s et reprise auto) sur banc réel.
%
%   res = verify_test07_failsafe_hw('Label', 'robot_link')
%   res = verify_test07_failsafe_hw('Label', 'pc_link', 'BaselineSec', 4.0, 'TotalWindowSec', 35.0)
%
%   Enregistre la chronologie 20 Hz dans benchmarks/<horodatage>_test07_<label>.csv
%   afin d'archiver t_last_joint, t_wd_failsafe, t_matlab_error et t_recovered sans modifier la Pi.

    p = inputParser;
    addParameter(p, 'RpiIP', '192.168.10.2', @(x) ischar(x) || isstring(x));
    addParameter(p, 'LocalIP', '192.168.10.10', @(x) ischar(x) || isstring(x));
    addParameter(p, 'DomainID', 42, @(x) isnumeric(x) && isscalar(x));
    addParameter(p, 'Label', 'robot_link', @(x) ischar(x) || isstring(x));
    addParameter(p, 'BaselineSec', 3.0, @(x) isnumeric(x) && isscalar(x) && x >= 1.0);
    addParameter(p, 'TotalWindowSec', 75.0, @(x) isnumeric(x) && isscalar(x) && x >= 10.0);
    addParameter(p, 'SaveCsv', true, @(x) islogical(x) || isnumeric(x));
    parse(p, varargin{:});

    rpiIp = char(strtrim(string(p.Results.RpiIP)));
    localIp = char(strtrim(string(p.Results.LocalIP)));
    domainId = double(p.Results.DomainID);
    label = regexprep(char(strtrim(string(p.Results.Label))), '[^A-Za-z0-9_-]', '_');
    baselineSec = double(p.Results.BaselineSec);
    totalWindowSec = double(p.Results.TotalWindowSec);
    saveCsv = logical(p.Results.SaveCsv);

    testsDir = fileparts(mfilename('fullpath'));
    matlabClientDir = fileparts(testsDir);
    repoRoot = fileparts(matlabClientDir);
    addpath(matlabClientDir);
    addpath(fullfile(matlabClientDir, 'src'));
    addpath(fullfile(matlabClientDir, 'config'));

    setup_ros2_env('Mode', 'rpi', 'DomainID', domainId, 'RpiIP', rpiIp, 'LocalIP', localIp);

    spec = nedtwin.RobotModelSpec.load('ned2');
    buf = nedtwin.StateBuffer(spec, 6000);
    health = nedtwin.GatewayHealth('live');

    conn = connect_robot( ...
        'NodeName', ['/nedtwin_test07_' label], ...
        'CmdTopic', '/niryo_robot_follow_joint_trajectory_controller/command', ...
        'HeartbeatHz', 2.0, ...
        'WaitForFirstMessage', false, ...
        'EnableServices', false, ...
        'EnableNedStatus', false, ...
        'JointCallback', @(msg) buf.pushJointState(msg), ...
        'WatchdogCallback', @(msg) health.onWatchdogMsg(msg), ...
        'GatewayHeartbeatCallback', @(msg) health.onGatewayHeartbeatMsg(msg));
    connGuard = onCleanup(@() conn.close());

    fprintf('[TEST-07][%s] Attente flux initial /joint_states et Watchdog OK...\n', label);
    tWait = tic;
    while toc(tWait) < 12.0
        stats = buf.computeStreamStats(2.0, 50.0);
        if buf.Count >= 25 && stats.AgeSec < 0.3 && strcmp(health.WatchdogState, 'OK')
            break;
        end
        pause(0.05);
    end

    statsInit = buf.computeStreamStats(2.0, 50.0);
    if buf.Count < 10 || statsInit.AgeSec > 0.5
        error('verify_test07_failsafe_hw:NoInitialStream', ...
            'Flux initial absent avant TEST-07 (Count=%d, Age=%.2fs, WD=%s).', ...
            buf.Count, statsInit.AgeSec, health.WatchdogState);
    end

    fprintf('[TEST-07][%s] Lien nominal OK (%.1f Hz, WD=%s). Baseline %.1f s en cours...\n', ...
        label, statsInit.RateHz, health.WatchdogState, baselineSec);

    maxRows = ceil(totalWindowSec * 25) + 50;
    tLog = zeros(maxRows, 1);
    jointAgeLog = nan(maxRows, 1);
    wdStateLog = cell(maxRows, 1);
    wdAgeLog = nan(maxRows, 1);
    rateLog = nan(maxRows, 1);
    globalLvlLog = cell(maxRows, 1);
    st1TitleLog = cell(maxRows, 1);
    st2TitleLog = cell(maxRows, 1);
    nRows = 0;

    promptUnplugPrinted = false;
    promptReplugPrinted = false;
    sawDrop = false;
    sawRecovery = false;
    tLastJointAtDrop = NaN;
    tFirstWdFailsafe = NaN;
    tFirstMatlabErr = NaN;
    tFirstRecovered = NaN;
    wdStateAtDrop = '';

    tStart = tic;
    while toc(tStart) < totalWindowSec
        tNow = toc(tStart);
        stats = buf.computeStreamStats(2.0, 50.0);
        rep = health.evaluate(stats);

        nRows = nRows + 1;
        if nRows <= maxRows
            tLog(nRows) = tNow;
            jointAgeLog(nRows) = stats.AgeSec;
            wdStateLog{nRows} = health.WatchdogState;
            wdAgeLog(nRows) = health.WatchdogJointAgeSec;
            rateLog(nRows) = stats.RateHz;
            globalLvlLog{nRows} = rep.GlobalLevel;
            st1TitleLog{nRows} = rep.Stage1.Title;
            st2TitleLog{nRows} = rep.Stage2.Title;
        end

        if ~promptUnplugPrinted && tNow >= baselineSec
            promptUnplugPrinted = true;
            fprintf('\n>>> [t=%.2fs][%s] DEBRANCHEZ LE CABLE RJ45 MAINTENANT (laissez 5 s) <<<\n', tNow, label);
        end

        isFailsafeOrErr = strcmp(health.WatchdogState, 'FAILSAFE') || strcmp(rep.GlobalLevel, 'ERROR');
        if tNow >= baselineSec && ~sawDrop && (stats.AgeSec > 1.5 || isFailsafeOrErr)
            sawDrop = true;
            if isfinite(stats.AgeSec)
                tLastJointAtDrop = max(0.0, tNow - stats.AgeSec);
            else
                tLastJointAtDrop = tNow;
            end
        end

        if sawDrop && isnan(tFirstWdFailsafe) && strcmp(health.WatchdogState, 'FAILSAFE')
            tFirstWdFailsafe = tNow;
            wdStateAtDrop = health.WatchdogState;
        end
        if sawDrop && isnan(tFirstMatlabErr) && strcmp(rep.GlobalLevel, 'ERROR')
            tFirstMatlabErr = tNow;
        end
        if sawDrop && ~promptReplugPrinted
            promptReplugPrinted = true;
            fprintf('>>> [t=%.2fs][%s] PERTE DETECTEE (WD=%s, MATLAB=%s). Attendez 3 s puis REBRANCHEZ LE CABLE <<<\n', ...
                tNow, label, health.WatchdogState, rep.GlobalLevel);
        end

        if sawDrop && ~sawRecovery && (tNow - tFirstMatlabErr) >= 1.0 && stats.AgeSec < 0.25 && strcmp(health.WatchdogState, 'OK')
            sawRecovery = true;
            tFirstRecovered = tNow;
            fprintf('>>> [t=%.2fs][%s] REPRISE AUTOMATIQUE CONFIRMEE (Age=%.0f ms, %.1f Hz, WD=%s) <<<\n', ...
                tNow, label, stats.AgeSec * 1000.0, stats.RateHz, health.WatchdogState);
        end

        if sawRecovery && (tNow - tFirstRecovered) >= 3.0
            break;
        end
        pause(0.05);
    end

    dtWdFailsafe = tFirstWdFailsafe - tLastJointAtDrop;
    dtMatlabErr = tFirstMatlabErr - tLastJointAtDrop;
    dtOutage = tFirstRecovered - tLastJointAtDrop;

    csvPath = '';
    if saveCsv && nRows > 0
        benchDir = fullfile(repoRoot, 'benchmarks');
        if ~isfolder(benchDir), mkdir(benchDir); end
        stamp = char(datetime('now', 'Format', 'yyyyMMdd_HHmmss'));
        csvPath = fullfile(benchDir, sprintf('%s_test07_%s_recovery.csv', stamp, label));
        fid = fopen(csvPath, 'w', 'n', 'UTF-8');
        fileGuard = onCleanup(@() fclose(fid));
        fprintf(fid, 't_s,joint_age_s,wd_state,wd_joint_age_s,rate_hz,global_level,stage1_title,stage2_title\n');
        for k = 1:min(nRows, maxRows)
            fprintf(fid, '%.3f,%.3f,%s,%.3f,%.2f,%s,"%s","%s"\n', ...
                tLog(k), jointAgeLog(k), wdStateLog{k}, wdAgeLog(k), ...
                rateLog(k), globalLvlLog{k}, st1TitleLog{k}, st2TitleLog{k});
        end
        clear fileGuard;
    end

    res = struct( ...
        'Label', label, ...
        'SawDrop', sawDrop, ...
        'SawRecovery', sawRecovery, ...
        'LastJointMonoSec', tLastJointAtDrop, ...
        'FirstWdFailsafeSec', tFirstWdFailsafe, ...
        'FirstMatlabErrorSec', tFirstMatlabErr, ...
        'FirstRecoveredSec', tFirstRecovered, ...
        'DtWdFailsafeSec', dtWdFailsafe, ...
        'DtMatlabErrorSec', dtMatlabErr, ...
        'OutageDurationSec', dtOutage, ...
        'WdStateObserved', wdStateAtDrop, ...
        'SamplesLogged', nRows, ...
        'CsvPath', csvPath);

    fprintf('[TEST-07][%s] Bilan : Drop=%d | Recovery=%d | dt_WD_FAILSAFE=%.3fs | dt_MATLAB_ERR=%.3fs | Outage=%.2fs | CSV=%s\n', ...
        label, sawDrop, sawRecovery, dtWdFailsafe, dtMatlabErr, dtOutage, csvPath);
end
