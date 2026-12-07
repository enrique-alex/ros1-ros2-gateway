function res = benchmark_nedtwin_budgets(varargin)
%BENCHMARK_NEDTWIN_BUDGETS Qualification métrologique des 4 budgets de performance de NedTwin en mode MOCK.
%
%   res = benchmark_nedtwin_budgets()
%   res = benchmark_nedtwin_budgets('DurationSec', 10.0, 'SaveCsv', true, 'Visible', false)
%
%   Budgets contractuels vérifiés (docs/07_jumeau_numerique.md) :
%     1. Temps de rendu moyen par image (30 FPS)  : <= 33.0 ms
%     2. Surcoût mémoire MATLAB (NedTwin actif)   : < 400.0 Mo
%     3. Latence d'affichage réception -> pixel   : < 100.0 ms (en MOCK)
%     4. Blocage maximal du thread UI             : <= 200.0 ms (en régime établi)

    p = inputParser;
    addParameter(p, 'DurationSec', 10.0, @(x) isnumeric(x) && isscalar(x) && x >= 3.0);
    addParameter(p, 'TargetFps', 30.0, @(x) isnumeric(x) && isscalar(x) && x >= 10 && x <= 60);
    addParameter(p, 'Visible', false, @(x) islogical(x) || isnumeric(x));
    addParameter(p, 'SaveCsv', true, @(x) islogical(x) || isnumeric(x));
    parse(p, varargin{:});

    durationSec = double(p.Results.DurationSec);
    targetFps = double(p.Results.TargetFps);
    isVis = logical(p.Results.Visible);
    saveCsv = logical(p.Results.SaveCsv);

    testsDir = fileparts(mfilename('fullpath'));
    matlabClientDir = fileparts(testsDir);
    repoRoot = fileparts(matlabClientDir);
    addpath(matlabClientDir);
    addpath(fullfile(matlabClientDir, 'src'));
    addpath(fullfile(matlabClientDir, 'config'));

    % Préchauffage unique des bibliothèques partagées MATLAB (CEF/WebGL, Robotics System Toolbox, ROS Toolbox)
    % afin d'isoler le surcoût mémoire réel d'une instance NedTwin du chargement initial des DLL MathWorks
    setup_ros2_env('Mode', 'local', 'DomainID', 42);
    memColdStartMb = readMatlabUsedMb();
    warmUpMatlabSharedRuntimes(isVis);
    memBeforeMb = readMatlabUsedMb();
    coldEngineInitMb = max(0.0, memBeforeMb - memColdStartMb);
    ddsBeforeMb = readDdsServersWorkingSetMb();

    app = nedtwin.launch('Mode', 'mock', 'Model', 'ned', 'Visible', isVis, 'TargetFps', targetFps);
    cleaner = onCleanup(@() app.close());

    % 1. Attendre la découverte Fast DDS Unicast et la montée complète du processus Chromium/WebGL (~3 s post-ouverture)
    tWarm = tic;
    while (app.Buffer.Count < 45 || ~app.Health.HasRttEcho || toc(tWarm) < 3.5) && toc(tWarm) < 12.0
        pause(0.025);
        drawnow;
    end

    % 2. Remise à zéro des compteurs après transitoire d'ouverture pour mesurer le régime établi réel
    app.resetPerformanceCounters();

    % 3. Exécution nominale pendant DurationSec : planification + SafetyGate 3D + animation fantôme orange + envoi + suivi 3 robots
    qGoal1 = [0.35; -0.30; 0.40; 0.10; -0.45; 0.25];
    tBench = tic;
    preparedCmd = false;
    sentCmd = false;
    maxDrawnowMs = 0.0;
    uiSamples = 0;

    while toc(tBench) < durationSec
        pause(0.010);
        tUi = tic;
        drawnow limitrate;
        uiMs = toc(tUi) * 1000.0;
        uiSamples = uiSamples + 1;
        if uiMs > maxDrawnowMs
            maxDrawnowMs = uiMs;
        end

        elapsed = toc(tBench);
        if ~preparedCmd && elapsed >= 0.8
            app.prepareTargetTrajectory(qGoal1, 2.5, 'quintic');
            app.startPreviewAnimation();
            preparedCmd = true;
        end
        if preparedCmd && ~sentCmd && elapsed >= 1.5
            app.sendPreparedTrajectory();
            sentCmd = true;
        end
    end

    memAfterMb = readMatlabUsedMb();
    ddsAfterMb = readDdsServersWorkingSetMb();
    matlabRamOverheadMb = max(0.0, memAfterMb - memBeforeMb);
    ddsServersDeltaMb = max(0.0, ddsAfterMb - ddsBeforeMb);
    totalTwinRamMb = matlabRamOverheadMb + ddsServersDeltaMb;
    streamStats = app.Buffer.computeStreamStats(min(8.0, durationSec), 44.0);

    meanRenderMs = app.Health.MeanRenderMs;
    p95RenderMs = app.Health.P95RenderMs;
    renderFps = app.Health.RenderFps;
    meanDispLatMs = app.Health.MeanDisplayLatencyMs;
    p95DispLatMs = app.Health.P95DisplayLatencyMs;
    maxTimerBlockMs = app.Health.MaxUiBlockMs;
    effectiveMaxUiBlockMs = max(maxDrawnowMs, maxTimerBlockMs);
    lastRttMs = app.Health.LastRttMs;
    p95RttMs = app.Health.P95RttMs;

    passRender = isfinite(meanRenderMs) && meanRenderMs > 0 && meanRenderMs <= 33.0;
    passRam = matlabRamOverheadMb < 400.0;
    passLatency = isfinite(meanDispLatMs) && meanDispLatMs < 100.0;
    passUiBlock = effectiveMaxUiBlockMs <= 200.0;
    allPass = passRender && passRam && passLatency && passUiBlock;

    csvPath = '';
    if saveCsv
        benchDir = fullfile(repoRoot, 'benchmarks');
        if ~isfolder(benchDir)
            mkdir(benchDir);
        end
        csvPath = fullfile(benchDir, 'nedtwin_budgets_mock.csv');
        fid = fopen(csvPath, 'w', 'n', 'UTF-8');
        if fid >= 0
            fGuard = onCleanup(@() fclose(fid));
            fprintf(fid, ['timestamp_iso,duration_s,render_fps,mean_render_ms,p95_render_ms,' ...
                'matlab_ram_overhead_mb,dds_servers_mb,total_twin_ram_mb,cold_engine_dll_mb,' ...
                'mean_display_latency_ms,p95_display_latency_ms,' ...
                'max_drawnow_ms,max_timer_excess_ms,max_ui_block_ms,dds_rate_hz,dds_jitter_ms,rtt_ms,' ...
                'pass_render,pass_ram,pass_latency,pass_uiblock,all_pass\n']);
            fprintf(fid, '%s,%.2f,%.2f,%.3f,%.3f,%.2f,%.2f,%.2f,%.2f,%.3f,%.3f,%.3f,%.3f,%.3f,%.2f,%.3f,%.3f,%d,%d,%d,%d,%d\n', ...
                char(datetime('now', 'Format', 'yyyy-MM-dd''T''HH:mm:ss')), ...
                durationSec, renderFps, meanRenderMs, p95RenderMs, ...
                matlabRamOverheadMb, ddsServersDeltaMb, totalTwinRamMb, coldEngineInitMb, ...
                meanDispLatMs, p95DispLatMs, ...
                maxDrawnowMs, maxTimerBlockMs, effectiveMaxUiBlockMs, ...
                streamStats.RateHz, streamStats.JitterStdMs, lastRttMs, ...
                passRender, passRam, passLatency, passUiBlock, allPass);
        end
    end

    res = struct( ...
        'DurationSec', durationSec, ...
        'RenderFps', renderFps, ...
        'MeanRenderMs', meanRenderMs, ...
        'P95RenderMs', p95RenderMs, ...
        'MatlabRamOverheadMb', matlabRamOverheadMb, ...
        'DdsServersDeltaMb', ddsServersDeltaMb, ...
        'TotalTwinRamMb', totalTwinRamMb, ...
        'ColdEngineInitMb', coldEngineInitMb, ...
        'MeanDisplayLatencyMs', meanDispLatMs, ...
        'P95DisplayLatencyMs', p95DispLatMs, ...
        'MaxDrawnowMs', maxDrawnowMs, ...
        'MaxTimerExcessMs', maxTimerBlockMs, ...
        'MaxUiBlockMs', effectiveMaxUiBlockMs, ...
        'DdsRateHz', streamStats.RateHz, ...
        'DdsJitterStdMs', streamStats.JitterStdMs, ...
        'LastRttMs', lastRttMs, ...
        'P95RttMs', p95RttMs, ...
        'UiLoopSamples', uiSamples, ...
        'PassRenderBudget', passRender, ...
        'PassRamBudget', passRam, ...
        'PassLatencyBudget', passLatency, ...
        'PassUiBlockBudget', passUiBlock, ...
        'AllBudgetsPassed', allPass, ...
        'CsvPath', csvPath);

    fprintf('\n[benchmark_nedtwin_budgets] Synthese qualification MOCK (%.1f s) :\n', durationSec);
    fprintf('  1. Rendu moyen image     : %.2f ms (p95 %.2f ms, %.1f FPS) [cible <= 33.0 ms] -> %s\n', ...
        meanRenderMs, p95RenderMs, renderFps, verdictStr(passRender));
    fprintf('  2. Surcout RAM NedTwin   : +%.1f Mo MATLAB (+%.1f Mo DDS = +%.1f Mo total ; init DLL moteur %.1f Mo) [cible < 400.0 Mo] -> %s\n', ...
        matlabRamOverheadMb, ddsServersDeltaMb, totalTwinRamMb, coldEngineInitMb, verdictStr(passRam));
    fprintf('  3. Latence affichage     : %.2f ms (p95 %.2f ms) [cible < 100.0 ms] -> %s\n', ...
        meanDispLatMs, p95DispLatMs, verdictStr(passLatency));
    fprintf('  4. Blocage UI maximal    : %.2f ms (drawnow %.2f ms, timer +%.2f ms) [cible <= 200.0 ms] -> %s\n', ...
        effectiveMaxUiBlockMs, maxDrawnowMs, maxTimerBlockMs, verdictStr(passUiBlock));
    fprintf('  Lien DDS MOCK            : %.1f Hz | gigue %.2f ms | RTT echo %.2f ms\n', ...
        streamStats.RateHz, streamStats.JitterStdMs, lastRttMs);
    if ~isempty(csvPath)
        fprintf('  Archive CSV              : %s\n', csvPath);
    end

    app.close();
    clear cleaner;
end

function warmUpMatlabSharedRuntimes(isVis)
%WARMUPMATLABSHAREDRUNTIMES Charge une fois les DLL partagées MATLAB (App Designer/CEF, RST, ROS 2) puis referme tout.
    wApp = nedtwin.launch('Mode', 'mock', 'Model', 'ned', 'Visible', isVis, 'TargetFps', 20);
    for k = 1:50
        pause(0.03);
        drawnow;
    end
    wApp.close();
    clear wApp;
    drawnow;
    pause(0.35);
    drawnow;
end

function mb = readMatlabUsedMb()
    mb = 0.0;
    try
        if ispc
            [u, ~] = memory;
            mb = double(u.MemUsedMATLAB) / (1024.0 * 1024.0);
        end
    catch
    end
end

function mb = readDdsServersWorkingSetMb()
    mb = 0.0;
    try
        if ispc
            procs = System.Diagnostics.Process.GetProcessesByName('libmwros2server');
            totalBytes = 0.0;
            for i = 1:procs.Length
                totalBytes = totalBytes + double(procs(i).WorkingSet64);
            end
            mb = totalBytes / (1024.0 * 1024.0);
        end
    catch
    end
end

function s = verdictStr(tf)
    if tf
        s = 'CONFORME';
    else
        s = 'HORS BUDGET';
    end
end
