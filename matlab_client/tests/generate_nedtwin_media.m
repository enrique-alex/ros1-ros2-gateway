function media = generate_nedtwin_media(varargin)
%GENERATE_NEDTWIN_MEDIA Génère automatiquement les 3 captures des modes (MOCK, LIVE, REPLAY) et le GIF de démonstration dans docs/img/.

    p = inputParser;
    addParameter(p, 'OutputDir', '', @(x) ischar(x) || isstring(x));
    parse(p, varargin{:});

    testsDir = fileparts(mfilename('fullpath'));
    matlabClientDir = fileparts(testsDir);
    repoRoot = fileparts(matlabClientDir);
    addpath(matlabClientDir);
    addpath(fullfile(matlabClientDir, 'src'));
    addpath(fullfile(matlabClientDir, 'config'));

    outDir = char(string(p.Results.OutputDir));
    if isempty(outDir)
        outDir = fullfile(repoRoot, 'docs', 'img');
    end
    if ~isfolder(outDir)
        mkdir(outDir);
    end

    setup_ros2_env('Mode', 'local', 'DomainID', 42);
    app = nedtwin.launch('Mode', 'mock', 'Model', 'ned', 'Visible', false, 'TargetFps', 30);
    cleaner = onCleanup(@() app.close());

    % 1. Mode MOCK : attendre découverte DDS, réinitialiser les métriques après préchauffage,
    %    envoyer une consigne, activer l'enveloppe 3D et capturer l'onglet 2 (Consigne et sécurité)
    tWait = tic;
    while (app.Buffer.Count < 45 || ~app.Health.HasRttEcho || toc(tWait) < 3.0) && toc(tWait) < 10.0
        pause(0.03);
        drawnow limitrate;
    end
    app.resetPerformanceCounters();
    for k = 1:25
        pause(0.03);
        drawnow limitrate;
    end

    qSent = [0.40; -0.35; 0.45; 0.15; -0.50; 0.30];
    app.prepareTargetTrajectory(qSent, 2.2, 'quintic');
    app.sendPreparedTrajectory();
    for k = 1:45
        pause(0.03);
        drawnow limitrate;
    end

    % Préparer une seconde cible visible sur le fantôme orange pour illustrer simultanément les 3 robots (Réel, Consigne bleue, Simulation orange)
    qPreview = [-0.45; -0.25; 0.30; -0.20; -0.40; -0.25];
    app.prepareTargetTrajectory(qPreview, 2.5, 'quintic');
    app.setWorkspaceEnvelopeVisible(true);
    app.selectTab(2);
    for k = 1:12
        pause(0.03);
        drawnow;
    end

    pngMock = fullfile(outDir, 'nedtwin_mode_mock.png');
    app.exportScreenshot(pngMock);
    fprintf('[generate_nedtwin_media] Capture MOCK enregistree : %s\n', pngMock);

    % Enregistrer le vol réel acquis en MOCK pour alimenter le mode REPLAY et le GIF
    tmpRecDir = fullfile(tempdir, sprintf('nedtwin_qualif_rec_%d', randi(1e6)));
    recGuard = onCleanup(@() safeRmDir(tmpRecDir));
    recFiles = app.Recorder.saveFromBuffer(app.Buffer, tmpRecDir, 'mock_qualif');

    % 2. Mode LIVE (hors laboratoire, surveillance dégradée automatique REQ-SAFE-02) sur l'onglet 3 (Diagnostic et réseau)
    app.setWorkspaceEnvelopeVisible(false);
    app.switchMode('live');
    app.selectTab(3);
    for k = 1:25
        pause(0.04);
        drawnow;
    end
    pngLive = fullfile(outDir, 'nedtwin_mode_live.png');
    app.exportScreenshot(pngLive);
    fprintf('[generate_nedtwin_media] Capture LIVE (surveillance degradee hors RPi) enregistree : %s\n', pngLive);

    % 3. Mode REPLAY (session enregistrée + démonstration intégrée riche) sur l'onglet 1 (Supervision articulaire)
    app.Recorder.loadDemoFallbackSession('ned');
    app.switchMode('replay');
    app.Recorder.setPlaying(false);
    pause(0.06);
    app.Buffer.reset();
    app.selectTab(1);
    tHist = linspace(0.0, 5.6, 56);
    for idxT = 1:(numel(tHist) - 1)
        [qH, dqH, qDH] = app.Recorder.sampleAt(tHist(idxT));
        app.Buffer.pushDirectSample(tHist(idxT), qH, dqH, qDH);
    end
    app.renderDeterministicReplayFrame(tHist(end));
    pngReplay = fullfile(outDir, 'nedtwin_mode_replay.png');
    app.exportScreenshot(pngReplay);
    fprintf('[generate_nedtwin_media] Capture REPLAY enregistree : %s\n', pngReplay);

    % 4. Export du GIF de démonstration de l'IHM complète (léger pour GitHub / portfolio)
    app.Buffer.reset();
    app.Recorder.seek(0.0);
    gifDemo = fullfile(outDir, 'nedtwin_demo.gif');
    gifInfo = app.exportVideo(gifDemo, 'DurationSec', 4.5, 'Fps', 6, 'MaxWidthPx', 800);
    fprintf('[generate_nedtwin_media] GIF demonstration enregistre : %s (%d images, %.1f Ko)\n', ...
        gifDemo, gifInfo.FrameCount, gifInfo.FileSizeBytes / 1024.0);

    media = struct( ...
        'MockPng', pngMock, ...
        'LivePng', pngLive, ...
        'ReplayPng', pngReplay, ...
        'DemoGif', gifDemo, ...
        'GifInfo', gifInfo, ...
        'TempRecordedMat', recFiles.MatPath);

    app.close();
    clear cleaner;
end

function safeRmDir(d)
    if isfolder(d)
        try
            rmdir(d, 's');
        catch
        end
    end
end
