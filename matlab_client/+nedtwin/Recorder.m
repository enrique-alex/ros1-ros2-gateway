classdef Recorder < handle
%RECORDER Enregistreur de vol (.mat + .csv + .mp4 + .gif) sur PC Windows et lecteur REPLAY (x0,25 a x4).
%
%   Respecte strictement REQ-STOR-02 : tous les exports sont écrits sur le disque local du PC
%   Windows (matlab_client/recordings/ par défaut), jamais sur la carte microSD de la RPi 4.

    properties (SetAccess = private)
        Session struct
        HasSession logical = false
        IsPlaying logical = false
        DurationSec double = 0.0
        CursorSec double = 0.0
        SpeedFactor double = 1.0
        LoadedFilePath char = ''
    end

    methods
        function obj = Recorder()
            obj.loadDemoFallbackSession('ned');
        end

        function loadDemoFallbackSession(obj, modelKey)
        %LOADDEMOFALLBACKSESSION Prépare une session réaliste intégrée (Plan B immédiat hors réseau).
            if nargin < 2 || isempty(modelKey)
                modelKey = 'ned';
            end
            fs = 50.0;
            dur = 12.0;
            t = (0 : 1/fs : dur)';
            M = numel(t);
            qDes = zeros(6, M);
            qReal = zeros(6, M);

            wps = [ ...
                0.00,  0.00,  0.65,  0.00;
                0.00, -0.35, -0.50,  0.45;
                0.00,  0.45,  0.35, -1.10;
                0.00,  0.00,  0.20,  0.00;
                0.00, -0.55, -0.60,  0.00;
                0.00,  0.00,  0.30,  0.00];
            wpTimes = [0.0, 4.0, 8.0, 12.0];
            for k = 1:M
                tk = t(k);
                seg = find(tk >= wpTimes(1:end-1) & tk <= wpTimes(2:end), 1, 'last');
                if isempty(seg), seg = 1; end
                alpha = (tk - wpTimes(seg)) / (wpTimes(seg + 1) - wpTimes(seg));
                s = 0.5 * (1.0 - cos(pi * alpha));
                qDes(:, k) = wps(:, seg) + s * (wps(:, seg + 1) - wps(:, seg));
                if k == 1
                    qReal(:, k) = qDes(:, k);
                else
                    dt = 1 / fs;
                    tau = 0.035;
                    qReal(:, k) = qReal(:, k - 1) + (dt / (tau + dt)) * (qDes(:, k) - qReal(:, k - 1));
                end
            end
            dqReal = [zeros(6, 1), diff(qReal, 1, 2) * fs];

            obj.Session = struct( ...
                'ModelKey', char(modelKey), ...
                'JointNames', {{'joint_1'; 'joint_2'; 'joint_3'; 'joint_4'; 'joint_5'; 'joint_6'}}, ...
                'CreatedIso', char(datetime('now', 'Format', 'yyyy-MM-dd''T''HH:mm:ss')), ...
                'TimeSec', t, ...
                'QReal', qReal, ...
                'DqReal', dqReal, ...
                'QDes', qDes, ...
                'TcpReal', zeros(3, M), ...
                'TcpDes', nan(3, M));
            obj.HasSession = true;
            obj.DurationSec = dur;
            obj.CursorSec = 0.0;
            obj.IsPlaying = true;
            obj.LoadedFilePath = '<session_demo_integree>';
        end

        function [session, sampleCount] = loadFromStateBuffer(obj, stateBuffer)
        %LOADFROMSTATEBUFFER Snapshotte le buffer temps réel en session mémoire sans écriture disque.
            raw = stateBuffer.exportRecordingStruct();
            if raw.SampleCount < 2
                error('nedtwin:Recorder:EmptyBuffer', ...
                    'Au moins 2 échantillons sont requis pour exporter un enregistrement de vol.');
            end

            N = size(raw.QReal, 1);
            modelKey = 'ned';
            jNames = arrayfun(@(i) sprintf('joint_%d', i), (1:N)', 'UniformOutput', false);
            if ~isempty(stateBuffer.ModelSpec)
                modelKey = stateBuffer.ModelSpec.ModelKey;
                jNames = stateBuffer.ModelSpec.RosJointNames;
            end

            tVec = double(raw.TimeSec(:));
            session = struct( ...
                'ModelKey', modelKey, ...
                'JointNames', {jNames}, ...
                'CreatedIso', char(datetime('now', 'Format', 'yyyy-MM-dd''T''HH:mm:ss')), ...
                'TimeSec', tVec, ...
                'QReal', raw.QReal, ...
                'DqReal', raw.DqReal, ...
                'QDes', raw.QDes, ...
                'TcpReal', raw.TcpReal, ...
                'TcpDes', raw.TcpDes);

            obj.Session = session;
            obj.HasSession = true;
            obj.DurationSec = max(tVec(end) - tVec(1), eps);
            obj.CursorSec = 0.0;
            obj.LoadedFilePath = '<buffer_memoire>';
            sampleCount = raw.SampleCount;
        end

        function files = saveFromBuffer(obj, stateBuffer, outputDir, labelStr)
        %SAVEFROMBUFFER Exporte simultanément .mat et .csv horodatés sur le PC Windows.
            if nargin < 3 || isempty(outputDir)
                matlabClientDir = fileparts(fileparts(mfilename('fullpath')));
                outputDir = fullfile(matlabClientDir, 'recordings');
            end
            if nargin < 4 || isempty(labelStr)
                labelStr = 'nedtwin';
            end
            if ~isfolder(outputDir)
                mkdir(outputDir);
            end

            [session, sampleCount] = obj.loadFromStateBuffer(stateBuffer);

            stamp = char(datetime('now', 'Format', 'yyyyMMdd_HHmmss'));
            safeLbl = regexprep(char(string(labelStr)), '[^A-Za-z0-9_-]', '_');
            if isempty(safeLbl), safeLbl = 'session'; end

            baseName = sprintf('%s_%s_flight', stamp, safeLbl);
            matPath = fullfile(outputDir, [baseName '.mat']);
            csvPath = fullfile(outputDir, [baseName '.csv']);

            save(matPath, 'session', '-v7');
            writeFlightCsv(csvPath, session);

            obj.LoadedFilePath = matPath;

            files = struct( ...
                'MatPath', matPath, ...
                'CsvPath', csvPath, ...
                'SampleCount', sampleCount, ...
                'DurationSec', obj.DurationSec);
        end

        function loadSessionFile(obj, filePath)
        %LOADSESSIONFILE Charge une session enregistrée depuis un fichier .mat ou .csv.
            if ~isfile(filePath)
                error('nedtwin:Recorder:FileNotFound', 'Fichier session introuvable : %s', filePath);
            end
            [~, ~, ext] = fileparts(filePath);
            switch lower(ext)
                case '.mat'
                    s = load(filePath, 'session');
                    if ~isfield(s, 'session') || ~isfield(s.session, 'TimeSec') || ~isfield(s.session, 'QReal')
                        error('nedtwin:Recorder:InvalidMat', ...
                            'Le fichier .mat ne contient pas une structure NedTwin "session" valide.');
                    end
                    sess = s.session;

                case '.csv'
                    sess = readFlightCsv(filePath);

                otherwise
                    error('nedtwin:Recorder:UnsupportedExt', ...
                        'Format "%s" non supporté (attendu : .mat ou .csv).', ext);
            end

            if isempty(sess.TimeSec)
                error('nedtwin:Recorder:EmptySession', 'Le fichier session ne contient aucun échantillon.');
            end

            obj.Session = sess;
            obj.HasSession = true;
            obj.DurationSec = max(double(sess.TimeSec(end)) - double(sess.TimeSec(1)), 0.01);
            obj.CursorSec = 0.0;
            obj.LoadedFilePath = char(filePath);
        end

        function setPlaying(obj, tf)
            obj.IsPlaying = logical(tf);
        end

        function setSpeedFactor(obj, factor)
        %SETSPEEDFACTOR Règle la vitesse de relecture (plage x0.25 à x4.0).
            if ~isnumeric(factor) || ~isscalar(factor) || ~isreal(factor) || ~isfinite(factor) ...
                    || double(factor) < 0.25 || double(factor) > 4.0
                error('nedtwin:Recorder:InvalidSpeed', ...
                    'Le facteur de vitesse REPLAY doit être un scalaire réel dans [0.25, 4.0].');
            end
            obj.SpeedFactor = double(factor);
        end

        function seek(obj, tSec)
            if ~obj.HasSession
                obj.CursorSec = 0.0;
                return;
            end
            obj.CursorSec = min(obj.DurationSec, max(0.0, double(tSec)));
        end

        function [qReal, dqReal, qDes, tCur] = stepPlayback(obj, dtWallSec, loopPlayback)
            if nargin < 3
                loopPlayback = true;
            end
            if ~obj.HasSession
                qReal = zeros(6, 1);
                dqReal = zeros(6, 1);
                qDes = nan(6, 1);
                tCur = 0.0;
                return;
            end

            if obj.IsPlaying && dtWallSec > 0
                nextT = obj.CursorSec + double(dtWallSec) * obj.SpeedFactor;
                if nextT >= obj.DurationSec
                    if loopPlayback
                        nextT = mod(nextT, max(obj.DurationSec, 1e-3));
                    else
                        nextT = obj.DurationSec;
                        obj.IsPlaying = false;
                    end
                end
                obj.CursorSec = nextT;
            end

            tCur = obj.CursorSec;
            [qReal, dqReal, qDes] = obj.sampleAt(tCur);
        end

        function [qReal, dqReal, qDes] = sampleAt(obj, tQuery)
            sess = obj.Session;
            tVec = double(sess.TimeSec(:)) - double(sess.TimeSec(1));
            M = numel(tVec);
            if M == 1
                qReal = double(sess.QReal(:, 1));
                dqReal = double(sess.DqReal(:, 1));
                if isfield(sess, 'QDes') && ~isempty(sess.QDes)
                    qDes = double(sess.QDes(:, 1));
                else
                    qDes = nan(size(qReal));
                end
                return;
            end

            tClamped = min(tVec(end), max(0.0, double(tQuery)));
            idx2 = find(tVec >= tClamped, 1, 'first');
            if isempty(idx2)
                idx2 = M;
            end
            if idx2 <= 1
                idx1 = 1;
                idx2 = 1;
                alpha = 0.0;
            else
                idx1 = idx2 - 1;
                dtSeg = tVec(idx2) - tVec(idx1);
                if dtSeg > 1e-12
                    alpha = (tClamped - tVec(idx1)) / dtSeg;
                else
                    alpha = 0.0;
                end
            end

            q1 = double(sess.QReal(:, idx1));
            q2 = double(sess.QReal(:, idx2));
            qReal = q1 + alpha * (q2 - q1);

            dq1 = double(sess.DqReal(:, idx1));
            dq2 = double(sess.DqReal(:, idx2));
            dqReal = dq1 + alpha * (dq2 - dq1);

            if isfield(sess, 'QDes') && ~isempty(sess.QDes) && size(sess.QDes, 2) >= idx2
                qd1 = double(sess.QDes(:, idx1));
                qd2 = double(sess.QDes(:, idx2));
                if all(isfinite(qd1)) && all(isfinite(qd2))
                    qDes = qd1 + alpha * (qd2 - qd1);
                elseif alpha < 0.5 && all(isfinite(qd1))
                    qDes = qd1;
                elseif alpha >= 0.5 && all(isfinite(qd2))
                    qDes = qd2;
                else
                    qDes = nan(size(qReal));
                end
            else
                qDes = nan(size(qReal));
            end
        end

        function videoInfo = exportVideo(obj, outFilePath, varargin)
        %EXPORTVIDEO Exporte la session ou la fenêtre App en vidéo .mp4 (VideoWriter) ou animation .gif.
            p = inputParser;
            addRequired(p, 'outFilePath', @(x) (ischar(x) || isstring(x)) && strlength(string(x)) > 0);
            addParameter(p, 'App', [], @(x) true);
            addParameter(p, 'ModelSpec', [], @(x) true);
            addParameter(p, 'DurationSec', [], @(x) isempty(x) || (isnumeric(x) && isscalar(x) && x > 0));
            addParameter(p, 'Fps', [], @(x) isempty(x) || (isnumeric(x) && isscalar(x) && x >= 2 && x <= 60));
            addParameter(p, 'MaxWidthPx', 0, @(x) isnumeric(x) && isscalar(x) && x >= 0);
            parse(p, outFilePath, varargin{:});

            outPath = char(string(p.Results.outFilePath));
            [outDir, ~, ext] = fileparts(outPath);
            extLower = lower(ext);
            if ~ismember(extLower, {'.mp4', '.gif'})
                error('nedtwin:Recorder:UnsupportedVideoExt', ...
                    'Format vidéo "%s" non supporté (attendu : .mp4 ou .gif).', ext);
            end
            if ~isempty(outDir) && ~isfolder(outDir)
                mkdir(outDir);
            end

            appObj = p.Results.App;
            useApp = ~isempty(appObj) && isprop(appObj, 'Figure') && ~isempty(appObj.Figure) && isgraphics(appObj.Figure);
            if ~useApp && ~obj.HasSession
                error('nedtwin:Recorder:EmptySession', ...
                    'Aucune session chargée pour l''export vidéo autonome.');
            end

            fps = p.Results.Fps;
            if isempty(fps)
                if strcmp(extLower, '.gif')
                    fps = 12;
                else
                    fps = 24;
                end
            else
                fps = round(double(fps));
            end

            dur = p.Results.DurationSec;
            if isempty(dur)
                if obj.HasSession
                    dur = min(obj.DurationSec, 6.0);
                else
                    dur = 4.0;
                end
            else
                dur = double(dur);
            end
            nFrames = max(2, round(dur * fps));
            tGrid = linspace(0.0, dur, nFrames);

            maxWidthPx = round(double(p.Results.MaxWidthPx));
            if maxWidthPx == 0 && strcmp(extLower, '.gif')
                maxWidthPx = 960;
            end

            % Préparer la scène autonome hors écran si aucune instance App n'est fournie
            figTmp = [];
            rendTmp = [];
            tcpTraceAcc = zeros(3, 0);
            cmdTraceAll = zeros(3, 0);
            if ~useApp
                spec = p.Results.ModelSpec;
                if isempty(spec)
                    mKey = 'ned';
                    if isfield(obj.Session, 'ModelKey') && ismember(obj.Session.ModelKey, {'ned', 'ned2', 'ur5e'})
                        mKey = obj.Session.ModelKey;
                    end
                    spec = nedtwin.RobotModelSpec.load(mKey);
                end
                figTmp = figure('Visible', 'off', 'HandleVisibility', 'off', ...
                    'Color', [0.068, 0.082, 0.106], 'Position', [80, 80, 960, 540]);
                figGuard = onCleanup(@() safeCloseFig(figTmp));
                axTmp = axes('Parent', figTmp, 'Position', [0.06, 0.08, 0.88, 0.84]);
                rendTmp = nedtwin.SceneRenderer(axTmp, spec);
                if isfield(obj.Session, 'QDes') && ~isempty(obj.Session.QDes) && any(isfinite(obj.Session.QDes(:)))
                    M = size(obj.Session.QDes, 2);
                    stride = unique(round(linspace(1, M, min(M, 120))));
                    for sIdx = stride
                        qdCol = obj.Session.QDes(:, sIdx);
                        if all(isfinite(qdCol))
                            [~, pDes] = spec.forwardKinematics(qdCol);
                            cmdTraceAll(:, end + 1) = pDes; %#ok<AGROW>
                        end
                    end
                end
            end

            vw = [];
            if strcmp(extLower, '.mp4')
                try
                    vw = VideoWriter(outPath, 'MPEG-4');
                    vw.Quality = 90;
                catch
                    vw = VideoWriter(outPath, 'Motion JPEG AVI');
                end
                vw.FrameRate = fps;
                open(vw);
                vwGuard = onCleanup(@() safeCloseVideoWriter(vw));
            end

            targetH = 0;
            targetW = 0;
            delaySec = 1.0 / fps;

            for fIdx = 1:nFrames
                tk = tGrid(fIdx);
                if useApp
                    if strcmp(appObj.Mode, 'replay')
                        appObj.renderDeterministicReplayFrame(tk);
                    else
                        drawnow;
                        if fIdx < nFrames
                            pause(delaySec);
                        end
                    end
                    rgb = captureFigureRgb(appObj.Figure);
                else
                    [qR, ~, qD] = obj.sampleAt(tk);
                    rendTmp.updateRealPose(qR, true);
                    if all(isfinite(qD))
                        rendTmp.setCommandGhostPose(qD, true);
                    end
                    [~, pReal] = spec.forwardKinematics(qR);
                    tcpTraceAcc(:, end + 1) = pReal; %#ok<AGROW>
                    rendTmp.updateTcpTraces(tcpTraceAcc, cmdTraceAll);
                    title(rendTmp.Axes, sprintf('%s  |  Relecture session  |  t = %05.2f / %05.2f s', ...
                        spec.DisplayName, tk, dur), 'Color', [0.90 0.94 0.99], 'FontSize', 11, 'FontWeight', 'bold');
                    drawnow;
                    fr = getframe(figTmp);
                    rgb = fr.cdata;
                end

                if maxWidthPx > 0 && size(rgb, 2) > maxWidthPx
                    rgb = downscaleRgbBilinear(rgb, maxWidthPx);
                end

                if fIdx == 1
                    % Dimensions paires requises par l'encodeur H.264 MPEG-4 sous Windows
                    targetH = max(2, 2 * floor(size(rgb, 1) / 2));
                    targetW = max(2, 2 * floor(size(rgb, 2) / 2));
                end
                rgb = conformFrameSize(rgb, targetH, targetW);

                if strcmp(extLower, '.mp4')
                    writeVideo(vw, rgb);
                else
                    [indImg, cmap] = rgb2ind(rgb, 256);
                    if fIdx == 1
                        imwrite(indImg, cmap, outPath, 'gif', 'LoopCount', Inf, 'DelayTime', delaySec);
                    else
                        imwrite(indImg, cmap, outPath, 'gif', 'WriteMode', 'append', 'DelayTime', delaySec);
                    end
                end
            end

            if ~isempty(vw)
                clear vwGuard;
            end
            if ~isempty(figTmp)
                clear figGuard;
            end

            fMeta = dir(outPath);
            fileBytes = 0;
            if ~isempty(fMeta)
                fileBytes = double(fMeta(1).bytes);
            end
            videoInfo = struct( ...
                'OutputPath', outPath, ...
                'Format', extLower(2:end), ...
                'FrameCount', nFrames, ...
                'Fps', fps, ...
                'DurationSec', dur, ...
                'WidthPx', targetW, ...
                'HeightPx', targetH, ...
                'FileSizeBytes', fileBytes);
        end
    end
end

function writeFlightCsv(csvPath, sess)
    fid = fopen(csvPath, 'w', 'n', 'UTF-8');
    if fid < 0
        error('nedtwin:Recorder:CsvWriteError', 'Impossible d''écrire le fichier CSV : %s', csvPath);
    end
    cleaner = onCleanup(@() fclose(fid));

    N = size(sess.QReal, 1);
    M = numel(sess.TimeSec);
    qHeaders    = arrayfun(@(i) sprintf('q%d_rad', i), 1:N, 'UniformOutput', false);
    dqHeaders   = arrayfun(@(i) sprintf('dq%d_rad_s', i), 1:N, 'UniformOutput', false);
    qDesHeaders = arrayfun(@(i) sprintf('qdes%d_rad', i), 1:N, 'UniformOutput', false);
    allHeaders  = [{'time_s'}, qHeaders, dqHeaders, qDesHeaders, {'tcp_x_m', 'tcp_y_m', 'tcp_z_m'}];
    fprintf(fid, '%s\n', strjoin(allHeaders, ','));

    tcpR = sess.TcpReal;
    if isempty(tcpR) || size(tcpR, 2) ~= M
        tcpR = nan(3, M);
    end
    matOut = [sess.TimeSec(:)'; sess.QReal; sess.DqReal; sess.QDes; tcpR];
    fmtRow = [strjoin(repmat({'%.6f'}, 1, size(matOut, 1)), ','), '\n'];
    fprintf(fid, fmtRow, matOut);
end

function sess = readFlightCsv(csvPath)
    tbl = readtable(csvPath, 'PreserveVariableNames', true);
    if isempty(tbl) || ~ismember('time_s', tbl.Properties.VariableNames)
        error('nedtwin:Recorder:InvalidCsv', 'En-tête "time_s" manquant dans le CSV : %s', csvPath);
    end
    vars = tbl.Properties.VariableNames;
    qCols = vars(startsWith(vars, 'q') & endsWith(vars, '_rad') & ~startsWith(vars, 'qdes'));
    N = numel(qCols);
    if N < 1
        error('nedtwin:Recorder:InvalidCsvAxes', 'Aucune colonne articulaire q*_rad trouvée dans %s', csvPath);
    end
    M = height(tbl);
    tVec = double(tbl.time_s(:));
    qReal = zeros(N, M);
    dqReal = zeros(N, M);
    qDes = nan(N, M);
    for i = 1:N
        qReal(i, :) = double(tbl.(sprintf('q%d_rad', i)))';
        dqColName = sprintf('dq%d_rad_s', i);
        if ismember(dqColName, vars)
            dqReal(i, :) = double(tbl.(dqColName))';
        end
        qdColName = sprintf('qdes%d_rad', i);
        if ismember(qdColName, vars)
            qDes(i, :) = double(tbl.(qdColName))';
        end
    end
    tcpReal = nan(3, M);
    if all(ismember({'tcp_x_m', 'tcp_y_m', 'tcp_z_m'}, vars))
        tcpReal = [double(tbl.tcp_x_m)'; double(tbl.tcp_y_m)'; double(tbl.tcp_z_m)'];
    end

    jNames = arrayfun(@(i) sprintf('joint_%d', i), (1:N)', 'UniformOutput', false);
    sess = struct( ...
        'ModelKey', 'ned', ...
        'JointNames', {jNames}, ...
        'CreatedIso', char(datetime('now', 'Format', 'yyyy-MM-dd''T''HH:mm:ss')), ...
        'TimeSec', tVec, ...
        'QReal', qReal, ...
        'DqReal', dqReal, ...
        'QDes', qDes, ...
        'TcpReal', tcpReal, ...
        'TcpDes', nan(3, M));
end

function safeCloseFig(h)
    if ~isempty(h) && isgraphics(h)
        try
            delete(h);
        catch
        end
    end
end

function safeCloseVideoWriter(vw)
    if ~isempty(vw)
        try
            close(vw);
        catch
        end
    end
end

function rgb = captureFigureRgb(figHandle)
    try
        fr = getframe(figHandle);
        rgb = fr.cdata;
        if ~isempty(rgb)
            return;
        end
    catch
    end
    tmpPng = fullfile(tempdir, sprintf('nedtwin_frame_%d.png', randi(1e9)));
    pngGuard = onCleanup(@() safeDeleteTmp(tmpPng));
    exportapp(figHandle, tmpPng);
    rgb = imread(tmpPng);
end

function safeDeleteTmp(p)
    if isfile(p)
        try
            delete(p);
        catch
        end
    end
end

function out = downscaleRgbBilinear(rgb, targetW)
    [hIn, wIn, ch] = size(rgb);
    scale = double(targetW) / double(wIn);
    targetH = max(2, round(double(hIn) * scale));
    ySrc = linspace(1, hIn, targetH);
    xSrc = linspace(1, wIn, targetW);
    y0 = floor(ySrc); y1 = min(hIn, y0 + 1); wy = (ySrc - y0)';
    x0 = floor(xSrc); x1 = min(wIn, x0 + 1); wx = (xSrc - x0);
    dRgb = single(rgb);
    out = zeros(targetH, targetW, ch, 'uint8');
    for c = 1:ch
        plane = dRgb(:, :, c);
        top = plane(y0, x0) .* (1 - wx) + plane(y0, x1) .* wx;
        bot = plane(y1, x0) .* (1 - wx) + plane(y1, x1) .* wx;
        out(:, :, c) = uint8(round(top .* (1 - wy) + bot .* wy));
    end
end

function out = conformFrameSize(rgb, targetH, targetW)
    [h, w, ~] = size(rgb);
    if h == targetH && w == targetW
        out = rgb;
        return;
    end
    out = zeros(targetH, targetW, 3, 'uint8');
    hCopy = min(h, targetH);
    wCopy = min(w, targetW);
    out(1:hCopy, 1:wCopy, :) = rgb(1:hCopy, 1:wCopy, :);
end
