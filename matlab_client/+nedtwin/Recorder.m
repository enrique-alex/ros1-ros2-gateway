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

            session = struct( ...
                'ModelKey', modelKey, ...
                'JointNames', {jNames}, ...
                'CreatedIso', char(datetime('now', 'Format', 'yyyy-MM-dd''T''HH:mm:ss')), ...
                'TimeSec', raw.TimeSec(:), ...
                'QReal', raw.QReal, ...
                'DqReal', raw.DqReal, ...
                'QDes', raw.QDes, ...
                'TcpReal', raw.TcpReal, ...
                'TcpDes', raw.TcpDes);

            stamp = char(datetime('now', 'Format', 'yyyyMMdd_HHmmss'));
            safeLbl = regexprep(char(string(labelStr)), '[^A-Za-z0-9_-]', '_');
            if isempty(safeLbl), safeLbl = 'session'; end

            baseName = sprintf('%s_%s_flight', stamp, safeLbl);
            matPath = fullfile(outputDir, [baseName '.mat']);
            csvPath = fullfile(outputDir, [baseName '.csv']);

            save(matPath, 'session', '-v7');
            writeFlightCsv(csvPath, session);

            obj.Session = session;
            obj.HasSession = true;
            obj.DurationSec = max(session.TimeSec(end), eps);
            obj.CursorSec = 0.0;
            obj.LoadedFilePath = matPath;

            files = struct( ...
                'MatPath', matPath, ...
                'CsvPath', csvPath, ...
                'SampleCount', raw.SampleCount, ...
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
    end
end

function writeFlightCsv(csvPath, sess)
    fid = fopen(csvPath, 'w', 'n', 'UTF-8');
    if fid < 0
        error('nedtwin:Recorder:CsvWriteError', 'Impossible d''écrire le fichier CSV : %s', csvPath);
    end
    cleaner = onCleanup(@() fclose(fid)); %#ok<NASGU>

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
