classdef Recorder < handle
%RECORDER Enregistreur de session PC Windows et lecteur déterministe pour le mode REPLAY.
%
%   Respecte strictement REQ-STOR-02 : tous les exports sont écrits sur le PC Windows
%   (matlab_client/recordings/ par défaut), jamais sur la carte microSD de la RPi 4.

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
        %LOADDEMOFALLBACKSESSION Prépare une session synthétique fluide prête à rejouer immédiatement.
            if nargin < 2 || isempty(modelKey)
                modelKey = 'ned';
            end
            fs = 50.0;
            dur = 12.0;
            t = (0 : 1/fs : dur)';
            M = numel(t);
            qDes = zeros(6, M);
            qReal = zeros(6, M);

            % Séquence de 3 mouvements réalistes (Zéro -> Observation -> PickGauche -> Repos)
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
                'QDes', qDes);
            obj.HasSession = true;
            obj.DurationSec = dur;
            obj.CursorSec = 0.0;
            obj.IsPlaying = true;
            obj.LoadedFilePath = '<session_demo_integree>';
        end

        function files = saveFromBuffer(obj, stateBuffer, outputDir, labelStr)
        %SAVEFROMBUFFER Exporte le contenu du StateBuffer en .mat sur le PC Windows.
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
                    'Au moins 2 échantillons sont requis pour enregistrer une session.');
            end

            modelKey = 'ned';
            jNames = arrayfun(@(i) sprintf('joint_%d', i), (1:stateBuffer.NumJoints)', 'UniformOutput', false);
            if ~isempty(stateBuffer.ModelSpec)
                modelKey = stateBuffer.ModelSpec.ModelKey;
                jNames = stateBuffer.ModelSpec.RosJointNames;
            end

            session = struct( ...
                'ModelKey', modelKey, ...
                'JointNames', {jNames}, ...
                'CreatedIso', char(datetime('now', 'Format', 'yyyy-MM-dd''T''HH:mm:ss')), ...
                'TimeSec', raw.TimeSec, ...
                'QReal', raw.QReal, ...
                'DqReal', raw.DqReal, ...
                'QDes', raw.QDes, ...
                'TcpReal', raw.TcpReal, ...
                'TcpDes', raw.TcpDes);

            stamp = char(datetime('now', 'Format', 'yyyyMMdd_HHmmss'));
            safeLbl = regexprep(char(string(labelStr)), '[^A-Za-z0-9_-]', '_');
            matPath = fullfile(outputDir, sprintf('%s_%s_session.mat', stamp, safeLbl));
            save(matPath, 'session', '-v7');

            obj.Session = session;
            obj.HasSession = true;
            obj.DurationSec = max(session.TimeSec(end), eps);
            obj.CursorSec = 0.0;
            obj.LoadedFilePath = matPath;
            files = struct('MatPath', matPath, 'SampleCount', raw.SampleCount, 'DurationSec', obj.DurationSec);
        end

        function loadSessionFile(obj, filePath)
            if ~isfile(filePath)
                error('nedtwin:Recorder:FileNotFound', 'Fichier session introuvable : %s', filePath);
            end
            [~, ~, ext] = fileparts(filePath);
            if strcmpi(ext, '.mat')
                s = load(filePath, 'session');
                if ~isfield(s, 'session')
                    error('nedtwin:Recorder:InvalidMat', 'Le fichier .mat ne contient pas la structure "session".');
                end
                sess = s.session;
            else
                error('nedtwin:Recorder:UnsupportedExt', 'Extension non supportée en P0 : %s', ext);
            end

            obj.Session = sess;
            obj.HasSession = true;
            obj.DurationSec = max(double(sess.TimeSec(end)), 0.01);
            obj.CursorSec = 0.0;
            obj.LoadedFilePath = char(filePath);
        end

        function setPlaying(obj, tf)
            obj.IsPlaying = logical(tf);
        end

        function setSpeedFactor(obj, factor)
            validateattributes(factor, {'numeric'}, {'scalar', 'real', 'finite', '>=', 0.1, '<=', 8.0});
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
        %STEPPLAYBACK Avance le curseur de lecture et interpole l'état à tCur.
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
                if nextT > obj.DurationSec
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
            tVec = double(sess.TimeSec(:));
            tClamped = min(tVec(end), max(tVec(1), double(tQuery)));
            if numel(tVec) == 1
                qReal = double(sess.QReal(:, 1));
                dqReal = double(sess.DqReal(:, 1));
                qDes = double(sess.QDes(:, 1));
                return;
            end
            qReal = interp1(tVec, double(sess.QReal)', tClamped, 'linear')';
            dqReal = interp1(tVec, double(sess.DqReal)', tClamped, 'linear')';
            if isfield(sess, 'QDes') && ~isempty(sess.QDes) && any(isfinite(sess.QDes(:)))
                qDes = interp1(tVec, double(sess.QDes)', tClamped, 'linear')';
            else
                qDes = nan(size(qReal));
            end
        end
    end
end
