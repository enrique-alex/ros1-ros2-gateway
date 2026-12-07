classdef StateBuffer < handle
%STATEBUFFER Buffer circulaire préalloué O(1) pour /joint_states et le suivi consigne/réel.
%
%   Conçu pour l'architecture temps réel non bloquante de NedTwin :
%     - Aucun réallouement mémoire dans les callbacks ROS 2 (tableaux double préalloués).
%     - Compteur monotone WriteCount permettant au timer 30 FPS de détecter instantanément
%       si un nouvel échantillon est arrivé.
%     - Interpolation à la volée de la dernière trajectoire envoyée afin de quantifier
%       l'erreur de suivi (RMS, crête, temps d'établissement) et la trace 3D du TCP.

    properties (SetAccess = private)
        Capacity double = 18000     % 6 min @ 50 Hz (~3,2 Mo de RAM)
        MaxJoints double = 12       % Supporte jusqu'à 12 DDL sans réallouer
        NumJoints double = 6
        ModelSpec                   % nedtwin.RobotModelSpec
        WriteCount uint64 = uint64(0)
        Count double = 0
        HeadIdx double = 0
        MonoClockRef uint64
    end

    properties (Access = private)
        RxMonoSec double            % 1 x Capacity
        MsgStampSec double          % 1 x Capacity
        QReal double                % MaxJoints x Capacity
        DqReal double               % MaxJoints x Capacity
        QDes double                 % MaxJoints x Capacity (NaN si aucune consigne active)
        TcpReal double              % 3 x Capacity
        TcpDes double               % 3 x Capacity

        % Dernière trajectoire envoyée (pour comparaison consigne / réel)
        HasActiveCmd logical = false
        CmdStartMonoSec double = 0.0
        CmdDurationSec double = 0.0
        CmdRelTimesSec double = []  % 1 x M
        CmdWaypointsRad double = [] % N x M
        CmdTcpPath double = []      % 3 x M
        CmdTargetRad double = []    % N x 1
    end

    methods
        function obj = StateBuffer(modelSpec, capacity)
            if nargin < 2 || isempty(capacity)
                capacity = 18000;
            end
            validateattributes(capacity, {'numeric'}, {'scalar', 'integer', '>=', 64, '<=', 200000});
            obj.Capacity = double(capacity);
            obj.MonoClockRef = tic;

            C = obj.Capacity;
            M = obj.MaxJoints;
            obj.RxMonoSec = nan(1, C);
            obj.MsgStampSec = nan(1, C);
            obj.QReal = zeros(M, C);
            obj.DqReal = zeros(M, C);
            obj.QDes = nan(M, C);
            obj.TcpReal = zeros(3, C);
            obj.TcpDes = nan(3, C);

            if nargin >= 1 && ~isempty(modelSpec)
                obj.setModelSpec(modelSpec);
            end
        end

        function tNow = nowMonoSec(obj)
            tNow = toc(obj.MonoClockRef);
        end

        function reset(obj)
            obj.WriteCount = uint64(0);
            obj.Count = 0;
            obj.HeadIdx = 0;
            obj.RxMonoSec(:) = NaN;
            obj.MsgStampSec(:) = NaN;
            obj.QReal(:) = 0;
            obj.DqReal(:) = 0;
            obj.QDes(:) = NaN;
            obj.TcpReal(:) = 0;
            obj.TcpDes(:) = NaN;
            obj.HasActiveCmd = false;
            obj.CmdRelTimesSec = [];
            obj.CmdWaypointsRad = [];
            obj.CmdTcpPath = [];
            obj.CmdTargetRad = [];
            obj.MonoClockRef = tic;
        end

        function setModelSpec(obj, modelSpec)
            obj.ModelSpec = modelSpec;
            obj.NumJoints = min(obj.MaxJoints, modelSpec.NumJoints);
            obj.HasActiveCmd = false;
        end

        function registerCommandTrajectory(obj, qWaypoints, tRelSec, startMonoSec, precomputedTcpPath)
        %REGISTERCOMMANDTRAJECTORY Enregistre la consigne envoyée au robot pour le diagnostic.
            if nargin < 4 || isempty(startMonoSec)
                startMonoSec = obj.nowMonoSec();
            end
            if nargin < 5
                precomputedTcpPath = [];
            end
            N = obj.NumJoints;
            qMat = double(qWaypoints);
            if size(qMat, 1) ~= N
                qMat = reshape(qMat, N, []);
            end
            tVec = double(tRelSec(:)');
            if isscalar(tVec)
                if obj.Count > 0
                    q0 = obj.QReal(1:N, obj.HeadIdx);
                else
                    q0 = zeros(N, 1);
                end
                tVec = [0.0, max(0.05, tVec(1))];
                qMat = [q0, qMat(:, end)];
                precomputedTcpPath = [];
            end

            M = size(qMat, 2);
            if ~isempty(precomputedTcpPath) && isequal(size(precomputedTcpPath), [3, M])
                tcpMat = double(precomputedTcpPath);
            else
                tcpMat = zeros(3, M);
                if ~isempty(obj.ModelSpec)
                    for k = 1:M
                        [~, tcpPos] = obj.ModelSpec.forwardKinematics(qMat(:, k));
                        tcpMat(:, k) = tcpPos;
                    end
                end
            end

            obj.CmdStartMonoSec = double(startMonoSec);
            obj.CmdDurationSec = tVec(end);
            obj.CmdRelTimesSec = tVec;
            obj.CmdWaypointsRad = qMat;
            obj.CmdTcpPath = tcpMat;
            obj.CmdTargetRad = qMat(:, end);
            obj.HasActiveCmd = true;
        end

        function clearCommand(obj)
            obj.HasActiveCmd = false;
        end

        function pushJointState(obj, msg, rxMonoSec)
        %PUSHJOINTSTATE Callback O(1) appelé par ros2subscriber sur /joint_states.
            if isempty(msg) || ~isfield(msg, 'position')
                return;
            end
            if nargin < 3 || isempty(rxMonoSec)
                rxMonoSec = obj.nowMonoSec();
            end

            N = obj.NumJoints;
            if obj.Count > 0
                prevQ = obj.QReal(1:N, obj.HeadIdx);
            else
                prevQ = zeros(N, 1);
            end

            msgNames = {};
            if isfield(msg, 'name') && ~isempty(msg.name)
                msgNames = msg.name;
            end

            if ~isempty(obj.ModelSpec)
                [qMapped, ~] = obj.ModelSpec.mapFromRosJointState(msgNames, msg.position, prevQ);
                [~, tcpPos] = obj.ModelSpec.forwardKinematics(qMapped);
            else
                rawP = double(msg.position(:));
                qMapped = prevQ;
                nCopy = min(N, numel(rawP));
                qMapped(1:nCopy) = rawP(1:nCopy);
                tcpPos = [0; 0; 0];
            end

            dqMapped = zeros(N, 1);
            if isfield(msg, 'velocity') && ~isempty(msg.velocity)
                if ~isempty(obj.ModelSpec) && ~isempty(msgNames) && numel(msgNames) == numel(msg.velocity)
                    [dqMapped, ~] = obj.ModelSpec.mapFromRosJointState(msgNames, msg.velocity, zeros(N, 1));
                else
                    rawV = double(msg.velocity(:));
                    nCopyV = min(N, numel(rawV));
                    dqMapped(1:nCopyV) = rawV(1:nCopyV);
                end
            elseif obj.Count > 0
                dtPrev = rxMonoSec - obj.RxMonoSec(obj.HeadIdx);
                if dtPrev > 1e-4
                    dqMapped = (qMapped - prevQ) / dtPrev;
                end
            end

            stampSec = NaN;
            if isfield(msg, 'header') && isfield(msg.header, 'stamp')
                stampSec = double(msg.header.stamp.sec) + 1e-9 * double(msg.header.stamp.nanosec);
            end

            [qDesNow, tcpDesNow] = obj.evaluateCommandAt(rxMonoSec);
            obj.writeRawSample(rxMonoSec, stampSec, qMapped, dqMapped, qDesNow, tcpPos, tcpDesNow);
        end

        function pushDirectSample(obj, rxMonoSec, qVec, dqVec, qDesVec)
        %PUSHDIRECTSAMPLE Injection directe utilisée par le mode REPLAY et les tests unitaires.
            N = obj.NumJoints;
            qCol = zeros(N, 1);
            qCol(1:min(N, numel(qVec))) = double(qVec(1:min(N, numel(qVec))));

            dqCol = zeros(N, 1);
            if nargin >= 4 && ~isempty(dqVec)
                dqCol(1:min(N, numel(dqVec))) = double(dqVec(1:min(N, numel(dqVec))));
            end

            if ~isempty(obj.ModelSpec)
                [~, tcpPos] = obj.ModelSpec.forwardKinematics(qCol);
            else
                tcpPos = [0; 0; 0];
            end

            qDesCol = nan(N, 1);
            tcpDesPos = nan(3, 1);
            if nargin >= 5 && ~isempty(qDesVec) && all(isfinite(qDesVec))
                qDesCol(1:min(N, numel(qDesVec))) = double(qDesVec(1:min(N, numel(qDesVec))));
                if ~isempty(obj.ModelSpec)
                    [~, tcpDesPos] = obj.ModelSpec.forwardKinematics(qDesCol);
                end
            end

            obj.writeRawSample(double(rxMonoSec), double(rxMonoSec), qCol, dqCol, qDesCol, tcpPos, tcpDesPos);
        end

        function snap = latestSnapshot(obj)
        %LATESTSNAPSHOT Lecture O(1) consommée par le timer UI 30 FPS.
            N = obj.NumJoints;
            if obj.Count == 0
                snap = struct( ...
                    'HasData', false, ...
                    'WriteCount', obj.WriteCount, ...
                    'RxMonoSec', NaN, ...
                    'AgeSec', Inf, ...
                    'QReal', zeros(N, 1), ...
                    'DqReal', zeros(N, 1), ...
                    'QDes', nan(N, 1), ...
                    'HasCommand', obj.HasActiveCmd, ...
                    'CmdTargetRad', obj.CmdTargetRad, ...
                    'TcpReal', zeros(3, 1), ...
                    'TcpDes', nan(3, 1));
                return;
            end
            idx = obj.HeadIdx;
            tRx = obj.RxMonoSec(idx);
            snap = struct( ...
                'HasData', true, ...
                'WriteCount', obj.WriteCount, ...
                'RxMonoSec', tRx, ...
                'AgeSec', max(0.0, obj.nowMonoSec() - tRx), ...
                'QReal', obj.QReal(1:N, idx), ...
                'DqReal', obj.DqReal(1:N, idx), ...
                'QDes', obj.QDes(1:N, idx), ...
                'HasCommand', obj.HasActiveCmd, ...
                'CmdTargetRad', obj.CmdTargetRad, ...
                'TcpReal', obj.TcpReal(:, idx), ...
                'TcpDes', obj.TcpDes(:, idx));
        end

        function hist = recentHistory(obj, windowSec, maxPoints)
        %RECENTHISTORY Extrait une fenêtre temporelle glissante décimée (courbes 10 s, traces TCP).
            if nargin < 2 || isempty(windowSec), windowSec = 10.0; end
            if nargin < 3 || isempty(maxPoints), maxPoints = 250; end
            N = obj.NumJoints;

            if obj.Count == 0
                hist = struct('TimeRelSec', zeros(1, 0), 'QReal', zeros(N, 0), ...
                    'QDes', zeros(N, 0), 'ErrorRad', zeros(N, 0), ...
                    'TcpReal', zeros(3, 0), 'CmdTcpPath', obj.CmdTcpPath);
                return;
            end

            indices = obj.orderedIndices();
            tAll = obj.RxMonoSec(indices);
            tEnd = tAll(end);
            keepMask = tAll >= (tEnd - windowSec);
            selIdx = indices(keepMask);

            if numel(selIdx) > maxPoints
                strideIdx = round(linspace(1, numel(selIdx), maxPoints));
                selIdx = selIdx(strideIdx);
            end

            tSel = obj.RxMonoSec(selIdx) - tEnd; % [-windowSec .. 0]
            qR = obj.QReal(1:N, selIdx);
            qD = obj.QDes(1:N, selIdx);
            err = qD - qR;

            hist = struct( ...
                'TimeRelSec', tSel, ...
                'QReal', qR, ...
                'QDes', qD, ...
                'ErrorRad', err, ...
                'TcpReal', obj.TcpReal(:, selIdx), ...
                'CmdTcpPath', obj.CmdTcpPath);
        end

        function stats = computeStreamStats(obj, windowSec, nominalRateHz)
        %COMPUTESTREAMSTATS Calcule fréquence, gigue, p95, pertes et périodes pour l'histogramme.
            if nargin < 2 || isempty(windowSec), windowSec = 5.0; end
            if nargin < 3 || isempty(nominalRateHz), nominalRateHz = 50.0; end

            if obj.Count < 2
                stats = struct('SampleCount', obj.Count, 'RateHz', 0.0, 'MeanPeriodMs', NaN, ...
                    'JitterStdMs', NaN, 'P95PeriodMs', NaN, 'DropPct', 0.0, ...
                    'AgeSec', Inf, 'PeriodsMs', zeros(1, 0));
                if obj.Count == 1
                    stats.AgeSec = max(0.0, obj.nowMonoSec() - obj.RxMonoSec(obj.HeadIdx));
                end
                return;
            end

            indices = obj.orderedIndices();
            tAll = obj.RxMonoSec(indices);
            tLatest = tAll(end);
            tWin = tAll(tAll >= (tLatest - windowSec));

            if numel(tWin) < 2
                tWin = tAll(max(1, end - 20):end);
            end
            % Si une coupure franche (> 0,5 s) a eu lieu suivie d'une reprise (>= 5 échantillons frais),
            % calculer la cadence et la gigue sur la séquence continue depuis la reconnexion
            rawGaps = diff(tWin);
            lastOutageIdx = find(rawGaps > 0.5, 1, 'last');
            if ~isempty(lastOutageIdx) && (numel(tWin) - lastOutageIdx) >= 5
                tWin = tWin((lastOutageIdx + 1):end);
            end
            dtMs = diff(tWin) * 1000.0;
            dtMs = dtMs(dtMs > 0 & isfinite(dtMs));

            if isempty(dtMs)
                stats = struct('SampleCount', obj.Count, 'RateHz', 0.0, 'MeanPeriodMs', NaN, ...
                    'JitterStdMs', NaN, 'P95PeriodMs', NaN, 'DropPct', 0.0, ...
                    'AgeSec', max(0.0, obj.nowMonoSec() - tLatest), 'PeriodsMs', zeros(1, 0));
                return;
            end

            meanMs = mean(dtMs);
            spanSec = max(tWin(end) - tWin(1), 1e-3);
            rateHz = (numel(tWin) - 1) / spanSec;
            jitterMs = std(dtMs);
            sortedDt = sort(dtMs);
            p95Idx = max(1, min(numel(sortedDt), ceil(0.95 * numel(sortedDt))));
            p95Ms = sortedDt(p95Idx);

            expectedSamples = nominalRateHz * spanSec;
            dropPct = max(0.0, (1.0 - ((numel(tWin) - 1) / max(expectedSamples, 1))) * 100.0);

            stats = struct( ...
                'SampleCount', obj.Count, ...
                'RateHz', rateHz, ...
                'MeanPeriodMs', meanMs, ...
                'JitterStdMs', jitterMs, ...
                'P95PeriodMs', p95Ms, ...
                'DropPct', dropPct, ...
                'AgeSec', max(0.0, obj.nowMonoSec() - tLatest), ...
                'PeriodsMs', dtMs);
        end

        function diag = computeTrackingDiagnostics(obj, windowSec, settleTolRad)
        %COMPUTETRACKINGDIAGNOSTICS Calcule RMS, erreur max et temps d'établissement par axe.
            if nargin < 2 || isempty(windowSec), windowSec = 12.0; end
            if nargin < 3 || isempty(settleTolRad), settleTolRad = deg2rad(1.0); end % 1 deg

            N = obj.NumJoints;
            rmsDeg = nan(N, 1);
            maxDeg = nan(N, 1);
            curDeg = nan(N, 1);
            settleSec = nan(N, 1);

            if obj.Count == 0 || ~obj.HasActiveCmd
                diag = struct('HasCommand', false, 'RmsErrorDeg', rmsDeg, ...
                    'MaxErrorDeg', maxDeg, 'CurrentErrorDeg', curDeg, ...
                    'SettlingTimeSec', settleSec, 'TcpRmsErrorMm', NaN, 'TcpMaxErrorMm', NaN);
                return;
            end

            indices = obj.orderedIndices();
            tAll = obj.RxMonoSec(indices);
            tEnd = tAll(end);
            mask = tAll >= max(obj.CmdStartMonoSec, tEnd - windowSec);
            selIdx = indices(mask);

            if isempty(selIdx)
                diag = struct('HasCommand', true, 'RmsErrorDeg', rmsDeg, ...
                    'MaxErrorDeg', maxDeg, 'CurrentErrorDeg', curDeg, ...
                    'SettlingTimeSec', settleSec, 'TcpRmsErrorMm', NaN, 'TcpMaxErrorMm', NaN);
                return;
            end

            qR = obj.QReal(1:N, selIdx);
            qD = obj.QDes(1:N, selIdx);
            validCols = all(isfinite(qD), 1);
            if any(validCols)
                errRad = qD(:, validCols) - qR(:, validCols);
                errDeg = rad2deg(errRad);
                rmsDeg = sqrt(mean(errDeg .^ 2, 2));
                maxDeg = max(abs(errDeg), [], 2);
                curDeg = errDeg(:, end);

                tcpErrMm = vecnorm(obj.TcpDes(:, selIdx(validCols)) - obj.TcpReal(:, selIdx(validCols)), 2, 1) * 1000.0;
                tcpRmsMm = sqrt(mean(tcpErrMm .^ 2));
                tcpMaxMm = max(tcpErrMm);
            else
                tcpRmsMm = NaN;
                tcpMaxMm = NaN;
            end

            % Temps d'établissement après la fin théorique du mouvement (CmdStart + CmdDuration)
            tNominalEnd = obj.CmdStartMonoSec + obj.CmdDurationSec;
            postMask = tAll >= tNominalEnd;
            if any(postMask) && ~isempty(obj.CmdTargetRad)
                postIdx = indices(postMask);
                tPost = tAll(postMask) - tNominalEnd;
                qPost = obj.QReal(1:N, postIdx);
                for j = 1:N
                    dev = abs(qPost(j, :) - obj.CmdTargetRad(j));
                    outIdx = find(dev > settleTolRad, 1, 'last');
                    if isempty(outIdx)
                        settleSec(j) = 0.0;
                    elseif outIdx < numel(tPost)
                        settleSec(j) = max(0.0, tPost(outIdx + 1));
                    else
                        settleSec(j) = NaN; % Pas encore établi
                    end
                end
            end

            diag = struct( ...
                'HasCommand', true, ...
                'RmsErrorDeg', rmsDeg, ...
                'MaxErrorDeg', maxDeg, ...
                'CurrentErrorDeg', curDeg, ...
                'SettlingTimeSec', settleSec, ...
                'TcpRmsErrorMm', tcpRmsMm, ...
                'TcpMaxErrorMm', tcpMaxMm);
        end

        function data = exportRecordingStruct(obj)
        %EXPORTRECORDINGSTRUCT Extrait tous les échantillons ordonnés chronologiquement pour Recorder.
            N = obj.NumJoints;
            if obj.Count == 0
                data = struct('TimeSec', zeros(0, 1), 'MsgStampSec', zeros(0, 1), ...
                    'QReal', zeros(N, 0), 'DqReal', zeros(N, 0), 'QDes', zeros(N, 0), ...
                    'TcpReal', zeros(3, 0), 'TcpDes', zeros(3, 0), 'SampleCount', 0);
                return;
            end
            idx = obj.orderedIndices();
            tRaw = obj.RxMonoSec(idx);
            tZero = tRaw - tRaw(1);
            data = struct( ...
                'TimeSec', tZero(:), ...
                'MsgStampSec', obj.MsgStampSec(idx)', ...
                'QReal', obj.QReal(1:N, idx), ...
                'DqReal', obj.DqReal(1:N, idx), ...
                'QDes', obj.QDes(1:N, idx), ...
                'TcpReal', obj.TcpReal(:, idx), ...
                'TcpDes', obj.TcpDes(:, idx), ...
                'SampleCount', numel(idx));
        end
    end

    methods (Access = private)
        function [qDesNow, tcpDesNow] = evaluateCommandAt(obj, monoSec)
            N = obj.NumJoints;
            if ~obj.HasActiveCmd || isempty(obj.CmdWaypointsRad)
                qDesNow = nan(N, 1);
                tcpDesNow = nan(3, 1);
                return;
            end
            rel = monoSec - obj.CmdStartMonoSec;
            if rel <= obj.CmdRelTimesSec(1)
                qDesNow = obj.CmdWaypointsRad(:, 1);
                tcpDesNow = obj.CmdTcpPath(:, 1);
            elseif rel >= obj.CmdRelTimesSec(end)
                qDesNow = obj.CmdWaypointsRad(:, end);
                tcpDesNow = obj.CmdTcpPath(:, end);
            else
                if numel(obj.CmdRelTimesSec) == 2
                    % Même loi cosinus douce que mock_ned_local / trajectoire 1 point
                    alpha = (rel - obj.CmdRelTimesSec(1)) / max(obj.CmdDurationSec, 1e-3);
                    smooth = 0.5 * (1.0 - cos(pi * min(1.0, max(0.0, alpha))));
                    qDesNow = obj.CmdWaypointsRad(:, 1) + smooth * (obj.CmdWaypointsRad(:, 2) - obj.CmdWaypointsRad(:, 1));
                else
                    qDesNow = interp1(obj.CmdRelTimesSec, obj.CmdWaypointsRad', rel, 'linear')';
                end
                if ~isempty(obj.ModelSpec)
                    [~, tcpDesNow] = obj.ModelSpec.forwardKinematics(qDesNow);
                else
                    tcpDesNow = nan(3, 1);
                end
            end
        end

        function writeRawSample(obj, rxMonoSec, stampSec, qCol, dqCol, qDesCol, tcpPos, tcpDesPos)
            C = obj.Capacity;
            N = obj.NumJoints;
            nextHead = mod(obj.HeadIdx, C) + 1;
            obj.HeadIdx = nextHead;
            if obj.Count < C
                obj.Count = obj.Count + 1;
            end
            obj.RxMonoSec(nextHead) = rxMonoSec;
            obj.MsgStampSec(nextHead) = stampSec;
            obj.QReal(1:N, nextHead) = qCol(1:N);
            obj.DqReal(1:N, nextHead) = dqCol(1:N);
            obj.QDes(1:N, nextHead) = qDesCol(1:N);
            obj.TcpReal(:, nextHead) = tcpPos;
            obj.TcpDes(:, nextHead) = tcpDesPos;
            obj.WriteCount = obj.WriteCount + uint64(1);
        end

        function idx = orderedIndices(obj)
            if obj.Count == 0
                idx = zeros(1, 0);
            elseif obj.Count < obj.Capacity
                idx = 1:obj.Count;
            else
                idx = [(obj.HeadIdx + 1):obj.Capacity, 1:obj.HeadIdx];
            end
        end
    end
end
