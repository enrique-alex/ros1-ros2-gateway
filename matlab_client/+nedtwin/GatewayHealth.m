classdef GatewayHealth < handle
%GATEWAYHEALTH Modèle de santé temps réel de la chaîne Ned (ROS 1) -> Bridge RPi -> DDS -> MATLAB.
%
%   Agrège sans blocage :
%     1. État du robot ROS 1 (/gateway/ned/status_json + fraîcheur /joint_states)
%     2. État de la passerelle RPi 4 (/gateway/watchdog_state + /gateway/heartbeat)
%     3. Qualité du lien DDS (fréquence, gigue, pertes issues de StateBuffer + RTT monotone)
%     4. Performances UI MATLAB (FPS, temps de rendu ms, latence réception->pixel, blocage max)

    properties (SetAccess = private)
        Mode char = 'mock'          % 'live' | 'mock' | 'replay'
        WatchdogState char = 'INIT'
        WatchdogReason char = 'Initialisation'
        WatchdogJointAgeSec double = NaN
        WatchdogMatlabAgeSec double = NaN
        LastWatchdogRxMonoSec double = NaN

        LastGwHbMonoSec double = NaN
        GwHbRateHz double = 0.0
        GwHbJitterMs double = NaN

        HasRttEcho logical = false
        LastRttMs double = NaN
        P95RttMs double = NaN

        NedStatusCode double = 0
        NedStatusLabel char = 'UNKNOWN'
        NedMessage char = 'En attente de statut'
        NedIsHealthy logical = false
        NedSourceFresh logical = false
        LastNedStatusMonoSec double = NaN

        % Métriques UI temps réel
        RenderFps double = 0.0
        MeanRenderMs double = 0.0
        P95RenderMs double = 0.0
        MeanDisplayLatencyMs double = NaN
        P95DisplayLatencyMs double = NaN
        MaxUiBlockMs double = 0.0
    end

    properties (Access = private)
        ClockRef uint64
        HbTimesRing double = nan(1, 64)
        HbHead double = 0
        HbCount double = 0

        RttRingMs double = nan(1, 64)
        RttHead double = 0
        RttCount double = 0

        RenderMsRing double = nan(1, 120)
        DisplayLatRing double = nan(1, 120)
        FrameMonoRing double = nan(1, 120)
        PerfHead double = 0
        PerfCount double = 0
        LastTimerTickMono double = NaN
    end

    methods
        function obj = GatewayHealth(modeStr)
            obj.ClockRef = tic;
            if nargin >= 1 && ~isempty(modeStr)
                obj.setMode(modeStr);
            end
        end

        function reset(obj, modeStr)
            obj.ClockRef = tic;
            if nargin >= 2 && ~isempty(modeStr)
                obj.Mode = lower(char(modeStr));
            end
            obj.WatchdogState = 'INIT';
            obj.WatchdogReason = 'En attente de données';
            obj.WatchdogJointAgeSec = NaN;
            obj.WatchdogMatlabAgeSec = NaN;
            obj.LastWatchdogRxMonoSec = NaN;
            obj.LastGwHbMonoSec = NaN;
            obj.GwHbRateHz = 0.0;
            obj.GwHbJitterMs = NaN;
            obj.HasRttEcho = false;
            obj.LastRttMs = NaN;
            obj.P95RttMs = NaN;
            obj.NedStatusCode = 0;
            obj.NedStatusLabel = 'UNKNOWN';
            obj.NedMessage = 'En attente';
            obj.NedIsHealthy = false;
            obj.NedSourceFresh = false;
            obj.LastNedStatusMonoSec = NaN;
            obj.HbTimesRing(:) = NaN; obj.HbHead = 0; obj.HbCount = 0;
            obj.RttRingMs(:) = NaN; obj.RttHead = 0; obj.RttCount = 0;
            obj.RenderMsRing(:) = NaN; obj.DisplayLatRing(:) = NaN; obj.FrameMonoRing(:) = NaN;
            obj.PerfHead = 0; obj.PerfCount = 0; obj.LastTimerTickMono = NaN;
            obj.RenderFps = 0.0; obj.MeanRenderMs = 0.0; obj.P95RenderMs = 0.0;
            obj.MeanDisplayLatencyMs = NaN; obj.P95DisplayLatencyMs = NaN; obj.MaxUiBlockMs = 0.0;
        end

        function setMode(obj, modeStr)
            obj.Mode = lower(char(modeStr));
        end

        function onWatchdogMsg(obj, msg)
            if isempty(msg) || ~isfield(msg, 'data') || isempty(msg.data)
                return;
            end
            obj.LastWatchdogRxMonoSec = toc(obj.ClockRef);
            try
                s = jsondecode(char(msg.data));
                if isfield(s, 'state'), obj.WatchdogState = char(string(s.state)); end
                if isfield(s, 'reason'), obj.WatchdogReason = char(string(s.reason)); end
                if isfield(s, 'joint_age_sec') && ~isempty(s.joint_age_sec) && isnumeric(s.joint_age_sec)
                    obj.WatchdogJointAgeSec = double(s.joint_age_sec);
                end
                if isfield(s, 'matlab_age_sec') && ~isempty(s.matlab_age_sec) && isnumeric(s.matlab_age_sec)
                    obj.WatchdogMatlabAgeSec = double(s.matlab_age_sec);
                end
            catch
                obj.WatchdogState = 'PARSE_ERROR';
                obj.WatchdogReason = 'JSON /gateway/watchdog_state invalide';
            end
        end

        function onGatewayHeartbeatMsg(obj, msg)
            tNow = toc(obj.ClockRef);
            obj.LastGwHbMonoSec = tNow;
            if ~isempty(msg) && isfield(msg, 'frame_id') && ~isempty(msg.frame_id)
                fId = char(string(msg.frame_id));
                if ismember(fId, {'INIT', 'OK', 'DEGRADED', 'FAILSAFE'}) && isnan(obj.LastWatchdogRxMonoSec)
                    obj.WatchdogState = fId;
                end
            end
            obj.HbHead = mod(obj.HbHead, numel(obj.HbTimesRing)) + 1;
            obj.HbTimesRing(obj.HbHead) = tNow;
            obj.HbCount = min(obj.HbCount + 1, numel(obj.HbTimesRing));

            if obj.HbCount >= 2
                validT = sort(obj.HbTimesRing(1:obj.HbCount));
                validT = validT(isfinite(validT));
                if numel(validT) >= 2
                    dt = diff(validT);
                    dt = dt(dt > 0);
                    if ~isempty(dt)
                        obj.GwHbRateHz = 1.0 / mean(dt);
                        obj.GwHbJitterMs = std(dt) * 1000.0;
                    end
                end
            end
        end

        function onHeartbeatEchoMsg(obj, msg, currentHbMonoSec)
        %ONHEARTBEATECHOMSG Calcule le RTT exact par soustraction sur l'horloge monotone MATLAB.
            if isempty(msg) || ~isfield(msg, 'stamp')
                return;
            end
            sentSec = double(msg.stamp.sec) + 1e-9 * double(msg.stamp.nanosec);
            rttMs = (double(currentHbMonoSec) - sentSec) * 1000.0;
            if ~isfinite(rttMs) || rttMs < 0 || rttMs > 10000
                return;
            end
            obj.HasRttEcho = true;
            obj.LastRttMs = rttMs;
            obj.RttHead = mod(obj.RttHead, numel(obj.RttRingMs)) + 1;
            obj.RttRingMs(obj.RttHead) = rttMs;
            obj.RttCount = min(obj.RttCount + 1, numel(obj.RttRingMs));
            vals = sort(obj.RttRingMs(1:obj.RttCount));
            vals = vals(isfinite(vals));
            if ~isempty(vals)
                idx95 = max(1, ceil(0.95 * numel(vals)));
                obj.P95RttMs = vals(idx95);
            end
        end

        function onNedStatusMsg(obj, msg)
            if isempty(msg) || ~isfield(msg, 'data') || isempty(msg.data)
                return;
            end
            obj.LastNedStatusMonoSec = toc(obj.ClockRef);
            try
                s = jsondecode(char(msg.data));
                if isfield(s, 'robot_status'), obj.NedStatusCode = double(s.robot_status); end
                if isfield(s, 'robot_status_label'), obj.NedStatusLabel = char(string(s.robot_status_label)); end
                if isfield(s, 'robot_message'), obj.NedMessage = char(string(s.robot_message)); end
                if isfield(s, 'is_healthy'), obj.NedIsHealthy = logical(s.is_healthy); end
                if isfield(s, 'source_fresh'), obj.NedSourceFresh = logical(s.source_fresh); end
            catch
                obj.NedStatusLabel = 'PARSE_ERROR';
            end
        end

        function recordFramePerformance(obj, renderDurationMs, displayLatencyMs, nominalPeriodMs)
        %RECORDFRAMEPERFORMANCE Enregistre la durée de rendu et le délai inter-ticks UI.
            if nargin < 4 || isempty(nominalPeriodMs)
                nominalPeriodMs = 33.33;
            end
            tNow = toc(obj.ClockRef);
            if ~isnan(obj.LastTimerTickMono)
                tickGapMs = (tNow - obj.LastTimerTickMono) * 1000.0;
                % Au-delà d'une période nominale, tout excès mesure un blocage effectif de la file UI
                blockExcessMs = max(0.0, tickGapMs - nominalPeriodMs);
                if blockExcessMs > obj.MaxUiBlockMs
                    obj.MaxUiBlockMs = blockExcessMs;
                end
            end
            obj.LastTimerTickMono = tNow;

            K = numel(obj.RenderMsRing);
            obj.PerfHead = mod(obj.PerfHead, K) + 1;
            obj.PerfCount = min(obj.PerfCount + 1, K);
            obj.RenderMsRing(obj.PerfHead) = double(renderDurationMs);
            obj.DisplayLatRing(obj.PerfHead) = double(displayLatencyMs);
            obj.FrameMonoRing(obj.PerfHead) = tNow;

            rVals = obj.RenderMsRing(1:obj.PerfCount);
            rVals = sort(rVals(isfinite(rVals)));
            if ~isempty(rVals)
                obj.MeanRenderMs = mean(rVals);
                obj.P95RenderMs = rVals(max(1, ceil(0.95 * numel(rVals))));
            end

            dVals = obj.DisplayLatRing(1:obj.PerfCount);
            dVals = sort(dVals(isfinite(dVals) & dVals >= 0));
            if ~isempty(dVals)
                obj.MeanDisplayLatencyMs = mean(dVals);
                obj.P95DisplayLatencyMs = dVals(max(1, ceil(0.95 * numel(dVals))));
            end

            tVals = sort(obj.FrameMonoRing(1:obj.PerfCount));
            tVals = tVals(isfinite(tVals));
            if numel(tVals) >= 3
                span = tVals(end) - tVals(1);
                if span > 0.05
                    obj.RenderFps = (numel(tVals) - 1) / span;
                end
            end
        end

        function resetPerfMaxBlock(obj)
            obj.MaxUiBlockMs = 0.0;
            obj.LastTimerTickMono = NaN;
        end

        function resetPerfCounters(obj)
            obj.RenderMsRing(:) = NaN;
            obj.DisplayLatRing(:) = NaN;
            obj.FrameMonoRing(:) = NaN;
            obj.PerfHead = 0;
            obj.PerfCount = 0;
            obj.RenderFps = 0.0;
            obj.MeanRenderMs = 0.0;
            obj.P95RenderMs = 0.0;
            obj.MeanDisplayLatencyMs = NaN;
            obj.P95DisplayLatencyMs = NaN;
            obj.MaxUiBlockMs = 0.0;
            obj.LastTimerTickMono = NaN;
            obj.RttRingMs(:) = NaN;
            obj.RttHead = 0;
            obj.RttCount = 0;
            if obj.HasRttEcho && isfinite(obj.LastRttMs) && obj.LastRttMs < 500.0
                obj.RttRingMs(1) = obj.LastRttMs;
                obj.RttHead = 1;
                obj.RttCount = 1;
                obj.P95RttMs = obj.LastRttMs;
            else
                obj.P95RttMs = NaN;
            end
        end

        function report = evaluate(obj, streamStats)
        %EVALUATE Synthétise l'état des 4 étages et le niveau global ('OK' | 'WARN' | 'ERROR').
            tNow = toc(obj.ClockRef);
            hbAgeSec = Inf;
            if ~isnan(obj.LastGwHbMonoSec)
                hbAgeSec = max(0.0, tNow - obj.LastGwHbMonoSec);
            end
            jointAgeSec = streamStats.AgeSec;

            if strcmp(obj.Mode, 'replay')
                report = buildReplayReport(obj, streamStats);
                return;
            end

            % 1. Étage Robot ROS 1
            if jointAgeSec > 1.5
                st1Level = 'ERROR';
                st1Title = 'Robot ROS 1 : PERTE FLUX';
                if isfinite(jointAgeSec)
                    st1Detail = sprintf('Dernier /joint_states il y a %.1f s (> 1,5 s)', jointAgeSec);
                else
                    st1Detail = 'Aucun /joint_states reçu';
                end
            elseif ~isnan(obj.LastNedStatusMonoSec) && ~obj.NedIsHealthy && obj.NedStatusCode < 0
                st1Level = 'ERROR';
                st1Title = sprintf('Robot : %s', obj.NedStatusLabel);
                st1Detail = obj.NedMessage;
            elseif ~isnan(obj.LastNedStatusMonoSec)
                st1Level = 'OK';
                st1Title = sprintf('Robot : %s', obj.NedStatusLabel);
                st1Detail = sprintf('Âge état %.0f ms', jointAgeSec * 1000.0);
            else
                st1Level = 'OK';
                st1Title = 'Robot ROS 1 : ACTIF';
                st1Detail = sprintf('Âge %.0f ms (Couche 1 générique)', jointAgeSec * 1000.0);
            end

            % 2. Étage Passerelle RPi 4 / Watchdog
            if strcmp(obj.WatchdogState, 'FAILSAFE') || (hbAgeSec > 2.0 && ~isnan(obj.LastGwHbMonoSec))
                st2Level = 'ERROR';
                st2Title = 'Bridge RPi : FAILSAFE';
                st2Detail = obj.WatchdogReason;
            elseif strcmp(obj.WatchdogState, 'DEGRADED')
                st2Level = 'WARN';
                st2Title = 'Bridge RPi : DÉGRADÉ';
                st2Detail = obj.WatchdogReason;
            elseif isfinite(hbAgeSec) && hbAgeSec <= 2.0
                st2Level = 'OK';
                st2Title = sprintf('Bridge : WD %s', obj.WatchdogState);
                st2Detail = sprintf('Hb %.1f Hz (âge %.0f ms)', obj.GwHbRateHz, hbAgeSec * 1000.0);
            elseif jointAgeSec <= 1.5
                st2Level = 'WARN';
                st2Title = 'Bridge : Sans Watchdog';
                st2Detail = 'Flux /joint_states direct (Watchdog absent)';
            else
                st2Level = 'ERROR';
                st2Title = 'Bridge : HORS LIGNE';
                st2Detail = 'En attente de découverte Fast DDS Unicast';
            end

            % 3. Étage Lien DDS
            % En mode LIVE (éditeur C++ externe sur RPi 4), seuils CdCT stricts (REQ-PERF-01/02) ;
            % en mode MOCK (simulateur + client + uifigure 30 FPS partageant l'unique thread MATLAB),
            % les valeurs mesurées sont affichées telles quelles sans fausse alerte d'ordonnancement.
            if streamStats.SampleCount < 2 || jointAgeSec > 1.5
                st3Level = 'ERROR';
                st3Title = 'DDS : 0,0 Hz';
                st3Detail = 'Télémétrie inactive';
            elseif strcmp(obj.Mode, 'live') && (streamStats.RateHz < 40.0 || streamStats.JitterStdMs > 8.0 || streamStats.DropPct > 5.0)
                st3Level = 'WARN';
                st3Title = sprintf('DDS : %.1f Hz', streamStats.RateHz);
                st3Detail = sprintf('Gigue %.1f ms | Pertes %.1f %%', streamStats.JitterStdMs, streamStats.DropPct);
            elseif strcmp(obj.Mode, 'mock') && streamStats.RateHz < 10.0
                st3Level = 'WARN';
                st3Title = sprintf('DDS : %.1f Hz', streamStats.RateHz);
                st3Detail = sprintf('Gigue %.1f ms | Pertes %.1f %%', streamStats.JitterStdMs, streamStats.DropPct);
            else
                st3Level = 'OK';
                st3Title = sprintf('DDS : %.1f Hz', streamStats.RateHz);
                st3Detail = sprintf('Gigue %.1f ms | Pertes %.1f %%', streamStats.JitterStdMs, streamStats.DropPct);
            end

            % 4. Étage Client MATLAB UI
            if obj.MeanRenderMs > 33.0
                st4Level = 'WARN';
            else
                st4Level = 'OK';
            end
            st4Title = sprintf('MATLAB : %.0f FPS', max(obj.RenderFps, 0));
            if isfinite(obj.MeanDisplayLatencyMs)
                st4Detail = sprintf('Rendu %.1f ms | Affichage %.0f ms', obj.MeanRenderMs, obj.MeanDisplayLatencyMs);
            else
                st4Detail = sprintf('Rendu %.1f ms/image', obj.MeanRenderMs);
            end

            % Niveau global & bannière dégradée
            levels = {st1Level, st2Level, st3Level};
            if any(strcmp(levels, 'ERROR'))
                globalLevel = 'ERROR';
                isDegraded = true;
                bannerTxt = sprintf('MODE DÉGRADÉ / SÉCURITÉ : %s (%s)', st1Title, st2Detail);
            elseif any(strcmp(levels, 'WARN'))
                globalLevel = 'WARN';
                isDegraded = true;
                bannerTxt = sprintf('SURVEILLANCE DÉGRADÉE : %s | %s', st2Title, st3Detail);
            else
                globalLevel = 'OK';
                isDegraded = false;
                if strcmp(obj.Mode, 'mock')
                    bannerTxt = 'SIMULATION LOCALE (MOCK) : chaîne DDS et services simulés nominaux';
                else
                    bannerTxt = 'PASSERELLE LIVE NOMINALE : liens ROS 1, RPi 4 et Fast DDS actifs';
                end
            end

            if obj.HasRttEcho && isfinite(obj.LastRttMs)
                rttText = sprintf('%.2f ms (p95 %.2f ms)', obj.LastRttMs, obj.P95RttMs);
            else
                rttText = 'N/A (écho RPi absent)';
            end

            report = struct( ...
                'Mode', obj.Mode, ...
                'GlobalLevel', globalLevel, ...
                'IsDegraded', isDegraded, ...
                'BannerText', bannerTxt, ...
                'RttText', rttText, ...
                'LastRttMs', obj.LastRttMs, ...
                'Stage1', struct('Level', st1Level, 'Title', st1Title, 'Detail', st1Detail), ...
                'Stage2', struct('Level', st2Level, 'Title', st2Title, 'Detail', st2Detail), ...
                'Stage3', struct('Level', st3Level, 'Title', st3Title, 'Detail', st3Detail), ...
                'Stage4', struct('Level', st4Level, 'Title', st4Title, 'Detail', st4Detail));
        end
    end
end

function report = buildReplayReport(obj, streamStats)
    st4Title = sprintf('MATLAB : %.0f FPS', max(obj.RenderFps, 0));
    st4Detail = sprintf('Rendu %.1f ms/image', obj.MeanRenderMs);
    report = struct( ...
        'Mode', 'replay', ...
        'GlobalLevel', 'REPLAY', ...
        'IsDegraded', false, ...
        'BannerText', 'MODE REPLAY HORS LIGNE : relecture déterministe d''une session enregistrée', ...
        'RttText', 'Hors ligne (Replay)', ...
        'LastRttMs', NaN, ...
        'Stage1', struct('Level', 'IDLE', 'Title', 'Robot : REPLAY', 'Detail', 'Source fichier local'), ...
        'Stage2', struct('Level', 'IDLE', 'Title', 'Pont : HORS LIGNE', 'Detail', 'Aucun noeud DDS actif'), ...
        'Stage3', struct('Level', 'IDLE', 'Title', sprintf('Échantillons : %d', streamStats.SampleCount), 'Detail', 'Lecture mémoire PC'), ...
        'Stage4', struct('Level', 'OK', 'Title', st4Title, 'Detail', st4Detail));
end
