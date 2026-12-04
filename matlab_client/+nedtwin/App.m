classdef App < handle
%APP Application principale du jumeau numérique industriel « NedTwin » (basée sur uifigure).
%
%   Implémente le socle P0 :
%     - 100 % App Building programmatique (aucun binaire .mlapp).
%     - 3 modes commutables à chaud sans redémarrer : LIVE, MOCK, REPLAY.
%     - Modèle paramétrable Ned 1 ('ned') / Ned 2 ('ned2').
%     - Boucle de rendu temps réel non bloquante par callbacks -> StateBuffer + timer 30 FPS
%       (BusyMode = 'drop', aucun receive() bloquant dans le thread UI).
%     - 6 jauges articulaires rapportées aux butées URDF (vert -> orange -> rouge) + courbes 10 s.
%     - Arrêt d'urgence logiciel toujours visible (/gateway/ned/stop) et bannière de mode dégradé.

    properties (SetAccess = private)
        Figure                      % uifigure principale
        Mode char = 'mock'          % 'live' | 'mock' | 'replay'
        ModelKey char = 'ned'       % 'ned' | 'ned2'
        RpiIP char = '192.168.10.2'
        LocalIP char = '192.168.10.10'
        DomainID double = 42

        ModelSpec                   % nedtwin.RobotModelSpec
        Buffer                      % nedtwin.StateBuffer
        Health                      % nedtwin.GatewayHealth
        Renderer                    % nedtwin.SceneRenderer
        Recorder                    % nedtwin.Recorder

        IsClosed logical = false
    end

    properties (Access = private)
        MainGrid
        HeaderBannerLabel
        ModeDropdown
        ModelDropdown
        PerfBadgeLabel
        EstopButton
        StatusFooterLabel

        % Zone 3D & contrôles caméra
        SceneAxes
        FramesCheck

        % Panneau articulaire P0 (6 jauges + courbes glissantes)
        RightTabs
        TabJoints
        GaugeAxes
        GaugeBarPatches             % 6x1 patch
        GaugeMarkers                % 6x1 line
        GaugeValueLabels            % 6x1 uilabel
        PlotAxes
        JointCurveLines             % 6x1 line

        % Contrôles Replay P0
        PlayPauseBtn
        ReplayTimeLabel

        % Ressources runtime (timers, nœuds ROS 2, mock)
        RenderTimer
        Conn struct = struct()
        HasConn logical = false
        MockSim struct = struct()
        HasMock logical = false
        LastRenderedSeq uint64 = uint64(0)
        TickCounter uint64 = uint64(0)
        IsReconfiguring logical = false
        LastReplayWallMono uint64
        BaselineMemMb double = 0.0
    end

    methods
        function obj = App(varargin)
            p = inputParser;
            addParameter(p, 'Mode', 'mock', @(x) ischar(x) || isstring(x));
            addParameter(p, 'Model', 'ned', @(x) ischar(x) || isstring(x));
            addParameter(p, 'RpiIP', '192.168.10.2', @(x) ischar(x) || isstring(x));
            addParameter(p, 'LocalIP', '192.168.10.10', @(x) ischar(x) || isstring(x));
            addParameter(p, 'DomainID', 42, @(x) isnumeric(x) && isscalar(x));
            addParameter(p, 'ReplayFile', '', @(x) ischar(x) || isstring(x));
            addParameter(p, 'Visible', true, @(x) islogical(x) || isnumeric(x));
            addParameter(p, 'TargetFps', 30.0, @(x) isnumeric(x) && isscalar(x) && x >= 5 && x <= 60);
            parse(p, varargin{:});

            initMode = lower(char(strtrim(string(p.Results.Mode))));
            initModel = lower(char(strtrim(string(p.Results.Model))));
            obj.RpiIP = char(string(p.Results.RpiIP));
            obj.LocalIP = char(string(p.Results.LocalIP));
            obj.DomainID = double(p.Results.DomainID);
            isVis = logical(p.Results.Visible);
            targetFps = double(p.Results.TargetFps);

            obj.BaselineMemMb = readMatlabMemoryMb();
            obj.ModelKey = initModel;
            obj.ModelSpec = nedtwin.RobotModelSpec.load(initModel);
            obj.Buffer = nedtwin.StateBuffer(obj.ModelSpec, 18000);
            obj.Health = nedtwin.GatewayHealth(initMode);
            obj.Recorder = nedtwin.Recorder();

            replayFile = char(string(p.Results.ReplayFile));
            if ~isempty(replayFile) && isfile(replayFile)
                obj.Recorder.loadSessionFile(replayFile);
            end

            obj.buildUi(isVis);
            obj.Renderer = nedtwin.SceneRenderer(obj.SceneAxes, obj.ModelSpec);
            obj.configureJointWidgets();
            drawnow;

            obj.switchMode(initMode);

            % Timer unique de rendu à cadence fixe (BusyMode = 'drop' -> zéro engorgement UI)
            staleT = timerfind('Name', 'NedTwinRenderTimer');
            if ~isempty(staleT)
                stop(staleT);
                delete(staleT);
            end
            periodSec = max(0.015, round(1.0 / targetFps, 3));
            obj.RenderTimer = timer( ...
                'Name', 'NedTwinRenderTimer', ...
                'ExecutionMode', 'fixedRate', ...
                'BusyMode', 'drop', ...
                'Period', periodSec, ...
                'TimerFcn', @(~, ~) obj.onRenderTimerTickSafe(periodSec * 1000.0), ...
                'ErrorFcn', @(~, evt) fprintf(2, '[NedTwin][RenderTimerError] %s\n', evt.Data.message));
            start(obj.RenderTimer);
        end

        function delete(obj)
            obj.close();
        end

        function close(obj)
        %CLOSE Libère proprement le timer, le mock, les abonnés ROS 2 et la fenêtre uifigure.
            if obj.IsClosed
                return;
            end
            obj.IsClosed = true;

            if ~isempty(obj.RenderTimer) && isvalid(obj.RenderTimer)
                try
                    stop(obj.RenderTimer);
                catch
                end
                delete(obj.RenderTimer);
            end
            obj.RenderTimer = [];

            obj.teardownActiveConnections();

            if ~isempty(obj.Figure) && isgraphics(obj.Figure)
                obj.Figure.CloseRequestFcn = '';
                delete(obj.Figure);
            end
            obj.Figure = [];
        end

        function switchMode(obj, newMode)
        %SWITCHMODE Bascule à chaud entre 'live', 'mock' et 'replay' sans redémarrer l'application.
            if obj.IsClosed
                return;
            end
            modeClean = lower(char(strtrim(string(newMode))));
            if ~ismember(modeClean, {'live', 'mock', 'replay'})
                error('nedtwin:App:InvalidMode', 'Mode invalide "%s" (attendu : live, mock, replay).', modeClean);
            end

            obj.IsReconfiguring = true;
            reconfGuard = onCleanup(@() obj.clearReconfiguring()); %#ok<NASGU>
            obj.teardownActiveConnections();
            obj.Mode = modeClean;
            obj.Buffer.reset();
            obj.Health.reset(modeClean);
            obj.LastRenderedSeq = uint64(0);
            obj.syncDropdownValue(obj.ModeDropdown, upper(modeClean));

            try
                switch modeClean
                    case 'mock'
                        setup_ros2_env('Mode', 'local', 'DomainID', obj.DomainID);
                        obj.MockSim = mock_ned_local('RateHz', 50, 'EnableGatewayMock', true);
                        obj.HasMock = true;
                        obj.openNonBlockingRosClient('/nedtwin_client_mock');
                        obj.setFooterStatus('Mode MOCK actif : simulateur ROS 2 local 50 Hz démarré.', [0.55 0.90 0.68]);

                    case 'live'
                        setup_ros2_env('Mode', 'rpi', 'DomainID', obj.DomainID, ...
                            'RpiIP', obj.RpiIP, 'LocalIP', obj.LocalIP);
                        obj.openNonBlockingRosClient('/nedtwin_client_live');
                        obj.setFooterStatus(sprintf( ...
                            'Mode LIVE actif : écoute Fast DDS Unicast vers RPi 4 (%s, Domain %d).', ...
                            obj.RpiIP, obj.DomainID), [0.68 0.84 0.98]);

                    case 'replay'
                        obj.Recorder.seek(0.0);
                        obj.Recorder.setPlaying(true);
                        obj.LastReplayWallMono = tic;
                        obj.setFooterStatus(sprintf('Mode REPLAY actif (%s, %.1f s) — aucun nœud DDS en mémoire.', ...
                            obj.Recorder.LoadedFilePath, obj.Recorder.DurationSec), [0.85 0.80 0.98]);
                end
            catch ex
                obj.setFooterStatus(sprintf('Erreur bascule mode %s : %s', upper(modeClean), ex.message), [0.98 0.45 0.45]);
            end

            obj.refreshBannerAndHealth();
        end

        function switchModel(obj, newModelKey)
        %SWITCHMODEL Change à chaud de robot ('ned' | 'ned2') en préservant la connexion active.
            if obj.IsClosed
                return;
            end
            obj.IsReconfiguring = true;
            reconfGuard = onCleanup(@() obj.clearReconfiguring()); %#ok<NASGU>
            mKey = lower(char(strtrim(string(newModelKey))));
            spec = nedtwin.RobotModelSpec.load(mKey);
            obj.ModelKey = spec.ModelKey;
            obj.ModelSpec = spec;
            obj.Buffer.setModelSpec(spec);
            obj.Renderer.setModel(spec);
            obj.configureJointWidgets();
            obj.LastRenderedSeq = uint64(0);
            obj.setFooterStatus(sprintf('Modèle chargé : %s (%s)', spec.DisplayName, spec.UrdfPath), [0.68 0.88 0.98]);
        end

        function [ok, msgTxt] = triggerEmergencyStop(obj)
        %TRIGGEREMERGENCYSTOP Déclenche immédiatement /gateway/ned/stop et fige toute consigne.
            obj.Buffer.clearCommand();
            if strcmp(obj.Mode, 'replay')
                obj.Recorder.setPlaying(false);
                ok = true;
                msgTxt = 'Lecture REPLAY mise en pause (arrêt d''urgence logiciel).';
                obj.setFooterStatus(['[STOP URGENCE] ' msgTxt], [1.0 0.55 0.45]);
                return;
            end

            ok = false;
            msgTxt = 'Aucune connexion active.';
            if obj.HasConn && isfield(obj.Conn, 'callStop')
                [ok, msgTxt] = obj.Conn.callStop(1.5);
            end
            if obj.HasMock && isfield(obj.MockSim, 'emergencyStop')
                obj.MockSim.emergencyStop();
                if ~ok
                    ok = true;
                    msgTxt = 'Simulateur local MOCK arrêté immédiatement.';
                end
            end

            if ok
                obj.setFooterStatus(sprintf('[STOP URGENCE EXÉCUTÉ] %s', msgTxt), [1.0 0.50 0.40]);
            else
                obj.setFooterStatus(sprintf('[ALERTE STOP URGENCE] %s — Vérifier l''arrêt physique du robot !', msgTxt), [1.0 0.32 0.32]);
            end
        end

        function exportScreenshot(obj, outPngPath)
        %EXPORTSCREENSHOT Enregistre une capture haute résolution de l'application uifigure.
            if obj.IsClosed || isempty(obj.Figure) || ~isgraphics(obj.Figure)
                error('nedtwin:App:ClosedFigure', 'La fenêtre NedTwin est fermée.');
            end
            outDir = fileparts(outPngPath);
            if ~isempty(outDir) && ~isfolder(outDir)
                mkdir(outDir);
            end
            drawnow;
            exportapp(obj.Figure, outPngPath);
        end

        function simHandle = getMockHandle(obj)
            if obj.HasMock
                simHandle = obj.MockSim;
            else
                simHandle = [];
            end
        end

        function connHandle = getConnection(obj)
            if obj.HasConn
                connHandle = obj.Conn;
            else
                connHandle = [];
            end
        end
    end

    methods (Access = private)
        function openNonBlockingRosClient(obj, nodeName)
            obj.Conn = connect_robot( ...
                'NodeName', nodeName, ...
                'WaitForFirstMessage', false, ...
                'EnableServices', true, ...
                'JointCallback', @(msg) obj.onJointStateCallback(msg), ...
                'WatchdogCallback', @(msg) obj.Health.onWatchdogMsg(msg), ...
                'GatewayHeartbeatCallback', @(msg) obj.Health.onGatewayHeartbeatMsg(msg), ...
                'HeartbeatEchoCallback', @(msg) obj.onHeartbeatEchoCallback(msg), ...
                'NedStatusCallback', @(msg) obj.Health.onNedStatusMsg(msg));
            obj.HasConn = true;
        end

        function teardownActiveConnections(obj)
            if obj.HasConn
                try
                    obj.Conn.close();
                catch
                end
                obj.Conn = struct();
                obj.HasConn = false;
            end
            if obj.HasMock
                try
                    obj.MockSim.stop();
                catch
                end
                obj.MockSim = struct();
                obj.HasMock = false;
            end
        end

        function onJointStateCallback(obj, msg)
            if obj.IsClosed
                return;
            end
            obj.Buffer.pushJointState(msg);
        end

        function onHeartbeatEchoCallback(obj, msg)
            if obj.IsClosed || ~obj.HasConn
                return;
            end
            obj.Health.onHeartbeatEchoMsg(msg, obj.Conn.getHeartbeatMonoSec());
        end

        function onRenderTimerTickSafe(obj, nominalPeriodMs)
            try
                obj.onRenderTimerTick(nominalPeriodMs);
            catch tickEx
                fprintf(2, '[NedTwin][TickRecoverable] %s\n', tickEx.message);
            end
        end

        function clearReconfiguring(obj)
            obj.IsReconfiguring = false;
        end

        function onRenderTimerTick(obj, nominalPeriodMs)
            if obj.IsClosed || obj.IsReconfiguring || isempty(obj.Figure) || ~isgraphics(obj.Figure)
                return;
            end
            tFrameStart = tic;
            obj.TickCounter = obj.TickCounter + uint64(1);

            % En mode REPLAY, faire avancer le lecteur hors-ligne à la cadence d'affichage
            if strcmp(obj.Mode, 'replay')
                dtWall = toc(obj.LastReplayWallMono);
                obj.LastReplayWallMono = tic;
                [qR, dqR, qD, tCur] = obj.Recorder.stepPlayback(dtWall, true);
                obj.Buffer.pushDirectSample(obj.Buffer.nowMonoSec(), qR, dqR, qD);
                if mod(obj.TickCounter, 3) == 0 && isgraphics(obj.ReplayTimeLabel)
                    obj.ReplayTimeLabel.Text = sprintf('REPLAY %05.2f s / %05.2f s (%s)', ...
                        tCur, obj.Recorder.DurationSec, ternaryPlay(obj.Recorder.IsPlaying));
                end
            end

            snap = obj.Buffer.latestSnapshot();
            displayLatMs = NaN;

            if snap.HasData && snap.WriteCount ~= obj.LastRenderedSeq
                obj.Renderer.updateRealPose(snap.QReal, false);
                obj.LastRenderedSeq = snap.WriteCount;
                drawnow limitrate;
                displayLatMs = (obj.Buffer.nowMonoSec() - snap.RxMonoSec) * 1000.0;
            end

            % Rafraîchissement 10 Hz des 6 jauges articulaires et des courbes glissantes
            if mod(obj.TickCounter, 3) == 0 && snap.HasData
                obj.updateGaugesAndCurves(snap.QReal);
            end

            % Rafraîchissement 4 Hz de l'état de santé passerelle et des métriques mémoire/FPS
            if mod(obj.TickCounter, 8) == 0
                obj.refreshBannerAndHealth();
            end

            renderMs = toc(tFrameStart) * 1000.0;
            obj.Health.recordFramePerformance(renderMs, displayLatMs, nominalPeriodMs);
        end

        function buildUi(obj, isVis)
            visStr = 'off';
            if isVis, visStr = 'on'; end

            obj.Figure = uifigure( ...
                'Name', 'NedTwin — Jumeau Numérique Industriel ROS 1 ↔ ROS 2 (Polytech Lille)', ...
                'Position', [60, 50, 1400, 820], ...
                'Color', [0.055, 0.070, 0.098], ...
                'Visible', visStr, ...
                'CloseRequestFcn', @(~, ~) obj.close());

            obj.MainGrid = uigridlayout(obj.Figure, [4, 2]);
            obj.MainGrid.RowHeight = {52, 34, '1x', 28};
            obj.MainGrid.ColumnWidth = {'1.25x', '1x'};
            obj.MainGrid.Padding = [10 8 10 8];
            obj.MainGrid.RowSpacing = 6;
            obj.MainGrid.ColumnSpacing = 10;
            obj.MainGrid.BackgroundColor = [0.055, 0.070, 0.098];

            % === Barre supérieure (Titre, Sélecteurs Mode/Modèle, Métriques, ARRÊT D'URGENCE) ===
            topBar = uigridlayout(obj.MainGrid, [1, 6]);
            topBar.Layout.Row = 1;
            topBar.Layout.Column = [1 2];
            topBar.ColumnWidth = {'1.4x', 150, 190, '1.1x', 110, 215};
            topBar.Padding = [8 4 8 4];
            topBar.ColumnSpacing = 8;
            topBar.BackgroundColor = [0.095, 0.122, 0.168];

            uilabel(topBar, ...
                'Text', 'NEDTWIN · Jumeau Numérique ROS 1 ↔ ROS 2', ...
                'FontSize', 15, 'FontWeight', 'bold', ...
                'FontColor', [0.93, 0.96, 1.00]);

            obj.ModeDropdown = uidropdown(topBar, ...
                'Items', {'Mode : MOCK (Local)', 'Mode : LIVE (RPi 4)', 'Mode : REPLAY'}, ...
                'ItemsData', {'MOCK', 'LIVE', 'REPLAY'}, ...
                'Value', 'MOCK', ...
                'BackgroundColor', [0.15, 0.20, 0.28], ...
                'FontColor', [0.95, 0.97, 1.00], ...
                'FontWeight', 'bold', ...
                'ValueChangedFcn', @(src, ~) obj.switchMode(lower(src.Value)));

            obj.ModelDropdown = uidropdown(topBar, ...
                'Items', {'Robot : Niryo Ned 1', 'Robot : Niryo Ned 2'}, ...
                'ItemsData', {'ned', 'ned2'}, ...
                'Value', obj.ModelKey, ...
                'BackgroundColor', [0.15, 0.20, 0.28], ...
                'FontColor', [0.95, 0.97, 1.00], ...
                'ValueChangedFcn', @(src, ~) obj.switchModel(src.Value));

            obj.PerfBadgeLabel = uilabel(topBar, ...
                'Text', 'FPS: -- | Rendu: -- ms | RAM: +0 Mo', ...
                'FontSize', 11, ...
                'HorizontalAlignment', 'center', ...
                'FontColor', [0.72, 0.82, 0.94]);

            obj.PlayPauseBtn = uibutton(topBar, 'push', ...
                'Text', '⏯ Replay', ...
                'BackgroundColor', [0.20, 0.26, 0.36], ...
                'FontColor', [0.92, 0.95, 1.00], ...
                'ButtonPushedFcn', @(~, ~) obj.onToggleReplayPlay());

            obj.EstopButton = uibutton(topBar, 'push', ...
                'Text', '⛔ ARRÊT D''URGENCE', ...
                'FontSize', 13, ...
                'FontWeight', 'bold', ...
                'BackgroundColor', [0.82, 0.14, 0.14], ...
                'FontColor', [1.00, 1.00, 1.00], ...
                'Tooltip', 'Appelle immédiatement /gateway/ned/stop et fige les consignes', ...
                'ButtonPushedFcn', @(~, ~) obj.triggerEmergencyStop());

            % === Bannière d'état système / mode dégradé (toujours visible) ===
            obj.HeaderBannerLabel = uilabel(obj.MainGrid, ...
                'Text', '  ● INITIALISATION DU JUMEAU NUMÉRIQUE...', ...
                'FontSize', 12, ...
                'FontWeight', 'bold', ...
                'FontColor', [0.96, 0.98, 1.00], ...
                'BackgroundColor', [0.14, 0.36, 0.24]);
            obj.HeaderBannerLabel.Layout.Row = 2;
            obj.HeaderBannerLabel.Layout.Column = [1 2];

            % === Colonne Gauche : Scène 3D + barre caméra ===
            leftPanel = uigridlayout(obj.MainGrid, [2, 1]);
            leftPanel.Layout.Row = 3;
            leftPanel.Layout.Column = 1;
            leftPanel.RowHeight = {'1x', 36};
            leftPanel.Padding = [4 4 4 4];
            leftPanel.RowSpacing = 4;
            leftPanel.BackgroundColor = [0.082, 0.105, 0.145];

            obj.SceneAxes = uiaxes(leftPanel);
            obj.SceneAxes.Layout.Row = 1;
            obj.SceneAxes.Layout.Column = 1;

            camBar = uigridlayout(leftPanel, [1, 7]);
            camBar.Layout.Row = 2;
            camBar.Layout.Column = 1;
            camBar.ColumnWidth = {65, 65, 65, 75, 115, '1x', 130};
            camBar.Padding = [2 2 2 2];
            camBar.ColumnSpacing = 6;
            camBar.BackgroundColor = [0.082, 0.105, 0.145];

            uibutton(camBar, 'Text', 'Vue 3D', 'BackgroundColor', [0.16 0.21 0.30], ...
                'FontColor', 'w', 'ButtonPushedFcn', @(~, ~) obj.Renderer.setCameraPreset('iso'));
            uibutton(camBar, 'Text', 'Face', 'BackgroundColor', [0.16 0.21 0.30], ...
                'FontColor', 'w', 'ButtonPushedFcn', @(~, ~) obj.Renderer.setCameraPreset('front'));
            uibutton(camBar, 'Text', 'Côté', 'BackgroundColor', [0.16 0.21 0.30], ...
                'FontColor', 'w', 'ButtonPushedFcn', @(~, ~) obj.Renderer.setCameraPreset('side'));
            uibutton(camBar, 'Text', 'Dessus', 'BackgroundColor', [0.16 0.21 0.30], ...
                'FontColor', 'w', 'ButtonPushedFcn', @(~, ~) obj.Renderer.setCameraPreset('top'));

            obj.FramesCheck = uicheckbox(camBar, ...
                'Text', 'Repères XYZ', 'Value', true, ...
                'FontColor', [0.85 0.90 0.96], ...
                'ValueChangedFcn', @(src, ~) obj.Renderer.setShowFrames(src.Value));

            obj.ReplayTimeLabel = uilabel(camBar, ...
                'Text', '', 'FontColor', [0.75 0.82 0.92], 'FontSize', 11);

            uibutton(camBar, 'Text', '💾 Enregistrer .mat', ...
                'BackgroundColor', [0.16 0.32 0.46], 'FontColor', 'w', ...
                'ButtonPushedFcn', @(~, ~) obj.onQuickSaveSession());

            % === Colonne Droite : Onglets d'ingénierie ===
            obj.RightTabs = uitabgroup(obj.MainGrid);
            obj.RightTabs.Layout.Row = 3;
            obj.RightTabs.Layout.Column = 2;

            obj.TabJoints = uitab(obj.RightTabs, 'Title', '1. État Articulaire (6 Axes)', ...
                'BackgroundColor', [0.082, 0.105, 0.145]);

            jGrid = uigridlayout(obj.TabJoints, [2, 1]);
            jGrid.RowHeight = {'1.05x', '1x'};
            jGrid.Padding = [6 6 6 6];
            jGrid.RowSpacing = 8;
            jGrid.BackgroundColor = [0.082, 0.105, 0.145];

            % Sous-panneau supérieur : 6 jauges normalisées aux butées URDF + valeurs exactes
            gaugeSplit = uigridlayout(jGrid, [1, 2]);
            gaugeSplit.Layout.Row = 1;
            gaugeSplit.ColumnWidth = {'1.3x', '1x'};
            gaugeSplit.Padding = [2 2 2 2];
            gaugeSplit.ColumnSpacing = 6;
            gaugeSplit.BackgroundColor = [0.095, 0.122, 0.168];

            obj.GaugeAxes = uiaxes(gaugeSplit);
            obj.GaugeAxes.Layout.Column = 1;
            obj.GaugeAxes.Toolbar.Visible = 'off';
            disableDefaultInteractivity(obj.GaugeAxes);

            valGrid = uigridlayout(gaugeSplit, [6, 1]);
            valGrid.Layout.Column = 2;
            valGrid.RowHeight = repmat({'1x'}, 1, 6);
            valGrid.Padding = [4 14 4 14];
            valGrid.RowSpacing = 2;
            valGrid.BackgroundColor = [0.095, 0.122, 0.168];

            obj.GaugeValueLabels = gobjects(6, 1);
            for k = 1:6
                obj.GaugeValueLabels(k) = uilabel(valGrid, ...
                    'Text', sprintf('J%d :   0.0°  [-- .. --]', k), ...
                    'FontName', 'Consolas', 'FontSize', 11, ...
                    'FontColor', [0.88, 0.93, 0.98]);
            end

            % Sous-panneau inférieur : Courbes temporelles glissantes 10 s
            obj.PlotAxes = uiaxes(jGrid);
            obj.PlotAxes.Layout.Row = 2;
            obj.PlotAxes.Toolbar.Visible = 'off';

            % === Pied de page : Journal d'événements actionnables ===
            obj.StatusFooterLabel = uilabel(obj.MainGrid, ...
                'Text', 'Prêt.', ...
                'FontSize', 11, ...
                'FontColor', [0.78, 0.86, 0.95], ...
                'BackgroundColor', [0.075, 0.095, 0.130]);
            obj.StatusFooterLabel.Layout.Row = 4;
            obj.StatusFooterLabel.Layout.Column = [1 2];
        end

        function configureJointWidgets(obj)
            N = min(6, obj.ModelSpec.NumJoints);
            limsDeg = rad2deg(obj.ModelSpec.JointLimitsRad(1:N, :));

            % Initialisation de l'axe des 6 jauges de proximité des butées URDF
            gax = obj.GaugeAxes;
            cla(gax);
            hold(gax, 'on');
            gax.Color = [0.075, 0.098, 0.135];
            gax.XColor = [0.68, 0.75, 0.84];
            gax.YColor = [0.85, 0.90, 0.96];
            gax.XLim = [-1.06, 1.06];
            gax.YLim = [0.4, N + 0.6];
            gax.YDir = 'reverse';
            gax.YTick = 1:N;
            gax.YTickLabel = arrayfun(@(i) sprintf('Axe %d', i), 1:N, 'UniformOutput', false);
            gax.XTick = [-1, -0.85, 0, 0.85, 1];
            gax.XTickLabel = {'Butée -', '-85%', 'Milieu', '+85%', 'Butée +'};
            title(gax, 'Jauges Articulaires & Proximité Butées URDF', ...
                'Color', [0.90 0.94 0.99], 'FontSize', 11, 'FontWeight', 'bold');

            % Zones d'alerte orange (85..95%) et rouge (95..100%)
            patch(gax, 'XData', [-1 -0.95 -0.95 -1], 'YData', [0.4 0.4 N+0.6 N+0.6], ...
                'FaceColor', [0.75 0.16 0.16], 'FaceAlpha', 0.24, 'EdgeColor', 'none');
            patch(gax, 'XData', [0.95 1 1 0.95], 'YData', [0.4 0.4 N+0.6 N+0.6], ...
                'FaceColor', [0.75 0.16 0.16], 'FaceAlpha', 0.24, 'EdgeColor', 'none');
            patch(gax, 'XData', [-0.95 -0.85 -0.85 -0.95], 'YData', [0.4 0.4 N+0.6 N+0.6], ...
                'FaceColor', [0.85 0.52 0.10], 'FaceAlpha', 0.18, 'EdgeColor', 'none');
            patch(gax, 'XData', [0.85 0.95 0.95 0.85], 'YData', [0.4 0.4 N+0.6 N+0.6], ...
                'FaceColor', [0.85 0.52 0.10], 'FaceAlpha', 0.18, 'EdgeColor', 'none');
            line(gax, [0 0], [0.4 N+0.6], 'Color', [0.40 0.48 0.58], 'LineStyle', '--');

            obj.GaugeBarPatches = gobjects(N, 1);
            obj.GaugeMarkers = gobjects(N, 1);
            barH = 0.28;
            for k = 1:N
                % Rail de fond [-1, +1]
                patch(gax, 'XData', [-1 1 1 -1], 'YData', [k-barH, k-barH, k+barH, k+barH], ...
                    'FaceColor', [0.14 0.18 0.25], 'EdgeColor', [0.26 0.33 0.43]);
                % Repère de l'angle 0 rad dans l'intervalle asymétrique [min, max]
                zeroNorm = normalizeToSpan(0.0, limsDeg(k, 1), limsDeg(k, 2));
                line(gax, [zeroNorm zeroNorm], [k-barH-0.06, k+barH+0.06], ...
                    'Color', [0.75 0.82 0.92], 'LineWidth', 1.2);

                obj.GaugeBarPatches(k) = patch(gax, ...
                    'XData', [zeroNorm zeroNorm zeroNorm zeroNorm], ...
                    'YData', [k-barH+0.03, k-barH+0.03, k+barH-0.03, k+barH-0.03], ...
                    'FaceColor', [0.18 0.78 0.46], 'EdgeColor', 'none');
                obj.GaugeMarkers(k) = line(gax, zeroNorm, k, ...
                    'Marker', 'o', 'MarkerSize', 6, ...
                    'MarkerFaceColor', [0.95 0.98 1.00], 'MarkerEdgeColor', [0.10 0.12 0.16]);

                obj.GaugeValueLabels(k).Text = sprintf('J%d: %+6.1f° [%+.0f°..%+.0f°]', ...
                    k, 0.0, limsDeg(k, 1), limsDeg(k, 2));
            end

            % Initialisation de l'axe des courbes glissantes 10 s
            pax = obj.PlotAxes;
            cla(pax);
            hold(pax, 'on');
            pax.Color = [0.075, 0.098, 0.135];
            pax.XColor = [0.68, 0.75, 0.84];
            pax.YColor = [0.68, 0.75, 0.84];
            pax.GridColor = [0.25, 0.31, 0.40];
            grid(pax, 'on');
            pax.XLim = [-10, 0];
            pax.YLim = [-180, 180];
            xlabel(pax, 'Temps relatif (s)');
            ylabel(pax, 'Angle (deg)');
            title(pax, 'Courbes Temporelles Glissantes /joint\_states (10 s)', ...
                'Color', [0.90 0.94 0.99], 'FontSize', 11, 'FontWeight', 'bold');

            palette = [
                0.22 0.70 0.96;
                0.96 0.56 0.18;
                0.26 0.86 0.52;
                0.92 0.36 0.62;
                0.72 0.52 0.98;
                0.96 0.84 0.24
            ];
            obj.JointCurveLines = gobjects(N, 1);
            for k = 1:N
                obj.JointCurveLines(k) = line(pax, nan, nan, ...
                    'Color', palette(k, :), 'LineWidth', 1.5, ...
                    'DisplayName', sprintf('J%d', k));
            end
            lgd = legend(pax, 'Location', 'northwest', 'Orientation', 'horizontal');
            lgd.TextColor = [0.88 0.92 0.98];
            lgd.Color = [0.10 0.13 0.18];
        end

        function updateGaugesAndCurves(obj, qReal)
            N = min(6, numel(obj.GaugeBarPatches));
            limsDeg = rad2deg(obj.ModelSpec.JointLimitsRad(1:N, :));
            qDeg = rad2deg(qReal(1:N));

            for k = 1:N
                lo = limsDeg(k, 1);
                hi = limsDeg(k, 2);
                uVal = normalizeToSpan(qDeg(k), lo, hi);
                uZero = normalizeToSpan(0.0, lo, hi);
                uClamped = min(1.05, max(-1.05, uVal));
                absNorm = abs(uVal);

                % Couleur dynamique à l'approche des butées URDF : Vert -> Orange (>=85%) -> Rouge (>=95%)
                if absNorm >= 0.95
                    barCol = [0.92, 0.22, 0.22];
                    txtCol = [1.00, 0.45, 0.45];
                elseif absNorm >= 0.85
                    barCol = [0.95, 0.60, 0.14];
                    txtCol = [1.00, 0.76, 0.32];
                else
                    barCol = [0.18, 0.78, 0.46];
                    txtCol = [0.88, 0.93, 0.98];
                end

                xLeft = min(uZero, uClamped);
                xRight = max(uZero, uClamped);
                if abs(xRight - xLeft) < 0.012
                    xRight = xLeft + 0.012;
                end
                obj.GaugeBarPatches(k).XData = [xLeft, xRight, xRight, xLeft];
                obj.GaugeBarPatches(k).FaceColor = barCol;
                obj.GaugeMarkers(k).XData = uClamped;

                obj.GaugeValueLabels(k).Text = sprintf('J%d: %+6.1f° [%+.0f°..%+.0f°]', ...
                    k, qDeg(k), lo, hi);
                obj.GaugeValueLabels(k).FontColor = txtCol;
            end

            hist = obj.Buffer.recentHistory(10.0, 220);
            if ~isempty(hist.TimeRelSec)
                qHistDeg = rad2deg(hist.QReal(1:N, :));
                for k = 1:N
                    obj.JointCurveLines(k).XData = hist.TimeRelSec;
                    obj.JointCurveLines(k).YData = qHistDeg(k, :);
                end
            end
        end

        function refreshBannerAndHealth(obj)
            streamStats = obj.Buffer.computeStreamStats(5.0, 50.0);
            rep = obj.Health.evaluate(streamStats);

            switch rep.GlobalLevel
                case 'OK'
                    bgCol = [0.11, 0.42, 0.25];
                    icon = '● NOMINAL';
                case 'WARN'
                    bgCol = [0.62, 0.38, 0.08];
                    icon = '▲ DÉGRADÉ';
                case 'ERROR'
                    bgCol = [0.65, 0.14, 0.14];
                    icon = '✖ SÉCURITÉ / PERTE LIEN';
                otherwise
                    bgCol = [0.24, 0.22, 0.46];
                    icon = '▶ REPLAY';
            end

            if isgraphics(obj.HeaderBannerLabel)
                obj.HeaderBannerLabel.BackgroundColor = bgCol;
                obj.HeaderBannerLabel.Text = sprintf('  %s  |  %s  |  %s  |  RTT: %s', ...
                    icon, rep.BannerText, rep.Stage3.Title, rep.RttText);
            end

            if isgraphics(obj.PerfBadgeLabel)
                memDelta = max(0.0, readMatlabMemoryMb() - obj.BaselineMemMb);
                latVal = obj.Health.MeanDisplayLatencyMs;
                if isfinite(latVal)
                    latTxt = sprintf('%.0f ms', latVal);
                else
                    latTxt = '--';
                end
                obj.PerfBadgeLabel.Text = sprintf('%.0f FPS · %.1f ms/img · Lat %s · +%0.0f Mo', ...
                    obj.Health.RenderFps, obj.Health.MeanRenderMs, latTxt, memDelta);
            end
        end

        function onToggleReplayPlay(obj)
            if ~strcmp(obj.Mode, 'replay')
                obj.switchMode('replay');
                return;
            end
            obj.Recorder.setPlaying(~obj.Recorder.IsPlaying);
        end

        function onQuickSaveSession(obj)
            try
                res = obj.Recorder.saveFromBuffer(obj.Buffer, '', obj.Mode);
                obj.setFooterStatus(sprintf('Session enregistrée (%d pts, %.1fs) : %s', ...
                    res.SampleCount, res.DurationSec, res.MatPath), [0.55 0.92 0.70]);
            catch ex
                obj.setFooterStatus(sprintf('Enregistrement impossible : %s', ex.message), [0.98 0.55 0.45]);
            end
        end

        function setFooterStatus(obj, txt, colorRgb)
            if ~isempty(obj.StatusFooterLabel) && isgraphics(obj.StatusFooterLabel)
                obj.StatusFooterLabel.Text = ['  ' char(txt)];
                if nargin >= 3 && numel(colorRgb) == 3
                    obj.StatusFooterLabel.FontColor = colorRgb;
                end
            end
        end

        function syncDropdownValue(~, dd, val)
            if ~isempty(dd) && isgraphics(dd) && any(strcmp(dd.ItemsData, val))
                dd.Value = val;
            end
        end
    end
end

function u = normalizeToSpan(val, low, high)
    mid = 0.5 * (low + high);
    halfSpan = max(0.5 * (high - low), eps);
    u = (val - mid) / halfSpan;
end

function mb = readMatlabMemoryMb()
    try
        if ispc
            [usrView, ~] = memory;
            mb = double(usrView.MemUsedMATLAB) / 1e6;
        else
            mb = 0.0;
        end
    catch
        mb = 0.0;
    end
end

function s = ternaryPlay(isPlaying)
    if isPlaying
        s = 'Lecture';
    else
        s = 'Pause';
    end
end
