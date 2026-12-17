classdef App < handle
%APP Application principale du jumeau numérique industriel NedTwin (basée sur uifigure).
%
%   Architecture temps réel non bloquante :
%     - 3 modes commutables à chaud (LIVE, MOCK, REPLAY) et modèles robotiques paramétrables.
%     - 3 robots superposés dans la même scène : Réel (STL), Consigne (bleu), Simulation (orange).
%     - Programmation articulaire ou cartésienne (MGI), profils quintique / trapézoïdal,
%       simulation avant exécution et verrouillage matériel/logiciel par SafetyGate (5/5).

    properties (SetAccess = private)
        Figure
        Mode char = 'mock'
        ModelKey char = 'ned'
        RpiIP char = '192.168.10.2'
        LocalIP char = '192.168.10.10'
        DomainID double = 42
        CmdTopic char = '/niryo_robot_follow_joint_trajectory_controller/command'

        ModelSpec                   % nedtwin.RobotModelSpec
        Buffer                      % nedtwin.StateBuffer
        Health                      % nedtwin.GatewayHealth
        SafetyGate                  % nedtwin.SafetyGate
        Planner                     % nedtwin.TrajectoryPlanner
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

        SceneAxes
        FramesCheck
        WorkspaceCheck

        RightTabs
        TabJoints
        TabPlanner
        TabDiag
        TabSecurity

        % Synoptique vivant de la passerelle (4 étages toujours visibles en haut à droite)
        GwStagePanels               % 4x1 uigridlayout colorés (vert/orange/rouge)
        GwStageTitleLabels          % 4x1 uilabel
        GwStageDetailLabels         % 4x1 uilabel
        GwRttSummaryLabel           % uilabel RTT + pertes + Domain ID
        LearningToggleBtn

        % Widgets Onglet 4 : Paramètres de sécurité (SafetyGate) & Mode apprentissage
        SafeMaxVelSpinner
        SafeMarginSpinner
        SafeTableMmSpinner
        SafeManipSpinner
        SafeSelfColCheck
        SafeTableCheck
        SafeSingModeDropdown
        LearnModeTabBtn
        LearnListBox
        LearnSegDurSpinner
        LearnSummaryLabel
        IsLearningMode logical = false
        LearnedWaypoints double = zeros(6, 0)

        % Onglet 3 : Diagnostic Consigne / Réel & Histogramme de latence
        DiagRowLabels               % 7x1 uilabel (J1..J6 + TCP)
        ErrorPlotAxes
        ErrorCurveLines             % 6x1 line
        HistAxes
        HistBarHandle
        HistP95Line

        GaugeAxes
        GaugeBarPatches
        GaugeMarkers
        GaugeValueLabels
        PlotAxes
        JointCurveLines

        % Widgets Onglet 2 : Planification & Porte de Sécurité
        TargetSliders               % 6x1 uislider (deg)
        TargetSpinners              % 6x1 uispinner (deg)
        CartSpinners                % 6x1 uispinner [Xmm, Ymm, Zmm, Rdeg, Pdeg, Ydeg]
        ProfileDropdown
        DurationSpinner
        DryRunCheck
        SafetyCheckLabels           % 5x1 uilabel
        SafetySummaryLabel
        SendBtn

        % Animation du fantôme orange de prévisualisation
        IsPreviewAnimating logical = false
        PreviewStartMono uint64

        PlayPauseBtn
        ReplaySlider
        ReplaySpeedDropdown
        ReplayTimeLabel

        RenderTimer
        Conn struct = struct()
        HasConn logical = false
        MockSim struct = struct()
        HasMock logical = false
        LastRenderedSeq uint64 = uint64(0)
        TickCounter uint64 = uint64(0)
        LastFrameEndMono uint64
        HasLastFrameEnd logical = false
        IsReconfiguring logical = false
        IsUpdatingControls logical = false
        IsEvaluatingSafety logical = false
        IsInRenderTick logical = false
        TargetGoalRad double = []
        PlannerControlsDirty logical = false
        LastReplayWallMono uint64
        BaselineMemMb double = 0.0
    end

    methods
        function obj = App(varargin)
            p = inputParser;
            addParameter(p, 'Mode', 'mock', @(x) ischar(x) || isstring(x));
            addParameter(p, 'Model', 'ned', @(x) ischar(x) || isstring(x));
            addParameter(p, 'UrdfPath', '', @(x) ischar(x) || isstring(x));
            addParameter(p, 'RosJointNames', {}, @(x) iscellstr(x) || isstring(x) || isempty(x));
            addParameter(p, 'CmdTopic', '/niryo_robot_follow_joint_trajectory_controller/command', @(x) ischar(x) || isstring(x));
            addParameter(p, 'RpiIP', '192.168.10.2', @(x) ischar(x) || isstring(x));
            addParameter(p, 'LocalIP', '192.168.10.10', @(x) ischar(x) || isstring(x));
            addParameter(p, 'DomainID', 42, @(x) isnumeric(x) && isscalar(x));
            addParameter(p, 'ReplayFile', '', @(x) ischar(x) || isstring(x));
            addParameter(p, 'Visible', true, @(x) islogical(x) || isnumeric(x));
            addParameter(p, 'TargetFps', 30.0, @(x) isnumeric(x) && isscalar(x) && x >= 5 && x <= 60);
            parse(p, varargin{:});

            initMode = lower(char(strtrim(string(p.Results.Mode))));
            initModel = lower(char(strtrim(string(p.Results.Model))));
            initUrdfPath = char(strtrim(string(p.Results.UrdfPath)));
            initRosJoints = p.Results.RosJointNames;
            obj.CmdTopic = char(strtrim(string(p.Results.CmdTopic)));
            obj.RpiIP = char(string(p.Results.RpiIP));
            obj.LocalIP = char(string(p.Results.LocalIP));
            obj.DomainID = double(p.Results.DomainID);
            isVis = logical(p.Results.Visible);
            targetFps = double(p.Results.TargetFps);

            obj.BaselineMemMb = readMatlabMemoryMb();
            obj.ModelKey = initModel;
            obj.ModelSpec = nedtwin.RobotModelSpec.load(initModel, ...
                'UrdfPath', initUrdfPath, 'RosJointNames', initRosJoints);
            obj.Buffer = nedtwin.StateBuffer(obj.ModelSpec, 18000);
            obj.Health = nedtwin.GatewayHealth(initMode);
            obj.SafetyGate = nedtwin.SafetyGate(obj.ModelSpec);
            % En espace articulaire (JointTrajectory), la singularité de poignet (J5 = 0 deg, ex. Zéro/Repos)
            % n'entraîne pas d'explosion de vitesse : avertissement actif par défaut, blocage strict activable en Onglet 4.
            obj.SafetyGate.BlockOnSingularity = false;
            obj.SafetyGate.InterPoseYieldFcn = @() obj.pumpCooperativeFrame();
            obj.Planner = nedtwin.TrajectoryPlanner(obj.ModelSpec, obj.SafetyGate);
            obj.Recorder = nedtwin.Recorder();
            obj.LearnedWaypoints = zeros(obj.ModelSpec.NumJoints, 0);

            replayFile = char(string(p.Results.ReplayFile));
            if ~isempty(replayFile) && isfile(replayFile)
                obj.Recorder.loadSessionFile(replayFile);
            end

            obj.buildUi(isVis);
            obj.Renderer = nedtwin.SceneRenderer(obj.SceneAxes, obj.ModelSpec);
            obj.configureJointWidgets();
            obj.configurePlannerBoundsAndPose(obj.ModelSpec.NamedPoses.Observation);
            if isVis
                obj.Renderer.prewarmGhostBuffers();
                drawnow limitrate;
            end

            obj.switchMode(initMode);

            staleT = timerfind('Name', 'NedTwinRenderTimer');
            if ~isempty(staleT)
                stop(staleT);
                delete(staleT);
            end
            periodSec = max(0.015, round(1.0 / targetFps, 3));
            obj.RenderTimer = timer( ...
                'Name', 'NedTwinRenderTimer', ...
                'ExecutionMode', 'fixedRate', ...
                'BusyMode', 'queue', ...
                'Period', periodSec, ...
                'TimerFcn', @(~, ~) obj.onRenderTimerTickSafe(periodSec * 1000.0), ...
                'ErrorFcn', @(~, evt) fprintf(2, '[NedTwin][RenderTimerError] %s\n', evt.Data.message));
            start(obj.RenderTimer);
        end

        function delete(obj)
            obj.close();
        end

        function close(obj)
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
            if obj.IsClosed
                return;
            end
            modeClean = lower(char(strtrim(string(newMode))));
            if ~ismember(modeClean, {'live', 'mock', 'replay'})
                error('nedtwin:App:InvalidMode', 'Mode invalide "%s" (attendu : live, mock, replay).', modeClean);
            end

            obj.IsReconfiguring = true;
            reconfGuard = onCleanup(@() obj.clearReconfiguring());
            obj.teardownActiveConnections();
            obj.Mode = modeClean;
            obj.Buffer.reset();
            obj.Health.reset(modeClean);
            obj.IsLearningMode = false;
            obj.syncLearningModeButtons();
            obj.IsPreviewAnimating = false;
            obj.Renderer.setPreviewGhostPose([], false);
            obj.Renderer.setCommandGhostPose([], false);
            obj.Renderer.setTargetTriadPose(eye(4), false);
            obj.Renderer.updateTcpTraces([], []);
            obj.LastRenderedSeq = uint64(0);
            obj.syncDropdownValue(obj.ModeDropdown, upper(modeClean));

            try
                switch modeClean
                    case 'mock'
                        setup_ros2_env('Mode', 'local', 'DomainID', obj.DomainID);
                        mockJoints = {'joint_1'; 'joint_2'; 'joint_3'; 'joint_4'; 'joint_5'; 'joint_6'};
                        mockHome = zeros(6, 1);
                        if ~isempty(obj.ModelSpec) && ~isempty(obj.ModelSpec.RosJointNames)
                            mockJoints = obj.ModelSpec.RosJointNames;
                            mockHome = obj.ModelSpec.HomeConfig;
                        end
                        obj.MockSim = mock_ned_local('RateHz', 44, 'JointNames', mockJoints, ...
                            'InitialPositions', mockHome, 'EnableGatewayMock', true);
                        obj.HasMock = true;
                        obj.openNonBlockingRosClient('/nedtwin_client_mock');
                        obj.setFooterStatus('Mode MOCK actif : simulateur ROS 2 local 44 Hz démarré.', [0.55 0.90 0.68]);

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
                        obj.syncPlayPauseButton();
                        obj.LastReplayWallMono = tic;
                        obj.setFooterStatus(sprintf('Mode REPLAY actif (%s, %.1f s) : aucun noeud DDS en mémoire.', ...
                            obj.Recorder.LoadedFilePath, obj.Recorder.DurationSec), [0.76 0.84 0.96]);
                end
            catch ex
                obj.setFooterStatus(sprintf('Erreur bascule mode %s : %s', upper(modeClean), ex.message), [0.98 0.45 0.45]);
            end

            if strcmp(modeClean, 'replay')
                obj.Renderer.setPreviewGhostPose([], false);
                obj.Renderer.updateTcpTraces([], []);
            else
                obj.refreshSafetyEvaluation();
                if strcmp(modeClean, 'live')
                    obj.Renderer.setPreviewGhostPose([], false);
                    obj.Renderer.updateTcpTraces([], []);
                end
            end
            obj.refreshBannerAndHealth();
        end

        function switchModel(obj, newModelKey)
            if obj.IsClosed
                return;
            end
            mKey = lower(char(strtrim(string(newModelKey))));
            if strcmp(mKey, 'custom')
                obj.onSelectCustomUrdfDialog();
                return;
            end
            spec = nedtwin.RobotModelSpec.load(mKey);
            obj.applyLoadedModelSpec(spec);
        end

        function loadCustomUrdf(obj, urdfPath, rosJointNames, cmdTopicOverride)
        %LOADCUSTOMURDF Charge un fichier URDF externe quelconque avec mappage des noms d'axes ROS.
            if obj.IsClosed
                return;
            end
            if nargin < 3
                rosJointNames = {};
            end
            if nargin >= 4 && ~isempty(cmdTopicOverride)
                obj.CmdTopic = char(strtrim(string(cmdTopicOverride)));
            end
            spec = nedtwin.RobotModelSpec.load('custom', ...
                'UrdfPath', urdfPath, 'RosJointNames', rosJointNames);
            obj.applyLoadedModelSpec(spec);
            if strcmp(obj.Mode, 'mock')
                obj.switchMode('mock');
            elseif obj.HasConn
                obj.switchMode(obj.Mode);
            end
        end

        function plan = prepareTargetTrajectory(obj, qGoalRad, durationSec, profileType)
        %PREPARETARGETTRAJECTORY Planifie, met à jour SafetyGate (UI + bouton Envoyer) et le fantôme orange.
            if nargin >= 3 && ~isempty(durationSec) && abs(obj.DurationSpinner.Value - double(durationSec)) > 1e-6
                obj.DurationSpinner.Value = double(durationSec);
            end
            if nargin >= 4 && ~isempty(profileType)
                obj.syncDropdownValue(obj.ProfileDropdown, lower(char(profileType)));
            end
            obj.setTargetControlsRad(qGoalRad);
            plan = obj.refreshSafetyEvaluation();
            if ~obj.IsClosed && ~isempty(obj.RenderTimer) && isvalid(obj.RenderTimer) ...
                    && strcmp(obj.RenderTimer.Running, 'on')
                obj.onRenderTimerTickSafe(obj.RenderTimer.Period * 1000.0);
            end
        end

        function startPreviewAnimation(obj)
        %STARTPREVIEWANIMATION Joue la trajectoire candidate sur le fantôme orange avant envoi.
            plan = obj.Planner.LastPlan;
            if isempty(plan) || ~isfield(plan, 'Q') || isempty(plan.Q)
                plan = obj.refreshSafetyEvaluation();
            end
            if isempty(plan.Q)
                return;
            end
            obj.IsPreviewAnimating = true;
            obj.PreviewStartMono = tic;
            obj.Renderer.setPreviewGhostPose(plan.Q(:, 1), true);
            obj.Renderer.updateTcpTraces([], plan.TcpPath);
            obj.setFooterStatus(sprintf('Prévisualisation trajectoire %s (%.2f s) en cours sur le fantôme orange...', ...
                plan.ProfileType, plan.DurationSec), [0.98 0.74 0.35]);
        end

        function report = sendPreparedTrajectory(obj)
        %SENDPREPAREDTRAJECTORY Envoie la trajectoire préparée (bloqué si SafetyGate ~= 5/5).
            [plan, didRecompute] = obj.getOrRefreshCurrentPlan();
            if ~plan.Verdict.IsAllowed
                error('nedtwin:App:SafetyGateLocked', ...
                    'Impossible d''envoyer : %s', plan.Verdict.SummaryFr);
            end
            if strcmp(obj.Mode, 'replay') && ~obj.DryRunCheck.Value
                error('nedtwin:App:ReplayReadOnly', ...
                    'Envoi réel interdit en mode REPLAY (activer DryRun ou passer en MOCK/LIVE).');
            end
            if didRecompute && ~obj.IsClosed
                % Pomper une trame UI 30 FPS coopérative entre la ré-évaluation 3D et l'émission DDS
                if ~isempty(obj.RenderTimer) && isvalid(obj.RenderTimer) && strcmp(obj.RenderTimer.Running, 'on')
                    obj.onRenderTimerTickSafe(obj.RenderTimer.Period * 1000.0);
                end
                if obj.IsClosed
                    error('nedtwin:App:ClosedFigure', 'La fenêtre NedTwin a été fermée avant l''envoi.');
                end
            end

            isDry = logical(obj.DryRunCheck.Value);
            if obj.IsLearningMode && ~isDry
                obj.onLearningModeToggled(false);
            end
            connArg = [];
            if obj.HasConn
                connArg = obj.Conn;
            end
            report = obj.Planner.executePlan(plan, connArg, obj.Buffer, isDry);

            if ~isDry
                obj.IsPreviewAnimating = false;
                obj.Renderer.setPreviewGhostPose([], false);
                obj.Renderer.setCommandGhostPose(plan.QGoal, true);
                obj.Renderer.updateTcpTraces([], plan.TcpPath);
                obj.setFooterStatus(sprintf('Trajectoire envoyée (%d pts, %.2f s) : fantôme bleu calé sur la consigne active.', ...
                    report.PointCount, report.DurationSec), [0.45 0.88 0.98]);
            else
                obj.setFooterStatus('Validation DryRun réussie (5/5 SafetyGate, aucun mouvement envoyé).', [0.65 0.92 0.72]);
            end
        end

        function [ok, msgTxt] = triggerEmergencyStop(obj)
            obj.Buffer.clearCommand();
            obj.IsPreviewAnimating = false;
            obj.Renderer.setPreviewGhostPose([], false);
            obj.Renderer.setCommandGhostPose([], false);

            if strcmp(obj.Mode, 'replay')
                obj.Recorder.setPlaying(false);
                obj.syncPlayPauseButton();
                ok = true;
                msgTxt = 'Lecture REPLAY mise en pause (arrêt d''urgence logiciel).';
                obj.setFooterStatus(['[ARRET URGENCE] ' msgTxt], [1.0 0.55 0.45]);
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
                obj.setFooterStatus(sprintf('[ARRET URGENCE EXECUTE] %s', msgTxt), [1.0 0.50 0.40]);
            else
                obj.setFooterStatus(sprintf('[ALERTE ARRET URGENCE] %s : vérifier l''arrêt physique du robot.', msgTxt), [1.0 0.32 0.32]);
            end
        end

        function exportScreenshot(obj, outPngPath)
            if obj.IsClosed || isempty(obj.Figure) || ~isgraphics(obj.Figure)
                error('nedtwin:App:ClosedFigure', 'La fenêtre NedTwin est fermée.');
            end
            outDir = fileparts(outPngPath);
            if ~isempty(outDir) && ~isfolder(outDir)
                mkdir(outDir);
            end
            wasRunningTimer = false;
            if ~isempty(obj.RenderTimer) && isvalid(obj.RenderTimer) ...
                    && strcmp(obj.RenderTimer.Running, 'on')
                stop(obj.RenderTimer);
                wasRunningTimer = true;
            end
            timerGuard = onCleanup(@() obj.resumeTimerIfNeeded(wasRunningTimer));
            prevTbVis = '';
            if ~isempty(obj.SceneAxes) && isgraphics(obj.SceneAxes) && ~isempty(obj.SceneAxes.Toolbar)
                prevTbVis = char(obj.SceneAxes.Toolbar.Visible);
                obj.SceneAxes.Toolbar.Visible = 'off';
            end
            tbGuard = onCleanup(@() obj.restoreSceneToolbar(prevTbVis));
            drawnow;
            exportapp(obj.Figure, outPngPath);
        end

        function selectTab(obj, tabIndex)
        %SELECTTAB Sélectionne l'onglet d'ingénierie actif (1 = Axes, 2 = Commande, 3 = Diagnostic, 4 = Sécurité & Apprentissage).
            if isempty(obj.RightTabs) || ~isgraphics(obj.RightTabs)
                return;
            end
            switch tabIndex
                case {1, 'joints', 'supervision', 'axes'}
                    obj.RightTabs.SelectedTab = obj.TabJoints;
                    snap = obj.Buffer.latestSnapshot();
                    if snap.HasData
                        obj.updateGaugesAndCurves(snap.QReal);
                    end
                case {2, 'planner', 'consigne', 'commande'}
                    obj.RightTabs.SelectedTab = obj.TabPlanner;
                    obj.flushPendingPlannerControls();
                    obj.refreshSafetyEvaluation();
                case {3, 'diag', 'diagnostic'}
                    obj.RightTabs.SelectedTab = obj.TabDiag;
                    obj.updateDiagnosticsWidgets();
                case {4, 'security', 'securite', 'learning', 'apprentissage'}
                    obj.RightTabs.SelectedTab = obj.TabSecurity;
                    obj.syncSafetyWidgetsFromGate();
                    obj.refreshLearnedListBox();
            end
            drawnow limitrate;
        end

        function resetPerformanceCounters(obj)
            obj.Health.resetPerfCounters();
        end

        function videoInfo = exportVideo(obj, outFilePath, varargin)
        %EXPORTVIDEO Exporte la session ou la fenêtre NedTwin active en .mp4 ou .gif.
            if obj.IsClosed || isempty(obj.Figure) || ~isgraphics(obj.Figure)
                error('nedtwin:App:ClosedFigure', 'La fenêtre NedTwin est fermée.');
            end
            timerGuard = obj.pauseRenderTimer(); %#ok<NASGU>
            prevTbVis = '';
            if ~isempty(obj.SceneAxes) && isgraphics(obj.SceneAxes) && ~isempty(obj.SceneAxes.Toolbar)
                prevTbVis = char(obj.SceneAxes.Toolbar.Visible);
                obj.SceneAxes.Toolbar.Visible = 'off';
            end
            tbGuard = onCleanup(@() obj.restoreSceneToolbar(prevTbVis));
            videoInfo = obj.Recorder.exportVideo(outFilePath, 'App', obj, varargin{:});
        end

        function vInfo = exportBufferedSceneVideo(obj, outPath, varargin)
        %EXPORTBUFFEREDSCENEVIDEO Exporte rapidement la scène 3D (sans figer l'IHM CEF) depuis le buffer ou Replay.
            p = inputParser;
            addParameter(p, 'DurationSec', [], @(x) isempty(x) || (isnumeric(x) && isscalar(x) && x > 0));
            addParameter(p, 'Fps', 10, @(x) isnumeric(x) && isscalar(x) && x >= 2 && x <= 30);
            parse(p, varargin{:});

            if strcmp(obj.Mode, 'replay')
                srcRec = obj.Recorder;
                if ~srcRec.HasSession
                    error('nedtwin:Recorder:EmptySession', ...
                        'Aucune session chargée pour l''export vidéo.');
                end
            else
                srcRec = nedtwin.Recorder();
                srcRec.loadFromStateBuffer(obj.Buffer);
            end
            timerGuard = obj.pauseRenderTimer(); %#ok<NASGU>
            exportDur = p.Results.DurationSec;
            if isempty(exportDur)
                exportDur = min(4.0, max(0.5, srcRec.DurationSec));
            end
            vInfo = srcRec.exportVideo(outPath, 'ModelSpec', obj.ModelSpec, ...
                'DurationSec', exportDur, 'Fps', round(double(p.Results.Fps)));
        end

        function renderDeterministicReplayFrame(obj, tSec)
        %RENDERDETERMINISTICREPLAYFRAME Positionne et rafraîchit toute l'IHM à l'instant REPLAY tSec.
            obj.Recorder.seek(double(tSec));
            [qR, dqR, qD, tCur] = obj.Recorder.stepPlayback(0.0, true);
            obj.Buffer.pushDirectSample(double(tSec), qR, dqR, qD);
            obj.Renderer.updateRealPose(qR, true);
            if all(isfinite(qD))
                obj.Renderer.setCommandGhostPose(qD, true);
            end
            obj.updateGaugesAndCurves(qR);
            obj.refreshBannerAndHealth();
            if isgraphics(obj.ReplaySlider)
                obj.ReplaySlider.Limits = [0, max(0.1, obj.Recorder.DurationSec)];
                obj.ReplaySlider.Value = min(obj.ReplaySlider.Limits(2), max(0, tCur));
            end
            if isgraphics(obj.ReplayTimeLabel)
                setTextIfChanged(obj.ReplayTimeLabel, sprintf('%05.2f / %05.2f s', tCur, obj.Recorder.DurationSec));
            end
            drawnow;
        end

        function simHandle = getMockHandle(obj)
            if obj.HasMock, simHandle = obj.MockSim; else, simHandle = []; end
        end

        function connHandle = getConnection(obj)
            if obj.HasConn, connHandle = obj.Conn; else, connHandle = []; end
        end

        function loadReplaySession(obj, sessionPath)
        %LOADREPLAYSESSION Charge un fichier .mat ou .csv et bascule en mode REPLAY.
            obj.Recorder.loadSessionFile(sessionPath);
            if isgraphics(obj.ReplaySlider)
                obj.ReplaySlider.Limits = [0, max(0.1, obj.Recorder.DurationSec)];
                obj.ReplaySlider.Value = 0;
            end
            obj.switchMode('replay');
        end

        function isEnabled = isSendButtonEnabled(obj)
            isEnabled = ~isempty(obj.SendBtn) && isgraphics(obj.SendBtn) && strcmp(obj.SendBtn.Enable, 'on');
        end

        function setWorkspaceEnvelopeVisible(obj, tf)
        %SETWORKSPACEENVELOPEVISIBLE Affiche ou masque l'enveloppe 3D précalculée (.mat hors Git).
            visFlag = logical(tf);
            if ~isempty(obj.WorkspaceCheck) && isgraphics(obj.WorkspaceCheck)
                obj.WorkspaceCheck.Value = visFlag;
            end
            obj.onToggleWorkspaceEnvelope(visFlag);
        end

        function applySafetySettings(obj, varargin)
        %APPLYSAFETYSETTINGS Modifie à chaud les paramètres de SafetyGate et réévalue la consigne active.
            p = inputParser;
            addParameter(p, 'MaxVelRadPerSec', [], @(x) isempty(x) || (isnumeric(x) && isscalar(x) && x > 0));
            addParameter(p, 'SafetyMarginDeg', [], @(x) isempty(x) || (isnumeric(x) && isscalar(x) && x >= 0));
            addParameter(p, 'TableClearanceMm', [], @(x) isempty(x) || (isnumeric(x) && isscalar(x) && x >= 0));
            addParameter(p, 'ManipulabilityMin', [], @(x) isempty(x) || (isnumeric(x) && isscalar(x) && x >= 0));
            addParameter(p, 'EnableSelfCollision', [], @(x) isempty(x) || islogical(x) || isnumeric(x));
            addParameter(p, 'EnableTableCheck', [], @(x) isempty(x) || islogical(x) || isnumeric(x));
            addParameter(p, 'BlockOnSingularity', [], @(x) isempty(x) || islogical(x) || isnumeric(x));
            parse(p, varargin{:});

            sg = obj.SafetyGate;
            velCeil = max(1.0, max(obj.ModelSpec.VelocityLimitsRad));
            if ~isempty(p.Results.MaxVelRadPerSec)
                sg.MaxVelRadPerSec = max(0.1, min(velCeil, double(p.Results.MaxVelRadPerSec)));
            end
            if ~isempty(p.Results.SafetyMarginDeg)
                sg.SafetyMarginDeg = max(0.0, min(20.0, double(p.Results.SafetyMarginDeg)));
            end
            if ~isempty(p.Results.TableClearanceMm)
                sg.TableClearanceMeters = max(0.0, min(0.25, double(p.Results.TableClearanceMm) / 1000.0));
            end
            if ~isempty(p.Results.ManipulabilityMin)
                sg.ManipulabilityMin = max(0.0, min(0.01, double(p.Results.ManipulabilityMin)));
            end
            if ~isempty(p.Results.EnableSelfCollision)
                sg.EnableSelfCollisionCheck = logical(p.Results.EnableSelfCollision);
            end
            if ~isempty(p.Results.EnableTableCheck)
                sg.EnableTableCheck = logical(p.Results.EnableTableCheck);
            end
            if ~isempty(p.Results.BlockOnSingularity)
                sg.BlockOnSingularity = logical(p.Results.BlockOnSingularity);
            end

            obj.syncSafetyWidgetsFromGate();
            obj.refreshSafetyEvaluation();
            obj.setFooterStatus(sprintf( ...
                'Sécurité mise à jour : vmax=%.2f rad/s, marge=%.1f°, table=%.0f mm, singularité=%s.', ...
                sg.MaxVelRadPerSec, sg.SafetyMarginDeg, sg.TableClearanceMeters * 1000.0, ...
                singularityModeText(sg.BlockOnSingularity)), [0.68 0.88 0.98]);
        end

        function resetSafetyDefaults(obj)
        %RESETSAFETYDEFAULTS Restaure les paramètres de sécurité par défaut du modèle actif.
            obj.SafetyGate.resetDefaults(false);
            obj.syncSafetyWidgetsFromGate();
            obj.refreshSafetyEvaluation();
            obj.setFooterStatus('Paramètres de sécurité réinitialisés aux valeurs prudentes par défaut.', [0.55 0.92 0.72]);
        end

        function [ok, msg] = setLearningMode(obj, enableFlag)
        %SETLEARNINGMODE Active ou désactive le mode apprentissage (/gateway/ned/learning_mode).
            [ok, msg] = obj.onLearningModeToggled(logical(enableFlag));
        end

        function count = captureLearnedWaypoint(obj, sourceMode)
        %CAPTURELEARNEDWAYPOINT Ajoute la pose réelle (ou la cible curseurs) à la séquence d'apprentissage.
            if nargin < 2 || isempty(sourceMode)
                sourceMode = 'real';
            end
            srcLower = lower(char(strtrim(string(sourceMode))));
            if strcmp(srcLower, 'target')
                qPt = obj.readTargetControlsRad();
            else
                snap = obj.Buffer.latestSnapshot();
                if snap.HasData
                    qPt = snap.QReal;
                else
                    qPt = obj.readTargetControlsRad();
                end
            end
            qPt = double(qPt(:));
            N = obj.ModelSpec.NumJoints;
            if numel(qPt) ~= N || any(~isfinite(qPt))
                error('nedtwin:App:InvalidWaypoint', 'Pose articulaire invalide pour la capture (%d axes attendus).', N);
            end
            if isempty(obj.LearnedWaypoints) || size(obj.LearnedWaypoints, 1) ~= N
                obj.LearnedWaypoints = qPt;
            else
                obj.LearnedWaypoints(:, end + 1) = qPt;
            end
            count = size(obj.LearnedWaypoints, 2);
            obj.refreshLearnedListBox();
            obj.setFooterStatus(sprintf('Point d''apprentissage #%d enregistré (%s).', count, srcLower), [0.55 0.92 0.72]);
        end

        function count = deleteLearnedWaypoint(obj, idx)
        %DELETELEARNEDWAYPOINT Supprime le point sélectionné dans la séquence d'apprentissage.
            K = size(obj.LearnedWaypoints, 2);
            if K == 0
                count = 0;
                return;
            end
            if nargin < 2 || isempty(idx)
                idx = K;
            end
            idx = round(double(idx));
            if idx >= 1 && idx <= K
                obj.LearnedWaypoints(:, idx) = [];
            end
            count = size(obj.LearnedWaypoints, 2);
            obj.refreshLearnedListBox();
        end

        function clearLearnedWaypoints(obj)
        %CLEARLEARNEDWAYPOINTS Vide la séquence d'apprentissage.
            obj.LearnedWaypoints = zeros(obj.ModelSpec.NumJoints, 0);
            obj.refreshLearnedListBox();
            obj.setFooterStatus('Séquence d''apprentissage vidée.', [0.78 0.86 0.95]);
        end

        function plan = planLearnedSequence(obj, segDurationSec, profileType)
        %PLANLEARNEDSEQUENCE Planifie et valide par SafetyGate la séquence de points appris.
            if isempty(obj.LearnedWaypoints)
                error('nedtwin:App:EmptySequence', 'Aucun point enregistré dans la séquence d''apprentissage.');
            end
            if nargin < 2 || isempty(segDurationSec)
                if ~isempty(obj.LearnSegDurSpinner) && isgraphics(obj.LearnSegDurSpinner)
                    segDurationSec = double(obj.LearnSegDurSpinner.Value);
                else
                    segDurationSec = 2.0;
                end
            end
            if nargin < 3 || isempty(profileType)
                profileType = char(obj.ProfileDropdown.Value);
            end
            snap = obj.Buffer.latestSnapshot();
            if snap.HasData
                qStart = snap.QReal;
            else
                qStart = obj.ModelSpec.HomeConfig;
            end
            plan = obj.Planner.planMultiWaypointTrajectory(qStart, obj.LearnedWaypoints, segDurationSec, profileType, 18);
            if ~isempty(plan.Q)
                obj.Renderer.setPreviewGhostPose(plan.QGoal, true);
                obj.Renderer.updateTcpTraces([], plan.TcpPath);
            end
            obj.updateSafetyLabelsFromVerdict(plan.Verdict, true);
        end

        function report = executeLearnedSequence(obj, segDurationSec, profileType)
        %EXECUTELEARNEDSEQUENCE Valide puis envoie la séquence multi-points apprise au robot.
            if nargin < 2, segDurationSec = []; end
            if nargin < 3, profileType = ''; end
            plan = obj.planLearnedSequence(segDurationSec, profileType);
            if ~plan.Verdict.IsAllowed
                error('nedtwin:App:SafetyGateLocked', ...
                    'Séquence bloquée par SafetyGate : %s', plan.Verdict.SummaryFr);
            end
            if strcmp(obj.Mode, 'replay') && ~obj.DryRunCheck.Value
                error('nedtwin:App:ReplayReadOnly', ...
                    'Envoi réel interdit en mode REPLAY (activer Test à blanc ou passer en MOCK/LIVE).');
            end
            if obj.IsLearningMode && ~obj.DryRunCheck.Value
                obj.onLearningModeToggled(false);
            end
            isDry = logical(obj.DryRunCheck.Value);
            connArg = [];
            if obj.HasConn
                connArg = obj.Conn;
            end
            report = obj.Planner.executePlan(plan, connArg, obj.Buffer, isDry);
            if ~isDry
                obj.IsPreviewAnimating = false;
                obj.Renderer.setPreviewGhostPose([], false);
                obj.Renderer.setCommandGhostPose(plan.QGoal, true);
                obj.Renderer.updateTcpTraces([], plan.TcpPath);
                obj.setFooterStatus(sprintf('Séquence apprise envoyée (%d pts, %.2f s).', ...
                    size(obj.LearnedWaypoints, 2), report.DurationSec), [0.45 0.88 0.98]);
            else
                obj.setFooterStatus(sprintf('Test à blanc séquence réussi (%d pts, SafetyGate OK).', ...
                    size(obj.LearnedWaypoints, 2)), [0.65 0.92 0.72]);
            end
        end

        function count = getLearnedWaypointCount(obj)
            count = size(obj.LearnedWaypoints, 2);
        end
    end

    methods (Access = private)
        function clearReconfiguring(obj)
            obj.IsReconfiguring = false;
        end

        function openNonBlockingRosClient(obj, nodeName)
            isMockMode = strcmp(obj.Mode, 'mock');
            obj.Conn = connect_robot( ...
                'NodeName', nodeName, ...
                'CmdTopic', obj.CmdTopic, ...
                'HeartbeatHz', 2.0, ...
                'WaitForFirstMessage', false, ...
                'EnableServices', true, ...
                'EnableNedStatus', isMockMode, ...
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
            if obj.IsClosed, return; end
            obj.Buffer.pushJointState(msg);
        end

        function onHeartbeatEchoCallback(obj, msg)
            if obj.IsClosed || ~obj.HasConn, return; end
            obj.Health.onHeartbeatEchoMsg(msg, obj.Conn.getHeartbeatMonoSec());
        end

        function pumpCooperativeFrame(obj)
            if obj.IsClosed || obj.IsReconfiguring || isempty(obj.RenderTimer) || ~isvalid(obj.RenderTimer)
                return;
            end
            if strcmp(obj.RenderTimer.Running, 'on')
                obj.onRenderTimerTickSafe(obj.RenderTimer.Period * 1000.0);
            end
        end

        function clearEvaluatingSafety(obj)
            obj.IsEvaluatingSafety = false;
        end

        function clearInRenderTick(obj)
            obj.IsInRenderTick = false;
        end

        function onRenderTimerTickSafe(obj, nominalPeriodMs)
            try
                obj.onRenderTimerTick(nominalPeriodMs);
            catch tickEx
                fprintf(2, '[NedTwin][TickRecoverable] %s\n', tickEx.message);
            end
        end

        function onRenderTimerTick(obj, nominalPeriodMs)
            if obj.IsClosed || obj.IsReconfiguring || obj.IsInRenderTick ...
                    || isempty(obj.Figure) || ~isgraphics(obj.Figure)
                return;
            end
            obj.IsInRenderTick = true;
            tickGuard = onCleanup(@() obj.clearInRenderTick());
            % Coalescence anti-avalanche : absorbe les micro-collisions de callbacks (< 5 ms) sans jeter l'image,
            % tout en ignorant instantanément (< 5 ms fin-début) tout tick accumulé en rafale.
            if obj.HasLastFrameEnd && (toc(obj.LastFrameEndMono) * 1000.0) < 5.0
                return;
            end
            tFrameStart = tic;
            obj.TickCounter = obj.TickCounter + uint64(1);

            if strcmp(obj.Mode, 'replay')
                dtWall = toc(obj.LastReplayWallMono);
                obj.LastReplayWallMono = tic;
                if obj.Recorder.IsPlaying
                    [qR, dqR, qD, tCur] = obj.Recorder.stepPlayback(dtWall, true);
                    obj.Buffer.pushDirectSample(obj.Buffer.nowMonoSec(), qR, dqR, qD);
                    if all(isfinite(qD))
                        obj.Renderer.setCommandGhostPose(qD, true);
                    end
                    if mod(obj.TickCounter, 4) == 0
                        if isgraphics(obj.ReplaySlider)
                            obj.ReplaySlider.Limits = [0, max(0.1, obj.Recorder.DurationSec)];
                            obj.ReplaySlider.Value = min(obj.ReplaySlider.Limits(2), max(0, tCur));
                        end
                        if isgraphics(obj.ReplayTimeLabel)
                            setTextIfChanged(obj.ReplayTimeLabel, sprintf('%05.2f / %05.2f s', tCur, obj.Recorder.DurationSec));
                        end
                    end
                end
            end

            % Animation fluide 30 FPS du fantôme orange (prévisualisation avant envoi)
            didChange3d = false;
            if obj.IsPreviewAnimating && ~isempty(obj.Planner.LastPlan) && ~isempty(obj.Planner.LastPlan.Q)
                plan = obj.Planner.LastPlan;
                tAnim = toc(obj.PreviewStartMono);
                if tAnim >= plan.DurationSec
                    obj.Renderer.setPreviewGhostPose(plan.Q(:, end), true);
                    obj.IsPreviewAnimating = false;
                else
                    qAnim = interp1(plan.TimeSec, plan.Q', tAnim, 'linear')';
                    obj.Renderer.setPreviewGhostPose(qAnim, true);
                end
                didChange3d = true;
            end

            snap = obj.Buffer.latestSnapshot();
            displayLatMs = NaN;

            if snap.HasData && snap.WriteCount ~= obj.LastRenderedSeq
                obj.Renderer.updateRealPose(snap.QReal, false);
                if snap.HasCommand && all(isfinite(snap.QDes))
                    obj.Renderer.setCommandGhostPose(snap.QDes, true);
                end
                obj.LastRenderedSeq = snap.WriteCount;
                didChange3d = true;
            end

            if didChange3d
                drawnow limitrate;
                if snap.HasData
                    displayLatMs = (obj.Buffer.nowMonoSec() - snap.RxMonoSec) * 1000.0;
                end
            end

            % Découplage strict des phases lentes sur des ticks disjoints (aucun cumul sur un même tick)
            activeTab = obj.RightTabs.SelectedTab;
            phase15 = mod(obj.TickCounter, 15);
            if mod(obj.TickCounter, 6) == 1 && snap.HasData
                if activeTab == obj.TabJoints
                    obj.updateGaugesAndCurves(snap.QReal);
                else
                    histTcp = obj.Buffer.recentHistory(10.0, 90);
                    if ~isempty(histTcp.TimeRelSec)
                        obj.Renderer.updateRealTcpTrace(histTcp.TcpReal);
                    end
                end
            elseif phase15 == 3
                obj.refreshBannerAndHealth();
            elseif phase15 == 9 && activeTab == obj.TabDiag
                obj.updateDiagnosticsWidgets();
            end

            renderMs = toc(tFrameStart) * 1000.0;
            obj.LastFrameEndMono = tic;
            obj.HasLastFrameEnd = true;
            obj.Health.recordFramePerformance(renderMs, displayLatMs, nominalPeriodMs);
        end

        function buildUi(obj, isVis)
            visStr = 'off';
            if isVis, visStr = 'on'; end

            obj.Figure = uifigure( ...
                'Name', 'NedTwin | Supervision et Commande ROS 1 / ROS 2 - Polytech Lille', ...
                'Position', [30, 30, 1260, 690], ...
                'Color', [0.068, 0.082, 0.106], ...
                'Visible', visStr, ...
                'CloseRequestFcn', @(~, ~) obj.close());

            obj.MainGrid = uigridlayout(obj.Figure, [4, 2]);
            obj.MainGrid.RowHeight = {44, 28, '1x', 24};
            obj.MainGrid.ColumnWidth = {'1.02x', '1x'};
            obj.MainGrid.Padding = [8 6 8 6];
            obj.MainGrid.RowSpacing = 5;
            obj.MainGrid.ColumnSpacing = 8;
            obj.MainGrid.BackgroundColor = [0.068, 0.082, 0.106];

            % Barre de commande supérieure
            topBar = uigridlayout(obj.MainGrid, [1, 5]);
            topBar.Layout.Row = 1;
            topBar.Layout.Column = [1 2];
            topBar.ColumnWidth = {188, 152, 156, '1x', 156};
            topBar.Padding = [10 4 10 4];
            topBar.ColumnSpacing = 8;
            topBar.BackgroundColor = [0.098, 0.118, 0.152];

            uilabel(topBar, ...
                'Text', 'NEDTWIN | ROS 1 / ROS 2', ...
                'FontName', 'Segoe UI', 'FontSize', 13, 'FontWeight', 'bold', ...
                'FontColor', [0.93, 0.96, 0.99]);

            obj.ModeDropdown = uidropdown(topBar, ...
                'Items', {'MOCK (Local)', 'LIVE (RPi 4)', 'REPLAY (Hors ligne)'}, ...
                'ItemsData', {'MOCK', 'LIVE', 'REPLAY'}, ...
                'Value', 'MOCK', ...
                'FontName', 'Segoe UI', 'FontSize', 10.5, 'FontWeight', 'bold', ...
                'BackgroundColor', [0.155, 0.185, 0.232], ...
                'FontColor', [0.95, 0.97, 1.00], ...
                'ValueChangedFcn', @(src, ~) obj.switchMode(lower(src.Value)));

            obj.ModelDropdown = uidropdown(topBar, ...
                'Items', {'Niryo Ned 1', 'Niryo Ned 2', 'Universal UR5e', 'URDF externe...'}, ...
                'ItemsData', {'ned', 'ned2', 'ur5e', 'custom'}, ...
                'Value', obj.ModelKey, ...
                'FontName', 'Segoe UI', 'FontSize', 10.5, ...
                'BackgroundColor', [0.155, 0.185, 0.232], ...
                'FontColor', [0.95, 0.97, 1.00], ...
                'ValueChangedFcn', @(src, ~) obj.switchModel(src.Value));

            obj.PerfBadgeLabel = uilabel(topBar, ...
                'Text', 'Cadence : N/A | Rendu : N/A | RAM : +0 Mo', ...
                'FontName', 'Consolas', 'FontSize', 10, ...
                'HorizontalAlignment', 'right', ...
                'FontColor', [0.76, 0.84, 0.94]);

            obj.EstopButton = uibutton(topBar, 'push', ...
                'Text', 'ARRÊT D''URGENCE', ...
                'FontName', 'Segoe UI', 'FontSize', 11, 'FontWeight', 'bold', ...
                'BackgroundColor', [0.78, 0.12, 0.12], ...
                'FontColor', [1.00, 1.00, 1.00], ...
                'Tooltip', 'Appelle immédiatement /gateway/ned/stop et fige les consignes', ...
                'ButtonPushedFcn', @(~, ~) obj.triggerEmergencyStop());

            % Bannière d'état opérationnel
            obj.HeaderBannerLabel = uilabel(obj.MainGrid, ...
                'Text', '  ÉTAT SYSTÈME : INITIALISATION EN COURS', ...
                'FontName', 'Segoe UI', 'FontSize', 10.5, 'FontWeight', 'bold', ...
                'FontColor', [0.96, 0.98, 1.00], ...
                'BackgroundColor', [0.12, 0.34, 0.22]);
            obj.HeaderBannerLabel.Layout.Row = 2;
            obj.HeaderBannerLabel.Layout.Column = [1 2];

            % Colonne gauche : Scène 3D, barre de vue et enregistreur de session
            leftPanel = uigridlayout(obj.MainGrid, [3, 1]);
            leftPanel.Layout.Row = 3;
            leftPanel.Layout.Column = 1;
            leftPanel.RowHeight = {'1x', 28, 32};
            leftPanel.Padding = [4 4 4 4];
            leftPanel.RowSpacing = 4;
            leftPanel.BackgroundColor = [0.088, 0.106, 0.138];

            obj.SceneAxes = uiaxes(leftPanel);
            obj.SceneAxes.Layout.Row = 1;

            camBar = uigridlayout(leftPanel, [1, 7]);
            camBar.Layout.Row = 2;
            camBar.ColumnWidth = {56, 42, 42, 50, 88, 94, '1x'};
            camBar.Padding = [2 2 2 2];
            camBar.ColumnSpacing = 4;
            camBar.BackgroundColor = [0.088, 0.106, 0.138];

            btnSlate = [0.160, 0.192, 0.242];
            uibutton(camBar, 'Text', 'Vue ISO', 'FontName', 'Segoe UI', 'FontSize', 9.5, ...
                'BackgroundColor', btnSlate, 'FontColor', 'w', ...
                'ButtonPushedFcn', @(~, ~) obj.Renderer.setCameraPreset('iso'));
            uibutton(camBar, 'Text', 'Face', 'FontName', 'Segoe UI', 'FontSize', 9.5, ...
                'BackgroundColor', btnSlate, 'FontColor', 'w', ...
                'ButtonPushedFcn', @(~, ~) obj.Renderer.setCameraPreset('front'));
            uibutton(camBar, 'Text', 'Côté', 'FontName', 'Segoe UI', 'FontSize', 9.5, ...
                'BackgroundColor', btnSlate, 'FontColor', 'w', ...
                'ButtonPushedFcn', @(~, ~) obj.Renderer.setCameraPreset('side'));
            uibutton(camBar, 'Text', 'Dessus', 'FontName', 'Segoe UI', 'FontSize', 9.5, ...
                'BackgroundColor', btnSlate, 'FontColor', 'w', ...
                'ButtonPushedFcn', @(~, ~) obj.Renderer.setCameraPreset('top'));

            obj.FramesCheck = uicheckbox(camBar, ...
                'Text', 'Repères XYZ', 'Value', true, ...
                'FontName', 'Segoe UI', 'FontSize', 9.5, ...
                'FontColor', [0.85 0.90 0.96], ...
                'ValueChangedFcn', @(src, ~) obj.Renderer.setShowFrames(src.Value));

            obj.WorkspaceCheck = uicheckbox(camBar, ...
                'Text', 'Enveloppe 3D', 'Value', false, ...
                'FontName', 'Segoe UI', 'FontSize', 9.5, ...
                'FontColor', [0.85 0.90 0.96], ...
                'Tooltip', 'Affiche l''enveloppe de travail atteignable mise en cache (.mat hors Git)', ...
                'ValueChangedFcn', @(src, ~) obj.onToggleWorkspaceEnvelope(src.Value));

            uilabel(camBar, 'Text', 'STL | Bleu: cons. | Or.: sim.', ...
                'FontName', 'Segoe UI', 'FontSize', 9, ...
                'HorizontalAlignment', 'right', 'FontColor', [0.68 0.78 0.90]);

            % Barre Enregistreur (.mat / .csv / .mp4 / .gif PC Windows) et commandes REPLAY (x0.25 à x4.0)
            flightBar = uigridlayout(leftPanel, [1, 7]);
            flightBar.Layout.Row = 3;
            flightBar.ColumnWidth = {108, 60, 90, 58, '1x', 58, 92};
            flightBar.Padding = [4 2 4 2];
            flightBar.ColumnSpacing = 4;
            flightBar.BackgroundColor = [0.098, 0.118, 0.152];

            uibutton(flightBar, 'Text', 'Exporter .mat/.csv', ...
                'FontName', 'Segoe UI', 'FontSize', 9.5, ...
                'BackgroundColor', [0.15 0.30 0.42], 'FontColor', 'w', ...
                'Tooltip', 'Exporte le buffer circulaire en .mat et .csv sur le PC Windows (0 octet sur RPi)', ...
                'ButtonPushedFcn', @(~, ~) obj.onQuickSaveSession());

            uibutton(flightBar, 'Text', 'Ouvrir...', ...
                'FontName', 'Segoe UI', 'FontSize', 9.5, ...
                'BackgroundColor', btnSlate, 'FontColor', 'w', ...
                'ButtonPushedFcn', @(~, ~) obj.onLoadSessionDialog());

            uibutton(flightBar, 'Text', 'Vidéo MP4/GIF', ...
                'FontName', 'Segoe UI', 'FontSize', 9.5, ...
                'BackgroundColor', [0.16 0.25 0.35], 'FontColor', 'w', ...
                'Tooltip', 'Exporte la session en vidéo MPEG-4 (.mp4) ou animation (.gif)', ...
                'ButtonPushedFcn', @(~, ~) obj.onExportVideoDialog());

            obj.PlayPauseBtn = uibutton(flightBar, 'push', ...
                'Text', 'Lecture', ...
                'FontName', 'Segoe UI', 'FontSize', 9.5, 'FontWeight', 'bold', ...
                'BackgroundColor', [0.18 0.24 0.33], 'FontColor', 'w', ...
                'ButtonPushedFcn', @(~, ~) obj.onToggleReplayPlay());

            obj.ReplaySlider = uislider(flightBar, ...
                'Limits', [0, max(1.0, obj.Recorder.DurationSec)], 'Value', 0, ...
                'MajorTicks', [], 'MinorTicks', [], ...
                'ValueChangedFcn', @(src, ~) obj.onReplaySliderScrubbed(src.Value));

            obj.ReplaySpeedDropdown = uidropdown(flightBar, ...
                'Items', {'x0.25', 'x0.5', 'x1.0', 'x2.0', 'x4.0'}, ...
                'ItemsData', {0.25, 0.5, 1.0, 2.0, 4.0}, ...
                'Value', 1.0, ...
                'FontName', 'Consolas', 'FontSize', 9.5, ...
                'BackgroundColor', [0.155 0.185 0.232], 'FontColor', 'w', ...
                'ValueChangedFcn', @(src, ~) obj.Recorder.setSpeedFactor(double(src.Value)));

            obj.ReplayTimeLabel = uilabel(flightBar, ...
                'Text', sprintf('00.00 / %05.2f s', obj.Recorder.DurationSec), ...
                'FontName', 'Consolas', 'FontSize', 9.5, ...
                'HorizontalAlignment', 'right', 'FontColor', [0.85 0.90 0.98]);

            % Colonne droite : Synoptique Passerelle (haut) et onglets d'ingénierie (bas)
            rightCol = uigridlayout(obj.MainGrid, [2, 1]);
            rightCol.Layout.Row = 3;
            rightCol.Layout.Column = 2;
            rightCol.RowHeight = {114, '1x'};
            rightCol.Padding = [0 0 0 0];
            rightCol.RowSpacing = 5;
            rightCol.BackgroundColor = [0.068, 0.082, 0.106];

            obj.buildGatewaySynoptic(rightCol);

            obj.RightTabs = uitabgroup(rightCol, ...
                'SelectionChangedFcn', @(~, ~) obj.onRightTabSelectionChanged());
            obj.RightTabs.Layout.Row = 2;

            obj.buildTabJoints();
            obj.buildTabPlanner();
            obj.buildTabDiagnostics();
            obj.buildTabSecurityAndLearning();
            obj.syncSafetyWidgetsFromGate();
            obj.refreshLearnedListBox();

            % Barre d'état inférieure
            obj.StatusFooterLabel = uilabel(obj.MainGrid, ...
                'Text', '  Système prêt.', 'FontName', 'Segoe UI', 'FontSize', 10, ...
                'FontColor', [0.78, 0.86, 0.95], ...
                'BackgroundColor', [0.085, 0.102, 0.132]);
            obj.StatusFooterLabel.Layout.Row = 4;
            obj.StatusFooterLabel.Layout.Column = [1 2];
        end

        function buildGatewaySynoptic(obj, parentGrid)
            gwBox = uigridlayout(parentGrid, [3, 1]);
            gwBox.Layout.Row = 1;
            gwBox.RowHeight = {18, 60, 24};
            gwBox.Padding = [6 3 6 3];
            gwBox.RowSpacing = 3;
            gwBox.BackgroundColor = [0.098, 0.118, 0.152];

            hdrRow = uigridlayout(gwBox, [1, 2]);
            hdrRow.Layout.Row = 1;
            hdrRow.ColumnWidth = {295, '1x'};
            hdrRow.Padding = [0 0 0 0];
            hdrRow.ColumnSpacing = 6;
            hdrRow.BackgroundColor = [0.098, 0.118, 0.152];

            uilabel(hdrRow, 'Text', 'PASSERELLE : Ned > RPi 4 > Fast DDS > MATLAB', ...
                'FontName', 'Segoe UI', 'FontSize', 9.5, 'FontWeight', 'bold', ...
                'FontColor', [0.92 0.96 1.00]);
            obj.GwRttSummaryLabel = uilabel(hdrRow, ...
                'Text', 'RTT: N/A | Pertes: 0.0 % | Dom 42', ...
                'FontName', 'Consolas', 'FontSize', 9.5, ...
                'HorizontalAlignment', 'right', 'FontColor', [0.74 0.86 0.96]);

            cardsRow = uigridlayout(gwBox, [1, 7]);
            cardsRow.Layout.Row = 2;
            cardsRow.ColumnWidth = {'1x', 12, '1x', 12, '1x', 12, '1x'};
            cardsRow.Padding = [0 0 0 0];
            cardsRow.ColumnSpacing = 2;
            cardsRow.BackgroundColor = [0.098, 0.118, 0.152];

            obj.GwStagePanels = gobjects(4, 1);
            obj.GwStageTitleLabels = gobjects(4, 1);
            obj.GwStageDetailLabels = gobjects(4, 1);
            initTitles = {'1. Ned (ROS 1)', '2. Pont RPi 4', '3. Fast DDS', '4. Client MATLAB'};
            for s = 1:4
                colPos = 2 * s - 1;
                card = uigridlayout(cardsRow, [2, 1]);
                card.Layout.Column = colPos;
                card.RowHeight = {20, '1x'};
                card.Padding = [5 3 5 3];
                card.RowSpacing = 1;
                card.BackgroundColor = [0.15, 0.18, 0.23];
                obj.GwStagePanels(s) = card;

                obj.GwStageTitleLabels(s) = uilabel(card, ...
                    'Text', initTitles{s}, 'FontName', 'Segoe UI', 'FontWeight', 'bold', 'FontSize', 9.5, ...
                    'FontColor', [0.98 0.99 1.00]);
                obj.GwStageDetailLabels(s) = uilabel(card, ...
                    'Text', 'Initialisation...', 'FontName', 'Segoe UI', 'FontSize', 8.5, 'WordWrap', 'on', ...
                    'FontColor', [0.86 0.92 0.98]);

                if s < 4
                    arr = uilabel(cardsRow, 'Text', '>', 'FontName', 'Consolas', ...
                        'FontSize', 11, 'FontWeight', 'bold', ...
                        'HorizontalAlignment', 'center', 'FontColor', [0.52 0.68 0.86]);
                    arr.Layout.Column = colPos + 1;
                end
            end

            % Barre d'actions Couche 2 Niryo Ned (std_srvs/Trigger et SetBool, zéro ros2genmsg)
            c2Bar = uigridlayout(gwBox, [1, 4]);
            c2Bar.Layout.Row = 3;
            c2Bar.ColumnWidth = {'1x', 100, 152, 98};
            c2Bar.Padding = [0 0 0 0];
            c2Bar.ColumnSpacing = 5;
            c2Bar.BackgroundColor = [0.098, 0.118, 0.152];

            uilabel(c2Bar, 'Text', 'Services Couche 2 (std_srvs) :', ...
                'FontName', 'Segoe UI', 'FontSize', 9.5, 'FontColor', [0.72 0.80 0.90]);
            uibutton(c2Bar, 'Text', 'Calibrer axes', ...
                'FontName', 'Segoe UI', 'FontSize', 9.5, ...
                'BackgroundColor', [0.165 0.205 0.265], 'FontColor', 'w', ...
                'ButtonPushedFcn', @(~, ~) obj.onCalibrateClicked());
            obj.LearningToggleBtn = uibutton(c2Bar, 'state', ...
                'Text', 'Apprentissage : OFF', 'Value', false, ...
                'FontName', 'Segoe UI', 'FontSize', 9.5, 'FontWeight', 'bold', ...
                'BackgroundColor', [0.165 0.205 0.265], 'FontColor', 'w', ...
                'Tooltip', 'Active le mode apprentissage (/gateway/ned/learning_mode : couple libre réel ou manipulation directe en MOCK)', ...
                'ValueChangedFcn', @(src, ~) obj.onLearningModeToggled(src.Value));
            uibutton(c2Bar, 'Text', 'Effacer traces', ...
                'FontName', 'Segoe UI', 'FontSize', 9.5, ...
                'BackgroundColor', [0.165 0.195 0.245], 'FontColor', 'w', ...
                'ButtonPushedFcn', @(~, ~) obj.Renderer.updateTcpTraces([], []));
        end

        function buildTabDiagnostics(obj)
            obj.TabDiag = uitab(obj.RightTabs, 'Title', '3. Diagnostic', ...
                'BackgroundColor', [0.088, 0.106, 0.138]);

            dGrid = uigridlayout(obj.TabDiag, [3, 1]);
            dGrid.RowHeight = {120, '1x', '1x'};
            dGrid.Padding = [5 4 5 4];
            dGrid.RowSpacing = 4;
            dGrid.BackgroundColor = [0.088, 0.106, 0.138];

            % Tableau synthétique RMS / Max / Temps d'établissement par axe et TCP
            tblGrid = uigridlayout(dGrid, [8, 1]);
            tblGrid.Layout.Row = 1;
            tblGrid.RowHeight = repmat({'1x'}, 1, 8);
            tblGrid.Padding = [6 3 6 3];
            tblGrid.RowSpacing = 1;
            tblGrid.BackgroundColor = [0.098, 0.118, 0.152];

            uilabel(tblGrid, ...
                'Text', 'Axe    | Écart      | RMS        | Crête      | Étab. (1°)', ...
                'FontName', 'Consolas', 'FontSize', 9.5, 'FontWeight', 'bold', ...
                'FontColor', [0.72 0.86 0.98]);

            obj.DiagRowLabels = gobjects(7, 1);
            for r = 1:7
                if r <= 6
                    tag = sprintf('Axe J%d |    N/A     |    N/A     |    N/A     |    N/A', r);
                else
                    tag = 'TCP 3D | Trace cyan |    N/A     |    N/A     | Trace 3D';
                end
                obj.DiagRowLabels(r) = uilabel(tblGrid, ...
                    'Text', tag, 'FontName', 'Consolas', 'FontSize', 9.2, ...
                    'FontColor', [0.88 0.93 0.98]);
            end

            % Courbes d'erreur de suivi e_i(t) = q_des - q_real (deg)
            obj.ErrorPlotAxes = uiaxes(dGrid);
            obj.ErrorPlotAxes.Layout.Row = 2;
            obj.ErrorPlotAxes.Toolbar.Visible = 'off';
            eax = obj.ErrorPlotAxes;
            hold(eax, 'on');
            grid(eax, 'on');
            eax.FontSize = 8.5;
            eax.Color = [0.075, 0.098, 0.135];
            eax.XColor = [0.68, 0.75, 0.84];
            eax.YColor = [0.68, 0.75, 0.84];
            eax.GridColor = [0.25, 0.31, 0.40];
            eax.XLim = [-10, 0];
            xlabel(eax, 'Temps relatif (s)', 'FontSize', 8.5);
            ylabel(eax, 'Erreur (deg)', 'FontSize', 8.5);
            title(eax, 'Erreur de Suivi Consigne - Réel (bande ±1°)', ...
                'Color', [0.90 0.94 0.99], 'FontSize', 9.5, 'FontWeight', 'bold');
            line(eax, [-10 0], [1 1], 'Color', [0.45 0.75 0.55], 'LineStyle', '--');
            line(eax, [-10 0], [-1 -1], 'Color', [0.45 0.75 0.55], 'LineStyle', '--');

            palette = [
                0.22 0.70 0.96; 0.96 0.56 0.18; 0.26 0.86 0.52;
                0.92 0.36 0.62; 0.72 0.52 0.98; 0.96 0.84 0.24
            ];
            obj.ErrorCurveLines = gobjects(6, 1);
            for k = 1:6
                obj.ErrorCurveLines(k) = line(eax, nan, nan, 'Color', palette(k, :), 'LineWidth', 1.3);
            end

            % Histogramme de période / latence inter-messages /joint_states
            obj.HistAxes = uiaxes(dGrid);
            obj.HistAxes.Layout.Row = 3;
            obj.HistAxes.Toolbar.Visible = 'off';
            hax = obj.HistAxes;
            hold(hax, 'on');
            grid(hax, 'on');
            hax.FontSize = 8.5;
            hax.Color = [0.075, 0.098, 0.135];
            hax.XColor = [0.68, 0.75, 0.84];
            hax.YColor = [0.68, 0.75, 0.84];
            hax.GridColor = [0.25, 0.31, 0.40];
            hax.XLim = [0, 50];
            xlabel(hax, 'Période inter-messages DDS (ms)', 'FontSize', 8.5);
            ylabel(hax, 'Occ.', 'FontSize', 8.5);
            title(hax, 'Histogramme Période /joint\_states (cible 20 ms @ 50 Hz)', ...
                'Color', [0.90 0.94 0.99], 'FontSize', 9.5, 'FontWeight', 'bold');
            binsCenters = 1:2:49;
            obj.HistBarHandle = bar(hax, binsCenters, zeros(size(binsCenters)), 0.85, ...
                'FaceColor', [0.22 0.66 0.88], 'EdgeColor', 'none');
            obj.HistP95Line = line(hax, [20 20], [0 1], 'Color', [0.98 0.60 0.18], 'LineWidth', 1.6, 'LineStyle', '--');
        end

        function buildTabJoints(obj)
            obj.TabJoints = uitab(obj.RightTabs, 'Title', '1. Axes', ...
                'BackgroundColor', [0.088, 0.106, 0.138]);

            jGrid = uigridlayout(obj.TabJoints, [2, 1]);
            jGrid.RowHeight = {'1.02x', '1x'};
            jGrid.Padding = [5 4 5 4];
            jGrid.RowSpacing = 5;
            jGrid.BackgroundColor = [0.088, 0.106, 0.138];

            gaugeSplit = uigridlayout(jGrid, [1, 2]);
            gaugeSplit.Layout.Row = 1;
            gaugeSplit.ColumnWidth = {'1.25x', '1x'};
            gaugeSplit.Padding = [2 2 2 2];
            gaugeSplit.ColumnSpacing = 4;
            gaugeSplit.BackgroundColor = [0.098, 0.118, 0.152];

            obj.GaugeAxes = uiaxes(gaugeSplit);
            obj.GaugeAxes.Layout.Column = 1;
            obj.GaugeAxes.Toolbar.Visible = 'off';
            disableDefaultInteractivity(obj.GaugeAxes);

            valGrid = uigridlayout(gaugeSplit, [6, 1]);
            valGrid.Layout.Column = 2;
            valGrid.RowHeight = repmat({'1x'}, 1, 6);
            valGrid.Padding = [4 10 4 10];
            valGrid.RowSpacing = 2;
            valGrid.BackgroundColor = [0.098, 0.118, 0.152];

            obj.GaugeValueLabels = gobjects(6, 1);
            for k = 1:6
                obj.GaugeValueLabels(k) = uilabel(valGrid, ...
                    'Text', sprintf('J%d :   0.0° [N/A]', k), ...
                    'FontName', 'Consolas', 'FontSize', 9.5, ...
                    'FontColor', [0.88, 0.93, 0.98]);
            end

            obj.PlotAxes = uiaxes(jGrid);
            obj.PlotAxes.Layout.Row = 2;
            obj.PlotAxes.Toolbar.Visible = 'off';
        end

        function buildTabPlanner(obj)
            obj.TabPlanner = uitab(obj.RightTabs, 'Title', '2. Commande', ...
                'BackgroundColor', [0.088, 0.106, 0.138]);

            pGrid = uigridlayout(obj.TabPlanner, [5, 1]);
            pGrid.RowHeight = {26, 132, 50, 28, '1x'};
            pGrid.Padding = [6 4 6 4];
            pGrid.RowSpacing = 4;
            pGrid.BackgroundColor = [0.088, 0.106, 0.138];

            % Poses de référence et copie de la posture réelle
            poseBar = uigridlayout(pGrid, [1, 6]);
            poseBar.Layout.Row = 1;
            poseBar.ColumnWidth = {'1x', '1x', '1x', '1x', '1.15x', '1.05x'};
            poseBar.Padding = [0 0 0 0];
            poseBar.ColumnSpacing = 4;
            poseBar.BackgroundColor = [0.088, 0.106, 0.138];

            btnPose = [0.160, 0.192, 0.242];
            uibutton(poseBar, 'Text', 'Zéro', 'FontName', 'Segoe UI', 'FontSize', 9.5, ...
                'BackgroundColor', btnPose, 'FontColor', 'w', ...
                'ButtonPushedFcn', @(~, ~) obj.onApplyNamedPose('Zero'));
            uibutton(poseBar, 'Text', 'Repos', 'FontName', 'Segoe UI', 'FontSize', 9.5, ...
                'BackgroundColor', btnPose, 'FontColor', 'w', ...
                'ButtonPushedFcn', @(~, ~) obj.onApplyNamedPose('Repos'));
            uibutton(poseBar, 'Text', 'Observ.', 'FontName', 'Segoe UI', 'FontSize', 9.5, ...
                'BackgroundColor', btnPose, 'FontColor', 'w', ...
                'ButtonPushedFcn', @(~, ~) obj.onApplyNamedPose('Observation'));
            uibutton(poseBar, 'Text', 'Prise G.', 'FontName', 'Segoe UI', 'FontSize', 9.5, ...
                'BackgroundColor', btnPose, 'FontColor', 'w', ...
                'ButtonPushedFcn', @(~, ~) obj.onApplyNamedPose('PickGauche'));
            uibutton(poseBar, 'Text', 'Copier réel', 'FontName', 'Segoe UI', 'FontSize', 9.5, ...
                'BackgroundColor', [0.16 0.28 0.38], 'FontColor', 'w', ...
                'ButtonPushedFcn', @(~, ~) obj.onCaptureRealPose());
            uibutton(poseBar, 'Text', 'Masquer', 'FontName', 'Segoe UI', 'FontSize', 9.5, ...
                'BackgroundColor', btnPose, 'FontColor', 'w', ...
                'ButtonPushedFcn', @(~, ~) obj.onHidePreview());

            % Curseurs articulaires 6 axes (deg)
            slidersGrid = uigridlayout(pGrid, [6, 3]);
            slidersGrid.Layout.Row = 2;
            slidersGrid.ColumnWidth = {48, '1x', 76};
            slidersGrid.RowHeight = repmat({'1x'}, 1, 6);
            slidersGrid.Padding = [5 2 5 2];
            slidersGrid.RowSpacing = 2;
            slidersGrid.ColumnSpacing = 6;
            slidersGrid.BackgroundColor = [0.098, 0.118, 0.152];

            obj.TargetSliders = gobjects(6, 1);
            obj.TargetSpinners = gobjects(6, 1);
            for k = 1:6
                uilabel(slidersGrid, 'Text', sprintf('Axe J%d', k), ...
                    'FontName', 'Segoe UI', 'FontSize', 9.5, ...
                    'FontColor', [0.88 0.93 0.98], 'FontWeight', 'bold');
                obj.TargetSliders(k) = uislider(slidersGrid, ...
                    'Limits', [-170, 170], 'Value', 0, ...
                    'MajorTicks', [], 'MinorTicks', [], ...
                    'FontColor', [0.75 0.82 0.92], ...
                    'ValueChangedFcn', @(src, ~) obj.onJointSliderChanged(k, src.Value));
                obj.TargetSpinners(k) = uispinner(slidersGrid, ...
                    'Limits', [-180, 180], 'Step', 2.0, 'Value', 0, ...
                    'ValueDisplayFormat', '%+.1f°', ...
                    'FontName', 'Consolas', 'FontSize', 9.5, ...
                    'BackgroundColor', [0.14 0.17 0.22], 'FontColor', 'w', ...
                    'ValueChangedFcn', @(src, ~) obj.onJointSpinnerChanged(k, src.Value));
            end

            % Saisie cartésienne TCP (X, Y, Z mm et Roll, Pitch, Yaw deg) vers MGI (inverseKinematics)
            cartGrid = uigridlayout(pGrid, [2, 7]);
            cartGrid.Layout.Row = 3;
            cartGrid.ColumnWidth = {'1x', '1x', '1x', '1x', '1x', '1x', 88};
            cartGrid.RowHeight = {16, 26};
            cartGrid.Padding = [4 2 4 2];
            cartGrid.RowSpacing = 2;
            cartGrid.ColumnSpacing = 3;
            cartGrid.BackgroundColor = [0.098, 0.118, 0.152];

            cartHeaders = {'X (mm)', 'Y (mm)', 'Z (mm)', 'Roll (°)', 'Pitch (°)', 'Yaw (°)', 'MGI'};
            for c = 1:7
                uilabel(cartGrid, 'Text', cartHeaders{c}, 'FontName', 'Segoe UI', 'FontSize', 9, ...
                    'FontColor', [0.74 0.84 0.96], 'HorizontalAlignment', 'center');
            end
            cartLims = [-900 900; -900 900; -50 1000; -180 180; -180 180; -180 180];
            cartSteps = [10, 10, 10, 5, 5, 5];
            obj.CartSpinners = gobjects(6, 1);
            for c = 1:6
                obj.CartSpinners(c) = uispinner(cartGrid, ...
                    'Limits', cartLims(c, :), 'Step', cartSteps(c), 'Value', 0, ...
                    'FontName', 'Consolas', 'FontSize', 9, ...
                    'BackgroundColor', [0.14 0.17 0.22], 'FontColor', 'w');
            end
            uibutton(cartGrid, 'Text', 'Calcul MGI', ...
                'FontName', 'Segoe UI', 'FontSize', 9.5, 'FontWeight', 'bold', ...
                'BackgroundColor', [0.17 0.29 0.42], 'FontColor', 'w', ...
                'ButtonPushedFcn', @(~, ~) obj.onSolveCartesianIk());

            % Loi horaire, durée, mode DryRun, simulation et exécution
            lawBar = uigridlayout(pGrid, [1, 5]);
            lawBar.Layout.Row = 4;
            lawBar.ColumnWidth = {122, 86, 86, '1x', '1.15x'};
            lawBar.Padding = [0 0 0 0];
            lawBar.ColumnSpacing = 4;
            lawBar.BackgroundColor = [0.088, 0.106, 0.138];

            obj.ProfileDropdown = uidropdown(lawBar, ...
                'Items', {'Quintique C2', 'Trapézoïdal'}, ...
                'ItemsData', {'quintic', 'trapezoidal'}, ...
                'Value', 'quintic', ...
                'FontName', 'Segoe UI', 'FontSize', 9.5, ...
                'BackgroundColor', [0.155 0.185 0.232], 'FontColor', 'w', ...
                'ValueChangedFcn', @(~, ~) obj.refreshSafetyEvaluation());

            obj.DurationSpinner = uispinner(lawBar, ...
                'Limits', [0.5, 20.0], 'Step', 0.5, 'Value', 2.5, ...
                'ValueDisplayFormat', '%.1f s', ...
                'FontName', 'Consolas', 'FontSize', 9.5, ...
                'BackgroundColor', [0.155 0.185 0.232], 'FontColor', 'w', ...
                'ValueChangedFcn', @(~, ~) obj.refreshSafetyEvaluation());

            obj.DryRunCheck = uicheckbox(lawBar, ...
                'Text', 'Test à blanc', 'Value', false, ...
                'FontName', 'Segoe UI', 'FontSize', 9.5, ...
                'FontColor', [0.88 0.93 0.98], ...
                'Tooltip', 'Valide la trajectoire par SafetyGate sans envoyer de mouvement au robot');

            uibutton(lawBar, 'Text', 'Simuler', ...
                'FontName', 'Segoe UI', 'FontSize', 9.5, 'FontWeight', 'bold', ...
                'BackgroundColor', [0.56 0.34 0.10], 'FontColor', 'w', ...
                'ButtonPushedFcn', @(~, ~) obj.startPreviewAnimation());

            obj.SendBtn = uibutton(lawBar, 'Text', 'Exécuter', ...
                'FontName', 'Segoe UI', 'FontSize', 9.5, 'FontWeight', 'bold', ...
                'BackgroundColor', [0.13 0.50 0.29], 'FontColor', 'w', ...
                'Enable', 'off', ...
                'ButtonPushedFcn', @(~, ~) obj.onSendButtonClicked());

            % Panneau Porte de Sécurité SafetyGate (5 contrôles explicites + raccourci Réglages)
            safePanel = uigridlayout(pGrid, [6, 1]);
            safePanel.Layout.Row = 5;
            safePanel.RowHeight = {22, '1x', '1x', '1x', '1x', '1x'};
            safePanel.Padding = [6 3 6 3];
            safePanel.RowSpacing = 1;
            safePanel.BackgroundColor = [0.098, 0.118, 0.152];

            safeHdrRow = uigridlayout(safePanel, [1, 2]);
            safeHdrRow.Layout.Row = 1;
            safeHdrRow.ColumnWidth = {'1x', 112};
            safeHdrRow.Padding = [0 0 0 0];
            safeHdrRow.ColumnSpacing = 6;
            safeHdrRow.BackgroundColor = [0.098, 0.118, 0.152];

            obj.SafetySummaryLabel = uilabel(safeHdrRow, ...
                'Text', 'PORTE DE SÉCURITÉ (SafetyGate) : évaluation en attente', ...
                'FontName', 'Segoe UI', 'FontWeight', 'bold', 'FontSize', 9.5, ...
                'FontColor', [0.95 0.97 1.00]);

            uibutton(safeHdrRow, 'Text', 'Réglages sécurité', ...
                'FontName', 'Segoe UI', 'FontSize', 9, 'FontWeight', 'bold', ...
                'BackgroundColor', [0.165 0.225 0.305], 'FontColor', [0.90 0.95 1.00], ...
                'Tooltip', 'Ouvre l''onglet 4 pour ajuster les seuils de sécurité et le mode apprentissage', ...
                'ButtonPushedFcn', @(~, ~) obj.selectTab(4));

            obj.SafetyCheckLabels = gobjects(5, 1);
            for c = 1:5
                obj.SafetyCheckLabels(c) = uilabel(safePanel, ...
                    'Text', sprintf('  [ATTENTE] Contrôle %d', c), ...
                    'FontName', 'Consolas', 'FontSize', 9.2, 'FontColor', [0.82 0.88 0.95]);
            end
        end

        function buildTabSecurityAndLearning(obj)
            obj.TabSecurity = uitab(obj.RightTabs, 'Title', '4. Sécurité & Apprent.', ...
                'BackgroundColor', [0.088, 0.106, 0.138]);

            sGrid = uigridlayout(obj.TabSecurity, [2, 1]);
            sGrid.RowHeight = {152, '1x'};
            sGrid.Padding = [6 5 6 5];
            sGrid.RowSpacing = 6;
            sGrid.BackgroundColor = [0.088, 0.106, 0.138];

            % Carte haute : Paramètres de sécurité (SafetyGate) modifiables en direct
            secCard = uigridlayout(sGrid, [5, 1]);
            secCard.Layout.Row = 1;
            secCard.RowHeight = {18, 16, 26, 26, 26};
            secCard.Padding = [8 5 8 5];
            secCard.RowSpacing = 4;
            secCard.BackgroundColor = [0.098, 0.118, 0.152];

            uilabel(secCard, 'Text', 'PARAMÈTRES DE SÉCURITÉ (SafetyGate, effet immédiat)', ...
                'FontName', 'Segoe UI', 'FontSize', 10, 'FontWeight', 'bold', ...
                'FontColor', [0.90 0.95 1.00]);

            lblRow = uigridlayout(secCard, [1, 4]);
            lblRow.Padding = [0 0 0 0];
            lblRow.ColumnSpacing = 6;
            lblRow.ColumnWidth = {'1x', '1x', '1x', '1x'};
            lblRow.BackgroundColor = [0.098, 0.118, 0.152];
            secHeaders = {'Vitesse max (rad/s)', 'Marge butées (°)', 'Garde table Z (mm)', 'Seuil singularité mu'};
            for i = 1:4
                uilabel(lblRow, 'Text', secHeaders{i}, 'FontName', 'Segoe UI', 'FontSize', 9, ...
                    'FontColor', [0.74 0.84 0.96]);
            end

            spinRow = uigridlayout(secCard, [1, 4]);
            spinRow.Padding = [0 0 0 0];
            spinRow.ColumnSpacing = 6;
            spinRow.ColumnWidth = {'1x', '1x', '1x', '1x'};
            spinRow.BackgroundColor = [0.098, 0.118, 0.152];

            obj.SafeMaxVelSpinner = uispinner(spinRow, ...
                'Limits', [0.10, 2.00], 'Step', 0.10, 'Value', 1.00, ...
                'ValueDisplayFormat', '%.2f', 'FontName', 'Consolas', 'FontSize', 9.5, ...
                'BackgroundColor', [0.14 0.17 0.22], 'FontColor', 'w', ...
                'Tooltip', 'Plafond opérateur (rad/s), borné à la limite matérielle URDF du modèle actif', ...
                'ValueChangedFcn', @(~, ~) obj.onSafetyWidgetsEdited());

            obj.SafeMarginSpinner = uispinner(spinRow, ...
                'Limits', [0.0, 20.0], 'Step', 0.5, 'Value', 2.0, ...
                'ValueDisplayFormat', '%.1f°', 'FontName', 'Consolas', 'FontSize', 9.5, ...
                'BackgroundColor', [0.14 0.17 0.22], 'FontColor', 'w', ...
                'ValueChangedFcn', @(~, ~) obj.onSafetyWidgetsEdited());

            obj.SafeTableMmSpinner = uispinner(spinRow, ...
                'Limits', [0, 200], 'Step', 5, 'Value', 8, ...
                'ValueDisplayFormat', '%.0f mm', 'FontName', 'Consolas', 'FontSize', 9.5, ...
                'BackgroundColor', [0.14 0.17 0.22], 'FontColor', 'w', ...
                'ValueChangedFcn', @(~, ~) obj.onSafetyWidgetsEdited());

            obj.SafeManipSpinner = uispinner(spinRow, ...
                'Limits', [0.00001, 0.00500], 'Step', 0.00005, 'Value', 0.00035, ...
                'ValueDisplayFormat', '%.5f', 'FontName', 'Consolas', 'FontSize', 9.5, ...
                'BackgroundColor', [0.14 0.17 0.22], 'FontColor', 'w', ...
                'ValueChangedFcn', @(~, ~) obj.onSafetyWidgetsEdited());

            chkRow = uigridlayout(secCard, [1, 3]);
            chkRow.Padding = [0 0 0 0];
            chkRow.ColumnSpacing = 8;
            chkRow.ColumnWidth = {'1x', '1x', 135};
            chkRow.BackgroundColor = [0.098, 0.118, 0.152];

            obj.SafeSelfColCheck = uicheckbox(chkRow, ...
                'Text', 'Auto-collision 3D (SRDF)', 'Value', true, ...
                'FontName', 'Segoe UI', 'FontSize', 9.5, 'FontColor', [0.88 0.93 0.98], ...
                'ValueChangedFcn', @(~, ~) obj.onSafetyWidgetsEdited());

            obj.SafeTableCheck = uicheckbox(chkRow, ...
                'Text', 'Garde plan de table Z', 'Value', true, ...
                'FontName', 'Segoe UI', 'FontSize', 9.5, 'FontColor', [0.88 0.93 0.98], ...
                'ValueChangedFcn', @(~, ~) obj.onSafetyWidgetsEdited());

            uibutton(chkRow, 'Text', 'Défauts prudents', ...
                'FontName', 'Segoe UI', 'FontSize', 9.5, ...
                'BackgroundColor', [0.18 0.23 0.30], 'FontColor', 'w', ...
                'ButtonPushedFcn', @(~, ~) obj.resetSafetyDefaults());

            singRow = uigridlayout(secCard, [1, 2]);
            singRow.Padding = [0 0 0 0];
            singRow.ColumnSpacing = 8;
            singRow.ColumnWidth = {168, '1x'};
            singRow.BackgroundColor = [0.098, 0.118, 0.152];

            uilabel(singRow, 'Text', 'Politique singularité (J5=0) :', ...
                'FontName', 'Segoe UI', 'FontSize', 9.5, 'FontColor', [0.78 0.86 0.96]);

            obj.SafeSingModeDropdown = uidropdown(singRow, ...
                'Items', {'Avertissement seul (articulaire libre)', 'Blocage strict (refus si mu < seuil)'}, ...
                'ItemsData', {'warn', 'block'}, ...
                'Value', 'warn', ...
                'FontName', 'Segoe UI', 'FontSize', 9.5, ...
                'BackgroundColor', [0.155 0.185 0.232], 'FontColor', 'w', ...
                'ValueChangedFcn', @(~, ~) obj.onSafetyWidgetsEdited());

            % Carte basse : Mode Apprentissage (/gateway/ned/learning_mode) et séquence de points
            learnCard = uigridlayout(sGrid, [4, 1]);
            learnCard.Layout.Row = 2;
            learnCard.RowHeight = {18, 28, '1x', 28};
            learnCard.Padding = [8 5 8 5];
            learnCard.RowSpacing = 5;
            learnCard.BackgroundColor = [0.098, 0.118, 0.152];

            obj.LearnSummaryLabel = uilabel(learnCard, ...
                'Text', 'MODE APPRENTISSAGE & SÉQUENCE (0 point enregistré)', ...
                'FontName', 'Segoe UI', 'FontSize', 10, 'FontWeight', 'bold', ...
                'FontColor', [0.90 0.95 1.00]);

            learnTop = uigridlayout(learnCard, [1, 3]);
            learnTop.Padding = [0 0 0 0];
            learnTop.ColumnSpacing = 6;
            learnTop.ColumnWidth = {'1.25x', '1x', '1x'};
            learnTop.BackgroundColor = [0.098, 0.118, 0.152];

            obj.LearnModeTabBtn = uibutton(learnTop, 'state', ...
                'Text', 'Mode apprentissage : OFF', 'Value', false, ...
                'FontName', 'Segoe UI', 'FontSize', 9.5, 'FontWeight', 'bold', ...
                'BackgroundColor', [0.165 0.205 0.265], 'FontColor', 'w', ...
                'Tooltip', 'LIVE : relâche les moteurs du Ned 1 pour bouger à la main | MOCK : les curseurs déplacent le bras en direct', ...
                'ValueChangedFcn', @(src, ~) obj.onLearningModeToggled(src.Value));

            uibutton(learnTop, 'Text', '+ Capturer pose réelle', ...
                'FontName', 'Segoe UI', 'FontSize', 9.5, 'FontWeight', 'bold', ...
                'BackgroundColor', [0.16 0.32 0.44], 'FontColor', 'w', ...
                'ButtonPushedFcn', @(~, ~) obj.captureLearnedWaypoint('real'));

            uibutton(learnTop, 'Text', '+ Capturer curseurs', ...
                'FontName', 'Segoe UI', 'FontSize', 9.5, ...
                'BackgroundColor', [0.18 0.24 0.33], 'FontColor', 'w', ...
                'ButtonPushedFcn', @(~, ~) obj.captureLearnedWaypoint('target'));

            obj.LearnListBox = uilistbox(learnCard, ...
                'Items', {'(Aucun point : activez le mode apprentissage puis capturez vos poses)'}, ...
                'FontName', 'Consolas', 'FontSize', 9.2, ...
                'BackgroundColor', [0.075 0.098 0.135], 'FontColor', [0.88 0.93 0.98]);

            learnBot = uigridlayout(learnCard, [1, 5]);
            learnBot.Padding = [0 0 0 0];
            learnBot.ColumnSpacing = 5;
            learnBot.ColumnWidth = {88, 72, 62, '1x', '1.15x'};
            learnBot.BackgroundColor = [0.098, 0.118, 0.152];

            obj.LearnSegDurSpinner = uispinner(learnBot, ...
                'Limits', [0.5, 10.0], 'Step', 0.5, 'Value', 2.0, ...
                'ValueDisplayFormat', '%.1f s/pt', 'FontName', 'Consolas', 'FontSize', 9.5, ...
                'BackgroundColor', [0.14 0.17 0.22], 'FontColor', 'w');

            uibutton(learnBot, 'Text', 'Suppr. pt', ...
                'FontName', 'Segoe UI', 'FontSize', 9.5, ...
                'BackgroundColor', [0.22 0.24 0.30], 'FontColor', 'w', ...
                'ButtonPushedFcn', @(~, ~) obj.onDeleteSelectedWaypoint());

            uibutton(learnBot, 'Text', 'Vider', ...
                'FontName', 'Segoe UI', 'FontSize', 9.5, ...
                'BackgroundColor', [0.22 0.24 0.30], 'FontColor', 'w', ...
                'ButtonPushedFcn', @(~, ~) obj.clearLearnedWaypoints());

            uibutton(learnBot, 'Text', 'Simuler séq.', ...
                'FontName', 'Segoe UI', 'FontSize', 9.5, 'FontWeight', 'bold', ...
                'BackgroundColor', [0.56 0.34 0.10], 'FontColor', 'w', ...
                'ButtonPushedFcn', @(~, ~) obj.onSimulateLearnedSequence());

            uibutton(learnBot, 'Text', 'Exécuter séq.', ...
                'FontName', 'Segoe UI', 'FontSize', 9.5, 'FontWeight', 'bold', ...
                'BackgroundColor', [0.13 0.50 0.29], 'FontColor', 'w', ...
                'ButtonPushedFcn', @(~, ~) obj.onExecuteLearnedSequence());
        end

        function configurePlannerBoundsAndPose(obj, initPoseRad)
            [lowRad, highRad] = obj.ModelSpec.getSafeJointLimits(0.0);
            lowDeg = rad2deg(lowRad);
            highDeg = rad2deg(highRad);
            N = obj.ModelSpec.NumJoints;
            obj.IsUpdatingControls = true;
            for k = 1:6
                if k <= N
                    obj.TargetSliders(k).Enable = 'on';
                    obj.TargetSpinners(k).Enable = 'on';
                    obj.TargetSliders(k).Limits = [lowDeg(k), highDeg(k)];
                    obj.TargetSpinners(k).Limits = [lowDeg(k) - 25.0, highDeg(k) + 25.0];
                else
                    obj.TargetSliders(k).Limits = [-180, 180];
                    obj.TargetSliders(k).Value = 0;
                    obj.TargetSliders(k).Enable = 'off';
                    obj.TargetSpinners(k).Limits = [-180, 180];
                    obj.TargetSpinners(k).Value = 0;
                    obj.TargetSpinners(k).Enable = 'off';
                end
            end
            obj.IsUpdatingControls = false;
            obj.setTargetControlsRad(initPoseRad);
            obj.refreshSafetyEvaluation();
        end

        function setTargetControlsRad(obj, qRad, forceWidgetSync)
            if nargin < 3
                forceWidgetSync = false;
            end
            qCol = double(qRad(:));
            N = obj.ModelSpec.NumJoints;
            if numel(qCol) < N
                tmp = obj.ModelSpec.HomeConfig;
                tmp(1:numel(qCol)) = qCol;
                qCol = tmp;
            elseif numel(qCol) > N
                qCol = qCol(1:N);
            end
            obj.TargetGoalRad = qCol;

            if ~forceWidgetSync && ~isempty(obj.RightTabs) && isgraphics(obj.RightTabs) ...
                    && obj.RightTabs.SelectedTab ~= obj.TabPlanner
                obj.PlannerControlsDirty = true;
                return;
            end
            obj.syncPlannerWidgetsNow(qCol);
        end

        function flushPendingPlannerControls(obj)
            if obj.PlannerControlsDirty && ~isempty(obj.TargetGoalRad)
                obj.syncPlannerWidgetsNow(obj.TargetGoalRad);
            end
        end

        function syncPlannerWidgetsNow(obj, qCol)
            obj.IsUpdatingControls = true;
            obj.PlannerControlsDirty = false;
            N = min(6, numel(qCol));
            qDeg = rad2deg(qCol(1:N));
            for k = 1:N
                sLim = obj.TargetSliders(k).Limits;
                obj.TargetSliders(k).Value = min(sLim(2), max(sLim(1), qDeg(k)));
                spLim = obj.TargetSpinners(k).Limits;
                obj.TargetSpinners(k).Value = min(spLim(2), max(spLim(1), qDeg(k)));
            end
            if all(isfinite(qCol))
                [xyzM, rpyDeg] = obj.Planner.computeCartesianPose(qCol);
                vals = [xyzM(:) * 1000.0; rpyDeg(:)];
                for c = 1:6
                    cLim = obj.CartSpinners(c).Limits;
                    obj.CartSpinners(c).Value = round(min(cLim(2), max(cLim(1), vals(c))), 1);
                end
            end
            obj.IsUpdatingControls = false;
        end

        function onRightTabSelectionChanged(obj)
            if isempty(obj.RightTabs) || ~isgraphics(obj.RightTabs)
                return;
            end
            if obj.RightTabs.SelectedTab == obj.TabPlanner
                obj.flushPendingPlannerControls();
                obj.refreshSafetyEvaluation();
            elseif obj.RightTabs.SelectedTab == obj.TabDiag
                obj.updateDiagnosticsWidgets();
            elseif obj.RightTabs.SelectedTab == obj.TabSecurity
                obj.syncSafetyWidgetsFromGate();
                obj.refreshLearnedListBox();
            end
        end

        function qGoalRad = readTargetControlsRad(obj)
            if ~isempty(obj.TargetGoalRad) && numel(obj.TargetGoalRad) == obj.ModelSpec.NumJoints ...
                    && obj.PlannerControlsDirty
                qGoalRad = obj.TargetGoalRad;
                return;
            end
            qDeg = zeros(6, 1);
            for k = 1:6
                qDeg(k) = double(obj.TargetSpinners(k).Value);
            end
            N = obj.ModelSpec.NumJoints;
            if N <= 6
                qGoalRad = deg2rad(qDeg(1:N));
            else
                qGoalRad = obj.ModelSpec.HomeConfig;
                qGoalRad(1:6) = deg2rad(qDeg);
            end
            obj.TargetGoalRad = qGoalRad;
        end

        function onJointSliderChanged(obj, idx, valDeg)
            if obj.IsUpdatingControls, return; end
            obj.IsUpdatingControls = true;
            obj.TargetSpinners(idx).Value = valDeg;
            obj.IsUpdatingControls = false;
            qGoal = obj.readTargetControlsRad();
            obj.syncCartesianSpinnersFromJoints(qGoal);
            if obj.IsLearningMode && strcmp(obj.Mode, 'mock') && obj.HasMock && isfield(obj.MockSim, 'setDirectPositions')
                obj.MockSim.setDirectPositions(qGoal);
            end
            obj.refreshSafetyEvaluation();
        end

        function onJointSpinnerChanged(obj, idx, valDeg)
            if obj.IsUpdatingControls, return; end
            obj.IsUpdatingControls = true;
            sLim = obj.TargetSliders(idx).Limits;
            obj.TargetSliders(idx).Value = min(sLim(2), max(sLim(1), valDeg));
            obj.IsUpdatingControls = false;
            qGoal = obj.readTargetControlsRad();
            obj.syncCartesianSpinnersFromJoints(qGoal);
            if obj.IsLearningMode && strcmp(obj.Mode, 'mock') && obj.HasMock && isfield(obj.MockSim, 'setDirectPositions')
                obj.MockSim.setDirectPositions(qGoal);
            end
            obj.refreshSafetyEvaluation();
        end

        function syncCartesianSpinnersFromJoints(obj, qRad)
            obj.IsUpdatingControls = true;
            [xyzM, rpyDeg] = obj.Planner.computeCartesianPose(qRad);
            vals = [xyzM(:) * 1000.0; rpyDeg(:)];
            for c = 1:6
                cLim = obj.CartSpinners(c).Limits;
                obj.CartSpinners(c).Value = round(min(cLim(2), max(cLim(1), vals(c))), 1);
            end
            obj.IsUpdatingControls = false;
        end

        function onSolveCartesianIk(obj)
            xyzM = [obj.CartSpinners(1).Value; obj.CartSpinners(2).Value; obj.CartSpinners(3).Value] / 1000.0;
            rpyDeg = [obj.CartSpinners(4).Value; obj.CartSpinners(5).Value; obj.CartSpinners(6).Value];
            snap = obj.Buffer.latestSnapshot();
            if snap.HasData
                qSeed = snap.QReal;
            else
                qSeed = obj.ModelSpec.HomeConfig;
            end
            [qSol, ikRep] = obj.Planner.solveCartesianTarget(xyzM, rpyDeg, qSeed, false);
            obj.Renderer.setTargetTriadPose(ikRep.TargetTform, true);
            obj.setTargetControlsRad(qSol);
            obj.refreshSafetyEvaluation();
            if ikRep.IsReachable
                obj.setFooterStatus(['[IK] ' ikRep.MessageFr], [0.55 0.92 0.72]);
            else
                obj.setFooterStatus(['[IK ATTENTION] ' ikRep.MessageFr], [0.98 0.65 0.35]);
            end
        end

        function onApplyNamedPose(obj, poseField)
            poses = obj.ModelSpec.NamedPoses;
            if isfield(poses, poseField)
                obj.Renderer.setTargetTriadPose(eye(4), false);
                obj.setTargetControlsRad(poses.(poseField));
                if obj.IsLearningMode && strcmp(obj.Mode, 'mock') && obj.HasMock && isfield(obj.MockSim, 'setDirectPositions')
                    obj.MockSim.setDirectPositions(poses.(poseField));
                end
                obj.refreshSafetyEvaluation();
            end
        end

        function onCaptureRealPose(obj)
            snap = obj.Buffer.latestSnapshot();
            if snap.HasData
                obj.setTargetControlsRad(snap.QReal);
                obj.refreshSafetyEvaluation();
                obj.setFooterStatus('Pose réelle capturée dans le planificateur.', [0.68 0.88 0.98]);
            end
        end

        function onHidePreview(obj)
            obj.IsPreviewAnimating = false;
            obj.Renderer.setPreviewGhostPose([], false);
            obj.Renderer.setTargetTriadPose(eye(4), false);
        end

        function onSendButtonClicked(obj)
            try
                obj.sendPreparedTrajectory();
            catch ex
                obj.setFooterStatus(sprintf('Envoi bloqué : %s', ex.message), [0.98 0.45 0.45]);
            end
        end

        function [plan, didRecompute] = getOrRefreshCurrentPlan(obj)
            didRecompute = false;
            snap = obj.Buffer.latestSnapshot();
            if snap.HasData
                qStartNow = snap.QReal;
            else
                qStartNow = obj.ModelSpec.HomeConfig;
            end
            qGoalNow = obj.readTargetControlsRad();
            durNow = double(obj.DurationSpinner.Value);
            profNow = lower(char(obj.ProfileDropdown.Value));
            if startsWith(profNow, 'trap')
                profNorm = 'trapezoidal';
            else
                profNorm = 'quintic';
            end

            cached = obj.Planner.LastPlan;
            if ~isempty(cached) && isfield(cached, 'QGoal') && isfield(cached, 'Verdict') ...
                    && isequal(size(cached.QGoal), size(qGoalNow)) ...
                    && all(isfinite(cached.QGoal)) && all(isfinite(qGoalNow)) ...
                    && max(abs(cached.QGoal - qGoalNow)) < 1e-5 ...
                    && abs(cached.DurationSec - durNow) < 1e-5 ...
                    && strcmp(cached.ProfileType, profNorm) ...
                    && isequal(size(cached.QStart), size(qStartNow)) ...
                    && max(abs(cached.QStart - qStartNow)) < 0.05
                plan = cached;
                return;
            end
            didRecompute = true;
            plan = obj.refreshSafetyEvaluation();
        end

        function plan = refreshSafetyEvaluation(obj)
            if obj.IsEvaluatingSafety && ~isempty(obj.Planner.LastPlan)
                plan = obj.Planner.LastPlan;
                return;
            end
            obj.IsEvaluatingSafety = true;
            evalGuard = onCleanup(@() obj.clearEvaluatingSafety());
            if ~isempty(obj.SendBtn) && isgraphics(obj.SendBtn) && ~strcmp(obj.SendBtn.Enable, 'off')
                obj.SendBtn.Enable = 'off';
            end

            snap = obj.Buffer.latestSnapshot();
            if snap.HasData
                qStart = snap.QReal;
            else
                qStart = obj.ModelSpec.HomeConfig;
            end
            qGoal = obj.readTargetControlsRad();
            dur = double(obj.DurationSpinner.Value);
            prof = char(obj.ProfileDropdown.Value);

            plan = obj.Planner.planJointTrajectory(qStart, qGoal, dur, prof, 20);
            verdict = plan.Verdict;

            % Afficher la cible sur le fantôme orange dès qu'on ajuste les curseurs
            if ~isempty(plan.Q)
                obj.Renderer.setPreviewGhostPose(plan.QGoal, true);
                obj.Renderer.updateTcpTraces([], plan.TcpPath);
            end

            plannerTabVisible = ~isempty(obj.RightTabs) && isgraphics(obj.RightTabs) ...
                && obj.RightTabs.SelectedTab == obj.TabPlanner;
            obj.updateSafetyLabelsFromVerdict(verdict, plannerTabVisible);
        end

        function updateSafetyLabelsFromVerdict(obj, verdict, updateTextWidgets)
            if nargin < 3
                updateTextWidgets = true;
            end
            if updateTextWidgets
                for c = 1:5
                    chk = verdict.Checks(c);
                    isWarn = isfield(chk, 'Warning') && logical(chk.Warning);
                    if chk.Passed && isWarn
                        prefix = '[AVERT.] ';
                        col = [0.98, 0.72, 0.24];
                    elseif chk.Passed
                        prefix = '[VALIDE] ';
                        col = [0.36, 0.90, 0.56];
                    else
                        prefix = '[REFUS]  ';
                        col = [0.96, 0.42, 0.42];
                    end
                    if isgraphics(obj.SafetyCheckLabels(c))
                        setTextIfChanged(obj.SafetyCheckLabels(c), [prefix chk.DetailFr]);
                        setFgIfChanged(obj.SafetyCheckLabels(c), col);
                    end
                end

                if isgraphics(obj.SafetySummaryLabel)
                    setTextIfChanged(obj.SafetySummaryLabel, verdict.SummaryFr);
                    hasWarn = isfield(verdict, 'HasWarnings') && logical(verdict.HasWarnings);
                    if verdict.IsAllowed && hasWarn
                        setFgIfChanged(obj.SafetySummaryLabel, [0.98, 0.78, 0.28]);
                    elseif verdict.IsAllowed
                        setFgIfChanged(obj.SafetySummaryLabel, [0.40, 0.92, 0.60]);
                    else
                        setFgIfChanged(obj.SafetySummaryLabel, [0.98, 0.50, 0.44]);
                    end
                end
            end

            % Verrouillage strict du bouton Exécuter tant que les 5 contrôles ne sont pas autorisés
            if isgraphics(obj.SendBtn)
                if verdict.IsAllowed
                    if ~strcmp(obj.SendBtn.Enable, 'on'), obj.SendBtn.Enable = 'on'; end
                    setBgIfChanged(obj.SendBtn, [0.13, 0.52, 0.30]);
                else
                    if ~strcmp(obj.SendBtn.Enable, 'off'), obj.SendBtn.Enable = 'off'; end
                    setBgIfChanged(obj.SendBtn, [0.22, 0.25, 0.30]);
                end
            end
        end

        function syncSafetyWidgetsFromGate(obj)
            if isempty(obj.SafeMaxVelSpinner) || ~isgraphics(obj.SafeMaxVelSpinner)
                return;
            end
            obj.IsUpdatingControls = true;
            sg = obj.SafetyGate;
            velCeil = max(1.0, max(obj.ModelSpec.VelocityLimitsRad));
            obj.SafeMaxVelSpinner.Limits = [0.10, velCeil];
            obj.SafeMaxVelSpinner.Value = min(velCeil, max(0.1, sg.MaxVelRadPerSec));
            obj.SafeMarginSpinner.Value = min(20.0, max(0.0, sg.SafetyMarginDeg));
            obj.SafeTableMmSpinner.Value = min(200, max(0, round(sg.TableClearanceMeters * 1000.0)));
            obj.SafeManipSpinner.Value = min(0.005, max(0.00001, sg.ManipulabilityMin));
            obj.SafeSelfColCheck.Value = logical(sg.EnableSelfCollisionCheck);
            obj.SafeTableCheck.Value = logical(sg.EnableTableCheck);
            if sg.BlockOnSingularity
                obj.SafeSingModeDropdown.Value = 'block';
            else
                obj.SafeSingModeDropdown.Value = 'warn';
            end
            obj.IsUpdatingControls = false;
        end

        function onSafetyWidgetsEdited(obj)
            if obj.IsUpdatingControls
                return;
            end
            obj.applySafetySettings( ...
                'MaxVelRadPerSec', double(obj.SafeMaxVelSpinner.Value), ...
                'SafetyMarginDeg', double(obj.SafeMarginSpinner.Value), ...
                'TableClearanceMm', double(obj.SafeTableMmSpinner.Value), ...
                'ManipulabilityMin', double(obj.SafeManipSpinner.Value), ...
                'EnableSelfCollision', logical(obj.SafeSelfColCheck.Value), ...
                'EnableTableCheck', logical(obj.SafeTableCheck.Value), ...
                'BlockOnSingularity', strcmp(char(obj.SafeSingModeDropdown.Value), 'block'));
        end

        function refreshLearnedListBox(obj)
            K = size(obj.LearnedWaypoints, 2);
            if ~isempty(obj.LearnSummaryLabel) && isgraphics(obj.LearnSummaryLabel)
                if K <= 1
                    ptWord = 'point enregistré';
                else
                    ptWord = 'points enregistrés';
                end
                setTextIfChanged(obj.LearnSummaryLabel, sprintf('MODE APPRENTISSAGE & SÉQUENCE (%d %s)', K, ptWord));
            end
            if isempty(obj.LearnListBox) || ~isgraphics(obj.LearnListBox)
                return;
            end
            if K == 0
                obj.LearnListBox.Items = {'(Aucun point : activez le mode apprentissage puis capturez vos poses)'};
                obj.LearnListBox.ItemsData = {0};
                return;
            end
            items = cell(1, K);
            itemsData = num2cell(1:K);
            for i = 1:K
                qi = obj.LearnedWaypoints(:, i);
                [~, tcpM] = obj.ModelSpec.forwardKinematics(qi);
                qDeg = rad2deg(qi);
                nShow = min(6, numel(qDeg));
                jTxt = strjoin(arrayfun(@(v) sprintf('%+.0f', v), qDeg(1:nShow), 'UniformOutput', false), ',');
                items{i} = sprintf('Pt %d | J=[%s]° | TCP=(%.0f, %.0f, %.0f) mm', ...
                    i, jTxt, tcpM(1)*1000, tcpM(2)*1000, tcpM(3)*1000);
            end
            obj.LearnListBox.Items = items;
            obj.LearnListBox.ItemsData = itemsData;
            obj.LearnListBox.Value = K;
        end

        function onDeleteSelectedWaypoint(obj)
            if isempty(obj.LearnedWaypoints) || isempty(obj.LearnListBox) || ~isgraphics(obj.LearnListBox)
                return;
            end
            sel = obj.LearnListBox.Value;
            if isnumeric(sel) && isscalar(sel) && sel >= 1
                obj.deleteLearnedWaypoint(sel);
            end
        end

        function onSimulateLearnedSequence(obj)
            try
                plan = obj.planLearnedSequence();
                obj.startPreviewAnimation();
                if plan.Verdict.IsAllowed
                    obj.setFooterStatus(sprintf('Simulation séquence (%d pts, %.1f s) : SafetyGate OK.', ...
                        size(obj.LearnedWaypoints, 2), plan.DurationSec), [0.98 0.74 0.35]);
                else
                    obj.setFooterStatus(sprintf('Simulation séquence bloquée : %s', plan.Verdict.SummaryFr), [0.98 0.45 0.45]);
                end
            catch ex
                obj.setFooterStatus(sprintf('Simulation séquence impossible : %s', ex.message), [0.98 0.45 0.45]);
            end
        end

        function onExecuteLearnedSequence(obj)
            try
                obj.executeLearnedSequence();
            catch ex
                obj.setFooterStatus(sprintf('Exécution séquence bloquée : %s', ex.message), [0.98 0.45 0.45]);
            end
        end

        function syncLearningModeButtons(obj)
            if ~isempty(obj.LearningToggleBtn) && isgraphics(obj.LearningToggleBtn)
                obj.LearningToggleBtn.Value = obj.IsLearningMode;
                if obj.IsLearningMode
                    obj.LearningToggleBtn.Text = 'Apprentissage : ON';
                    obj.LearningToggleBtn.BackgroundColor = [0.62 0.38 0.10];
                else
                    obj.LearningToggleBtn.Text = 'Apprentissage : OFF';
                    obj.LearningToggleBtn.BackgroundColor = [0.165 0.205 0.265];
                end
            end
            if ~isempty(obj.LearnModeTabBtn) && isgraphics(obj.LearnModeTabBtn)
                obj.LearnModeTabBtn.Value = obj.IsLearningMode;
                if obj.IsLearningMode
                    obj.LearnModeTabBtn.Text = 'Mode apprentissage : ON';
                    obj.LearnModeTabBtn.BackgroundColor = [0.62 0.38 0.10];
                else
                    obj.LearnModeTabBtn.Text = 'Mode apprentissage : OFF';
                    obj.LearnModeTabBtn.BackgroundColor = [0.165 0.205 0.265];
                end
            end
        end

        function configureJointWidgets(obj)
            N = min(6, obj.ModelSpec.NumJoints);
            limsDeg = rad2deg(obj.ModelSpec.JointLimitsRad(1:N, :));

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
            gax.XTick = [-1, 0, 1];
            gax.XTickLabel = {'Butée -', 'Milieu', 'Butée +'};
            gax.FontSize = 9;
            title(gax, 'Jauges Articulaires & Proximité Butées URDF', ...
                'Color', [0.90 0.94 0.99], 'FontSize', 10, 'FontWeight', 'bold');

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
                patch(gax, 'XData', [-1 1 1 -1], 'YData', [k-barH, k-barH, k+barH, k+barH], ...
                    'FaceColor', [0.14 0.18 0.25], 'EdgeColor', [0.26 0.33 0.43]);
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
                obj.GaugeValueLabels(k).FontColor = [0.88, 0.93, 0.98];
            end
            for k = (N + 1):6
                obj.GaugeValueLabels(k).Text = sprintf('J%d: inactif (%d DDL)', k, obj.ModelSpec.NumJoints);
                obj.GaugeValueLabels(k).FontColor = [0.46, 0.52, 0.60];
            end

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
                if max(abs(double(obj.GaugeBarPatches(k).FaceColor) - barCol)) > 1e-3
                    obj.GaugeBarPatches(k).FaceColor = barCol;
                end
                obj.GaugeMarkers(k).XData = uClamped;

                setTextIfChanged(obj.GaugeValueLabels(k), sprintf('J%d: %+6.1f° [%+.0f°..%+.0f°]', ...
                    k, qDeg(k), lo, hi));
                setFgIfChanged(obj.GaugeValueLabels(k), txtCol);
            end

            hist = obj.Buffer.recentHistory(10.0, 140);
            if ~isempty(hist.TimeRelSec)
                qHistDeg = rad2deg(hist.QReal(1:N, :));
                nPts = min(numel(hist.TimeRelSec), size(qHistDeg, 2));
                tPlot = hist.TimeRelSec(1:nPts);
                for k = 1:N
                    set(obj.JointCurveLines(k), 'XData', tPlot, 'YData', qHistDeg(k, 1:nPts));
                end
                obj.Renderer.updateRealTcpTrace(hist.TcpReal);
            end
        end

        function refreshBannerAndHealth(obj)
            streamStats = obj.Buffer.computeStreamStats(5.0, 50.0);
            rep = obj.Health.evaluate(streamStats);

            switch rep.GlobalLevel
                case 'OK'
                    bgCol = [0.11, 0.36, 0.23];
                    statusPrefix = 'ÉTAT : NOMINAL';
                case 'WARN'
                    bgCol = [0.56, 0.35, 0.08];
                    statusPrefix = 'ÉTAT : DÉGRADÉ';
                case 'ERROR'
                    bgCol = [0.60, 0.13, 0.14];
                    statusPrefix = 'ÉTAT : DÉFAUT SÉCURITÉ';
                otherwise
                    bgCol = [0.16, 0.25, 0.38];
                    statusPrefix = 'ÉTAT : RELECTURE HORS LIGNE';
            end

            if isgraphics(obj.HeaderBannerLabel)
                setBgIfChanged(obj.HeaderBannerLabel, bgCol);
                setTextIfChanged(obj.HeaderBannerLabel, sprintf('  %s  |  %s  |  %s  |  RTT : %s', ...
                    statusPrefix, rep.BannerText, rep.Stage3.Title, rep.RttText));
            end

            if isgraphics(obj.PerfBadgeLabel)
                memDelta = max(0.0, readMatlabMemoryMb() - obj.BaselineMemMb);
                latVal = obj.Health.MeanDisplayLatencyMs;
                if isfinite(latVal), latTxt = sprintf('%.0f ms', latVal); else, latTxt = 'N/A'; end
                setTextIfChanged(obj.PerfBadgeLabel, sprintf('%2.0f FPS | %4.1f ms/img | Lat. %s | +%0.0f Mo', ...
                    obj.Health.RenderFps, obj.Health.MeanRenderMs, latTxt, memDelta));
            end

            % Mise à jour différentielle des 4 cartes du synoptique passerelle (évite les IPC CEF redondants)
            stages = {rep.Stage1, rep.Stage2, rep.Stage3, rep.Stage4};
            for s = 1:4
                if ~isempty(obj.GwStagePanels) && isgraphics(obj.GwStagePanels(s))
                    st = stages{s};
                    setBgIfChanged(obj.GwStagePanels(s), stageLevelColor(st.Level));
                    setTextIfChanged(obj.GwStageTitleLabels(s), st.Title);
                    setTextIfChanged(obj.GwStageDetailLabels(s), st.Detail);
                end
            end
            if ~isempty(obj.GwRttSummaryLabel) && isgraphics(obj.GwRttSummaryLabel)
                if strcmp(obj.Mode, 'replay')
                    setTextIfChanged(obj.GwRttSummaryLabel, 'Mode : REPLAY | Hors ligne (0 DDS)');
                else
                    if isfinite(rep.LastRttMs)
                        rttShort = sprintf('%.1f ms', rep.LastRttMs);
                    else
                        rttShort = 'N/A';
                    end
                    setTextIfChanged(obj.GwRttSummaryLabel, sprintf('RTT: %s | Pertes: %.1f %% | Dom %d', ...
                        rttShort, streamStats.DropPct, obj.DomainID));
                end
            end
        end

        function updateDiagnosticsWidgets(obj)
            if isempty(obj.DiagRowLabels) || ~all(isgraphics(obj.DiagRowLabels))
                return;
            end
            diag = obj.Buffer.computeTrackingDiagnostics(12.0, deg2rad(1.0));
            N = min(6, obj.ModelSpec.NumJoints);

            if diag.HasCommand
                for j = 1:N
                    if isfinite(diag.SettlingTimeSec(j))
                        tsStr = sprintf('%5.2f s', diag.SettlingTimeSec(j));
                    else
                        tsStr = 'en cours';
                    end
                    obj.DiagRowLabels(j).Text = sprintf('Axe J%d | %+7.2f°   |  %6.2f°   |  %6.2f°   | %s', ...
                        j, diag.CurrentErrorDeg(j), diag.RmsErrorDeg(j), diag.MaxErrorDeg(j), tsStr);
                end
                for j = (N + 1):6
                    obj.DiagRowLabels(j).Text = sprintf('Axe J%d | inactif    |    N/A     |    N/A     |    N/A', j);
                end
                obj.DiagRowLabels(7).Text = sprintf('TCP 3D | Trace cyan | %6.1f mm  | %6.1f mm  | Pointillé', ...
                    diag.TcpRmsErrorMm, diag.TcpMaxErrorMm);
            end

            hist = obj.Buffer.recentHistory(10.0, 180);
            if ~isempty(hist.TimeRelSec) && any(isfinite(hist.ErrorRad(:)))
                errDeg = rad2deg(hist.ErrorRad(1:N, :));
                nErrPts = min(numel(hist.TimeRelSec), size(errDeg, 2));
                tErr = hist.TimeRelSec(1:nErrPts);
                for j = 1:N
                    set(obj.ErrorCurveLines(j), 'XData', tErr, 'YData', errDeg(j, 1:nErrPts));
                end
                for j = (N + 1):6
                    set(obj.ErrorCurveLines(j), 'XData', nan, 'YData', nan);
                end
            end

            st = obj.Buffer.computeStreamStats(8.0, 50.0);
            if ~isempty(st.PeriodsMs) && isgraphics(obj.HistBarHandle)
                edges = 0:2:50;
                counts = histcounts(min(49.9, max(0.1, st.PeriodsMs)), edges);
                obj.HistBarHandle.YData = counts;
                maxC = max([counts, 5]);
                obj.HistAxes.YLim = [0, ceil(maxC * 1.15)];
                if isfinite(st.P95PeriodMs)
                    p95Clamped = min(49.5, st.P95PeriodMs);
                    set(obj.HistP95Line, 'XData', [p95Clamped, p95Clamped], 'YData', [0, maxC * 1.1]);
                end
            end
        end

        function onCalibrateClicked(obj)
            if ~obj.HasConn
                obj.setFooterStatus('Calibration indisponible hors connexion ROS 2.', [0.98 0.65 0.35]);
                return;
            end
            [ok, msg] = obj.Conn.callCalibrate(5.0);
            if ok
                obj.setFooterStatus(['[CALIBRATION OK] ' msg], [0.55 0.92 0.72]);
            else
                obj.setFooterStatus(['[CALIBRATION REFUSÉE] ' msg], [0.98 0.52 0.45]);
            end
        end

        function [ok, msg] = onLearningModeToggled(obj, enableVal)
            enableFlag = logical(enableVal);
            if ~obj.HasConn
                obj.IsLearningMode = false;
                obj.syncLearningModeButtons();
                ok = false;
                msg = 'Mode apprentissage indisponible hors connexion ROS 2 (passer en MOCK ou LIVE).';
                obj.setFooterStatus(msg, [0.98 0.65 0.35]);
                return;
            end
            [ok, msg] = obj.Conn.callLearningMode(enableFlag, 3.0);
            if ok
                obj.IsLearningMode = enableFlag;
                obj.syncLearningModeButtons();
                if enableFlag
                    if strcmp(obj.Mode, 'mock')
                        obj.setFooterStatus('[APPRENTISSAGE ON] Déplacez les curseurs (Onglet 2) pour poser le bras en direct, puis capturez vos points (Onglet 4).', [0.98 0.78 0.30]);
                    else
                        obj.setFooterStatus('[APPRENTISSAGE ON] Moteurs relâchés : guidez le bras à la main puis capturez vos points dans l''Onglet 4.', [0.98 0.78 0.30]);
                    end
                else
                    obj.setFooterStatus(['[APPRENTISSAGE OFF] ' msg], [0.68 0.88 0.98]);
                end
            else
                obj.syncLearningModeButtons();
                obj.setFooterStatus(['[APPRENTISSAGE ERREUR] ' msg], [0.98 0.52 0.45]);
            end
        end

        function onToggleReplayPlay(obj)
            if ~strcmp(obj.Mode, 'replay')
                obj.switchMode('replay');
                return;
            end
            obj.Recorder.setPlaying(~obj.Recorder.IsPlaying);
            obj.syncPlayPauseButton();
        end

        function syncPlayPauseButton(obj)
            if ~isempty(obj.PlayPauseBtn) && isgraphics(obj.PlayPauseBtn)
                if strcmp(obj.Mode, 'replay') && obj.Recorder.IsPlaying
                    obj.PlayPauseBtn.Text = 'Pause';
                else
                    obj.PlayPauseBtn.Text = 'Lecture';
                end
            end
        end

        function onQuickSaveSession(obj)
            try
                res = obj.Recorder.saveFromBuffer(obj.Buffer, '', obj.Mode);
                if isgraphics(obj.ReplaySlider)
                    obj.ReplaySlider.Limits = [0, max(0.1, res.DurationSec)];
                end
                obj.setFooterStatus(sprintf('Vol exporté (%d pts, %.1fs) -> %s + .csv', ...
                    res.SampleCount, res.DurationSec, res.MatPath), [0.55 0.92 0.70]);
            catch ex
                obj.setFooterStatus(sprintf('Enregistrement impossible : %s', ex.message), [0.98 0.55 0.45]);
            end
        end

        function onLoadSessionDialog(obj)
            matlabClientDir = fileparts(fileparts(mfilename('fullpath')));
            recDir = fullfile(matlabClientDir, 'recordings');
            if ~isfolder(recDir), recDir = matlabClientDir; end
            [fName, fDir] = uigetfile({'*.mat;*.csv', 'Sessions NedTwin (*.mat, *.csv)'}, ...
                'Charger une session enregistrée', recDir);
            if isequal(fName, 0)
                return;
            end
            obj.loadReplaySession(fullfile(fDir, fName));
        end

        function onExportVideoDialog(obj)
            if strcmp(obj.Mode, 'replay')
                if ~obj.Recorder.HasSession
                    obj.setFooterStatus('Export vidéo impossible : aucune session chargée en mode REPLAY.', [0.98 0.72 0.34]);
                    return;
                end
            elseif isempty(obj.Buffer) || obj.Buffer.Count < 2
                obj.setFooterStatus('Export vidéo impossible : attendez au moins 2 échantillons dans le buffer.', [0.98 0.72 0.34]);
                return;
            end

            matlabClientDir = fileparts(fileparts(mfilename('fullpath')));
            recDir = fullfile(matlabClientDir, 'recordings');
            if ~isfolder(recDir), mkdir(recDir); end
            defaultFile = fullfile(recDir, sprintf('%s_nedtwin_demo.mp4', char(datetime('now', 'Format', 'yyyyMMdd_HHmmss'))));
            [fName, fDir] = uiputfile( ...
                {'*.mp4', 'Vidéo MPEG-4 (*.mp4)'; '*.gif', 'Animation GIF (*.gif)'}, ...
                'Exporter la session en vidéo', defaultFile);
            if isequal(fName, 0)
                return;
            end
            outPath = fullfile(fDir, fName);
            try
                obj.setFooterStatus('Export vidéo hors écran en cours (scène 3D)...', [0.74 0.86 0.98]);
                drawnow;
                vInfo = obj.exportBufferedSceneVideo(outPath);
                obj.setFooterStatus(sprintf('Vidéo exportée (%d images, %.1f Ko) : %s', ...
                    vInfo.FrameCount, vInfo.FileSizeBytes / 1024.0, vInfo.OutputPath), [0.55 0.92 0.70]);
            catch ex
                obj.setFooterStatus(sprintf('Échec export vidéo : %s', ex.message), [0.98 0.50 0.45]);
            end
        end

        function timerGuard = pauseRenderTimer(obj)
            wasRunning = ~isempty(obj.RenderTimer) && isvalid(obj.RenderTimer) ...
                && strcmp(obj.RenderTimer.Running, 'on');
            if wasRunning
                stop(obj.RenderTimer);
            end
            timerGuard = onCleanup(@() obj.resumeTimerIfNeeded(wasRunning));
        end

        function resumeTimerIfNeeded(obj, shouldResume)
            if shouldResume && ~obj.IsClosed && ~isempty(obj.RenderTimer) && isvalid(obj.RenderTimer) ...
                    && strcmp(obj.RenderTimer.Running, 'off')
                start(obj.RenderTimer);
            end
        end

        function restoreSceneToolbar(obj, prevVis)
            if ~isempty(prevVis) && ~obj.IsClosed && ~isempty(obj.SceneAxes) ...
                    && isgraphics(obj.SceneAxes) && ~isempty(obj.SceneAxes.Toolbar)
                try
                    obj.SceneAxes.Toolbar.Visible = prevVis;
                catch
                end
            end
        end

        function onReplaySliderScrubbed(obj, tSec)
            if ~strcmp(obj.Mode, 'replay')
                obj.switchMode('replay');
            end
            obj.Recorder.seek(double(tSec));
            [qR, dqR, qD, tCur] = obj.Recorder.stepPlayback(0.0, true);
            obj.Buffer.pushDirectSample(obj.Buffer.nowMonoSec(), qR, dqR, qD);
            obj.Renderer.updateRealPose(qR, true);
            if isgraphics(obj.ReplayTimeLabel)
                setTextIfChanged(obj.ReplayTimeLabel, sprintf('%05.2f / %05.2f s', tCur, obj.Recorder.DurationSec));
            end
        end

        function setFooterStatus(obj, txt, colorRgb)
            if ~isempty(obj.StatusFooterLabel) && isgraphics(obj.StatusFooterLabel)
                setTextIfChanged(obj.StatusFooterLabel, ['  ' char(txt)]);
                if nargin >= 3 && numel(colorRgb) == 3
                    setFgIfChanged(obj.StatusFooterLabel, colorRgb);
                end
            end
        end

        function applyLoadedModelSpec(obj, spec)
            obj.IsReconfiguring = true;
            reconfGuard = onCleanup(@() obj.clearReconfiguring());
            obj.ModelKey = spec.ModelKey;
            obj.ModelSpec = spec;
            obj.Buffer.setModelSpec(spec);
            obj.Planner.setModelSpec(spec);
            obj.SafetyGate.BlockOnSingularity = false;
            obj.LearnedWaypoints = zeros(spec.NumJoints, 0);
            obj.Renderer.setModel(spec);
            if ~isempty(obj.WorkspaceCheck) && isgraphics(obj.WorkspaceCheck) && obj.WorkspaceCheck.Value
                obj.Renderer.setShowWorkspaceEnvelope(true);
            end
            obj.configureJointWidgets();
            obj.configurePlannerBoundsAndPose(spec.NamedPoses.Observation);
            obj.syncSafetyWidgetsFromGate();
            obj.refreshLearnedListBox();
            obj.syncDropdownValue(obj.ModelDropdown, spec.ModelKey);
            obj.LastRenderedSeq = uint64(0);
            for r = 1:6
                if r <= spec.NumJoints
                    obj.DiagRowLabels(r).Text = sprintf('Axe J%d |    N/A     |    N/A     |    N/A     |    N/A', r);
                else
                    obj.DiagRowLabels(r).Text = sprintf('Axe J%d | inactif    |    N/A     |    N/A     |    N/A', r);
                end
            end
            obj.setFooterStatus(sprintf('Modèle actif : %s (%d DDL, %s)', ...
                spec.DisplayName, spec.NumJoints, spec.UrdfPath), [0.68 0.88 0.98]);
        end

        function onToggleWorkspaceEnvelope(obj, tf)
            visFlag = logical(tf);
            obj.Renderer.setShowWorkspaceEnvelope(visFlag);
            if visFlag
                cloud = obj.ModelSpec.getOrComputeWorkspaceCloud(2200, false);
                obj.setFooterStatus(sprintf( ...
                    'Enveloppe de travail affichée : portée max %.0f mm (cache local hors Git).', ...
                    cloud.ReachRadiusMaxMeters * 1000.0), [0.64 0.88 0.98]);
            else
                obj.setFooterStatus('Enveloppe de travail masquée.', [0.78 0.86 0.95]);
            end
        end

        function onSelectCustomUrdfDialog(obj)
            matlabClientDir = fileparts(fileparts(mfilename('fullpath')));
            urdfDir = fullfile(matlabClientDir, 'urdf');
            [fName, fDir] = uigetfile({'*.urdf;*.xml', 'Fichiers URDF (*.urdf, *.xml)'}, ...
                'Sélectionner un fichier URDF robotique', urdfDir);
            if isequal(fName, 0)
                obj.syncDropdownValue(obj.ModelDropdown, obj.ModelKey);
                return;
            end
            try
                obj.loadCustomUrdf(fullfile(fDir, fName), {});
            catch ex
                obj.syncDropdownValue(obj.ModelDropdown, obj.ModelKey);
                obj.setFooterStatus(sprintf('Échec chargement URDF : %s', ex.message), [0.98 0.45 0.45]);
            end
        end

        function syncDropdownValue(~, dd, val)
            if ~isempty(dd) && isgraphics(dd) && any(strcmp(dd.ItemsData, val)) && ~isequal(dd.Value, val)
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
%READMATLABMEMORYMB Lecture O(1) (< 0,05 ms) du WorkingSet processus sans parcourir la table virtuelle (évite le gel de memory()).
    persistent cachedProc
    try
        if ispc
            if isempty(cachedProc)
                cachedProc = System.Diagnostics.Process.GetCurrentProcess();
            else
                cachedProc.Refresh();
            end
            mb = double(cachedProc.WorkingSet64) / (1024.0 * 1024.0);
        else
            mb = 0.0;
        end
    catch
        mb = 0.0;
    end
end

function col = stageLevelColor(lvl)
    switch char(lvl)
        case 'OK'
            col = [0.12, 0.42, 0.26];
        case 'WARN'
            col = [0.62, 0.38, 0.08];
        case 'ERROR'
            col = [0.62, 0.14, 0.15];
        otherwise
            col = [0.22, 0.24, 0.36];
    end
end

function setTextIfChanged(h, newTxt)
    if ~strcmp(h.Text, newTxt)
        h.Text = newTxt;
    end
end

function setBgIfChanged(h, newCol)
    if max(abs(double(h.BackgroundColor) - double(newCol))) > 1e-3
        h.BackgroundColor = newCol;
    end
end

function setFgIfChanged(h, newCol)
    if max(abs(double(h.FontColor) - double(newCol))) > 1e-3
        h.FontColor = newCol;
    end
end

function s = singularityModeText(blockFlag)
    if blockFlag
        s = 'blocage strict';
    else
        s = 'avertissement';
    end
end
