classdef SceneRenderer < handle
%SCENERENDERER Moteur de rendu 3D temps réel multi-robots sur uiaxes pour NedTwin.
%
%   Superpose dans la même scène 3D (P0 + P1 + P2) :
%     1. Robot RÉEL (opaque, couleurs Niryo maillées STL) = dernier /joint_states.
%     2. Fantôme CONSIGNE (semi-transparent bleu, alpha=0.25) = dernière trajectoire envoyée.
%     3. Fantôme PRÉVISUALISATION (semi-transparent orange, alpha=0.35) = trajectoire préparée.
%     4. Traces 3D du TCP (trace réelle cyan vs trajectoire prévue pointillée) + trièdre cible IK.
%     5. Enveloppe de travail 3D précalculée (translucide, activable à la demande en P2).

    properties (SetAccess = private)
        Axes
        ModelSpec                   % nedtwin.RobotModelSpec courant
        ShowFrames logical = true
        ShowCmdGhost logical = false
        ShowPreviewGhost logical = false
        ShowWorkspace logical = false
    end

    properties (Access = private)
        FloorGroup
        RealBodyTfs                 % (B+1) x 1 hgtransform
        CmdBodyTfs                  % (B+1) x 1 hgtransform (fantôme bleu)
        PreviewBodyTfs              % (B+1) x 1 hgtransform (fantôme orange)
        BaseTriadGroup
        TcpTriadTf
        TargetIkTriadTf
        RealTcpLine
        PlannedTcpLine
        WorkspacePatch

        LastQReal double = []
        LastQCmd double = []
        LastQPreview double = []
    end

    methods
        function obj = SceneRenderer(targetAxes, modelSpec)
            if nargin < 1 || isempty(targetAxes) || ~isgraphics(targetAxes)
                error('nedtwin:SceneRenderer:InvalidAxes', 'Un objet uiaxes ou axes valide est requis.');
            end
            obj.Axes = targetAxes;
            obj.configureAxesStyle();
            if nargin >= 2 && ~isempty(modelSpec)
                obj.setModel(modelSpec);
            end
        end

        function setModel(obj, modelSpec)
            obj.ModelSpec = modelSpec;
            obj.LastQReal = [];
            obj.LastQCmd = [];
            obj.LastQPreview = [];
            obj.ShowCmdGhost = false;
            obj.ShowPreviewGhost = false;
            obj.ShowWorkspace = false;
            obj.rebuildScene();
        end

        function setShowFrames(obj, tf)
            obj.ShowFrames = logical(tf);
            visStr = onOffStr(obj.ShowFrames);
            if ~isempty(obj.BaseTriadGroup) && isgraphics(obj.BaseTriadGroup)
                obj.BaseTriadGroup.Visible = visStr;
            end
            if ~isempty(obj.TcpTriadTf) && isgraphics(obj.TcpTriadTf)
                obj.TcpTriadTf.Visible = visStr;
            end
        end

        function setCameraPreset(obj, presetName)
            ax = obj.Axes;
            if ~isgraphics(ax)
                return;
            end
            switch lower(char(string(presetName)))
                case {'iso', '3d'}
                    view(ax, 135, 24);
                case {'front', 'face'}
                    view(ax, 90, 12);
                case {'side', 'cote', 'côté'}
                    view(ax, 0, 12);
                case {'top', 'dessus'}
                    view(ax, 0, 90);
            end
        end

        function updated = updateRealPose(obj, qReal, forceUpdate)
            updated = false;
            if isempty(obj.ModelSpec) || isempty(obj.Axes) || ~isgraphics(obj.Axes)
                return;
            end
            if nargin < 3, forceUpdate = false; end
            qCol = double(qReal(:));
            if ~forceUpdate && ~isempty(obj.LastQReal) && numel(obj.LastQReal) == numel(qCol)
                if max(abs(qCol - obj.LastQReal)) < 1e-5
                    return;
                end
            end

            [Tbodies, ~, tcpTform] = obj.ModelSpec.forwardKinematics(qCol);
            applyTransforms(obj.RealBodyTfs, Tbodies, obj.ModelSpec.NumBodies);
            if ~isempty(obj.TcpTriadTf) && isgraphics(obj.TcpTriadTf)
                obj.TcpTriadTf.Matrix = tcpTform;
            end
            obj.LastQReal = qCol;
            updated = true;
        end

        function setCommandGhostPose(obj, qCmd, visibleFlag)
        %SETCOMMANDGHOSTPOSE Affiche ou masque le fantôme bleu (dernière consigne envoyée).
            if nargin < 3
                visibleFlag = true;
            end
            obj.ShowCmdGhost = logical(visibleFlag) && ~isempty(qCmd) && all(isfinite(qCmd(:)));
            setRigVisibility(obj.CmdBodyTfs, obj.ShowCmdGhost);
            if ~obj.ShowCmdGhost || isempty(obj.ModelSpec)
                return;
            end
            qCol = double(qCmd(:));
            if ~isempty(obj.LastQCmd) && numel(obj.LastQCmd) == numel(qCol) && max(abs(qCol - obj.LastQCmd)) < 1e-5
                return;
            end
            [Tbodies, ~] = obj.ModelSpec.forwardKinematics(qCol);
            applyTransforms(obj.CmdBodyTfs, Tbodies, obj.ModelSpec.NumBodies);
            obj.LastQCmd = qCol;
        end

        function setPreviewGhostPose(obj, qPreview, visibleFlag)
        %SETPREVIEWGHOSTPOSE Affiche ou anime le fantôme orange (trajectoire avant envoi).
            if nargin < 3
                visibleFlag = true;
            end
            obj.ShowPreviewGhost = logical(visibleFlag) && ~isempty(qPreview) && all(isfinite(qPreview(:)));
            setRigVisibility(obj.PreviewBodyTfs, obj.ShowPreviewGhost);
            if ~obj.ShowPreviewGhost || isempty(obj.ModelSpec)
                return;
            end
            qCol = double(qPreview(:));
            if ~isempty(obj.LastQPreview) && numel(obj.LastQPreview) == numel(qCol) && max(abs(qCol - obj.LastQPreview)) < 1e-5
                return;
            end
            [Tbodies, ~] = obj.ModelSpec.forwardKinematics(qCol);
            applyTransforms(obj.PreviewBodyTfs, Tbodies, obj.ModelSpec.NumBodies);
            obj.LastQPreview = qCol;
        end

        function setTargetTriadPose(obj, Tgoal, visibleFlag)
            if isempty(obj.TargetIkTriadTf) || ~isgraphics(obj.TargetIkTriadTf)
                return;
            end
            if nargin < 3, visibleFlag = true; end
            if visibleFlag && isequal(size(Tgoal), [4 4]) && all(isfinite(Tgoal(:)))
                obj.TargetIkTriadTf.Matrix = double(Tgoal);
                obj.TargetIkTriadTf.Visible = 'on';
            else
                obj.TargetIkTriadTf.Visible = 'off';
            end
        end

        function updateRealTcpTrace(obj, realTcpMat)
        %UPDATEREALTCPTRACE Met uniquement à jour la trace 3D réelle (cyan) sans toucher à la trace prévue.
            if ~isempty(obj.RealTcpLine) && isgraphics(obj.RealTcpLine)
                if nargin >= 2 && ~isempty(realTcpMat) && size(realTcpMat, 1) == 3
                    obj.RealTcpLine.XData = realTcpMat(1, :);
                    obj.RealTcpLine.YData = realTcpMat(2, :);
                    obj.RealTcpLine.ZData = realTcpMat(3, :);
                else
                    obj.RealTcpLine.XData = nan;
                    obj.RealTcpLine.YData = nan;
                    obj.RealTcpLine.ZData = nan;
                end
            end
        end

        function updateTcpTraces(obj, realTcpMat, plannedTcpMat)
        %UPDATETCPTRACES Met à jour la trace 3D réelle (cyan) et la trace prévue/consigne (pointillé).
            obj.updateRealTcpTrace(realTcpMat);
            if nargin >= 3 && ~isempty(obj.PlannedTcpLine) && isgraphics(obj.PlannedTcpLine)
                if ~isempty(plannedTcpMat) && size(plannedTcpMat, 1) == 3
                    obj.PlannedTcpLine.XData = plannedTcpMat(1, :);
                    obj.PlannedTcpLine.YData = plannedTcpMat(2, :);
                    obj.PlannedTcpLine.ZData = plannedTcpMat(3, :);
                else
                    obj.PlannedTcpLine.XData = nan;
                    obj.PlannedTcpLine.YData = nan;
                    obj.PlannedTcpLine.ZData = nan;
                end
            end
        end

        function prewarmGhostBuffers(obj)
        %PREWARMGHOSTBUFFERS Force le téléversement initial des maillages fantômes vers WebGL au démarrage.
            if isempty(obj.ModelSpec) || isempty(obj.Axes) || ~isgraphics(obj.Axes)
                return;
            end
            q0 = obj.ModelSpec.HomeConfig;
            obj.setCommandGhostPose(q0, true);
            obj.setPreviewGhostPose(q0, true);
            drawnow limitrate;
            obj.setCommandGhostPose([], false);
            obj.setPreviewGhostPose([], false);
        end

        function setShowWorkspaceEnvelope(obj, tf)
        %SETSHOWWORKSPACEENVELOPE Active/masque l'enveloppe de travail 3D mise en cache (.mat hors Git).
            obj.ShowWorkspace = logical(tf);
            if obj.ShowWorkspace && (isempty(obj.WorkspacePatch) || ~isgraphics(obj.WorkspacePatch))
                cloud = obj.ModelSpec.getOrComputeWorkspaceCloud(2200, false);
                obj.WorkspacePatch = patch('Parent', obj.Axes, ...
                    'Faces', double(cloud.BoundaryFaces), ...
                    'Vertices', double(cloud.Points), ...
                    'FaceColor', [0.16, 0.72, 0.92], ...
                    'FaceAlpha', 0.10, ...
                    'EdgeColor', [0.22, 0.78, 0.96], ...
                    'EdgeAlpha', 0.14, ...
                    'FaceLighting', 'none', ...
                    'HitTest', 'off', ...
                    'PickableParts', 'none');
            end
            if ~isempty(obj.WorkspacePatch) && isgraphics(obj.WorkspacePatch)
                obj.WorkspacePatch.Visible = onOffStr(obj.ShowWorkspace);
            end
        end
    end

    methods (Access = private)
        function configureAxesStyle(obj)
            ax = obj.Axes;
            cla(ax, 'reset');
            hold(ax, 'on');
            ax.Color = [0.075, 0.098, 0.135];
            ax.XColor = [0.62, 0.68, 0.76];
            ax.YColor = [0.62, 0.68, 0.76];
            ax.ZColor = [0.62, 0.68, 0.76];
            ax.GridColor = [0.28, 0.34, 0.44];
            ax.GridAlpha = 0.35;
            ax.Box = 'off';
            ax.Projection = 'perspective';
            grid(ax, 'on');
            xlabel(ax, 'X (m)');
            ylabel(ax, 'Y (m)');
            zlabel(ax, 'Z (m)');
            ax.DataAspectRatio = [1 1 1];
            ax.DataAspectRatioMode = 'manual';
            view(ax, 135, 24);
        end

        function rebuildScene(obj)
            ax = obj.Axes;
            cla(ax);
            hold(ax, 'on');
            obj.WorkspacePatch = [];

            spec = obj.ModelSpec;
            reachLim = 0.55;
            zMax = 0.66;
            if strcmp(spec.ModelKey, 'ur5e')
                reachLim = 0.95;
                zMax = 1.05;
            elseif strcmp(spec.ModelKey, 'custom')
                [~, tcp0] = spec.forwardKinematics(spec.HomeConfig);
                estSpan = max([norm(tcp0(1:2)) + 0.25, tcp0(3) + 0.15, 0.55]);
                reachLim = min(2.0, max(0.50, round(estSpan * 1.15, 2)));
                zMax = min(2.2, max(0.65, round((max(tcp0(3), 0.45) + 0.22), 2)));
            end
            ax.XLim = [-reachLim, reachLim];
            ax.YLim = [-reachLim, reachLim];
            ax.ZLim = [-0.04, zMax];
            ax.XLimMode = 'manual';
            ax.YLimMode = 'manual';
            ax.ZLimMode = 'manual';
            ax.DataAspectRatio = [1 1 1];

            light(ax, 'Position', [0.9, -1.0, 1.5], 'Style', 'infinite', 'Color', [1.00, 0.98, 0.94]);
            light(ax, 'Position', [-1.1, 0.9, 0.6], 'Style', 'infinite', 'Color', [0.42, 0.50, 0.64]);

            obj.FloorGroup = obj.buildFloorGrid(ax, reachLim);

            % 1. Robot RÉEL (opaque, couleurs fidèles par corps)
            obj.RealBodyTfs = buildRobotRig(ax, spec, [], 1.0, 'on');
            % 2. Fantôme CONSIGNE (bleu semi-transparent, pré-initialisé puis masqué après montage WebGL)
            obj.CmdBodyTfs = buildRobotRig(ax, spec, [0.16, 0.58, 0.98], 0.25, 'off');
            % 3. Fantôme PRÉVISUALISATION (orange semi-transparent, animé avant envoi)
            obj.PreviewBodyTfs = buildRobotRig(ax, spec, [0.98, 0.54, 0.12], 0.34, 'off');

            % Traces 3D du TCP (réelle continue + prévue/consigne pointillée)
            obj.RealTcpLine = line('Parent', ax, 'XData', nan, 'YData', nan, 'ZData', nan, ...
                'Color', [0.18, 0.90, 0.78], 'LineWidth', 1.8, 'HitTest', 'off', 'PickableParts', 'none');
            obj.PlannedTcpLine = line('Parent', ax, 'XData', nan, 'YData', nan, 'ZData', nan, ...
                'Color', [0.98, 0.64, 0.20], 'LineStyle', '--', 'LineWidth', 1.8, ...
                'HitTest', 'off', 'PickableParts', 'none');

            visStr = onOffStr(obj.ShowFrames);
            obj.BaseTriadGroup = buildTriadGraphics(ax, 0.09, 2.2, visStr);
            obj.TcpTriadTf = hgtransform('Parent', ax, 'Visible', visStr, 'HitTest', 'off', 'PickableParts', 'none');
            buildTriadGraphics(obj.TcpTriadTf, 0.075, 2.0, 'on');

            obj.TargetIkTriadTf = hgtransform('Parent', ax, 'Visible', 'off', 'HitTest', 'off', 'PickableParts', 'none');
            buildTriadGraphics(obj.TargetIkTriadTf, 0.085, 2.6, 'on');

            title(ax, sprintf('%s  |  Réel (STL)  -  Consigne (Bleu)  -  Simulation (Orange)', ...
                spec.DisplayName), 'Color', [0.88, 0.92, 0.97], 'FontSize', 11, 'FontWeight', 'bold');

            obj.updateRealPose(spec.HomeConfig, true);
        end

        function grp = buildFloorGrid(~, ax, lim)
            grp = hggroup('Parent', ax, 'HitTest', 'off', 'PickableParts', 'none');
            patch('Parent', grp, ...
                'Faces', [1 2 3 4], ...
                'Vertices', [-lim -lim -0.001; lim -lim -0.001; lim lim -0.001; -lim lim -0.001], ...
                'FaceColor', [0.11, 0.14, 0.19], ...
                'FaceAlpha', 0.88, ...
                'EdgeColor', [0.25, 0.32, 0.42], ...
                'FaceLighting', 'none', ...
                'HitTest', 'off', 'PickableParts', 'none');

            step = 0.10;
            ticks = -floor(lim / step) * step : step : floor(lim / step) * step;
            nT = numel(ticks);
            xLines = nan(1, 3 * nT * 2);
            yLines = nan(1, 3 * nT * 2);
            zLines = zeros(1, 3 * nT * 2);
            ptr = 1;
            for k = 1:nT
                v = ticks(k);
                xLines(ptr:ptr+2) = [v, v, NaN];
                yLines(ptr:ptr+2) = [-lim, lim, NaN];
                ptr = ptr + 3;
                xLines(ptr:ptr+2) = [-lim, lim, NaN];
                yLines(ptr:ptr+2) = [v, v, NaN];
                ptr = ptr + 3;
            end
            line('Parent', grp, 'XData', xLines, 'YData', yLines, 'ZData', zLines, ...
                'Color', [0.22, 0.28, 0.37], 'LineWidth', 0.7, 'HitTest', 'off', 'PickableParts', 'none');

            rNom = min(lim * 0.82, 0.44 + 0.41 * (lim > 0.7));
            th = linspace(0, 2*pi, 96);
            line('Parent', grp, 'XData', rNom * cos(th), 'YData', rNom * sin(th), 'ZData', zeros(size(th)), ...
                'Color', [0.19, 0.66, 0.87], 'LineStyle', '--', 'LineWidth', 1.0, ...
                'HitTest', 'off', 'PickableParts', 'none');
        end
    end
end

function tfs = buildRobotRig(ax, spec, overrideColor, alphaVal, initVis)
    B = spec.NumBodies;
    tfs = gobjects(B + 1, 1);
    for idx = 1:(B + 1)
        hTf = hgtransform('Parent', ax, 'Visible', initVis, 'HitTest', 'off', 'PickableParts', 'none');
        tfs(idx) = hTf;
        vm = spec.VisualMeshes(idx);
        if vm.HasMesh && ~isempty(vm.Faces) && ~isempty(vm.Vertices)
            if isempty(overrideColor)
                fCol = vm.Color;
            else
                fCol = overrideColor;
            end
            patch('Parent', hTf, ...
                'Faces', vm.Faces, ...
                'Vertices', vm.Vertices, ...
                'FaceColor', fCol, ...
                'FaceAlpha', alphaVal, ...
                'EdgeColor', 'none', ...
                'FaceLighting', 'gouraud', ...
                'AmbientStrength', 0.44, ...
                'DiffuseStrength', 0.74, ...
                'SpecularStrength', 0.28, ...
                'SpecularExponent', 20, ...
                'BackFaceLighting', 'reverselit', ...
                'HitTest', 'off', ...
                'PickableParts', 'none');
        end
    end
end

function applyTransforms(tfs, Tbodies, B)
    for i = 1:B
        hTf = tfs(i);
        if isgraphics(hTf)
            hTf.Matrix = Tbodies(:, :, i);
        end
    end
end

function setRigVisibility(tfs, visFlag)
    if isempty(tfs)
        return;
    end
    visStr = onOffStr(visFlag);
    for i = 1:numel(tfs)
        if isgraphics(tfs(i)) && ~strcmp(tfs(i).Visible, visStr)
            tfs(i).Visible = visStr;
        end
    end
end

function grp = buildTriadGraphics(parentObj, axisLen, lineW, visStr)
    grp = hggroup('Parent', parentObj, 'Visible', visStr, 'HitTest', 'off', 'PickableParts', 'none');
    line('Parent', grp, 'XData', [0 axisLen], 'YData', [0 0], 'ZData', [0 0], ...
        'Color', [0.95 0.26 0.26], 'LineWidth', lineW, 'HitTest', 'off', 'PickableParts', 'none');
    line('Parent', grp, 'XData', [0 0], 'YData', [0 axisLen], 'ZData', [0 0], ...
        'Color', [0.22 0.88 0.42], 'LineWidth', lineW, 'HitTest', 'off', 'PickableParts', 'none');
    line('Parent', grp, 'XData', [0 0], 'YData', [0 0], 'ZData', [0 axisLen], ...
        'Color', [0.26 0.58 0.98], 'LineWidth', lineW, 'HitTest', 'off', 'PickableParts', 'none');
end

function s = onOffStr(flag)
    if flag
        s = 'on';
    else
        s = 'off';
    end
end
