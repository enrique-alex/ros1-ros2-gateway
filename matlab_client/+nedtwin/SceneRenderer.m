classdef SceneRenderer < handle
%SCENERENDERER Moteur de rendu 3D temps réel sur uiaxes pour NedTwin.
%
%   Caractéristiques :
%     - Maillages STL fidèles aux couleurs Niryo Ned / Ned 2 (ou UR5e / URDF générique).
%     - Éclairage studio double source (Gouraud + matériau métallique doux), sol quadrillé Z=0,
%       cercle de portée nominale, anticrénelage et repères base/TCP optionnels.
%     - Mise à jour O(B) directe des matrices 4x4 hgtransform (zéro appel lent show() par trame),
%       boîte englobante verrouillée manuellement (DataAspectRatio=[1 1 1]) et HitTest='off'
%       sur les maillages pour maintenir < 15 ms/image à 30 FPS.

    properties (SetAccess = private)
        Axes                        % uiaxes ou axes cible
        ModelSpec                   % nedtwin.RobotModelSpec courant
        ShowFrames logical = true
    end

    properties (Access = private)
        FloorGroup
        RealBodyTfs                 % (B+1) x 1 hgtransform
        RealPatches                 % Cell array des patchs du robot réel
        BaseTriadGroup
        TcpTriadTf                  % hgtransform du repère outil (TCP)
        LastQReal double = []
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
        %SETMODEL Charge ou remplace à chaud le modèle 3D sans recréer l'axe.
            obj.ModelSpec = modelSpec;
            obj.LastQReal = [];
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
        %UPDATEREALPOSE Met à jour les matrices hgtransform du robot réel si la pose a changé.
            updated = false;
            if isempty(obj.ModelSpec) || isempty(obj.Axes) || ~isgraphics(obj.Axes)
                return;
            end
            if nargin < 3
                forceUpdate = false;
            end
            qCol = double(qReal(:));
            if ~forceUpdate && ~isempty(obj.LastQReal) && numel(obj.LastQReal) == numel(qCol)
                if max(abs(qCol - obj.LastQReal)) < 1e-5
                    return;
                end
            end

            [Tbodies, ~, tcpTform] = obj.ModelSpec.forwardKinematics(qCol);
            B = obj.ModelSpec.NumBodies;
            for i = 1:B
                hTf = obj.RealBodyTfs(i);
                if isgraphics(hTf)
                    hTf.Matrix = Tbodies(:, :, i);
                end
            end
            if ~isempty(obj.TcpTriadTf) && isgraphics(obj.TcpTriadTf)
                obj.TcpTriadTf.Matrix = tcpTform;
            end
            obj.LastQReal = qCol;
            updated = true;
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

            spec = obj.ModelSpec;
            reachLim = 0.55;
            zMax = 0.66;
            if strcmp(spec.ModelKey, 'ur5e')
                reachLim = 0.95;
                zMax = 1.05;
            end
            ax.XLim = [-reachLim, reachLim];
            ax.YLim = [-reachLim, reachLim];
            ax.ZLim = [-0.04, zMax];
            ax.XLimMode = 'manual';
            ax.YLimMode = 'manual';
            ax.ZLimMode = 'manual';
            ax.DataAspectRatio = [1 1 1];

            % Éclairage studio double source (clé chaude + débouchage froid)
            light(ax, 'Position', [0.9, -1.0, 1.5], 'Style', 'infinite', 'Color', [1.00, 0.98, 0.94]);
            light(ax, 'Position', [-1.1, 0.9, 0.6], 'Style', 'infinite', 'Color', [0.42, 0.50, 0.64]);

            % Sol quadrillé Z = 0 (plan de table de sécurité)
            obj.FloorGroup = obj.buildFloorGrid(ax, reachLim);

            % Construction de l'arbre hgtransform du robot réel
            B = spec.NumBodies;
            obj.RealBodyTfs = gobjects(B + 1, 1);
            obj.RealPatches = cell(B + 1, 1);
            for idx = 1:(B + 1)
                hTf = hgtransform('Parent', ax, 'HitTest', 'off', 'PickableParts', 'none');
                obj.RealBodyTfs(idx) = hTf;
                vm = spec.VisualMeshes(idx);
                if vm.HasMesh && ~isempty(vm.Faces) && ~isempty(vm.Vertices)
                    hp = patch('Parent', hTf, ...
                        'Faces', vm.Faces, ...
                        'Vertices', vm.Vertices, ...
                        'FaceColor', vm.Color, ...
                        'FaceAlpha', 1.0, ...
                        'EdgeColor', 'none', ...
                        'FaceLighting', 'gouraud', ...
                        'AmbientStrength', 0.42, ...
                        'DiffuseStrength', 0.76, ...
                        'SpecularStrength', 0.30, ...
                        'SpecularExponent', 20, ...
                        'BackFaceLighting', 'reverselit', ...
                        'HitTest', 'off', ...
                        'PickableParts', 'none');
                    obj.RealPatches{idx} = hp;
                end
            end

            % Repères optionnels (Base Z=0 + TCP mobile)
            visStr = onOffStr(obj.ShowFrames);
            obj.BaseTriadGroup = buildTriadGraphics(ax, 0.09, 2.2, visStr);
            obj.TcpTriadTf = hgtransform('Parent', ax, 'Visible', visStr, 'HitTest', 'off', 'PickableParts', 'none');
            buildTriadGraphics(obj.TcpTriadTf, 0.075, 2.0, 'on');

            title(ax, sprintf('%s — Scène 3D Temps Réel (%s)', ...
                spec.DisplayName, ternaryLabel(spec.UsesStlMeshes, 'Maillage STL', 'Primitives URDF')), ...
                'Color', [0.88, 0.92, 0.97], 'FontWeight', 'bold');

            obj.updateRealPose(spec.HomeConfig, true);
        end

        function grp = buildFloorGrid(~, ax, lim)
            grp = hggroup('Parent', ax, 'HitTest', 'off', 'PickableParts', 'none');
            % Dalle de table subtile à Z = 0
            patch('Parent', grp, ...
                'Faces', [1 2 3 4], ...
                'Vertices', [-lim -lim -0.001; lim -lim -0.001; lim lim -0.001; -lim lim -0.001], ...
                'FaceColor', [0.11, 0.14, 0.19], ...
                'FaceAlpha', 0.88, ...
                'EdgeColor', [0.25, 0.32, 0.42], ...
                'FaceLighting', 'none', ...
                'HitTest', 'off', 'PickableParts', 'none');

            % Quadrillage métrique tous les 10 cm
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

            % Cercle de portée nominale (0,44 m sur Ned / Ned 2, 0,85 m sur UR5e)
            rNom = min(lim * 0.82, 0.44 + 0.41 * (lim > 0.7));
            th = linspace(0, 2*pi, 96);
            line('Parent', grp, 'XData', rNom * cos(th), 'YData', rNom * sin(th), 'ZData', zeros(size(th)), ...
                'Color', [0.19, 0.66, 0.87], 'LineStyle', '--', 'LineWidth', 1.0, ...
                'HitTest', 'off', 'PickableParts', 'none');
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

function out = ternaryLabel(cond, a, b)
    if cond
        out = a;
    else
        out = b;
    end
end
