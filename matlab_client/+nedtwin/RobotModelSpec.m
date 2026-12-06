classdef RobotModelSpec < handle
%ROBOTMODELSPEC Spécification cinématique, géométrique et sécuritaire d'un robot pour NedTwin.
%
%   Charge et normalise de manière paramétrable :
%     - 'ned'    : Niryo Ned 1 (STL synchronisés depuis _refs si présents, sinon primitives URDF)
%     - 'ned2'   : Niryo Ned 2 (STL avec rotations RPY propres à Ned 2, sinon primitives URDF)
%     - 'ur5e'   : Universal Robots UR5e (loadrobot, démonstration de généricité Couche 1)
%     - 'custom' : Tout fichier URDF externe avec mappage configurable des noms d'axes
%
%   Pré-extrait la chaîne cinématique directe (JointToParentTransform, axe, ChildToJointTransform)
%   afin que StateBuffer et SceneRenderer calculent toutes les poses 4x4 en < 0,05 ms sans
%   appel OOP getTransform() dans la boucle temps réel à 30 FPS.

    properties (SetAccess = private)
        ModelKey char = 'ned'
        DisplayName char = 'Niryo Ned'
        UrdfPath char = ''
        UsesStlMeshes logical = false
        Tree                     % rigidBodyTree (DataFormat = 'column')
        NumJoints double = 6
        UrdfJointNames cell = {} % Noms des axes mobiles dans le rigidBodyTree (Nx1)
        RosJointNames cell = {}  % Noms attendus sur /joint_states (Nx1)
        JointLimitsRad double    % Nx2 [min, max] issues de l'URDF
        ConservativeLimitsRad double % Nx2 (intersection Ned1/Ned2 si applicable)
        VelocityLimitsRad double % Nx1 rad/s issues de l'URDF
        DefaultMaxVelRad double = 1.0
        SafetyMarginDeg double = 2.0
        HomeConfig double        % Nx1 rad
        NamedPoses struct        % Poses nommées (Zero, Repos, Observation, Vertical)
        EndEffectorName char = 'tool_link'

        % Chaîne cinématique rapide (pré-extraite topologiquement)
        NumBodies double = 0
        BodyNames cell = {}
        ParentBodyIdx double     % 1xB (0 = Base)
        JointConfigIdx double    % 1xB (0 = fixe, 1..N = indice dans q)
        JointTypeCode double     % 1xB (0 = fixe, 1 = revolute, 2 = prismatic)
        JointAxis double         % 3xB
        TJointToParent double    % 4x4xB
        TChildToJoint double     % 4x4xB
        EndEffectorBodyIdx double = 1

        % Maillages visuels par corps (1..B + Base à l'indice B+1)
        VisualMeshes struct
        % Matrice booléenne (B+1)x(B+1) : true = paire d'auto-collision à contrôler (issue du SRDF)
        SelfCollisionCheckMask logical
        % Seuil de manipulabilité de Yoshikawa en dessous duquel SafetyGate signale une singularité
        ManipulabilityMin double = 0.0012
    end

    methods (Static)
        function spec = load(modelKey, varargin)
        %LOAD Charge un modèle robot ('ned' | 'ned2' | 'ur5e' | 'custom').
            p = inputParser;
            addRequired(p, 'modelKey', @(x) ischar(x) || isstring(x));
            addParameter(p, 'UrdfPath', '', @(x) ischar(x) || isstring(x));
            addParameter(p, 'RosJointNames', {}, @(x) iscellstr(x) || isstring(x) || isempty(x));
            addParameter(p, 'AutoSyncMeshes', true, @(x) islogical(x) || isnumeric(x));
            addParameter(p, 'ConservativeNedLimits', false, @(x) islogical(x) || isnumeric(x));
            addParameter(p, 'SafetyMarginDeg', 2.0, @(x) isnumeric(x) && isscalar(x) && x >= 0);
            parse(p, modelKey, varargin{:});

            spec = nedtwin.RobotModelSpec( ...
                lower(char(strtrim(string(p.Results.modelKey)))), ...
                char(string(p.Results.UrdfPath)), ...
                p.Results.RosJointNames, ...
                logical(p.Results.AutoSyncMeshes), ...
                logical(p.Results.ConservativeNedLimits), ...
                double(p.Results.SafetyMarginDeg));
        end
    end

    methods
        function obj = RobotModelSpec(modelKey, customUrdfPath, customRosJoints, autoSync, conservativeNed, marginDeg)
            if nargin < 1 || isempty(modelKey)
                modelKey = 'ned';
            end
            if nargin < 2, customUrdfPath = ''; end
            if nargin < 3, customRosJoints = {}; end
            if nargin < 4, autoSync = true; end
            if nargin < 5, conservativeNed = false; end
            if nargin < 6, marginDeg = 2.0; end

            obj.ModelKey = lower(char(modelKey));
            obj.SafetyMarginDeg = double(marginDeg);

            matlabClientDir = fileparts(fileparts(mfilename('fullpath')));
            urdfDir = fullfile(matlabClientDir, 'urdf');

            switch obj.ModelKey
                case {'ned', 'ned1'}
                    obj.ModelKey = 'ned';
                    obj.DisplayName = 'Niryo Ned (6 DDL)';
                    stlUrdf = fullfile(urdfDir, 'meshes', 'ned', 'niryo_ned_stl.urdf');
                    if ~isfile(stlUrdf) && autoSync
                        obj.tryAutoSyncStl(urdfDir, 'ned');
                    end
                    if isfile(stlUrdf)
                        obj.UrdfPath = stlUrdf;
                        obj.UsesStlMeshes = true;
                    else
                        obj.UrdfPath = fullfile(urdfDir, 'niryo_ned.urdf');
                        obj.UsesStlMeshes = false;
                    end
                    obj.Tree = importrobot(obj.UrdfPath, 'DataFormat', 'column');
                    obj.ManipulabilityMin = 0.00035;

                case 'ned2'
                    obj.DisplayName = 'Niryo Ned 2 (6 DDL)';
                    stlUrdf = fullfile(urdfDir, 'meshes', 'ned2', 'niryo_ned2_stl.urdf');
                    if ~isfile(stlUrdf) && autoSync
                        obj.tryAutoSyncStl(urdfDir, 'ned2');
                    end
                    if isfile(stlUrdf)
                        obj.UrdfPath = stlUrdf;
                        obj.UsesStlMeshes = true;
                    else
                        obj.UrdfPath = fullfile(urdfDir, 'niryo_ned2.urdf');
                        obj.UsesStlMeshes = false;
                    end
                    obj.Tree = importrobot(obj.UrdfPath, 'DataFormat', 'column');
                    obj.ManipulabilityMin = 0.00035;

                case 'ur5e'
                    obj.DisplayName = 'Universal Robots UR5e (Générique)';
                    obj.UrdfPath = 'loadrobot:universalUR5e';
                    obj.Tree = loadrobot('universalUR5e', 'DataFormat', 'column');
                    obj.UsesStlMeshes = true;
                    obj.ManipulabilityMin = 0.0020;
                    if isempty(customRosJoints)
                        % Mappage automatique des 6 axes /joint_states de la passerelle vers l'UR5e
                        customRosJoints = {'joint_1'; 'joint_2'; 'joint_3'; 'joint_4'; 'joint_5'; 'joint_6'};
                    end

                case 'custom'
                    if isempty(customUrdfPath) || ~isfile(customUrdfPath)
                        error('nedtwin:RobotModelSpec:MissingUrdf', ...
                            'Chemin URDF introuvable pour le mode custom : "%s".', customUrdfPath);
                    end
                    obj.UrdfPath = customUrdfPath;
                    [~, fName] = fileparts(customUrdfPath);
                    obj.DisplayName = sprintf('URDF Générique (%s)', fName);
                    obj.Tree = importrobot(customUrdfPath, 'DataFormat', 'column');
                    obj.UsesStlMeshes = contains(fileread(customUrdfPath), '<mesh', 'IgnoreCase', true);
                    obj.ManipulabilityMin = 0.00010;

                otherwise
                    error('nedtwin:RobotModelSpec:UnknownModel', ...
                        'Modèle robot "%s" non reconnu. Valeurs valides : ned, ned2, ur5e, custom.', obj.ModelKey);
            end

            obj.extractKinematicChain();
            obj.configureJointMappingAndLimits(customRosJoints, conservativeNed);
            obj.extractVisualMeshes(urdfDir);
            obj.configureSelfCollisionMask();
            obj.configureNamedPoses();
        end

        function [Tbodies, tcpPos, tcpTform] = forwardKinematics(obj, q)
        %FORWARDKINEMATICS Calcule en < 0,05 ms les poses monde 4x4 de tous les corps + TCP.
            qCol = double(q(:));
            B = obj.NumBodies;
            Tbodies = repmat(eye(4), 1, 1, B);

            for i = 1:B
                jCode = obj.JointTypeCode(i);
                if jCode == 0
                    Tstep = obj.TJointToParent(:, :, i) * obj.TChildToJoint(:, :, i);
                elseif jCode == 1
                    theta = qCol(obj.JointConfigIdx(i));
                    u = obj.JointAxis(:, i);
                    R = axangToRot3(u, theta);
                    Tm = [R, [0; 0; 0]; 0 0 0 1];
                    Tstep = obj.TJointToParent(:, :, i) * Tm * obj.TChildToJoint(:, :, i);
                else
                    d = qCol(obj.JointConfigIdx(i));
                    u = obj.JointAxis(:, i);
                    Tm = [eye(3), u * d; 0 0 0 1];
                    Tstep = obj.TJointToParent(:, :, i) * Tm * obj.TChildToJoint(:, :, i);
                end

                pIdx = obj.ParentBodyIdx(i);
                if pIdx == 0
                    Tbodies(:, :, i) = Tstep;
                else
                    Tbodies(:, :, i) = Tbodies(:, :, pIdx) * Tstep;
                end
            end

            tcpTform = Tbodies(:, :, obj.EndEffectorBodyIdx);
            tcpPos = tcpTform(1:3, 4);
        end

        function [qMapped, matchedCount] = mapFromRosJointState(obj, msgNames, msgPositions, fallbackPrevQ)
        %MAPFROMROSJOINTSTATE Aligne un vecteur /joint_states sur l'ordre interne du modèle.
            N = obj.NumJoints;
            if nargin >= 4 && numel(fallbackPrevQ) == N
                qMapped = double(fallbackPrevQ(:));
            else
                qMapped = obj.HomeConfig;
            end
            matchedCount = 0;
            rawPos = double(msgPositions(:));
            if isempty(rawPos)
                return;
            end

            if ~isempty(msgNames) && numel(msgNames) == numel(rawPos)
                % 1) Correspondance sur RosJointNames configurés
                for k = 1:N
                    idx = find(strcmp(msgNames, obj.RosJointNames{k}), 1);
                    if isempty(idx)
                        % 2) Correspondance directe sur les noms URDF natifs
                        idx = find(strcmp(msgNames, obj.UrdfJointNames{k}), 1);
                    end
                    if ~isempty(idx)
                        qMapped(k) = rawPos(idx);
                        matchedCount = matchedCount + 1;
                    end
                end
                if matchedCount > 0
                    return;
                end
            end

            % 3) Fallback positionnel pour robots génériques sans correspondance de nom
            nCopy = min(N, numel(rawPos));
            qMapped(1:nCopy) = rawPos(1:nCopy);
            matchedCount = nCopy;
        end

        function [lowRad, highRad] = getSafeJointLimits(obj, customMarginDeg)
        %GETSAFEJOINTLIMITS Retourne les bornes articulaires réduites de la marge de sécurité.
            if nargin < 2 || isempty(customMarginDeg)
                marginRad = deg2rad(obj.SafetyMarginDeg);
            else
                marginRad = deg2rad(double(customMarginDeg));
            end
            lims = obj.ConservativeLimitsRad;
            lowRad = lims(:, 1) + marginRad;
            highRad = lims(:, 2) - marginRad;
        end

        function setRosJointNames(obj, rosNames)
            namesCell = cellstr(string(rosNames(:)));
            if numel(namesCell) ~= obj.NumJoints
                error('nedtwin:RobotModelSpec:InvalidJointMap', ...
                    'RosJointNames doit contenir exactement %d noms (reçu %d).', obj.NumJoints, numel(namesCell));
            end
            obj.RosJointNames = namesCell;
        end

        function cloud = getOrComputeWorkspaceCloud(obj, numSamples, forceRecompute)
        %GETORCOMPUTEWORKSPACECLOUD Précalcule et met en cache hors Git l'enveloppe 3D atteignable.
            if nargin < 2 || isempty(numSamples)
                numSamples = 2200;
            end
            if nargin < 3
                forceRecompute = false;
            end
            matlabClientDir = fileparts(fileparts(mfilename('fullpath')));
            cacheDir = fullfile(matlabClientDir, 'cache');
            if ~isfolder(cacheDir)
                mkdir(cacheDir);
            end
            modelIdTag = obj.ModelKey;
            if strcmp(obj.ModelKey, 'custom') && ~isempty(obj.UrdfPath)
                [~, uStem] = fileparts(obj.UrdfPath);
                chkSum = mod(sum(double(char(obj.UrdfPath)) .* (1:numel(obj.UrdfPath))), 99991);
                modelIdTag = sprintf('custom_%s_%05d', uStem, chkSum);
            end
            safeKey = regexprep(sprintf('%s_%d', modelIdTag, numSamples), '[^A-Za-z0-9_-]', '_');
            cacheFile = fullfile(cacheDir, sprintf('workspace_%s.mat', safeKey));

            if ~forceRecompute && isfile(cacheFile)
                loaded = load(cacheFile, 'cloud');
                if isfield(loaded, 'cloud') && isfield(loaded.cloud, 'Points')
                    cloud = loaded.cloud;
                    cloud.FromCache = true;
                    cloud.CacheFile = cacheFile;
                    return;
                end
            end

            % Échantillonnage déterministe borné aux limites articulaires sécurisées
            [lowRad, highRad] = obj.getSafeJointLimits(0.5);
            rngState = rng(42, 'twister');
            rngGuard = onCleanup(@() rng(rngState));
            u = rand(obj.NumJoints, numSamples);
            qSamples = lowRad + (highRad - lowRad) .* u;
            pts = zeros(3, numSamples);
            for k = 1:numSamples
                [~, tcpPos] = obj.forwardKinematics(qSamples(:, k));
                pts(:, k) = tcpPos;
            end
            clear rngGuard;

            % Enveloppe surfacique 3D légère (avec repli anti-coplanarité pour robots plans 1-2 DDL)
            ptsT = pts';
            hullFaces = computeSafeBoundaryFaces(ptsT);

            cloud = struct( ...
                'ModelKey', obj.ModelKey, ...
                'Points', single(ptsT), ...
                'BoundaryFaces', uint32(hullFaces), ...
                'ReachRadiusMaxMeters', max(vecnorm(pts(1:2, :), 2, 1)), ...
                'ZRangeMeters', [min(pts(3, :)), max(pts(3, :))], ...
                'FromCache', false, ...
                'CacheFile', cacheFile);
            save(cacheFile, 'cloud', '-v7');
        end
    end

    methods (Access = private)
        function tryAutoSyncStl(~, urdfDir, modelStr)
            syncScript = fullfile(urdfDir, 'sync_urdf_from_refs.ps1');
            refsDir = 'C:\Projets\_refs\ned_ros';
            if ispc && isfile(syncScript) && isfolder(refsDir)
                cmd = sprintf('powershell -NoProfile -ExecutionPolicy Bypass -File "%s" -Model %s', syncScript, modelStr);
                [status, ~] = system(cmd);
                if status ~= 0
                    warning('nedtwin:RobotModelSpec:SyncFailed', ...
                        'Synchronisation automatique des STL %s échouée ; repli sur primitives URDF.', modelStr);
                end
            end
        end

        function extractKinematicChain(obj)
            rbt = obj.Tree;
            B = rbt.NumBodies;
            obj.NumBodies = B;
            obj.BodyNames = rbt.BodyNames(:);
            obj.ParentBodyIdx = zeros(1, B);
            obj.JointConfigIdx = zeros(1, B);
            obj.JointTypeCode = zeros(1, B);
            obj.JointAxis = zeros(3, B);
            obj.TJointToParent = repmat(eye(4), 1, 1, B);
            obj.TChildToJoint = repmat(eye(4), 1, 1, B);

            urdfJoints = {};
            urdfLimits = [];
            urdfVelLimits = [];
            qCounter = 0;

            for i = 1:B
                body = rbt.Bodies{i};
                pName = body.Parent.Name;
                if strcmp(pName, rbt.BaseName)
                    obj.ParentBodyIdx(i) = 0;
                else
                    pIdx = find(strcmp(obj.BodyNames, pName), 1);
                    obj.ParentBodyIdx(i) = pIdx;
                end

                jnt = body.Joint;
                obj.TJointToParent(:, :, i) = double(jnt.JointToParentTransform);
                obj.TChildToJoint(:, :, i) = double(jnt.ChildToJointTransform);

                switch char(jnt.Type)
                    case 'revolute'
                        qCounter = qCounter + 1;
                        obj.JointTypeCode(i) = 1;
                        obj.JointConfigIdx(i) = qCounter;
                        ax = double(jnt.JointAxis(:));
                        obj.JointAxis(:, i) = ax / max(norm(ax), eps);
                        urdfJoints{end + 1, 1} = char(jnt.Name); %#ok<AGROW>
                        lims = double(jnt.PositionLimits(:)');
                        if any(~isfinite(lims)) || lims(1) >= lims(2)
                            lims = [-pi, pi];
                        end
                        urdfLimits = [urdfLimits; lims]; %#ok<AGROW>
                        urdfVelLimits = [urdfVelLimits; 2.0]; %#ok<AGROW>
                    case 'prismatic'
                        qCounter = qCounter + 1;
                        obj.JointTypeCode(i) = 2;
                        obj.JointConfigIdx(i) = qCounter;
                        ax = double(jnt.JointAxis(:));
                        obj.JointAxis(:, i) = ax / max(norm(ax), eps);
                        urdfJoints{end + 1, 1} = char(jnt.Name); %#ok<AGROW>
                        lims = double(jnt.PositionLimits(:)');
                        if any(~isfinite(lims)) || lims(1) >= lims(2)
                            lims = [-0.5, 0.5];
                        end
                        urdfLimits = [urdfLimits; lims]; %#ok<AGROW>
                        urdfVelLimits = [urdfVelLimits; 0.5]; %#ok<AGROW>
                    otherwise
                        obj.JointTypeCode(i) = 0;
                        obj.JointConfigIdx(i) = 0;
                end
            end

            obj.NumJoints = qCounter;
            obj.UrdfJointNames = urdfJoints;
            obj.JointLimitsRad = urdfLimits;
            obj.VelocityLimitsRad = urdfVelLimits;
            obj.HomeConfig = zeros(qCounter, 1);

            % Déterminer l'organe terminal (tool_link, tool0, sinon dernier corps)
            candidates = {'tool_link', 'tool0', 'ee_link', 'flange', 'hand_link'};
            eeIdx = B;
            for c = 1:numel(candidates)
                found = find(strcmp(obj.BodyNames, candidates{c}), 1);
                if ~isempty(found)
                    eeIdx = found;
                    break;
                end
            end
            obj.EndEffectorBodyIdx = eeIdx;
            obj.EndEffectorName = obj.BodyNames{eeIdx};
        end

        function configureJointMappingAndLimits(obj, customRosJoints, conservativeNed)
            if ~isempty(customRosJoints)
                names = cellstr(string(customRosJoints(:)));
                if numel(names) == obj.NumJoints
                    obj.RosJointNames = names;
                else
                    obj.RosJointNames = obj.UrdfJointNames;
                end
            else
                obj.RosJointNames = obj.UrdfJointNames;
            end

            if conservativeNed && ismember(obj.ModelKey, {'ned', 'ned2'}) && obj.NumJoints == 6
                lowDeg  = [-170.00; -105.00; -76.78; -119.75; -110.01; -144.96];
                highDeg = [ 170.00;   34.96;  85.50;  119.75;   60.17;  144.96];
                obj.ConservativeLimitsRad = [deg2rad(lowDeg), deg2rad(highDeg)];
            else
                obj.ConservativeLimitsRad = obj.JointLimitsRad;
            end

            if ismember(obj.ModelKey, {'ned', 'ned2'})
                obj.DefaultMaxVelRad = 1.0;
            else
                obj.DefaultMaxVelRad = 1.2;
            end
        end

        function extractVisualMeshes(obj, urdfDir)
            B = obj.NumBodies;
            meshes = repmat(struct('BodyName', '', 'BodyIdx', 0, 'Faces', zeros(0, 3), ...
                'Vertices', zeros(0, 3), 'Color', [0.75 0.78 0.82], 'HasMesh', false), B + 1, 1);

            % Voie directe rapide et haute fidélité pour Ned 1 et Ned 2 maillés STL
            if ismember(obj.ModelKey, {'ned', 'ned2'}) && obj.UsesStlMeshes
                stlDir = fullfile(urdfDir, 'meshes', obj.ModelKey, 'stl');
                ned2Rpy = getNed2StlRpyMap();
                allNames = [obj.BodyNames(:); {obj.Tree.BaseName}];
                for idx = 1:(B + 1)
                    bName = allNames{idx};
                    meshes(idx).BodyName = bName;
                    meshes(idx).BodyIdx = idx * (idx <= B);
                    meshes(idx).Color = niryoBodyColor(obj.ModelKey, bName);
                    stlFile = fullfile(stlDir, [bName '.stl']);
                    if isfile(stlFile)
                        tr = stlread(stlFile);
                        V = double(tr.Points);
                        if strcmp(obj.ModelKey, 'ned2') && isKey(ned2Rpy, bName)
                            rpy = ned2Rpy(bName);
                            R = rpyToRot3(rpy);
                            V = V * R';
                        end
                        meshes(idx).Faces = double(tr.ConnectivityList);
                        meshes(idx).Vertices = V;
                        meshes(idx).HasMesh = true;
                    elseif strcmp(bName, 'led_ring_link')
                        [F, V] = makeCylinderMesh(0.0775, 0.0035, [0 0 0]);
                        meshes(idx).Faces = F;
                        meshes(idx).Vertices = V;
                        meshes(idx).Color = [0.10 0.88 0.65];
                        meshes(idx).HasMesh = true;
                    end
                end
                obj.VisualMeshes = meshes;
                return;
            end

            % Voie universelle (UR5e, URDF génériques, ou primitives Ned hors STL) :
            % extraction unique via show() dans une figure invisible puis reprojection locale
            q0 = obj.HomeConfig;
            [T0, ~] = obj.forwardKinematics(q0);
            fTmp = figure('Visible', 'off', 'HandleVisibility', 'off');
            figCleanup = onCleanup(@() deleteIfValid(fTmp));
            axTmp = axes('Parent', fTmp);
            show(obj.Tree, q0, 'Parent', axTmp, 'Visuals', 'on', 'Collisions', 'off', 'Frames', 'off');

            allNames = [obj.BodyNames(:); {obj.Tree.BaseName}];
            allPatches = findobj(axTmp, 'Type', 'patch');

            for idx = 1:(B + 1)
                bName = allNames{idx};
                meshes(idx).BodyName = bName;
                meshes(idx).BodyIdx = idx * (idx <= B);
                if idx <= B
                    Twb = T0(:, :, idx);
                else
                    Twb = eye(4);
                end

                facesAcc = zeros(0, 3);
                vertsAcc = zeros(0, 3);
                colPicked = niryoBodyColor(obj.ModelKey, bName);
                foundColor = false;

                for pIdx = 1:numel(allPatches)
                    hp = allPatches(pIdx);
                    tagStr = char(hp.Tag);
                    dispStr = char(hp.DisplayName);
                    % Robotics System Toolbox nomme chaque patch "<bodyName>_mesh" ou via son hgtransform parent
                    ownerMatch = strcmpi(dispStr, [bName '_mesh']) || strcmpi(tagStr, [bName '_mesh']) ...
                        || startsWith(dispStr, [bName '_'], 'IgnoreCase', true);
                    if ~ownerMatch && ~isempty(hp.Parent) && isa(hp.Parent, 'matlab.graphics.primitive.Transform')
                        pTag = char(hp.Parent.Tag);
                        ownerMatch = strcmpi(pTag, bName) || startsWith(pTag, [bName '_'], 'IgnoreCase', true);
                    end
                    if ~ownerMatch
                        continue;
                    end

                    Vp = double(hp.Vertices);
                    Fp = double(hp.Faces);
                    if isempty(Vp) || isempty(Fp)
                        continue;
                    end
                    % Remonter la chaîne hgtransform jusqu'à axTmp pour obtenir les sommets monde à q0
                    Mworld = eye(4);
                    anc = hp.Parent;
                    while ~isempty(anc) && anc ~= axTmp
                        if isprop(anc, 'Matrix')
                            Mworld = double(anc.Matrix) * Mworld;
                        end
                        anc = anc.Parent;
                    end
                    Mlocal = Twb \ Mworld;
                    Vhom = [Vp, ones(size(Vp, 1), 1)] * Mlocal';
                    vOffset = size(vertsAcc, 1);
                    vertsAcc = [vertsAcc; Vhom(:, 1:3)]; %#ok<AGROW>
                    facesAcc = [facesAcc; Fp + vOffset]; %#ok<AGROW>
                    if ~foundColor && isnumeric(hp.FaceColor) && numel(hp.FaceColor) == 3
                        if ~isequal(round(hp.FaceColor, 2), [0.8 0.8 0.8])
                            colPicked = double(hp.FaceColor(:)');
                            foundColor = true;
                        end
                    end
                end

                meshes(idx).Faces = facesAcc;
                meshes(idx).Vertices = vertsAcc;
                meshes(idx).Color = colPicked;
                meshes(idx).HasMesh = ~isempty(facesAcc);
            end

            clear figCleanup;
            obj.VisualMeshes = meshes;
        end

        function configureSelfCollisionMask(obj)
        %CONFIGURESELFCOLLISIONMASK Construit la matrice des paires d'auto-collision à surveiller.
        %   Pour Ned 1 et Ned 2, applique fidèlement les exclusions <disable_collisions> de
        %   niryo_ned.srdf / niryo_ned2.srdf afin d'éliminer les faux positifs d'enveloppes convexes.
            B = obj.NumBodies;
            allNames = [obj.BodyNames(:); {obj.Tree.BaseName}];
            mask = true(B + 1, B + 1);
            mask(1:(B + 2):end) = false; % diagonale

            % Toujours exclure les paires parent-enfant et grand-parent directes
            for i = 1:B
                p = obj.ParentBodyIdx(i);
                pMatIdx = ternaryIdx(p == 0, B + 1, p);
                mask(i, pMatIdx) = false;
                mask(pMatIdx, i) = false;
                if p > 0
                    gp = obj.ParentBodyIdx(p);
                    gpMatIdx = ternaryIdx(gp == 0, B + 1, gp);
                    mask(i, gpMatIdx) = false;
                    mask(gpMatIdx, i) = false;
                end
            end

            if ismember(obj.ModelKey, {'ned', 'ned2'})
                % Paires désactivées dans niryo_robot_moveit_config/config/ned(2)/niryo_ned(2).srdf
                srdfDisabled = {
                    'world', 'base_link';
                    'world', 'shoulder_link';
                    'world', 'led_ring_link';
                    'arm_link', 'base_link';
                    'arm_link', 'elbow_link';
                    'arm_link', 'forearm_link';
                    'arm_link', 'hand_link';
                    'arm_link', 'shoulder_link';
                    'arm_link', 'wrist_link';
                    'base_link', 'elbow_link';
                    'base_link', 'shoulder_link';
                    'elbow_link', 'forearm_link';
                    'elbow_link', 'hand_link';
                    'elbow_link', 'shoulder_link';
                    'elbow_link', 'tool_link';
                    'elbow_link', 'wrist_link';
                    'forearm_link', 'hand_link';
                    'forearm_link', 'shoulder_link';
                    'forearm_link', 'tool_link';
                    'forearm_link', 'wrist_link';
                    'hand_link', 'tool_link';
                    'hand_link', 'wrist_link';
                    'tool_link', 'wrist_link';
                    'led_ring_link', 'base_link';
                    'led_ring_link', 'shoulder_link';
                    'led_ring_link', 'elbow_link';
                    'led_ring_link', 'forearm_link'
                };
                for k = 1:size(srdfDisabled, 1)
                    i1 = find(strcmp(allNames, srdfDisabled{k, 1}), 1);
                    i2 = find(strcmp(allNames, srdfDisabled{k, 2}), 1);
                    if ~isempty(i1) && ~isempty(i2)
                        mask(i1, i2) = false;
                        mask(i2, i1) = false;
                    end
                end
            end

            obj.SelfCollisionCheckMask = mask;
        end

        function configureNamedPoses(obj)
            N = obj.NumJoints;
            poses = struct();
            poses.Zero = zeros(N, 1);
            if ismember(obj.ModelKey, {'ned', 'ned2'}) && N == 6
                poses.Repos = [0; 0.50; -1.20; 0; 0; 0];
                poses.Observation = [0.0; -0.35; 0.45; 0.0; -0.55; 0.0];
                poses.PickGauche = [0.65; -0.50; 0.35; 0.0; -0.65; 0.30];
            elseif strcmp(obj.ModelKey, 'ur5e') && N == 6
                poses.Repos = [0; -1.57; 1.57; -1.57; -1.57; 0];
                poses.Observation = [0.35; -1.25; 1.15; -1.45; -1.57; 0.25];
                poses.PickGauche = [0.80; -1.05; 1.20; -1.70; -1.57; 0.0];
                obj.HomeConfig = poses.Repos;
            else
                [lo, hi] = obj.getSafeJointLimits(5.0);
                mid = 0.5 * (lo + hi);
                span = hi - lo;
                altSigns = (-1) .^ ((1:N)');
                poses.Repos = mid + 0.12 * altSigns .* span;
                poses.Observation = mid + 0.20 * altSigns .* span;
                poses.PickGauche = mid - 0.18 * altSigns .* span;
                J0 = geometricJacobian(obj.Tree, obj.HomeConfig, obj.EndEffectorName);
                if size(J0, 2) >= 6
                    m0 = sqrt(max(0.0, real(det(J0 * J0'))));
                else
                    m0 = sqrt(max(0.0, real(det(J0' * J0))));
                end
                if m0 < 2.0 * obj.ManipulabilityMin
                    obj.HomeConfig = poses.Repos;
                end
            end
            obj.NamedPoses = poses;
        end
    end
end

function idxOut = ternaryIdx(cond, a, b)
    if cond
        idxOut = a;
    else
        idxOut = b;
    end
end

function deleteIfValid(h)
    if ~isempty(h) && isgraphics(h)
        delete(h);
    end
end

function R = axangToRot3(u, theta)
    c = cos(theta);
    s = sin(theta);
    v = 1.0 - c;
    ux = u(1); uy = u(2); uz = u(3);
    R = [
        ux*ux*v + c,    ux*uy*v - uz*s, ux*uz*v + uy*s;
        uy*ux*v + uz*s, uy*uy*v + c,    uy*uz*v - ux*s;
        uz*ux*v - uy*s, uz*uy*v + ux*s, uz*uz*v + c
    ];
end

function R = rpyToRot3(rpy)
    cr = cos(rpy(1)); sr = sin(rpy(1));
    cp = cos(rpy(2)); sp = sin(rpy(2));
    cy = cos(rpy(3)); sy = sin(rpy(3));
    Rx = [1 0 0; 0 cr -sr; 0 sr cr];
    Ry = [cp 0 sp; 0 1 0; -sp 0 cp];
    Rz = [cy -sy 0; sy cy 0; 0 0 1];
    R = Rz * Ry * Rx;
end

function m = getNed2StlRpyMap()
    m = containers.Map( ...
        {'base_link', 'shoulder_link', 'arm_link', 'elbow_link', 'forearm_link', 'wrist_link', 'hand_link'}, ...
        {[-pi/2, 0, 0], [0, 0, -pi/2], [0, pi, 0], [0, pi, -pi/2], [0, 0, -pi/2], [0, 0, -pi/2], [0, 0, -pi/2]});
end

function col = niryoBodyColor(modelKey, bodyName)
%NIRYOBODYCOLOR Palette fidèle extraite des fichiers Collada officiels Niryo Ned / Ned 2.
    niryoBlue   = [0.192, 0.663, 0.867];
    anthracite  = [0.220, 0.235, 0.260];
    silverAlu   = [0.840, 0.865, 0.905];
    pearlShell  = [0.905, 0.922, 0.942];
    darkFlange  = [0.280, 0.300, 0.330];

    if strcmp(modelKey, 'ned2')
        switch bodyName
            case 'base_link',     col = anthracite;
            case 'shoulder_link', col = niryoBlue;
            case 'arm_link',      col = pearlShell;
            case 'elbow_link',    col = anthracite;
            case 'forearm_link',  col = pearlShell;
            case 'wrist_link',    col = niryoBlue;
            case 'hand_link',     col = silverAlu;
            otherwise,            col = silverAlu;
        end
    elseif strcmp(modelKey, 'ned')
        switch bodyName
            case 'base_link',     col = anthracite;
            case 'shoulder_link', col = silverAlu;
            case 'arm_link',      col = niryoBlue;
            case 'elbow_link',    col = anthracite;
            case 'forearm_link',  col = niryoBlue;
            case 'wrist_link',    col = silverAlu;
            case 'hand_link',     col = darkFlange;
            otherwise,            col = silverAlu;
        end
    else
        % Palette industrielle UR5e / générique (bleu acier + aluminium brossé)
        if contains(bodyName, {'base', 'wrist', 'flange', 'tool'}, 'IgnoreCase', true)
            col = anthracite;
        elseif contains(bodyName, {'shoulder', 'forearm', 'upper'}, 'IgnoreCase', true)
            col = [0.35, 0.62, 0.84];
        else
            col = silverAlu;
        end
    end
end

function [F, V] = makeCylinderMesh(radius, height, center)
    nSeg = 32;
    th = linspace(0, 2*pi, nSeg + 1)';
    th(end) = [];
    x = radius * cos(th) + center(1);
    y = radius * sin(th) + center(2);
    zBot = repmat(center(3) - 0.5*height, nSeg, 1);
    zTop = repmat(center(3) + 0.5*height, nSeg, 1);
    V = [[x, y, zBot]; [x, y, zTop]; [center(1), center(2), center(3) - 0.5*height]; [center(1), center(2), center(3) + 0.5*height]];
    iBotCenter = 2*nSeg + 1;
    iTopCenter = 2*nSeg + 2;
    F = zeros(4*nSeg, 3);
    row = 0;
    for k = 1:nSeg
        kn = mod(k, nSeg) + 1;
        row = row + 1; F(row, :) = [k, kn, nSeg + kn];
        row = row + 1; F(row, :) = [k, nSeg + kn, nSeg + k];
        row = row + 1; F(row, :) = [iBotCenter, kn, k];
        row = row + 1; F(row, :) = [iTopCenter, nSeg + k, nSeg + kn];
    end
end

function faces = computeSafeBoundaryFaces(ptsT)
    faces = zeros(0, 3);
    if size(ptsT, 1) < 4
        return;
    end
    try
        faces = boundary(ptsT(:, 1), ptsT(:, 2), ptsT(:, 3), 0.65);
        if ~isempty(faces)
            return;
        end
    catch
    end
    try
        faces = convhull(ptsT(:, 1), ptsT(:, 2), ptsT(:, 3));
        return;
    catch
    end
    % Repli pour nuage coplanaire (ex. robot planaire 2 DDL) : légère épaisseur isotrope 1 mm
    nP = size(ptsT, 1);
    ang = (1:nP)';
    jitter = 1e-3 * [sin(ang), cos(1.7 * ang), sin(2.3 * ang)];
    ptsJit = ptsT + jitter;
    try
        faces = convhull(ptsJit(:, 1), ptsJit(:, 2), ptsJit(:, 3));
    catch
        faces = [1 2 3];
    end
end
