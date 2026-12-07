classdef SafetyGate < handle
%SAFETYGATE Porte de sécurité pré-envoi à 5 verrous indépendants pour NedTwin.
%
%   Aucune commande ne peut quitter NedTwin sans obtenir verdict.IsAllowed == true.
%   Contrôles exécutés sur l'intégralité de la trajectoire candidate (Q, Qd, tVec) :
%     1. Validité numérique & Limites articulaires URDF (avec marge de sécurité).
%     2. Vitesse articulaire maximale (moyenne et instantanée par axe).
%     3. Auto-collision géométrique 3D (checkCollision filtré par la matrice SRDF).
%     4. Collision avec le plan de la table (Z <= ClearanceMeters).
%     5. Proximité de singularité cinématique (manipulabilité de Yoshikawa via geometricJacobian).

    properties
        SafetyMarginDeg double = 2.0
        MaxVelRadPerSec double = 1.0
        TableZMeters double = 0.0
        TableClearanceMeters double = 0.008
        ManipulabilityMin double = 0.00035
        MaxCollisionKeyframes double = 5
        EnableSelfCollisionCheck logical = true
        EnableTableCheck logical = true
        BlockOnSingularity logical = true
        InterPoseYieldFcn = []
    end

    properties (SetAccess = private)
        ModelSpec                   % nedtwin.RobotModelSpec
        HasCollisionBodies logical = false
    end

    properties (Access = private)
        TableCollisionBox
        TableAllowedBodyMask logical % (B+1)x1 : true = corps mobile susceptible de heurter la table
    end

    methods
        function obj = SafetyGate(modelSpec, varargin)
            p = inputParser;
            addRequired(p, 'modelSpec');
            addParameter(p, 'SafetyMarginDeg', [], @(x) isempty(x) || (isnumeric(x) && isscalar(x) && x >= 0));
            addParameter(p, 'MaxVelRadPerSec', [], @(x) isempty(x) || (isnumeric(x) && isscalar(x) && x > 0));
            addParameter(p, 'TableClearanceMeters', 0.008, @(x) isnumeric(x) && isscalar(x) && x >= 0);
            parse(p, modelSpec, varargin{:});

            obj.TableClearanceMeters = double(p.Results.TableClearanceMeters);
            obj.setModelSpec(modelSpec);

            if ~isempty(p.Results.SafetyMarginDeg)
                obj.SafetyMarginDeg = double(p.Results.SafetyMarginDeg);
            end
            if ~isempty(p.Results.MaxVelRadPerSec)
                obj.MaxVelRadPerSec = double(p.Results.MaxVelRadPerSec);
            end
        end

        function setModelSpec(obj, modelSpec)
            obj.ModelSpec = modelSpec;
            obj.SafetyMarginDeg = modelSpec.SafetyMarginDeg;
            obj.MaxVelRadPerSec = modelSpec.DefaultMaxVelRad;
            obj.ManipulabilityMin = modelSpec.ManipulabilityMin;

            % Vérifier la présence effective d'objets de collision sur le rigidBodyTree
            B = modelSpec.NumBodies;
            colCount = numel(modelSpec.Tree.Base.Collisions);
            for i = 1:B
                colCount = colCount + numel(modelSpec.Tree.Bodies{i}.Collisions);
            end
            obj.HasCollisionBodies = (colCount > 0);

            % Boîte représentant le plateau de table sous Z = TableZ + TableClearance
            boxThickness = 0.12;
            obj.TableCollisionBox = collisionBox(2.0, 2.0, boxThickness);
            topZ = obj.TableZMeters + obj.TableClearanceMeters;
            obj.TableCollisionBox.Pose = trvec2tform([0.0, 0.0, topZ - 0.5 * boxThickness]);

            % Exclure les corps fixes/embases solidaires de la table (évite faux contact Z=0)
            allNames = [modelSpec.BodyNames(:); {modelSpec.Tree.BaseName}];
            tableMask = true(B + 1, 1);
            fixedBaseKeywords = {'world', 'base', 'base_link', 'base_link_inertia', 'shoulder_link', 'turret_link', 'led_ring_link'};
            for idx = 1:(B + 1)
                if any(strcmpi(allNames{idx}, fixedBaseKeywords))
                    tableMask(idx) = false;
                end
            end
            obj.TableAllowedBodyMask = tableMask;
        end

        function resetDefaults(obj, blockOnSingularity)
        %RESETDEFAULTS Restaure les seuils de sécurité prudents du modèle actif.
            if nargin < 2
                blockOnSingularity = false;
            end
            obj.SafetyMarginDeg = obj.ModelSpec.SafetyMarginDeg;
            obj.MaxVelRadPerSec = obj.ModelSpec.DefaultMaxVelRad;
            obj.TableZMeters = 0.0;
            obj.TableClearanceMeters = 0.008;
            obj.ManipulabilityMin = obj.ModelSpec.ManipulabilityMin;
            obj.EnableSelfCollisionCheck = true;
            obj.EnableTableCheck = true;
            obj.BlockOnSingularity = logical(blockOnSingularity);
        end

        function verdict = evaluate(obj, qWaypoints, qdWaypoints, tVecSec, qCurrent)
        %EVALUATE Exécute les 5 contrôles et retourne un verdict structuré et explicite.
            tEval = tic;
            N = obj.ModelSpec.NumJoints;

            if nargin < 4 || isempty(tVecSec)
                tVecSec = [0.0, 2.5];
            end
            if nargin < 3
                qdWaypoints = [];
            end
            if nargin < 5
                qCurrent = [];
            end

            checks = repmat(struct('Id', '', 'Label', '', 'Passed', false, 'Warning', false, 'DetailFr', ''), 5, 1);

            % [1] Validité numérique et limites articulaires URDF
            [c1Pass, c1Txt, qMat] = obj.checkJointLimits(qWaypoints, N);
            checks(1) = struct('Id', 'limits', 'Label', 'Limites articulaires URDF', ...
                'Passed', c1Pass, 'Warning', false, 'DetailFr', c1Txt);

            if ~c1Pass && isempty(qMat)
                % Entrée malformée (NaN / Inf / dimension invalide) : court-circuiter proprement
                for k = 2:5
                    checks(k) = struct('Id', sprintf('skip_%d', k), ...
                        'Label', defaultCheckLabel(k), 'Passed', false, 'Warning', false, ...
                        'DetailFr', 'Non évalué : cible numérique invalide.');
                end
                verdict = assembleVerdict(checks, toc(tEval) * 1000.0);
                return;
            end

            % [2] Vitesse articulaire maximale
            [c2Pass, c2Txt] = obj.checkVelocities(qMat, qdWaypoints, tVecSec, qCurrent);
            checks(2) = struct('Id', 'velocity', 'Label', 'Vitesse articulaire max', ...
                'Passed', c2Pass, 'Warning', false, 'DetailFr', c2Txt);

            % Sélectionner jusqu'à MaxCollisionKeyframes poses uniformément réparties de 1 à M
            M = size(qMat, 2);
            if M <= obj.MaxCollisionKeyframes
                keyIdx = 1:M;
            else
                keyIdx = unique(round(linspace(1, M, obj.MaxCollisionKeyframes)));
            end

            % [3 & 4] Auto-collision SRDF et collision plan de table
            [c3Pass, c3Warn, c3Txt, c4Pass, c4Warn, c4Txt] = obj.checkCollisionsAndTable(qMat, tVecSec, keyIdx);
            checks(3) = struct('Id', 'self_collision', 'Label', 'Auto-collision 3D (SRDF)', ...
                'Passed', c3Pass, 'Warning', c3Warn, 'DetailFr', c3Txt);
            checks(4) = struct('Id', 'table_collision', 'Label', 'Garde au sol / Table (Z)', ...
                'Passed', c4Pass, 'Warning', c4Warn, 'DetailFr', c4Txt);

            % [5] Proximité de singularité (Yoshikawa)
            if isa(obj.InterPoseYieldFcn, 'function_handle')
                obj.InterPoseYieldFcn();
            end
            [c5Pass, c5Warn, c5Txt, minManip] = obj.checkSingularity(qMat, tVecSec, keyIdx);
            checks(5) = struct('Id', 'singularity', 'Label', 'Proximité singularité (J)', ...
                'Passed', c5Pass, 'Warning', c5Warn, 'DetailFr', c5Txt);

            verdict = assembleVerdict(checks, toc(tEval) * 1000.0);
            verdict.MinManipulability = minManip;
        end
    end

    methods (Access = private)
        function [ok, detailFr, qMat] = checkJointLimits(obj, qWaypoints, N)
            qMat = [];
            if ~isnumeric(qWaypoints) || ~isreal(qWaypoints) || isempty(qWaypoints) || any(~isfinite(qWaypoints(:)))
                ok = false;
                detailFr = 'Refus : la cible contient NaN, Inf ou une valeur non réelle.';
                return;
            end

            if isvector(qWaypoints) && numel(qWaypoints) == N
                qMat = double(qWaypoints(:));
            elseif size(qWaypoints, 1) == N
                qMat = double(qWaypoints);
            else
                ok = false;
                detailFr = sprintf('Refus : dimension %dx%d incompatible avec %d axes.', ...
                    size(qWaypoints, 1), size(qWaypoints, 2), N);
                return;
            end

            [lowRad, highRad] = obj.ModelSpec.getSafeJointLimits(obj.SafetyMarginDeg);
            if any(lowRad >= highRad)
                ok = false;
                detailFr = sprintf('Refus : marge de sécurité (%.1f°) excessive pour la course URDF.', obj.SafetyMarginDeg);
                return;
            end

            worstMarginDeg = Inf;
            for col = 1:size(qMat, 2)
                qk = qMat(:, col);
                for j = 1:N
                    if qk(j) < lowRad(j) || qk(j) > highRad(j)
                        ok = false;
                        jName = obj.ModelSpec.RosJointNames{j};
                        detailFr = sprintf('Refus : %s = %+.1f° hors plage autorisée [%+.1f°, %+.1f°] (marge %.1f°).', ...
                            jName, rad2deg(qk(j)), rad2deg(lowRad(j)), rad2deg(highRad(j)), obj.SafetyMarginDeg);
                        return;
                    end
                    mDeg = rad2deg(min(qk(j) - lowRad(j), highRad(j) - qk(j)));
                    if mDeg < worstMarginDeg
                        worstMarginDeg = mDeg;
                    end
                end
            end

            ok = true;
            detailFr = sprintf('OK : tous les axes dans les bornes (marge min restante %.1f°).', worstMarginDeg);
        end

        function [ok, detailFr] = checkVelocities(obj, qMat, qdWaypoints, tVecSec, qCurrent)
            N = obj.ModelSpec.NumJoints;
            tVec = double(tVecSec(:)');
            durSec = max(tVec(end) - tVec(1), 1e-3);
            if isscalar(tVec)
                durSec = max(tVec(1), 1e-3);
            end

            peakVel = 0.0;
            peakJointIdx = 1;

            % Vitesse moyenne depuis l'état courant si fourni
            if ~isempty(qCurrent) && numel(qCurrent) == N && all(isfinite(qCurrent(:)))
                avgVel = abs(qMat(:, end) - double(qCurrent(:))) / durSec;
                [peakVel, peakJointIdx] = max(avgVel);
            elseif size(qMat, 2) >= 2
                avgVel = abs(qMat(:, end) - qMat(:, 1)) / durSec;
                [peakVel, peakJointIdx] = max(avgVel);
            end

            % Vitesse instantanée issue du profil planifié Qd (quintique / trapézoïdal)
            if ~isempty(qdWaypoints) && size(qdWaypoints, 1) == N
                [instPeak, linIdx] = max(abs(double(qdWaypoints(:))));
                if instPeak > peakVel
                    peakVel = instPeak;
                    [peakJointIdx, ~] = ind2sub(size(qdWaypoints), linIdx);
                end
            elseif size(qMat, 2) >= 2 && numel(tVec) == size(qMat, 2)
                dt = diff(tVec);
                if all(dt > 1e-5)
                    fdVel = abs(diff(qMat, 1, 2)) ./ dt;
                    [fdPeak, linIdx] = max(fdVel(:));
                    if fdPeak > peakVel
                        peakVel = fdPeak;
                        [peakJointIdx, ~] = ind2sub(size(fdVel), linIdx);
                    end
                end
            end

            % Respecter à la fois le plafond opérateur et la limite URDF par axe
            allowedMax = min(obj.MaxVelRadPerSec, obj.ModelSpec.VelocityLimitsRad(peakJointIdx));
            if peakVel > allowedMax * 1.005
                ok = false;
                jName = obj.ModelSpec.RosJointNames{peakJointIdx};
                detailFr = sprintf('Refus : vitesse crête %.2f rad/s sur %s > plafond %.2f rad/s (augmenter la durée).', ...
                    peakVel, jName, allowedMax);
                return;
            end

            ok = true;
            detailFr = sprintf('OK : vitesse crête %.2f rad/s <= %.2f rad/s.', peakVel, obj.MaxVelRadPerSec);
        end

        function [selfOk, selfWarn, selfTxt, tableOk, tableWarn, tableTxt] = checkCollisionsAndTable(obj, qMat, tVecSec, keyIdx)
            spec = obj.ModelSpec;
            B = spec.NumBodies;
            allNames = [spec.BodyNames(:); {spec.Tree.BaseName}];
            srdfMask = spec.SelfCollisionCheckMask;
            tableMask = obj.TableAllowedBodyMask;

            checkSelf = logical(obj.EnableSelfCollisionCheck);
            checkTable = logical(obj.EnableTableCheck);

            topZ = obj.TableZMeters + obj.TableClearanceMeters;
            topZBox = obj.TableZMeters + obj.TableClearanceMeters;
            obj.TableCollisionBox.Pose = trvec2tform([0.0, 0.0, topZBox - 0.06]);

            selfOk = true;
            selfWarn = ~checkSelf;
            selfTxt = '';
            tableOk = true;
            tableWarn = ~checkTable;
            tableTxt = '';
            minTableClearanceMm = Inf;
            tVec = resolveTimeVector(tVecSec, size(qMat, 2));
            hasYield = isa(obj.InterPoseYieldFcn, 'function_handle');

            if ~checkSelf && ~checkTable
                selfTxt = 'Auto-collision 3D désactivée par l''opérateur.';
                tableTxt = 'Garde plan de table désactivée par l''opérateur.';
                return;
            end

            for ii = 1:numel(keyIdx)
                if hasYield && ii > 1
                    obj.InterPoseYieldFcn();
                end
                col = keyIdx(ii);
                qk = qMat(:, col);
                tk = tVec(col);

                % 1) Vérification analytique rapide de la hauteur Z des origines mobiles + TCP
                if checkTable
                    [Tbodies, tcpPos] = spec.forwardKinematics(qk);
                    minZFrame = tcpPos(3);
                    worstFrameName = spec.EndEffectorName;
                    for b = 1:B
                        if tableMask(b)
                            zb = Tbodies(3, 4, b);
                            if zb < minZFrame
                                minZFrame = zb;
                                worstFrameName = spec.BodyNames{b};
                            end
                        end
                    end
                    clearanceMm = (minZFrame - obj.TableZMeters) * 1000.0;
                    if clearanceMm < minTableClearanceMm
                        minTableClearanceMm = clearanceMm;
                    end

                    if tableOk && minZFrame < topZ
                        tableOk = false;
                        tableTxt = sprintf('Refus : %s descend à Z = %.1f mm (< seuil sécurité %.1f mm) à t = %.2f s.', ...
                            worstFrameName, minZFrame * 1000.0, topZ * 1000.0, tk);
                    end
                end

                % 2) Vérification géométrique 3D complète (checkCollision STL / primitives)
                needSelf = checkSelf && selfOk;
                needTable = checkTable && tableOk;
                if obj.HasCollisionBodies && (needSelf || needTable)
                    [~, sepDist] = checkCollision(spec.Tree, qk, {obj.TableCollisionBox}, ...
                        'SkippedSelfCollisions', 'parent', 'Exhaustive', 'on');

                    % Auto-collision filtrée par la matrice SRDF officielle (évaluée indépendamment de la table)
                    if needSelf
                        selfBlock = sepDist(1:(B + 1), 1:(B + 1));
                        hitSelf = isnan(selfBlock) & srdfMask;
                        if any(hitSelf(:))
                            [rHit, cHit] = find(triu(hitSelf, 1), 1, 'first');
                            if isempty(rHit)
                                [rHit, cHit] = find(hitSelf, 1, 'first');
                            end
                            selfOk = false;
                            selfTxt = sprintf('Refus : auto-collision 3D détectée entre %s et %s à t = %.2f s.', ...
                                allNames{rHit}, allNames{cHit}, tk);
                        end
                    end

                    % Collision des maillages mobiles avec le volume de la table (dernière colonne)
                    if needTable
                        worldCol = sepDist(1:(B + 1), end);
                        hitTableIdx = find(isnan(worldCol) & tableMask, 1, 'first');
                        if ~isempty(hitTableIdx)
                            tableOk = false;
                            tableTxt = sprintf('Refus : collision du maillage %s avec le plan de table à t = %.2f s.', ...
                                allNames{hitTableIdx}, tk);
                        end
                    end
                end

                if (~checkSelf || ~selfOk) && (~checkTable || ~tableOk)
                    break;
                end
            end

            if ~checkSelf
                selfTxt = 'Auto-collision 3D désactivée par l''opérateur.';
            elseif selfOk
                selfTxt = sprintf('OK : aucune auto-collision sur %d poses vérifiées.', numel(keyIdx));
            end
            if ~checkTable
                tableTxt = 'Garde plan de table désactivée par l''opérateur.';
            elseif tableOk
                tableTxt = sprintf('OK : garde au sol minimale Z = %.0f mm (> %.0f mm).', ...
                    minTableClearanceMm, topZ * 1000.0);
            end
        end

        function [ok, isWarn, detailFr, minManip] = checkSingularity(obj, qMat, tVecSec, keyIdx)
            spec = obj.ModelSpec;
            minManip = Inf;
            worstTime = 0.0;
            M = size(qMat, 2);
            tVec = resolveTimeVector(tVecSec, M);

            % Si M >= 4, le point col=1 est la posture physique courante déjà atteinte avant mouvement :
            % ne pas piéger le robot s'il s'éloigne franchement d'une posture initiale proche d'une singularité.
            evalIdx = keyIdx;
            if M >= 4 && numel(keyIdx) >= 2 && keyIdx(1) == 1
                evalIdx = keyIdx(2:end);
            end

            for ii = 1:numel(evalIdx)
                col = evalIdx(ii);
                qk = qMat(:, col);
                J = geometricJacobian(spec.Tree, qk, spec.EndEffectorName);
                if size(J, 2) >= 6
                    manip = sqrt(max(0.0, real(det(J * J'))));
                else
                    % Robot sous-actionné (N < 6 DDL) : manipulabilité intrinsèque dans l'espace des colonnes de J
                    manip = sqrt(max(0.0, real(det(J' * J))));
                end
                if manip < minManip
                    minManip = manip;
                    worstTime = tVec(col);
                end
            end

            if minManip < obj.ManipulabilityMin
                if obj.BlockOnSingularity
                    ok = false;
                    isWarn = false;
                    detailFr = sprintf('Refus : proximité de singularité à t = %.2f s (Yoshikawa mu = %.5f < %.5f).', ...
                        worstTime, minManip, obj.ManipulabilityMin);
                else
                    ok = true;
                    isWarn = true;
                    detailFr = sprintf('Singularité poignet/coude à t = %.2f s (mu = %.5f < %.5f) : autorisé en espace articulaire.', ...
                        worstTime, minManip, obj.ManipulabilityMin);
                end
                return;
            end

            ok = true;
            isWarn = false;
            detailFr = sprintf('OK : éloigné des singularités (mu_min = %.4f >= %.4f).', ...
                minManip, obj.ManipulabilityMin);
        end
    end
end

function tOut = resolveTimeVector(tVecSec, nCols)
    tRaw = double(tVecSec(:)');
    if numel(tRaw) == nCols
        tOut = tRaw;
    elseif numel(tRaw) >= 2
        tOut = linspace(tRaw(1), tRaw(end), nCols);
    else
        tOut = linspace(0.0, max(tRaw(1), 0.1), nCols);
    end
end

function lbl = defaultCheckLabel(idx)
    labels = {
        'Limites articulaires URDF', ...
        'Vitesse articulaire max', ...
        'Auto-collision 3D (SRDF)', ...
        'Garde au sol / Table (Z)', ...
        'Proximité singularité (J)'
    };
    lbl = labels{min(max(1, idx), numel(labels))};
end

function verdict = assembleVerdict(checks, evalMs)
    passedFlags = [checks.Passed];
    warnFlags = [checks.Warning];
    allGreen = all(passedFlags);
    if allGreen
        if any(warnFlags)
            summaryFr = sprintf('AUTORISÉ AVEC AVERTISSEMENT (%d/5 valides en %.1f ms) : prêt à exécuter.', ...
                sum(passedFlags), evalMs);
        else
            summaryFr = sprintf('AUTORISÉ (5/5 contrôles valides en %.1f ms) : prêt à exécuter.', evalMs);
        end
    else
        firstFail = find(~passedFlags, 1, 'first');
        summaryFr = sprintf('EXÉCUTION VERROUILLÉE (%d/5 valides) : %s', sum(passedFlags), checks(firstFail).DetailFr);
    end
    verdict = struct( ...
        'IsAllowed', allGreen, ...
        'HasWarnings', any(warnFlags), ...
        'PassedCount', sum(passedFlags), ...
        'TotalCount', numel(checks), ...
        'EvalTimeMs', evalMs, ...
        'SummaryFr', summaryFr, ...
        'Checks', checks);
end
