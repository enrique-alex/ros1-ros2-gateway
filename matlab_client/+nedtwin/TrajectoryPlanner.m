classdef TrajectoryPlanner < handle
%TRAJECTORYPLANNER Planification lissée (quintique / trapézoïdale), IK et envoi verrouillé par SafetyGate.
%
%   Implémente la programmation par démonstration dans NedTwin (P1) :
%     - Cible saisie en coordonnées articulaires (q1..qN) ou en pose cartésienne TCP
%       (X, Y, Z, Roll, Pitch, Yaw) résolue par inverseKinematics mis en cache.
%     - Génération de profils C² (quinticpolytraj) ou trapézoïdaux (trapveltraj).
%     - Évaluation systématique par SafetyGate : aucune commande ne peut être envoyée
%       sans verdict.IsAllowed == true.

    properties (SetAccess = private)
        ModelSpec                   % nedtwin.RobotModelSpec
        SafetyGate                  % nedtwin.SafetyGate
        LastPlan struct = struct()
        HasValidPlan logical = false
    end

    properties (Access = private)
        IKSolver                    % inverseKinematics (instancié paresseusement et mis en cache)
    end

    methods
        function obj = TrajectoryPlanner(modelSpec, safetyGate)
            if nargin < 2 || isempty(safetyGate)
                safetyGate = nedtwin.SafetyGate(modelSpec);
            end
            obj.ModelSpec = modelSpec;
            obj.SafetyGate = safetyGate;
            obj.IKSolver = [];
        end

        function setModelSpec(obj, modelSpec)
            obj.ModelSpec = modelSpec;
            obj.SafetyGate.setModelSpec(modelSpec);
            obj.IKSolver = [];
            obj.LastPlan = struct();
            obj.HasValidPlan = false;
        end

        function [xyzMeters, rpyDeg] = computeCartesianPose(obj, q)
        %COMPUTECARTESIANPOSE Calcule la pose TCP (m et deg RPY intrinsèque ZYX / extrinsèque XYZ).
            [~, xyzMeters, T] = obj.ModelSpec.forwardKinematics(q);
            eulZYX = tform2eul(T, 'ZYX'); % [yaw, pitch, roll]
            rpyDeg = rad2deg([eulZYX(3); eulZYX(2); eulZYX(1)]);
        end

        function [qSol, ikReport] = solveCartesianTarget(obj, xyzMeters, rpyDeg, qSeed, positionOnly)
        %SOLVECARTESIANTARGET Résout la cinématique inverse vers une pose TCP cible.
            if nargin < 5 || isempty(positionOnly)
                positionOnly = false;
            end
            if nargin < 4 || isempty(qSeed) || numel(qSeed) ~= obj.ModelSpec.NumJoints
                qSeed = obj.ModelSpec.HomeConfig;
            end

            if isempty(obj.IKSolver)
                obj.IKSolver = inverseKinematics('RigidBodyTree', obj.ModelSpec.Tree);
                obj.IKSolver.SolverParameters.AllowRandomRestart = false;
                obj.IKSolver.SolverParameters.MaxIterations = 120;
            end

            rpyRad = deg2rad(double(rpyDeg(:)));
            eulZYX = [rpyRad(3), rpyRad(2), rpyRad(1)];
            Tgoal = trvec2tform(double(xyzMeters(:)')) * eul2tform(eulZYX, 'ZYX');

            if positionOnly
                weights = [0.0, 0.0, 0.0, 1.0, 1.0, 1.0];
            else
                weights = [0.35, 0.35, 0.35, 1.0, 1.0, 1.0];
            end

            tIk = tic;
            [qRaw, solInfo] = obj.IKSolver(obj.ModelSpec.EndEffectorName, Tgoal, weights, double(qSeed(:)));
            solveMs = toc(tIk) * 1000.0;

            qSol = double(qRaw(:));
            [~, tcpSol, Tsol] = obj.ModelSpec.forwardKinematics(qSol);
            posErrMm = norm(tcpSol - double(xyzMeters(:))) * 1000.0;
            Rerr = Tgoal(1:3, 1:3)' * Tsol(1:3, 1:3);
            cosAng = min(1.0, max(-1.0, 0.5 * (trace(Rerr) - 1.0)));
            rotErrDeg = rad2deg(acos(cosAng));

            isReachable = (posErrMm <= 6.0) && (positionOnly || rotErrDeg <= 8.0);
            if isReachable
                msgFr = sprintf('IK convergée en %.1f ms (écart pos %.1f mm, orient %.1f°).', ...
                    solveMs, posErrMm, rotErrDeg);
            else
                msgFr = sprintf('Cible cartésienne hors d''atteinte (écart résiduel %.1f mm, %.1f°).', ...
                    posErrMm, rotErrDeg);
            end

            ikReport = struct( ...
                'IsReachable', isReachable, ...
                'Status', char(string(solInfo.Status)), ...
                'SolveTimeMs', solveMs, ...
                'PositionErrorMm', posErrMm, ...
                'OrientationErrorDeg', rotErrDeg, ...
                'TargetTform', Tgoal, ...
                'MessageFr', msgFr);
        end

        function plan = planJointTrajectory(obj, qStart, qGoal, durationSec, profileType, numSamples)
        %PLANJOINTTRAJECTORY Génère une trajectoire lissée et l'évalue via SafetyGate.
            if nargin < 4 || isempty(durationSec)
                durationSec = 2.5;
            end
            if nargin < 5 || isempty(profileType)
                profileType = 'quintic';
            end
            if nargin < 6 || isempty(numSamples)
                numSamples = 50;
            end

            N = obj.ModelSpec.NumJoints;
            if isempty(qStart) || numel(qStart) ~= N || any(~isfinite(qStart(:)))
                qStartCol = obj.ModelSpec.HomeConfig;
            else
                qStartCol = double(qStart(:));
            end

            dur = max(0.5, double(durationSec));
            M = max(10, round(double(numSamples)));
            tVec = linspace(0.0, dur, M);
            prof = lower(char(strtrim(string(profileType))));

            % Si qGoal est invalide (NaN/Inf/dimension), déléguer directement à SafetyGate pour refus clair
            if ~isnumeric(qGoal) || ~isreal(qGoal) || numel(qGoal) ~= N || any(~isfinite(qGoal(:)))
                verdict = obj.SafetyGate.evaluate(qGoal, [], [0.0, dur], qStartCol);
                plan = struct( ...
                    'ProfileType', prof, ...
                    'DurationSec', dur, ...
                    'TimeSec', tVec, ...
                    'Q', [], 'Qd', [], 'Qdd', [], ...
                    'QStart', qStartCol, 'QGoal', qGoal, ...
                    'TcpPath', zeros(3, 0), 'GoalTform', eye(4), ...
                    'Verdict', verdict);
                obj.LastPlan = plan;
                obj.HasValidPlan = false;
                return;
            end

            qGoalCol = double(qGoal(:));
            maxDelta = max(abs(qGoalCol - qStartCol));

            if maxDelta < 1e-6
                Q = repmat(qGoalCol, 1, M);
                Qd = zeros(N, M);
                Qdd = zeros(N, M);
            elseif startsWith(prof, 'trap')
                [Q, Qd, Qdd] = trapveltraj([qStartCol, qGoalCol], M, 'EndTime', dur);
                prof = 'trapezoidal';
            else
                [Q, Qd, Qdd] = quinticpolytraj([qStartCol, qGoalCol], [0.0, dur], tVec);
                prof = 'quintic';
            end

            tcpPath = zeros(3, M);
            for k = 1:M
                [~, tcpPos] = obj.ModelSpec.forwardKinematics(Q(:, k));
                tcpPath(:, k) = tcpPos;
            end
            [~, ~, goalTform] = obj.ModelSpec.forwardKinematics(qGoalCol);

            verdict = obj.SafetyGate.evaluate(Q, Qd, tVec, qStartCol);

            plan = struct( ...
                'ProfileType', prof, ...
                'DurationSec', dur, ...
                'TimeSec', tVec, ...
                'Q', Q, ...
                'Qd', Qd, ...
                'Qdd', Qdd, ...
                'QStart', qStartCol, ...
                'QGoal', qGoalCol, ...
                'TcpPath', tcpPath, ...
                'GoalTform', goalTform, ...
                'Verdict', verdict, ...
                'SafetySignature', []);
            plan.SafetySignature = obj.computePlanSignature(plan);

            obj.LastPlan = plan;
            obj.HasValidPlan = verdict.IsAllowed;
        end

        function plan = planMultiWaypointTrajectory(obj, qStart, waypointsMat, segDurationSec, profileType, samplesPerSeg)
        %PLANMULTIWAYPOINTTRAJECTORY Enchaîne une séquence de points appris (mode apprentissage) validée par SafetyGate.
            if nargin < 4 || isempty(segDurationSec)
                segDurationSec = 2.0;
            end
            if nargin < 5 || isempty(profileType)
                profileType = 'quintic';
            end
            if nargin < 6 || isempty(samplesPerSeg)
                samplesPerSeg = 18;
            end

            N = obj.ModelSpec.NumJoints;
            if isempty(qStart) || numel(qStart) ~= N || any(~isfinite(qStart(:)))
                qStartCol = obj.ModelSpec.HomeConfig;
            else
                qStartCol = double(qStart(:));
            end

            wp = double(waypointsMat);
            if isempty(wp) || size(wp, 1) ~= N
                error('nedtwin:TrajectoryPlanner:EmptyWaypoints', ...
                    'La séquence d''apprentissage ne contient aucun point compatible (%d axes).', N);
            end

            K = size(wp, 2);
            segDur = max(0.5, double(segDurationSec));
            mSeg = max(8, round(double(samplesPerSeg)));
            prof = lower(char(strtrim(string(profileType))));
            useTrap = startsWith(prof, 'trap');
            if useTrap
                prof = 'trapezoidal';
            else
                prof = 'quintic';
            end

            allQ = [qStartCol, wp];
            totalPts = K * (mSeg - 1) + 1;
            Q = zeros(N, totalPts);
            Qd = zeros(N, totalPts);
            Qdd = zeros(N, totalPts);
            tVec = zeros(1, totalPts);

            writePos = 1;
            tOffset = 0.0;
            for seg = 1:K
                qa = allQ(:, seg);
                qb = allQ(:, seg + 1);
                tSeg = linspace(0.0, segDur, mSeg);
                if max(abs(qb - qa)) < 1e-6
                    qS = repmat(qb, 1, mSeg);
                    qdS = zeros(N, mSeg);
                    qddS = zeros(N, mSeg);
                elseif useTrap
                    [qS, qdS, qddS] = trapveltraj([qa, qb], mSeg, 'EndTime', segDur);
                else
                    [qS, qdS, qddS] = quinticpolytraj([qa, qb], [0.0, segDur], tSeg);
                end

                if seg == 1
                    idxDst = 1:mSeg;
                    idxSrc = 1:mSeg;
                else
                    idxDst = writePos:(writePos + mSeg - 2);
                    idxSrc = 2:mSeg;
                end
                Q(:, idxDst) = qS(:, idxSrc);
                Qd(:, idxDst) = qdS(:, idxSrc);
                Qdd(:, idxDst) = qddS(:, idxSrc);
                tVec(idxDst) = tOffset + tSeg(idxSrc);
                writePos = idxDst(end) + 1;
                tOffset = tOffset + segDur;
            end

            tcpPath = zeros(3, totalPts);
            for k = 1:totalPts
                [~, tcpPos] = obj.ModelSpec.forwardKinematics(Q(:, k));
                tcpPath(:, k) = tcpPos;
            end
            qGoalCol = Q(:, end);
            [~, ~, goalTform] = obj.ModelSpec.forwardKinematics(qGoalCol);

            verdict = obj.SafetyGate.evaluate(Q, Qd, tVec, qStartCol);

            plan = struct( ...
                'ProfileType', prof, ...
                'DurationSec', tVec(end), ...
                'TimeSec', tVec, ...
                'Q', Q, ...
                'Qd', Qd, ...
                'Qdd', Qdd, ...
                'QStart', qStartCol, ...
                'QGoal', qGoalCol, ...
                'TcpPath', tcpPath, ...
                'GoalTform', goalTform, ...
                'Verdict', verdict, ...
                'SafetySignature', []);
            plan.SafetySignature = obj.computePlanSignature(plan);

            obj.LastPlan = plan;
            obj.HasValidPlan = verdict.IsAllowed;
        end

        function sendReport = executePlan(obj, plan, conn, stateBuffer, dryRun)
        %EXECUTEPLAN Publie une trajectoire UNIQUEMENT si SafetyGate a donné son feu vert (5/5).
            if nargin < 5 || isempty(dryRun)
                dryRun = false;
            end
            if nargin < 4
                stateBuffer = [];
            end
            if nargin < 3
                conn = [];
            end

            if isempty(plan) || ~isfield(plan, 'Q') || isempty(plan.Q)
                if isfield(plan, 'Verdict') && isstruct(plan.Verdict) && isfield(plan.Verdict, 'IsAllowed') && ~plan.Verdict.IsAllowed
                    error('nedtwin:TrajectoryPlanner:SafetyGateBlocked', ...
                        'Envoi refusé par SafetyGate : %s', plan.Verdict.SummaryFr);
                end
                error('nedtwin:TrajectoryPlanner:EmptyPlan', ...
                    'Aucune trajectoire valide n''est préparée.');
            end

            % Réutiliser le verdict si et seulement si la signature d'intégrité du plan et des seuils SafetyGate est intacte
            if isfield(plan, 'Verdict') && isstruct(plan.Verdict) ...
                    && isfield(plan, 'SafetySignature') && ~isempty(plan.SafetySignature) ...
                    && isequal(plan.SafetySignature, obj.computePlanSignature(plan))
                freshVerdict = plan.Verdict;
            else
                freshVerdict = obj.SafetyGate.evaluate(plan.Q, plan.Qd, plan.TimeSec, plan.QStart);
            end
            if ~freshVerdict.IsAllowed
                error('nedtwin:TrajectoryPlanner:SafetyGateBlocked', ...
                    'Envoi refusé par SafetyGate : %s', freshVerdict.SummaryFr);
            end

            sendReport = send_trajectory(plan.QGoal, ...
                'Connection', conn, ...
                'DurationSec', plan.DurationSec, ...
                'SafetyMarginDeg', obj.SafetyGate.SafetyMarginDeg, ...
                'MaxVelRadPerSec', obj.SafetyGate.MaxVelRadPerSec, ...
                'JointNames', obj.ModelSpec.RosJointNames, ...
                'JointLimitsRad', obj.ModelSpec.ConservativeLimitsRad, ...
                'CurrentPositionsRad', plan.QStart, ...
                'WaypointsRad', plan.Q, ...
                'WaypointVelocitiesRad', plan.Qd, ...
                'WaypointTimesSec', plan.TimeSec, ...
                'DryRun', logical(dryRun));

            if ~dryRun && ~isempty(stateBuffer) && isa(stateBuffer, 'nedtwin.StateBuffer')
                tcpCached = [];
                if isfield(plan, 'TcpPath')
                    tcpCached = plan.TcpPath;
                end
                stateBuffer.registerCommandTrajectory(plan.Q, plan.TimeSec, [], tcpCached);
            end
        end
    end

    methods (Access = private)
        function sig = computePlanSignature(obj, plan)
            sg = obj.SafetyGate;
            qVec = double(plan.Q(:));
            qdVec = double(plan.Qd(:));
            tVec = double(plan.TimeSec(:));
            qsVec = double(plan.QStart(:));
            wQ = (1:numel(qVec))';
            wQd = (1:numel(qdVec))';
            sig = [ ...
                double(size(plan.Q, 1)), double(size(plan.Q, 2)), ...
                sum(qVec .* wQ), sum(abs(qVec)), ...
                sum(qdVec .* wQd), sum(abs(qdVec)), ...
                sum(tVec), tVec(1), tVec(end), ...
                sum(qsVec .* (1:numel(qsVec))'), ...
                double(sg.SafetyMarginDeg), double(sg.MaxVelRadPerSec), ...
                double(sg.TableZMeters), double(sg.TableClearanceMeters), ...
                double(sg.ManipulabilityMin), double(sg.MaxCollisionKeyframes), ...
                double(sg.EnableSelfCollisionCheck), double(sg.EnableTableCheck), ...
                double(sg.BlockOnSingularity), ...
                double(sum(double(char(obj.ModelSpec.ModelKey))))];
        end
    end
end
