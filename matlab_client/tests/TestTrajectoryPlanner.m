classdef TestTrajectoryPlanner < matlab.unittest.TestCase
%TESTTRAJECTORYPLANNER Tests unitaires et d'intégration de TrajectoryPlanner + 3 robots superposés.

    properties
        Spec
        Gate
        Planner
    end

    methods (TestClassSetup)
        function setup(tc)
            testsDir = fileparts(mfilename('fullpath'));
            matlabClientDir = fileparts(testsDir);
            addpath(matlabClientDir);
            addpath(fullfile(matlabClientDir, 'src'));
            addpath(fullfile(matlabClientDir, 'config'));

            tc.Spec = nedtwin.RobotModelSpec.load('ned');
            tc.Gate = nedtwin.SafetyGate(tc.Spec);
            tc.Planner = nedtwin.TrajectoryPlanner(tc.Spec, tc.Gate);
        end
    end

    methods (Test)
        function testQuinticAndTrapezoidalProfilesRespectBoundaryConditions(tc)
            q0 = zeros(6, 1);
            q1 = [0.25; -0.30; 0.40; 0.10; -0.45; 0.20];

            pQuint = tc.Planner.planJointTrajectory(q0, q1, 3.0, 'quintic', 60);
            tc.verifyTrue(pQuint.Verdict.IsAllowed, pQuint.Verdict.SummaryFr);
            tc.verifyEqual(size(pQuint.Q), [6, 60]);
            tc.verifyLessThan(norm(pQuint.Q(:, 1) - q0), 1e-10);
            tc.verifyLessThan(norm(pQuint.Q(:, end) - q1), 1e-10);
            tc.verifyLessThan(norm(pQuint.Qd(:, 1)), 1e-10);
            tc.verifyLessThan(norm(pQuint.Qd(:, end)), 1e-10);

            pTrap = tc.Planner.planJointTrajectory(q0, q1, 3.0, 'trapezoidal', 60);
            tc.verifyTrue(pTrap.Verdict.IsAllowed, pTrap.Verdict.SummaryFr);
            tc.verifyLessThan(norm(pTrap.Q(:, end) - q1), 1e-8);
        end

        function testCartesianInverseKinematicsReachableAndUnreachable(tc)
            qRef = [0.20; -0.35; 0.45; 0.0; -0.50; 0.15];
            [xyzM, rpyDeg] = tc.Planner.computeCartesianPose(qRef);
            [qSol, ikRep] = tc.Planner.solveCartesianTarget(xyzM, rpyDeg, zeros(6, 1), false);
            tc.verifyTrue(ikRep.IsReachable, ikRep.MessageFr);
            tc.verifyLessThan(ikRep.PositionErrorMm, 2.0);

            plan = tc.Planner.planJointTrajectory(zeros(6, 1), qSol, 3.0, 'quintic', 40);
            tc.verifyTrue(plan.Verdict.IsAllowed);

            % Cible à 2,5 mètres -> hors d'atteinte d'un Niryo Ned (portée ~0,44 m)
            [~, ikFar] = tc.Planner.solveCartesianTarget([2.5; 0.0; 0.5], [0; 0; 0], zeros(6, 1), true);
            tc.verifyFalse(ikFar.IsReachable);
        end

        function testExecutePlanRefusesUnsafeAndDisablesSendButtonInApp(tc)
            badPlan = tc.Planner.planJointTrajectory(zeros(6, 1), [0; 0.85; 0; 0; 0; 0], 2.0, 'quintic', 30);
            tc.verifyFalse(badPlan.Verdict.IsAllowed);
            tc.verifyError(@() tc.Planner.executePlan(badPlan, [], [], true), ...
                'nedtwin:TrajectoryPlanner:SafetyGateBlocked');

            % Vérifier dans l'application que le bouton Envoyer se verrouille/déverrouille et que
            % les 3 robots (Réel, Consigne bleue, Prévisualisation orange) fonctionnent en MOCK
            setup_ros2_env('Mode', 'local', 'DomainID', 42);
            app = nedtwin.launch('Mode', 'mock', 'Model', 'ned', 'Visible', false);
            cleaner = onCleanup(@() app.close());

            tDisc = tic;
            while app.Buffer.Count == 0 && toc(tDisc) < 3.5
                pause(0.05);
            end

            % 1. Cible dangereuse (vitesse trop rapide : 1.5 rad en 0.5 s = 3 rad/s) -> bouton verrouillé
            pUnsafe = app.prepareTargetTrajectory([1.5; 0; 0; 0; 0; 0], 0.5, 'quintic');
            tc.verifyFalse(pUnsafe.Verdict.IsAllowed);
            tc.verifyFalse(app.isSendButtonEnabled());

            % 2. Cible sûre -> bouton déverrouillé + prévisualisation fantôme orange + envoi vers MOCK
            qTarget = [0.30; -0.25; 0.35; 0.0; -0.40; 0.15];
            pSafe = app.prepareTargetTrajectory(qTarget, 2.0, 'quintic');
            tc.verifyTrue(pSafe.Verdict.IsAllowed, pSafe.Verdict.SummaryFr);
            tc.verifyTrue(app.isSendButtonEnabled());

            app.startPreviewAnimation();
            tc.verifyTrue(app.Renderer.ShowPreviewGhost);

            repSend = app.sendPreparedTrajectory();
            tc.verifyTrue(repSend.Sent);
            tc.verifyTrue(app.Renderer.ShowCmdGhost);

            tExec = tic;
            while toc(tExec) < 4.0
                pause(0.08);
                drawnow limitrate;
                qNow = app.Buffer.latestSnapshot().QReal;
                if max(abs(qNow - qTarget)) < 0.08
                    break;
                end
            end
            qAfter = app.Buffer.latestSnapshot().QReal;
            tc.verifyLessThan(max(abs(qAfter - qTarget)), 0.10, ...
                'Le robot MOCK doit avoir suivi la trajectoire envoyée par TrajectoryPlanner.');

            app.close();
            clear cleaner;
        end
    end
end
