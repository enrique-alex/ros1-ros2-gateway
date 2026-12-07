classdef TestSafetySettingsAndLearning < matlab.unittest.TestCase
%TESTSAFETYSETTINGSANDLEARNING Vérifie les réglages de sécurité modifiables dans l'IHM et le mode apprentissage.

    methods (TestClassSetup)
        function addPaths(~)
            testsDir = fileparts(mfilename('fullpath'));
            matlabClientDir = fileparts(testsDir);
            addpath(matlabClientDir);
            addpath(fullfile(matlabClientDir, 'src'));
            addpath(fullfile(matlabClientDir, 'config'));
        end
    end

    methods (Test)
        function testSingularityWarningVsStrictAndLiveSafetySettings(tc)
            setup_ros2_env('Mode', 'local', 'DomainID', 42);
            app = nedtwin.launch('Mode', 'replay', 'Model', 'ned', 'Visible', false);
            cleaner = onCleanup(@() app.close());
            app.Recorder.setPlaying(false);
            app.Buffer.reset();

            % Pose Repos (J5 = 0 deg, singularité poignet) : autorisée avec avertissement par défaut dans NedTwin
            qRepos = app.ModelSpec.NamedPoses.Repos;
            pWarn = app.prepareTargetTrajectory(qRepos, 2.5, 'quintic');
            tc.verifyTrue(pWarn.Verdict.IsAllowed, ['La pose Repos (J5=0) doit être autorisée en espace articulaire par défaut : ' pWarn.Verdict.SummaryFr]);
            tc.verifyTrue(pWarn.Verdict.HasWarnings);
            tc.verifyTrue(pWarn.Verdict.Checks(5).Warning);
            tc.verifyTrue(app.isSendButtonEnabled());

            % Activer le blocage strict sur singularité -> la même pose est refusée et Exécuter est verrouillé
            app.applySafetySettings('BlockOnSingularity', true);
            pStrict = app.prepareTargetTrajectory(qRepos, 2.5, 'quintic');
            tc.verifyFalse(pStrict.Verdict.IsAllowed);
            tc.verifyFalse(pStrict.Verdict.Checks(5).Passed);
            tc.verifyFalse(app.isSendButtonEnabled());

            % Ajuster la vitesse max à la hausse débloque une trajectoire rapide refusée à 1.0 rad/s
            app.applySafetySettings('BlockOnSingularity', false, 'MaxVelRadPerSec', 1.0);
            qFast = [0.85; -0.25; 0.30; 0.0; -0.40; 0.0];
            pTooFast = app.prepareTargetTrajectory(qFast, 1.0, 'quintic');
            tc.verifyFalse(pTooFast.Verdict.IsAllowed);
            tc.verifyFalse(pTooFast.Verdict.Checks(2).Passed);

            app.applySafetySettings('MaxVelRadPerSec', 1.8);
            pNowFastOk = app.prepareTargetTrajectory(qFast, 1.0, 'quintic');
            tc.verifyTrue(pNowFastOk.Verdict.IsAllowed, pNowFastOk.Verdict.SummaryFr);
            tc.verifyTrue(app.isSendButtonEnabled());

            % Désactiver puis réactiver la garde table + reset défauts prudents
            app.applySafetySettings('EnableTableCheck', false, 'EnableSelfCollision', false);
            tc.verifyFalse(app.SafetyGate.EnableTableCheck);
            tc.verifyFalse(app.SafetyGate.EnableSelfCollisionCheck);
            app.resetSafetyDefaults();
            tc.verifyTrue(app.SafetyGate.EnableTableCheck);
            tc.verifyTrue(app.SafetyGate.EnableSelfCollisionCheck);
            tc.verifyEqual(app.SafetyGate.MaxVelRadPerSec, app.ModelSpec.DefaultMaxVelRad, 'AbsTol', 1e-9);
            tc.verifyFalse(app.SafetyGate.BlockOnSingularity);

            app.close();
            clear cleaner;
        end

        function testLearningModeCaptureAndMultiPointExecutionInMock(tc)
            setup_ros2_env('Mode', 'local', 'DomainID', 42);
            app = nedtwin.launch('Mode', 'mock', 'Model', 'ned', 'Visible', false);
            cleaner = onCleanup(@() app.close());

            tWait = tic;
            while app.Buffer.Count < 10 && toc(tWait) < 6.0
                pause(0.04);
                drawnow limitrate;
            end
            tc.verifyGreaterThanOrEqual(app.Buffer.Count, 10);

            % Activer le mode apprentissage (/gateway/ned/learning_mode)
            [okOn, ~] = app.setLearningMode(true);
            tc.verifyTrue(okOn, 'L''activation du mode apprentissage doit réussir en mode MOCK.');

            % Déplacer le bras mock directement et enregistrer 2 points de passage
            sim = app.getMockHandle();
            qPt1 = [0.25; -0.25; 0.30; 0.0; -0.40; 0.10];
            qPt2 = [-0.30; -0.20; 0.35; 0.15; -0.45; -0.15];
            sim.setDirectPositions(qPt1);
            pause(0.25);
            drawnow;
            c1 = app.captureLearnedWaypoint('real');
            tc.verifyEqual(c1, 1);

            sim.setDirectPositions(qPt2);
            pause(0.25);
            drawnow;
            c2 = app.captureLearnedWaypoint('real');
            tc.verifyEqual(c2, 2);

            % Revenir près du zéro, quitter le mode apprentissage et exécuter la séquence apprise
            sim.setDirectPositions(zeros(6, 1));
            pause(0.25);
            drawnow;
            [okOff, ~] = app.setLearningMode(false);
            tc.verifyTrue(okOff);

            repSeq = app.executeLearnedSequence(1.2, 'quintic');
            tc.verifyTrue(repSeq.Sent);
            tc.verifyGreaterThanOrEqual(repSeq.DurationSec, 2.3);

            pause(2.7);
            drawnow;
            qEnd = app.Buffer.latestSnapshot().QReal;
            tc.verifyLessThan(max(abs(qEnd - qPt2)), 0.12, ...
                'Le bras MOCK doit atteindre le dernier point de la séquence apprise.');

            app.clearLearnedWaypoints();
            tc.verifyEqual(app.getLearnedWaypointCount(), 0);

            app.close();
            clear cleaner;
        end
    end
end
