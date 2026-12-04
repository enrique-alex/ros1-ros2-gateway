classdef TestGatewayAndDiagnostics < matlab.unittest.TestCase
%TESTGATEWAYANDDIAGNOSTICS Vérifie le synoptique passerelle 4 étages et le diagnostic consigne/réel (P1).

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
        function testTrackingDiagnosticsRmsMaxAndSettlingTime(tc)
            spec = nedtwin.RobotModelSpec.load('ned');
            buf = nedtwin.StateBuffer(spec, 500);

            qStart = zeros(6, 1);
            qGoal  = [0.40; -0.25; 0.30; 0.0; -0.35; 0.20];
            tCmd   = linspace(0, 1.5, 31);
            qCmd   = qStart + (qGoal - qStart) .* (tCmd / 1.5);
            buf.registerCommandTrajectory(qCmd, tCmd, 0.0);

            % Simuler un asservissement avec constante de temps tau = 0,10 s pendant 2,5 s (50 Hz)
            dt = 0.02;
            tau = 0.10;
            qActual = qStart;
            for k = 1:125
                tk = k * dt;
                if tk <= 1.5
                    qRef = qStart + (qGoal - qStart) * (tk / 1.5);
                else
                    qRef = qGoal;
                end
                qActual = qActual + (dt / (tau + dt)) * (qRef - qActual);
                msg = struct('name', {spec.RosJointNames}, 'position', qActual, 'velocity', zeros(6, 1), ...
                    'header', struct('stamp', struct('sec', int32(floor(tk)), 'nanosec', uint32(0))));
                buf.pushJointState(msg, tk);
            end

            diag = buf.computeTrackingDiagnostics(10.0, deg2rad(1.0));
            tc.verifyTrue(diag.HasCommand);
            tc.verifyGreaterThan(diag.RmsErrorDeg(1), 0.2, 'L''erreur RMS sur J1 doit refléter le traînage dynamique.');
            tc.verifyGreaterThanOrEqual(diag.MaxErrorDeg(1), diag.RmsErrorDeg(1));
            tc.verifyGreaterThan(diag.TcpMaxErrorMm, 0.5);
            tc.verifyTrue(all(isfinite(diag.SettlingTimeSec)), 'Tous les axes doivent être établis à +-1 deg après 2,5 s.');
            tc.verifyLessThan(diag.SettlingTimeSec(1), 0.60);
        end

        function testLiveGatewaySynopticRttCouche2AndLinkLossRecovery(tc)
            setup_ros2_env('Mode', 'local', 'DomainID', 42);
            app = nedtwin.launch('Mode', 'mock', 'Model', 'ned', 'Visible', false);
            cleaner = onCleanup(@() app.close());

            tWait = tic;
            while (app.Buffer.Count < 20 || ~app.Health.HasRttEcho) && toc(tWait) < 8.0
                pause(0.04);
                drawnow limitrate;
            end
            % Pomper la boucle d'événements en pas fins (comme en session interactive) pendant 0,8 s
            for k = 1:20
                pause(0.04);
                drawnow limitrate;
            end

            tc.verifyTrue(app.Health.HasRttEcho, 'L''écho monotone /gateway/heartbeat_echo doit fournir le RTT en MOCK.');
            % En MOCK mono-processus, l'aller-retour traverse 2 files de callbacks MATLAB (typ. 20-250 ms)
            tc.verifyLessThan(app.Health.LastRttMs, 350.0, ...
                sprintf('RTT post-découverte trop élevé : %.2f ms', app.Health.LastRttMs));

            repOk = app.Health.evaluate(app.Buffer.computeStreamStats(4.0, 50.0));
            tc.verifyEqual(repOk.GlobalLevel, 'OK', ...
                sprintf('Attendu OK, reçu %s (%s | %s | %s)', repOk.GlobalLevel, ...
                repOk.Stage1.Title, repOk.Stage2.Title, repOk.Stage3.Title));
            tc.verifyFalse(repOk.IsDegraded);

            % Tester les services Couche 2 (calibration + learning mode) sans ros2genmsg
            conn = app.getConnection();
            [okCal, ~] = conn.callCalibrate(3.0);
            tc.verifyTrue(okCal);
            [okLm, ~] = conn.callLearningMode(true, 3.0);
            tc.verifyTrue(okLm);
            [okLmOff, ~] = conn.callLearningMode(false, 3.0);
            tc.verifyTrue(okLmOff);

            % Simuler une coupure réseau (arrêt publication télémétrie) -> détection <= 1,8 s
            sim = app.getMockHandle();
            sim.setTelemetryPaused(true);
            pause(1.75);
            repLost = app.Health.evaluate(app.Buffer.computeStreamStats(4.0, 50.0));
            tc.verifyTrue(repLost.IsDegraded, 'La perte de /joint_states doit activer le mode dégradé (< 1,8 s).');
            tc.verifyEqual(repLost.GlobalLevel, 'ERROR');

            % Reprise réseau -> retour automatique à l'état nominal sans redémarrer
            sim.setTelemetryPaused(false);
            sim.setIdleWave(true);
            for k = 1:22
                pause(0.04);
                drawnow limitrate;
            end
            repRecov = app.Health.evaluate(app.Buffer.computeStreamStats(2.0, 50.0));
            tc.verifyFalse(repRecov.IsDegraded, ...
                sprintf('Reprise attendue OK, reçu %s (%s | %s | %s)', repRecov.GlobalLevel, ...
                repRecov.Stage1.Title, repRecov.Stage2.Title, repRecov.Stage3.Title));

            app.close();
            clear cleaner;
        end
    end
end
