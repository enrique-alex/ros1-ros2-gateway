classdef TestNedTwinP0 < matlab.unittest.TestCase
%TESTNEDTWINP0 Suite matlab.unittest du socle P0 de NedTwin (modèles, buffer, santé, modes, façade).

    methods (TestClassSetup)
        function addClientPaths(~)
            testsDir = fileparts(mfilename('fullpath'));
            matlabClientDir = fileparts(testsDir);
            addpath(matlabClientDir);
            addpath(fullfile(matlabClientDir, 'src'));
            addpath(fullfile(matlabClientDir, 'config'));
        end
    end

    methods (Test)
        function testRobotModelSpecFkMatchesRstNedAndNed2(tc)
            for m = {'ned', 'ned2'}
                spec = nedtwin.RobotModelSpec.load(m{1});
                tc.verifyEqual(spec.NumJoints, 6);
                tc.verifyTrue(all(spec.JointLimitsRad(:, 1) < spec.JointLimitsRad(:, 2)));

                qTest = [0.25; -0.40; 0.55; -0.30; -0.45; 0.70];
                [Tbodies, tcpPos, tcpTform] = spec.forwardKinematics(qTest);
                for b = 1:spec.NumBodies
                    Tref = double(getTransform(spec.Tree, qTest, spec.BodyNames{b}));
                    tc.verifyLessThan(max(abs(Tbodies(:, :, b) - Tref), [], 'all'), 1e-11, ...
                        sprintf('Écart FK sur %s (%s)', spec.BodyNames{b}, m{1}));
                end
                TtcpRef = double(getTransform(spec.Tree, qTest, spec.EndEffectorName));
                tc.verifyLessThan(max(abs(tcpTform - TtcpRef), [], 'all'), 1e-11);
                tc.verifyLessThan(norm(tcpPos - TtcpRef(1:3, 4)), 1e-11);
            end
        end

        function testJointStateMappingPermutedAndFallback(tc)
            spec = nedtwin.RobotModelSpec.load('ned');
            shuffledNames = {'joint_6'; 'joint_4'; 'joint_2'; 'joint_1'; 'joint_5'; 'joint_3'};
            shuffledVals  = [0.6; 0.4; -0.2; 0.1; -0.5; 0.3];
            [qMap, nMatched] = spec.mapFromRosJointState(shuffledNames, shuffledVals);
            tc.verifyEqual(nMatched, 6);
            tc.verifyLessThan(norm(qMap - [0.1; -0.2; 0.3; 0.4; -0.5; 0.6]), 1e-12);

            % Fallback positionnel si les noms d'axes viennent d'un robot générique inconnu
            [qGen, nGen] = spec.mapFromRosJointState({'a1'; 'a2'; 'a3'; 'a4'}, [0.11; 0.22; 0.33; 0.44], zeros(6, 1));
            tc.verifyEqual(nGen, 4);
            tc.verifyLessThan(norm(qGen - [0.11; 0.22; 0.33; 0.44; 0; 0]), 1e-12);
        end

        function testStateBufferWrapAroundAndStats(tc)
            spec = nedtwin.RobotModelSpec.load('ned');
            buf = nedtwin.StateBuffer(spec, 64);

            snap0 = buf.latestSnapshot();
            tc.verifyFalse(snap0.HasData);

            dt = 0.02; % 50 Hz
            for k = 1:150
                t = k * dt;
                q = 0.1 * sin(t) * ones(6, 1);
                msg = struct('name', {spec.RosJointNames}, 'position', q, 'velocity', zeros(6, 1), ...
                    'header', struct('stamp', struct('sec', int32(floor(t)), 'nanosec', uint32(0))));
                buf.pushJointState(msg, t);
            end

            tc.verifyEqual(buf.Count, 64);
            tc.verifyEqual(buf.WriteCount, uint64(150));

            rec = buf.exportRecordingStruct();
            tc.verifyEqual(rec.SampleCount, 64);
            tc.verifyTrue(all(diff(rec.TimeSec) > 0), 'Les instants après rebouclage circulaire doivent être strictement croissants.');

            st = buf.computeStreamStats(2.0, 50.0);
            tc.verifyEqual(st.RateHz, 50.0, 'AbsTol', 0.5);
            tc.verifyLessThan(st.JitterStdMs, 0.05);
        end

        function testGatewayHealthDegradedAndRtt(tc)
            gh = nedtwin.GatewayHealth('live');
            echoMsg = struct('stamp', struct('sec', int32(10), 'nanosec', uint32(500000000)));
            gh.onHeartbeatEchoMsg(echoMsg, 10.5042); % RTT = 4,2 ms
            tc.verifyTrue(gh.HasRttEcho);
            tc.verifyEqual(gh.LastRttMs, 4.2, 'AbsTol', 0.05);

            wdFail = struct('data', '{"state":"FAILSAFE","reason":"Perte robot","joint_age_sec":2.1}');
            gh.onWatchdogMsg(wdFail);
            rep = gh.evaluate(struct('SampleCount', 10, 'RateHz', 0, 'JitterStdMs', 0, 'DropPct', 100, 'AgeSec', 2.1));
            tc.verifyEqual(rep.GlobalLevel, 'ERROR');
            tc.verifyTrue(rep.IsDegraded);
        end

        function testAppP0LifecycleModesEstopAndFacade(tc)
            setup_ros2_env('Mode', 'local', 'DomainID', 42);
            app = nedtwin.launch('Mode', 'mock', 'Model', 'ned', 'Visible', false);
            cleaner = onCleanup(@() app.close());

            % Attendre la découverte Fast DDS Unicast (<= 3 s) puis vérifier l'acquisition continue
            tDisc = tic;
            while app.Buffer.Count == 0 && toc(tDisc) < 3.5
                pause(0.05);
            end
            tc.verifyTrue(app.Buffer.latestSnapshot().HasData, 'NedTwin en mode MOCK doit recevoir /joint_states par callback.');
            pause(0.3);
            w0 = double(app.Buffer.WriteCount);
            pause(1.2);
            w1 = double(app.Buffer.WriteCount);
            tc.verifyGreaterThanOrEqual(w1 - w0, 20, 'Débit effectif par callback en MOCK insuffisant.');

            % Bascule à chaud Ned 1 -> Ned 2 sans redémarrer (zéro GraphicsPlaceholder)
            app.switchModel('ned2');
            pause(0.6);
            tc.verifyEqual(app.ModelKey, 'ned2');
            tc.verifyGreaterThan(app.Buffer.Count, 5);

            % Test de l'arrêt d'urgence /gateway/ned/stop en MOCK
            [okStop, ~] = app.triggerEmergencyStop();
            tc.verifyTrue(okStop, 'L''arrêt d''urgence /gateway/ned/stop doit réussir en mode MOCK.');
            pause(0.60);
            drawnow;
            qFrozen1 = app.Buffer.latestSnapshot().QReal;
            pause(0.30);
            drawnow;
            qFrozen2 = app.Buffer.latestSnapshot().QReal;
            tc.verifyLessThan(max(abs(qFrozen2 - qFrozen1)), 1e-3, 'Le robot mock doit être figé après arrêt d''urgence.');

            % Bascule à chaud vers REPLAY (libère les nœuds DDS)
            app.switchMode('replay');
            pause(0.7);
            tc.verifyEqual(app.Mode, 'replay');
            tc.verifyTrue(app.Buffer.latestSnapshot().HasData);

            % Bascule à chaud vers LIVE sans RPi -> ne doit pas planter et doit signaler l'état dégradé
            app.switchMode('live');
            pause(0.4);
            tc.verifyEqual(app.Mode, 'live');
            repLive = app.Health.evaluate(app.Buffer.computeStreamStats());
            tc.verifyTrue(repLive.IsDegraded);

            % Fermeture propre et vérification d'absence de timers orphelins
            app.close();
            clear cleaner;
            tc.verifyEmpty(timerfind('Name', 'NedTwinRenderTimer'));
            tc.verifyEmpty(timerfind('Name', 'MockNedLocalTimer'));

            % Vérifier la façade rétrocompatible monitor_joint_states (TEST-03 / TEST-10)
            setup_ros2_env('Mode', 'local', 'DomainID', 42);
            sim = mock_ned_local('RateHz', 50);
            simGuard = onCleanup(@() sim.stop());
            sumHeadless = monitor_joint_states('DurationSec', 1.2, 'Headless', true);
            tc.verifyGreaterThanOrEqual(sumHeadless.SampleCount, 35);
            tc.verifyEqual(numel(sumHeadless.LastTcpMeters), 3);
            clear simGuard;
        end
    end
end
