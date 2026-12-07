classdef TestRecorderReplay < matlab.unittest.TestCase
%TESTRECORDERREPLAY Tests unitaires de l'enregistreur de vol (.mat + .csv) et du moteur REPLAY (x0,25 à x4).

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
        function testRejectsEmptyBufferAndInvalidSpeeds(tc)
            spec = nedtwin.RobotModelSpec.load('ned');
            buf = nedtwin.StateBuffer(spec, 64);
            rec = nedtwin.Recorder();

            tc.verifyError(@() rec.saveFromBuffer(buf, tempdir, 'empty'), 'nedtwin:Recorder:EmptyBuffer');
            tc.verifyError(@() rec.setSpeedFactor(0.10), 'nedtwin:Recorder:InvalidSpeed');
            tc.verifyError(@() rec.setSpeedFactor(5.00), 'nedtwin:Recorder:InvalidSpeed');
            tc.verifyError(@() rec.setSpeedFactor(NaN), 'nedtwin:Recorder:InvalidSpeed');
        end

        function testMatAndCsvRoundTripAndVariableSpeedPlayback(tc)
            spec = nedtwin.RobotModelSpec.load('ned');
            buf = nedtwin.StateBuffer(spec, 256);

            qTarget = [0.30; -0.20; 0.35; 0.10; -0.40; 0.25];
            buf.registerCommandTrajectory([zeros(6, 1), qTarget], [0, 2.0], 0.0);
            for k = 1:101
                tk = (k - 1) * 0.02; % 0 .. 2,00 s
                qNow = qTarget * (tk / 2.0);
                msg = struct('name', {spec.RosJointNames}, 'position', qNow, ...
                    'velocity', qTarget / 2.0, ...
                    'header', struct('stamp', struct('sec', int32(floor(tk)), 'nanosec', uint32(0))));
                buf.pushJointState(msg, tk);
            end

            outDir = fullfile(tempdir, sprintf('nedtwin_rec_test_%d', randi(1e6)));
            dirGuard = onCleanup(@() safeRmDir(outDir));

            rec = nedtwin.Recorder();
            files = rec.saveFromBuffer(buf, outDir, 'unit_test');
            tc.verifyTrue(isfile(files.MatPath));
            tc.verifyTrue(isfile(files.CsvPath));
            tc.verifyEqual(files.SampleCount, 101);
            tc.verifyEqual(files.DurationSec, 2.0, 'AbsTol', 1e-6);

            % Rechargement depuis .mat + vitesses x0,25 et x4 + pause + bornage seek
            recMat = nedtwin.Recorder();
            recMat.loadSessionFile(files.MatPath);
            recMat.setPlaying(true);
            recMat.setSpeedFactor(0.25);
            [qQuarter, ~, qDesQuarter, tQuarter] = recMat.stepPlayback(1.0, false); % 1s murale * 0,25 = 0,25s
            tc.verifyEqual(tQuarter, 0.25, 'AbsTol', 1e-6);
            tc.verifyLessThan(norm(qQuarter - qTarget * (0.25 / 2.0)), 1e-4);
            tc.verifyTrue(all(isfinite(qDesQuarter)));

            recMat.setPlaying(false);
            [~, ~, ~, tPaused] = recMat.stepPlayback(1.0, false);
            tc.verifyEqual(tPaused, 0.25, 'AbsTol', 1e-9, 'En pause, le curseur ne doit pas avancer.');

            recMat.setPlaying(true);
            recMat.setSpeedFactor(4.0);
            [qEnd, ~, ~, tEnd] = recMat.stepPlayback(1.0, false); % 0,25 + 4,0 -> plafonné à 2,0 s (sans boucle)
            tc.verifyEqual(tEnd, 2.0, 'AbsTol', 1e-6);
            tc.verifyFalse(recMat.IsPlaying);
            tc.verifyLessThan(norm(qEnd - qTarget), 1e-4);

            recMat.seek(-5.0);
            tc.verifyEqual(recMat.CursorSec, 0.0);
            recMat.seek(99.0);
            tc.verifyEqual(recMat.CursorSec, 2.0, 'AbsTol', 1e-6);

            % Rechargement indépendant depuis .csv (interopérabilité sans binaire MATLAB)
            recCsv = nedtwin.Recorder();
            recCsv.loadSessionFile(files.CsvPath);
            [qMidCsv, ~, qDesMidCsv] = recCsv.sampleAt(1.0);
            tc.verifyLessThan(norm(qMidCsv - 0.5 * qTarget), 1e-4);
            tc.verifyTrue(all(isfinite(qDesMidCsv)));

            % Cas limite : horodatages dupliqués et QDes partiellement NaN (aucune consigne au début)
            bufEdge = nedtwin.StateBuffer(spec, 64);
            msg0 = struct('name', {spec.RosJointNames}, 'position', zeros(6, 1), 'velocity', zeros(6, 1));
            bufEdge.pushJointState(msg0, 0.00);
            bufEdge.pushJointState(msg0, 0.00); % horodatage identique
            bufEdge.registerCommandTrajectory([zeros(6, 1), qTarget], [0, 1.0], 0.50);
            msg1 = struct('name', {spec.RosJointNames}, 'position', 0.5 * qTarget, 'velocity', zeros(6, 1));
            bufEdge.pushJointState(msg1, 1.00);
            edgeFiles = rec.saveFromBuffer(bufEdge, outDir, 'edge_dup_nan');
            recEdge = nedtwin.Recorder();
            recEdge.loadSessionFile(edgeFiles.MatPath);
            [qE0, ~, qdE0] = recEdge.sampleAt(0.0);
            tc.verifyEqual(numel(qE0), 6);
            tc.verifyTrue(all(isnan(qdE0)));
            [qE1, ~, qdE1] = recEdge.sampleAt(1.0);
            tc.verifyLessThan(norm(qE1 - 0.5 * qTarget), 1e-5);
            tc.verifyTrue(all(isfinite(qdE1)));
        end
    end
end

function safeRmDir(d)
    if isfolder(d)
        try
            rmdir(d, 's');
        catch
        end
    end
end
