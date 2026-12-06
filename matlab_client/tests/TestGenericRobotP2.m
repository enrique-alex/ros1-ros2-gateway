classdef TestGenericRobotP2 < matlab.unittest.TestCase
%TESTGENERICROBOTP2 Vérifie la généricité Couche 1 (TEST-08) : Universal UR5e et URDF externe 4 DDL avec mappage d'axes.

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
        function testUniversalUR5eFollowsMockAndExecutesTrajectory(tc)
            setup_ros2_env('Mode', 'local', 'DomainID', 42);
            app = nedtwin.launch('Mode', 'mock', 'Model', 'ur5e', 'Visible', false);
            cleaner = onCleanup(@() app.close());

            tc.verifyEqual(app.ModelKey, 'ur5e');
            tc.verifyEqual(app.ModelSpec.NumJoints, 6);
            tc.verifyEqual(app.ModelSpec.UrdfJointNames{1}, 'shoulder_pan_joint');
            tc.verifyEqual(app.ModelSpec.RosJointNames{1}, 'joint_1');

            tWait = tic;
            while app.Buffer.Count < 10 && toc(tWait) < 10.0
                pause(0.05);
                drawnow limitrate;
            end
            tc.verifyGreaterThanOrEqual(app.Buffer.Count, 10, ...
                'L''UR5e doit recevoir /joint_states du mock local via le mappage automatique des 6 axes.');

            qGoalUr5e = [0.45; -1.20; 1.10; -1.40; -1.57; 0.30];
            plan = app.prepareTargetTrajectory(qGoalUr5e, 3.5, 'quintic');
            tc.verifyTrue(plan.Verdict.IsAllowed, plan.Verdict.SummaryFr);
            tc.verifyTrue(app.isSendButtonEnabled());

            rep = app.sendPreparedTrajectory();
            tc.verifyTrue(rep.Sent);

            for k = 1:95
                pause(0.04);
                drawnow limitrate;
            end
            qNow = app.Buffer.latestSnapshot().QReal;
            tc.verifyLessThan(max(abs(qNow - qGoalUr5e)), 0.12, ...
                'Le jumeau UR5e doit suivre la trajectoire commandée via le simulateur ROS 2.');

            app.close();
            clear cleaner;
        end

        function testCustom4DofUrdfAxisMappingAndHotSwitch(tc)
            testsDir = fileparts(mfilename('fullpath'));
            urdf4Path = fullfile(fileparts(testsDir), 'urdf', 'generic_4dof_arm.urdf');
            tc.verifyTrue(isfile(urdf4Path));

            rosAxes4 = {'axis_1'; 'axis_2'; 'axis_3'; 'axis_4'};
            spec4 = nedtwin.RobotModelSpec.load('custom', ...
                'UrdfPath', urdf4Path, 'RosJointNames', rosAxes4);
            tc.verifyEqual(spec4.NumJoints, 4);
            tc.verifyEqual(spec4.UrdfJointNames, {'urdf_j1'; 'urdf_j2'; 'urdf_j3'; 'urdf_j4'});

            % Vérifier le refus explicite si le mappage d'axes n'a pas la bonne dimension
            tc.verifyError(@() spec4.setRosJointNames({'a1'; 'a2'}), 'nedtwin:RobotModelSpec:InvalidJointMap');
            tc.verifyError(@() nedtwin.RobotModelSpec.load('custom', 'UrdfPath', 'inexistant.urdf'), ...
                'nedtwin:RobotModelSpec:MissingUrdf');

            % Vérifier l'exactitude cinématique directe rapide par rapport à getTransform
            qTest4 = [0.40; -0.30; 0.55; -0.25];
            [Tb, tcpPos] = spec4.forwardKinematics(qTest4);
            Tref = double(getTransform(spec4.Tree, qTest4, spec4.EndEffectorName));
            tc.verifyLessThan(norm(tcpPos - Tref(1:3, 4)), 1e-11);
            tc.verifyEqual(size(Tb, 3), spec4.NumBodies);

            % Lancer NedTwin sur Ned 1 (mode replay sans DDS), basculer à chaud sur l'URDF 4 axes puis activer MOCK
            setup_ros2_env('Mode', 'local', 'DomainID', 42);
            app = nedtwin.launch('Mode', 'replay', 'Model', 'ned', 'Visible', false);
            cleaner = onCleanup(@() app.close());

            app.loadCustomUrdf(urdf4Path, rosAxes4, '/joint_trajectory_controller/command');
            tc.verifyEqual(app.ModelKey, 'custom');
            tc.verifyEqual(app.ModelSpec.NumJoints, 4);

            app.switchMode('mock');
            tWait = tic;
            while app.Buffer.Count < 10 && toc(tWait) < 10.0
                pause(0.05);
                drawnow limitrate;
            end
            tc.verifyGreaterThanOrEqual(app.Buffer.Count, 10);

            qTarget4 = [0.45; -0.35; 0.50; -0.20];
            plan4 = app.prepareTargetTrajectory(qTarget4, 2.0, 'trapezoidal');
            tc.verifyTrue(plan4.Verdict.IsAllowed, plan4.Verdict.SummaryFr);

            rep4 = app.sendPreparedTrajectory();
            tc.verifyTrue(rep4.Sent);
            tc.verifyEqual(rep4.Topic, '/joint_trajectory_controller/command');
            tc.verifyEqual(numel(rep4.TargetPositionsRad), 4);

            for k = 1:65
                pause(0.04);
                drawnow limitrate;
            end
            qFinal4 = app.Buffer.latestSnapshot().QReal;
            tc.verifyLessThan(max(abs(qFinal4 - qTarget4)), 0.12, ...
                sprintf('qFinal4=[%s] vs qTarget4=[%s]', num2str(qFinal4', '%.3f '), num2str(qTarget4', '%.3f ')));

            app.close();
            clear cleaner;
        end
    end
end
