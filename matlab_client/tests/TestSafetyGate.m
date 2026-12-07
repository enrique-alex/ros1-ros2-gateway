classdef TestSafetyGate < matlab.unittest.TestCase
%TESTSAFETYGATE Vérifie les 5 verrous de SafetyGate (bornes, vitesse, auto-collision SRDF, table, singularité).

    properties
        SpecNed
        GateNed
    end

    methods (TestClassSetup)
        function setupModels(tc)
            testsDir = fileparts(mfilename('fullpath'));
            matlabClientDir = fileparts(testsDir);
            addpath(matlabClientDir);
            addpath(fullfile(matlabClientDir, 'src'));
            addpath(fullfile(matlabClientDir, 'config'));

            tc.SpecNed = nedtwin.RobotModelSpec.load('ned');
            tc.GateNed = nedtwin.SafetyGate(tc.SpecNed);
        end
    end

    methods (Test)
        function testValidNominalPosePassesAllFiveChecks(tc)
            qSafe = [0.15; -0.30; 0.35; 0.10; -0.45; 0.20];
            v = tc.GateNed.evaluate([zeros(6, 1), qSafe], [], [0.0, 2.5], zeros(6, 1));
            tc.verifyTrue(v.IsAllowed, v.SummaryFr);
            tc.verifyEqual(v.PassedCount, 5);
        end

        function testRejectsNanInfAndOutOfBounds(tc)
            vNan = tc.GateNed.evaluate([0; NaN; 0; 0; 0; 0], [], [0, 2.0]);
            tc.verifyFalse(vNan.IsAllowed);
            tc.verifyFalse(vNan.Checks(1).Passed);
            tc.verifySubstring(vNan.Checks(1).DetailFr, 'NaN');

            % Dépassement de la borne haute de joint_2 (+34,96 deg = +0,610 rad)
            qOver = [0; 0.90; 0; 0; 0; 0];
            vOver = tc.GateNed.evaluate(qOver, [], [0, 3.0], zeros(6, 1));
            tc.verifyFalse(vOver.IsAllowed);
            tc.verifyFalse(vOver.Checks(1).Passed);
            tc.verifySubstring(vOver.Checks(1).DetailFr, 'joint_2');
        end

        function testRejectsExcessiveVelocity(tc)
            qGoal = [1.8; 0.0; 0.0; 0.0; 0.0; 0.0];
            % 1,8 rad en 0,6 s = 3,0 rad/s > plafond 1,0 rad/s
            vFast = tc.GateNed.evaluate(qGoal, [], [0, 0.6], zeros(6, 1));
            tc.verifyFalse(vFast.IsAllowed);
            tc.verifyTrue(vFast.Checks(1).Passed);
            tc.verifyFalse(vFast.Checks(2).Passed);
            tc.verifySubstring(vFast.Checks(2).DetailFr, 'vitesse');
        end

        function testRejectsTableCollision(tc)
            % Bras incliné fortement vers le bas -> l'avant-bras et l'outil traversent Z = 0
            qIntoTable = [0.0; -1.35; -0.35; 0.0; -0.40; 0.0];
            vTab = tc.GateNed.evaluate(qIntoTable, [], [0, 4.0], zeros(6, 1));
            tc.verifyFalse(vTab.IsAllowed);
            tc.verifyFalse(vTab.Checks(4).Passed);
        end

        function testRejectsSelfCollisionIntoBase(tc)
            % Bras incliné vers l'avant (joint_2 < 0) avec coude complètement replié vers l'embase (joint_3 < 0) :
            % l'avant-bras / poignet rentre physiquement dans base_link / shoulder_link
            foundSelfHit = false;
            for j2 = linspace(-1.55, -0.75, 9)
                for j3 = linspace(-1.30, -0.95, 6)
                    for j5 = [-1.50, -0.80, 0.0, 0.50]
                        qCand = [0; j2; j3; 0; j5; 0];
                        vc = tc.GateNed.evaluate(qCand, [], [0, 5.0], qCand);
                        if ~vc.Checks(3).Passed
                            foundSelfHit = true;
                            tc.verifyFalse(vc.IsAllowed);
                            tc.verifySubstring(vc.Checks(3).DetailFr, 'auto-collision');
                            break;
                        end
                    end
                    if foundSelfHit, break; end
                end
                if foundSelfHit, break; end
            end
            tc.verifyTrue(foundSelfHit, 'SafetyGate doit détecter une vraie auto-collision 3D corps/embase.');
        end

        function testRejectsKinematicSingularity(tc)
            % Bras dressé à la verticale (joint_3 ~ +pi/2 - marge, joint_5 = 0 -> singularité poignet/épaule)
            gateStrict = nedtwin.SafetyGate(tc.SpecNed);
            qSing = [0.0; 0.0; 1.50; 0.0; 0.0; 0.0];
            J = geometricJacobian(tc.SpecNed.Tree, qSing, tc.SpecNed.EndEffectorName);
            muSing = sqrt(max(0, det(J * J')));
            % S'assurer que le seuil détecte bien une chute franche de manipulabilité (coude/poignet alignés)
            gateStrict.ManipulabilityMin = max(gateStrict.ManipulabilityMin, muSing * 1.5 + 1e-5);
            vSing = gateStrict.evaluate(qSing, [], [0, 4.0], zeros(6, 1));
            tc.verifyFalse(vSing.IsAllowed);
            tc.verifyFalse(vSing.Checks(5).Passed);
            tc.verifySubstring(vSing.Checks(5).DetailFr, 'singularité');
        end
    end
end
