classdef TestWorkspaceEnvelopeP2 < matlab.unittest.TestCase
%TESTWORKSPACEENVELOPEP2 Vérifie le calcul, la mise en cache .mat hors Git et le rendu 3D de l'enveloppe de travail (P2).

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
        function testWorkspaceCacheHitDistinctModelsAndPlanarFallback(tc)
            specNed = nedtwin.RobotModelSpec.load('ned');
            cFresh = specNed.getOrComputeWorkspaceCloud(600, true);
            tc.verifyFalse(cFresh.FromCache);
            tc.verifyTrue(isfile(cFresh.CacheFile));
            tc.verifyGreaterThan(cFresh.ReachRadiusMaxMeters, 0.35);
            tc.verifyLessThan(cFresh.ReachRadiusMaxMeters, 0.55);
            tc.verifyNotEmpty(cFresh.BoundaryFaces);

            tHit = tic;
            cCached = specNed.getOrComputeWorkspaceCloud(600, false);
            hitMs = toc(tHit) * 1000.0;
            tc.verifyTrue(cCached.FromCache);
            tc.verifyLessThan(hitMs, 150.0, 'La lecture depuis le cache .mat doit être immédiate.');
            tc.verifyEqual(size(cCached.Points), [600, 3]);

            % Cas limite : URDF planaire 2 axes (points 100 % coplanaires dans Y = 0)
            planarUrdf = fullfile(tempdir, sprintf('planar_2dof_%d.urdf', randi(1e6)));
            fileGuard = onCleanup(@() safeDeleteFile(planarUrdf));
            writePlanar2DofUrdf(planarUrdf);
            specPlanar = nedtwin.RobotModelSpec.load('custom', 'UrdfPath', planarUrdf);
            cPlanar = specPlanar.getOrComputeWorkspaceCloud(200, true);
            tc.verifyNotEmpty(cPlanar.BoundaryFaces, 'L''enveloppe d''un bras planaire coplanaire ne doit pas échouer.');
            tc.verifyNotEqual(string(cPlanar.CacheFile), string(cFresh.CacheFile));
            safeDeleteFile(cPlanar.CacheFile);
        end

        function testAppWorkspaceOverlayPersistsAcrossModelSwitch(tc)
            app = nedtwin.launch('Mode', 'replay', 'Model', 'ned', 'Visible', false);
            cleaner = onCleanup(@() app.close());

            tc.verifyFalse(app.Renderer.ShowWorkspace);
            app.setWorkspaceEnvelopeVisible(true);
            tc.verifyTrue(app.Renderer.ShowWorkspace);

            app.switchModel('ned2');
            tc.verifyTrue(app.Renderer.ShowWorkspace, ...
                'L''affichage de l''enveloppe 3D doit être conservé lors d''un changement de modèle.');

            app.setWorkspaceEnvelopeVisible(false);
            tc.verifyFalse(app.Renderer.ShowWorkspace);

            app.close();
            clear cleaner;
        end
    end
end

function writePlanar2DofUrdf(outPath)
    xml = [ ...
        '<?xml version="1.0" encoding="utf-8"?>' newline ...
        '<robot name="planar_2dof">' newline ...
        '  <link name="base_link"/>' newline ...
        '  <link name="link_1"/>' newline ...
        '  <joint name="j1" type="revolute">' newline ...
        '    <parent link="base_link"/><child link="link_1"/>' newline ...
        '    <origin xyz="0 0 0.1" rpy="0 0 0"/><axis xyz="0 1 0"/>' newline ...
        '    <limit lower="-1.2" upper="1.2" effort="10" velocity="1.5"/>' newline ...
        '  </joint>' newline ...
        '  <link name="tool0"/>' newline ...
        '  <joint name="j2" type="revolute">' newline ...
        '    <parent link="link_1"/><child link="tool0"/>' newline ...
        '    <origin xyz="0.2 0 0" rpy="0 0 0"/><axis xyz="0 1 0"/>' newline ...
        '    <limit lower="-1.2" upper="1.2" effort="10" velocity="1.5"/>' newline ...
        '  </joint>' newline ...
        '</robot>' newline];
    fid = fopen(outPath, 'w', 'n', 'UTF-8');
    cleaner = onCleanup(@() fclose(fid));
    fwrite(fid, xml, 'char');
end

function safeDeleteFile(p)
    if isfile(p)
        try
            delete(p);
        catch
        end
    end
end
