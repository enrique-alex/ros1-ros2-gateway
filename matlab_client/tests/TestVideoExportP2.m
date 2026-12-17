classdef TestVideoExportP2 < matlab.unittest.TestCase
%TESTVIDEOEXPORTP2 Vérifie l'export vidéo de session en .mp4 (VideoWriter) et .gif (imwrite) (P2).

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
        function testStandaloneMp4ExportAndValidation(tc)
            rec = nedtwin.Recorder();
            tc.verifyError(@() rec.exportVideo(fullfile(tempdir, 'bad.mkv')), ...
                'nedtwin:Recorder:UnsupportedVideoExt');

            outDir = fullfile(tempdir, sprintf('nedtwin_vid_test_%d', randi(1e6)));
            dirGuard = onCleanup(@() safeRmDir(outDir));

            mp4Path = fullfile(outDir, 'demo_session.mp4');
            infoMp4 = rec.exportVideo(mp4Path, 'DurationSec', 1.0, 'Fps', 10);
            tc.verifyTrue(isfile(mp4Path));
            tc.verifyEqual(infoMp4.FrameCount, 10);
            tc.verifyEqual(mod(infoMp4.WidthPx, 2), 0);
            tc.verifyEqual(mod(infoMp4.HeightPx, 2), 0);
            tc.verifyGreaterThan(infoMp4.FileSizeBytes, 2000);

            vr = VideoReader(mp4Path);
            tc.verifyGreaterThanOrEqual(vr.NumFrames, 8);
            firstFrame = readFrame(vr);
            tc.verifyEqual(size(firstFrame, 3), 3);
        end

        function testAppFullHmiGifExport(tc)
            outDir = fullfile(tempdir, sprintf('nedtwin_gif_test_%d', randi(1e6)));
            dirGuard = onCleanup(@() safeRmDir(outDir));

            app = nedtwin.launch('Mode', 'replay', 'Model', 'ned', 'Visible', false);
            cleaner = onCleanup(@() app.close());

            gifPath = fullfile(outDir, 'demo_hmi.gif');
            infoGif = app.exportVideo(gifPath, 'DurationSec', 0.8, 'Fps', 8, 'MaxWidthPx', 640);
            tc.verifyTrue(isfile(gifPath));
            tc.verifyLessThanOrEqual(infoGif.WidthPx, 640);
            tc.verifyGreaterThan(infoGif.FileSizeBytes, 5000);

            gifMeta = imfinfo(gifPath);
            tc.verifyEqual(numel(gifMeta), infoGif.FrameCount, ...
                'Le fichier GIF doit contenir exactement le nombre d''images exportées.');

            app.close();
            clear cleaner;
        end

        function testMockBufferedSceneVideoExportFast(tc)
            outDir = fullfile(tempdir, sprintf('nedtwin_buf_vid_%d', randi(1e6)));
            dirGuard = onCleanup(@() safeRmDir(outDir));

            app = nedtwin.launch('Mode', 'mock', 'Model', 'ned', 'Visible', false);
            cleaner = onCleanup(@() app.close());

            % Simuler un vol dans le buffer temps réel (au moins 2 échantillons)
            q0 = zeros(6, 1);
            q1 = [0.20; -0.30; 0.40; 0.0; 0.25; 0.0];
            for k = 0:15
                tNow = k * 0.05;
                qCur = q0 + (k / 15.0) * (q1 - q0);
                app.Buffer.pushDirectSample(tNow, qCur, zeros(6, 1), q1);
            end

            mp4Path = fullfile(outDir, 'mock_buf_scene.mp4');
            t0 = tic;
            vInfo = app.exportBufferedSceneVideo(mp4Path, 'DurationSec', 0.8, 'Fps', 8);
            elapsedSec = toc(t0);

            tc.verifyTrue(isfile(mp4Path));
            tc.verifyEqual(vInfo.FrameCount, 6);
            tc.verifyGreaterThan(vInfo.FileSizeBytes, 2000);
            tc.verifyLessThan(elapsedSec, 20.0, ...
                'L''export vidéo hors écran depuis le buffer doit rester rapide et ne pas figer l''IHM.');

            app.close();
            clear cleaner;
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
