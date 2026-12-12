classdef testEndToEndPipeline < matlab.unittest.TestCase
%TESTENDTOENDPIPELINE End-to-end integration tests for runProject.m and src/pipeline/.

    properties (Access = private)
        RepoRoot
    end

    methods (TestClassSetup)
        function addRepoRootPath(testCase)
            testDir = fileparts(mfilename('fullpath'));
            testCase.RepoRoot = fileparts(testDir);
            addpath(testCase.RepoRoot);
            addpath(genpath(fullfile(testCase.RepoRoot, 'src')));
        end
    end

    methods (Test)
        function testGenerateAssetsMode(testCase)
            res = runProject('generate-assets', 'Verbose', false);
            testCase.verifyTrue(isstruct(res));

            expectedAssets = { ...
                fullfile(testCase.RepoRoot, 'assets', 'floorplan_printable.png'), ...
                fullfile(testCase.RepoRoot, 'assets', 'floorplan_reference.mat'), ...
                fullfile(testCase.RepoRoot, 'assets', 'demo_floorplan_video.avi'), ...
                fullfile(testCase.RepoRoot, 'assets', 'demo_video_metadata.mat') ...
            };
            for i = 1:numel(expectedAssets)
                testCase.verifyTrue(isfile(expectedAssets{i}), ...
                    sprintf('Missing asset: %s', expectedAssets{i}));
                info = dir(expectedAssets{i});
                testCase.verifyGreaterThan(info.bytes, 1024);
            end

            img = imread(expectedAssets{1});
            testCase.verifyEqual(size(img), [1240, 1754, 3]);
            vr = VideoReader(expectedAssets{3});
            testCase.verifyEqual(vr.Width, 1280);
            testCase.verifyEqual(vr.Height, 720);
        end

        function testDemoModeAndArtifacts(testCase)
            results = runProject('demo', 'Verbose', false);
            testCase.verifyTrue(isstruct(results));
            testCase.verifyEqual(results.summary.totalFrames, 100);
            testCase.verifyEqual(results.summary.poseSuccessRate, 1.0, 'AbsTol', 1e-9);
            testCase.verifyEqual(results.summary.detectedWalls, 7);
            testCase.verifyEqual(results.summary.detectedDoors, 4);
            testCase.verifyEqual(results.summary.detectedWindows, 5);
            testCase.verifyEqual(results.summary.detectedFurniture, 6);
            testCase.verifyLessThan(results.summary.wallLengthErrorPct, 5.0);
            testCase.verifyLessThan(results.summary.meanReprojErrorPx, 2.0);

            % Verify output AVI video
            aviPath = fullfile(testCase.RepoRoot, 'results', 'ar_demo_output.avi');
            testCase.verifyTrue(isfile(aviPath));
            vr = VideoReader(aviPath);
            testCase.verifyEqual(vr.Width, 1280);
            testCase.verifyEqual(vr.Height, 720);
            nFrames = 0;
            while hasFrame(vr)
                f = readFrame(vr);
                nFrames = nFrames + 1;
                if nFrames == 1
                    testCase.verifyEqual(size(f), [720, 1280, 3]);
                    testCase.verifyClass(f, 'uint8');
                end
            end
            testCase.verifyEqual(nFrames, 100);

            % Verify all 5 showcase PNG images exist and are valid non-empty RGB images
            showcaseNames = { ...
                'showcase_overview.png', ...
                'showcase_lighting_comparison.png', ...
                'showcase_occlusion_transparency.png', ...
                'showcase_feature_detection.png', ...
                'showcase_pose_modes.png' ...
            };
            for i = 1:numel(showcaseNames)
                p = fullfile(testCase.RepoRoot, 'results', showcaseNames{i});
                testCase.verifyTrue(isfile(p), sprintf('Missing showcase PNG: %s', p));
                info = dir(p);
                testCase.verifyGreaterThan(info.bytes, 10000);
                img = imread(p);
                testCase.verifyEqual(ndims(img), 3);
                testCase.verifyEqual(size(img, 3), 3);
                testCase.verifyGreaterThan(size(img, 1), 200);
                testCase.verifyGreaterThan(size(img, 2), 400);
                testCase.verifyGreaterThan(std(double(img(:))), 5.0);
            end
        end

        function testImageMode(testCase)
            tmpDir = tempname;
            mkdir(tmpDir);
            cleanup = onCleanup(@() rmdir(tmpDir, 's')); %#ok<NASGU>

            inImg = fullfile(testCase.RepoRoot, 'assets', 'floorplan_printable.png');
            outImg = fullfile(tmpDir, 'single_image_ar.png');

            results = runProject('image', 'InputPath', inImg, 'OutputImage', outImg, 'Verbose', false);
            testCase.verifyEqual(results.summary.totalFrames, 1);
            testCase.verifyEqual(results.summary.poseSuccessRate, 1.0, 'AbsTol', 1e-9);
            testCase.verifyEqual(results.summary.detectedWalls, 7);
            testCase.verifyEqual(results.summary.detectedDoors, 4);
            testCase.verifyEqual(results.summary.detectedWindows, 5);
            testCase.verifyEqual(results.summary.detectedFurniture, 6);
            testCase.verifyLessThan(results.summary.wallLengthErrorPct, 2.0);

            testCase.verifyTrue(isfile(outImg));
            imgOut = imread(outImg);
            testCase.verifyEqual(size(imgOut), [1240, 1754, 3]);
            testCase.verifyClass(imgOut, 'uint8');
        end

        function testWebcamGracefulFallback(testCase)
            results = runProject('webcam', 'MaxFrames', 1, 'Verbose', false);
            testCase.verifyTrue(isstruct(results));
            testCase.verifyTrue(isfield(results, 'status'));
            testCase.verifyTrue(ismember(string(results.status), ["no_webcam", "ok", "stopped"]));
        end
    end
end
