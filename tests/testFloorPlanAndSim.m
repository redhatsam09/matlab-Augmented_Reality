classdef testFloorPlanAndSim < matlab.unittest.TestCase
%TESTFLOORPLANANDSIM Unit tests for src/floorplan/ and src/simulation/.

    properties (Access = private)
        RepoRoot
    end

    methods (TestClassSetup)
        function addProjectPaths(testCase)
            testDir = fileparts(mfilename('fullpath'));
            testCase.RepoRoot = fileparts(testDir);
            addpath(genpath(fullfile(testCase.RepoRoot, 'src')));
        end
    end

    methods (Test)
        function testSpecValidity(testCase)
            spec = createDefaultFloorPlanSpec();
            testCase.verifyEqual(spec.paperWidthM, 0.297, 'AbsTol', 1e-12);
            testCase.verifyEqual(spec.paperHeightM, 0.210, 'AbsTol', 1e-12);
            testCase.verifyEqual(spec.dpi, 150);
            testCase.verifyEqual(spec.scaleFactor, 50);
            testCase.verifyEqual(spec.imageSize, [1240, 1754]);
            testCase.verifyEqual(spec.origin, [0, 0, 0]);

            % Architectural elements
            testCase.verifyNumElements(spec.walls, 7);
            testCase.verifyNumElements(spec.doors, 4);
            testCase.verifyNumElements(spec.windows, 5);
            testCase.verifyNumElements(spec.furniture, 6);

            expectedWallLengthsRealM = [9.0, 9.0, 7.5, 7.5, 7.5, 5.0, 4.0];
            actualLengths = [spec.walls.realLengthM];
            testCase.verifyEqual(actualLengths, expectedWallLengthsRealM, 'AbsTol', 1e-9);
            testCase.verifyEqual(sum(actualLengths), 49.5, 'AbsTol', 1e-9);

            % AprilTag spec
            testCase.verifyEqual(spec.aprilTag.family, 'tag36h11');
            testCase.verifyEqual(spec.aprilTag.id, 0);
            testCase.verifyEqual(spec.aprilTag.sizeM, 0.042, 'AbsTol', 1e-12);
            testCase.verifyEqual(size(spec.aprilTag.cornersPaperM), [4, 2]);
            testCase.verifyEqual(size(spec.aprilTag.cornersWorld3D), [4, 3]);
            testCase.verifyTrue(all(spec.aprilTag.cornersWorld3D(:, 3) == 0));

            % Custom scaleFactor override
            spec100 = createDefaultFloorPlanSpec(struct('scaleFactor', 100));
            testCase.verifyEqual(spec100.scaleFactor, 100);
            testCase.verifyEqual(sum([spec100.walls.realLengthM]), 99.0, 'AbsTol', 1e-9);
        end

        function testCoordinateRoundTrip(testCase)
            spec = createDefaultFloorPlanSpec();
            ptsPaper = [ ...
                0.000, 0.000; ...
                spec.paperWidthM, 0.000; ...
                spec.paperWidthM, spec.paperHeightM; ...
                0.000, spec.paperHeightM; ...
                0.045, 0.165; ...
                0.090, 0.030; ...
                0.270, 0.180; ...
                0.135, 0.088; ...
                0.236, 0.138  ...
            ];

            % Boundary convention checks
            [uBL, vBL] = paperToImagePx([0, 0], spec);
            testCase.verifyEqual(uBL, 0.5, 'AbsTol', 1e-12);
            testCase.verifyEqual(vBL, spec.imageSize(1) + 0.5, 'AbsTol', 1e-12);

            [uTR, vTR] = paperToImagePx([spec.paperWidthM, spec.paperHeightM], spec);
            testCase.verifyEqual(uTR, spec.imageSize(2) + 0.5, 'AbsTol', 1e-12);
            testCase.verifyEqual(vTR, 0.5, 'AbsTol', 1e-12);

            % 1-output and 2-output round-trips
            uvSingle = paperToImagePx(ptsPaper, spec);
            recSingle = imagePxToPaper(uvSingle, spec);
            testCase.verifyEqual(recSingle, ptsPaper, 'AbsTol', 1e-12);

            [u, v] = paperToImagePx(ptsPaper, spec);
            [xRec, yRec] = imagePxToPaper([u, v], spec);
            testCase.verifyEqual([xRec, yRec], ptsPaper, 'AbsTol', 1e-12);
        end

        function testSheetAndAprilTag64Cells(testCase)
            spec = createDefaultFloorPlanSpec();
            tmpDir = tempname;
            mkdir(tmpDir);
            cleanup = onCleanup(@() rmdir(tmpDir, 's')); %#ok<NASGU>

            [imgRGB, outSpec] = generateFloorPlanSheet(spec, tmpDir);
            testCase.verifyEqual(size(imgRGB), [spec.imageSize(1), spec.imageSize(2), 3]);
            testCase.verifyClass(imgRGB, 'uint8');
            testCase.verifyTrue(isfile(fullfile(tmpDir, 'floorplan_printable.png')));
            testCase.verifyTrue(isfile(fullfile(tmpDir, 'floorplan_reference.mat')));

            refData = load(fullfile(tmpDir, 'floorplan_reference.mat'));
            testCase.verifyTrue(isfield(refData, 'spec'));
            testCase.verifyTrue(isfield(refData, 'refImageRGB'));
            testCase.verifyTrue(isfield(refData, 'refImageGray'));
            testCase.verifyTrue(isfield(refData, 'aprilTagGrid8x8'));
            testCase.verifyEqual(size(refData.aprilTagGrid8x8), [8, 8]);

            % Verify all 64/64 AprilTag cells in the rendered image
            c = outSpec.aprilTag.centerXY;
            s = outSpec.aprilTag.sizeM;
            tlPx = paperToImagePx([c(1) - s/2, c(2) + s/2], outSpec);
            brPx = paperToImagePx([c(1) + s/2, c(2) - s/2], outSpec);
            uMin = round(tlPx(1));
            uMax = round(brPx(1));
            vMin = round(tlPx(2));
            vMax = round(brPx(2));
            tagW = uMax - uMin + 1;
            tagH = vMax - vMin + 1;

            sampledGrid = zeros(8, 8);
            for r = 1:8
                vSample = vMin + round((r - 0.5) / 8 * tagH) - 1;
                vSample = min(vMax, max(vMin, vSample));
                for col = 1:8
                    uSample = uMin + round((col - 0.5) / 8 * tagW) - 1;
                    uSample = min(uMax, max(uMin, uSample));
                    pix = mean(double(imgRGB(vSample, uSample, :)));
                    sampledGrid(r, col) = double(pix > 128);
                end
            end

            matches = nnz(sampledGrid == refData.aprilTagGrid8x8);
            testCase.verifyEqual(matches, 64, 'All 64/64 AprilTag cells must match grid.');
            % Verify outer black border (rows 1,8 and cols 1,8 are all 0)
            testCase.verifyTrue(all(sampledGrid(1, :) == 0));
            testCase.verifyTrue(all(sampledGrid(8, :) == 0));
            testCase.verifyTrue(all(sampledGrid(:, 1) == 0));
            testCase.verifyTrue(all(sampledGrid(:, 8) == 0));
        end

        function testSyntheticVideoReadback(testCase)
            spec = createDefaultFloorPlanSpec();
            tmpDir = tempname;
            mkdir(tmpDir);
            cleanup = onCleanup(@() rmdir(tmpDir, 's')); %#ok<NASGU>

            [refImg, spec] = generateFloorPlanSheet(spec, tmpDir);
            vidPath = fullfile(tmpDir, 'test_sim.avi');
            metaPath = fullfile(tmpDir, 'test_meta.mat');

            opts = struct('numFrames', 8, 'fps', 24, 'noiseSigma', 0.5);
            meta = generateSyntheticARVideo(spec, refImg, vidPath, metaPath, opts);

            testCase.verifyTrue(isfile(vidPath));
            testCase.verifyTrue(isfile(metaPath));
            testCase.verifyEqual(numel(meta.frames), 8);

            vr = VideoReader(vidPath);
            testCase.verifyEqual(vr.Width, 1280);
            testCase.verifyEqual(vr.Height, 720);
            testCase.verifyEqual(vr.FrameRate, 24, 'AbsTol', 1e-6);

            frameCount = 0;
            while hasFrame(vr)
                f = readFrame(vr);
                frameCount = frameCount + 1;
                testCase.verifyEqual(size(f), [720, 1280, 3]);
                testCase.verifyClass(f, 'uint8');
            end
            testCase.verifyEqual(frameCount, 8);

            % Check ground-truth homography consistency with K*[R(:,1:2), t']
            K = meta.K;
            cornersW = [0, 0, 0; spec.paperWidthM, 0, 0; ...
                        spec.paperWidthM, spec.paperHeightM, 0; 0, spec.paperHeightM, 0];
            for k = 1:8
                fr = meta.frames(k);
                H = fr.H_paperToFrame;
                projH = (H * [cornersW(:, 1:2), ones(4, 1)]')';
                uvH = projH(:, 1:2) ./ projH(:, 3);

                projP = (K * (fr.R * cornersW' + fr.t(:)))';
                uvP = projP(:, 1:2) ./ projP(:, 3);

                testCase.verifyEqual(uvH, uvP, 'AbsTol', 1e-6);
            end
        end
    end
end
