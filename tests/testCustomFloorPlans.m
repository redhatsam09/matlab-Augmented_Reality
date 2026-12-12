classdef testCustomFloorPlans < matlab.unittest.TestCase
%TESTCUSTOMFLOORPLANS Unit and integration tests for custom external floor plan AR support.

    properties (Access = private)
        RepoRoot
        SamplePaths
    end

    methods (TestClassSetup)
        function setupPaths(testCase)
            testDir = fileparts(mfilename('fullpath'));
            testCase.RepoRoot = fileparts(testDir);
            addpath(testCase.RepoRoot);
            addpath(genpath(fullfile(testCase.RepoRoot, 'src')));

            testCase.SamplePaths = { ...
                fullfile(testCase.RepoRoot, 'assets', 'samples', 'floorplan_clean_walls.png'), ...
                fullfile(testCase.RepoRoot, 'assets', 'samples', 'floorplan_detailed_cad.png'), ...
                fullfile(testCase.RepoRoot, 'assets', 'samples', 'floorplan_hand_sketch_2bd2ba.png') ...
            };
        end
    end

    methods (Test)
        function testPrepareCustomFloorPlanSheetAllSamples(testCase)
            tmpDir = tempname;
            mkdir(tmpDir);
            cleanup = onCleanup(@() rmdir(tmpDir, 's')); %#ok<NASGU>

            for i = 1:numel(testCase.SamplePaths)
                p = testCase.SamplePaths{i};
                testCase.verifyTrue(isfile(p), sprintf('Missing sample image: %s', p));
                [~, baseName, ~] = fileparts(p);

                [sheetRGB, customSpec, refMatPath] = prepareCustomFloorPlanSheet(p, tmpDir);
                testCase.verifyEqual(size(sheetRGB), [1240, 1754, 3]);
                testCase.verifyClass(sheetRGB, 'uint8');
                testCase.verifyTrue(customSpec.isCustom);
                testCase.verifyEqual(customSpec.scaleFactor, 50);
                testCase.verifyTrue(isfile(fullfile(tmpDir, [baseName '_printable.png'])));
                testCase.verifyTrue(isfile(refMatPath));

                % Verify placedBoundsM stays inside floorPlanBoundsM (with 1 mm rounding margin)
                fb = customSpec.floorPlanBoundsM;
                pb = customSpec.placedBoundsM;
                testCase.verifyGreaterThanOrEqual(pb(1), fb(1) - 1e-3);
                testCase.verifyGreaterThanOrEqual(pb(2), fb(2) - 1e-3);
                testCase.verifyLessThanOrEqual(pb(3), fb(3) + 1e-3);
                testCase.verifyLessThanOrEqual(pb(4), fb(4) + 1e-3);

                % Verify 64/64 AprilTag cells on the prepared sheet
                refData = load(refMatPath, 'aprilTagGrid8x8');
                c = customSpec.aprilTag.centerXY;
                s = customSpec.aprilTag.sizeM;
                tlPx = paperToImagePx([c(1) - s/2, c(2) + s/2], customSpec);
                brPx = paperToImagePx([c(1) + s/2, c(2) - s/2], customSpec);
                uMin = round(tlPx(1)); uMax = round(brPx(1));
                vMin = round(tlPx(2)); vMax = round(brPx(2));
                tagW = uMax - uMin + 1; tagH = vMax - vMin + 1;
                sampled = zeros(8, 8);
                for r = 1:8
                    vs = min(vMax, max(vMin, vMin + round((r - 0.5) / 8 * tagH) - 1));
                    for col = 1:8
                        us = min(uMax, max(uMin, uMin + round((col - 0.5) / 8 * tagW) - 1));
                        sampled(r, col) = double(mean(double(sheetRGB(vs, us, :))) > 128);
                    end
                end
                testCase.verifyEqual(nnz(sampled == refData.aprilTagGrid8x8), 64);
            end
        end

        function testDetectCustomFloorPlanWallsAllSamples(testCase)
            minExpectedWalls = [10, 20, 12];
            for i = 1:numel(testCase.SamplePaths)
                p = testCase.SamplePaths{i};
                [sheetRGB, customSpec, ~] = prepareCustomFloorPlanSheet(p, '');
                features = detectCustomFloorPlanWalls(sheetRGB, customSpec);

                testCase.verifyGreaterThanOrEqual(features.metrics.numWalls, minExpectedWalls(i), ...
                    sprintf('Too few walls detected for %s', p));
                testCase.verifyGreaterThan(features.metrics.totalWallLengthRealM, 20.0);
                testCase.verifyLessThan(features.metrics.totalWallLengthRealM, 60.0);

                for wIdx = 1:numel(features.walls)
                    w = features.walls(wIdx);
                    testCase.verifyEqual(w.realLengthM, w.paperLengthM * customSpec.scaleFactor, ...
                        'AbsTol', 1e-6);
                end
            end
        end

        function testCustomModeAllSamples(testCase)
            outDir = fullfile(testCase.RepoRoot, 'results', 'samples');
            for i = 1:numel(testCase.SamplePaths)
                p = testCase.SamplePaths{i};
                [~, baseName, ~] = fileparts(p);

                res = runProject('custom', 'InputPath', p, 'OutputDir', outDir, 'Verbose', false);
                testCase.verifyTrue(res.poseOblique.valid);
                testCase.verifyLessThan(res.summary.reprojectionErrorPx, 1.0);
                testCase.verifyGreaterThanOrEqual(res.summary.detectedWalls, 10);
                testCase.verifyGreaterThan(res.summary.numFacesDrawn, 20);
                testCase.verifyGreaterThan(res.summary.numObscuringWalls, 0);

                expectedFiles = { ...
                    fullfile(outDir, [baseName '_printable.png']), ...
                    fullfile(outDir, [baseName '_printable_sheet.png']), ...
                    fullfile(outDir, [baseName '_reference.mat']), ...
                    fullfile(outDir, [baseName '_ar_3d_view.png']), ...
                    fullfile(outDir, [baseName '_custom_ar_showcase.png']) ...
                };
                for fIdx = 1:numel(expectedFiles)
                    testCase.verifyTrue(isfile(expectedFiles{fIdx}), ...
                        sprintf('Missing output file: %s', expectedFiles{fIdx}));
                    info = dir(expectedFiles{fIdx});
                    testCase.verifyGreaterThan(info.bytes, 5000);
                end

                img3D = imread(expectedFiles{4});
                testCase.verifyEqual(size(img3D), [720, 1280, 3]);
                imgShowcase = imread(expectedFiles{5});
                testCase.verifyEqual(ndims(imgShowcase), 3);
                testCase.verifyEqual(size(imgShowcase, 3), 3);
                testCase.verifyGreaterThan(size(imgShowcase, 1), 200);
                testCase.verifyGreaterThan(size(imgShowcase, 2), 600);
            end
        end

        function testImageModeAutoCustomFallback(testCase)
            tmpDir = tempname;
            mkdir(tmpDir);
            cleanup = onCleanup(@() rmdir(tmpDir, 's')); %#ok<NASGU>

            inPath = testCase.SamplePaths{1};
            outImg = fullfile(tmpDir, 'clean_walls_fallback.png');
            res = runProject('image', 'InputPath', inPath, 'OutputDir', tmpDir, ...
                'OutputImage', outImg, 'Verbose', false);

            testCase.verifyTrue(isfield(res, 'customFallback') && res.customFallback);
            testCase.verifyGreaterThanOrEqual(res.summary.detectedWalls, 10);
            testCase.verifyTrue(isfile(outImg));
            img = imread(outImg);
            testCase.verifyEqual(size(img), [720, 1280, 3]);
        end
    end
end
