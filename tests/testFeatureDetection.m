classdef testFeatureDetection < matlab.unittest.TestCase
%TESTFEATUREDETECTION Unit tests for src/features/ (rectification & feature detection).

    properties (Access = private)
        RepoRoot
        Spec
        RefRGB
        RefGray
        Intrinsics
    end

    methods (TestClassSetup)
        function setupTestData(testCase)
            testDir = fileparts(mfilename('fullpath'));
            testCase.RepoRoot = fileparts(testDir);
            addpath(genpath(fullfile(testCase.RepoRoot, 'src')));

            testCase.Spec = createDefaultFloorPlanSpec();
            testCase.Intrinsics = getCameraCalibration();

            refMat = fullfile(testCase.RepoRoot, 'assets', 'floorplan_reference.mat');
            if isfile(refMat)
                loaded = load(refMat, 'refImageRGB', 'refImageGray');
                testCase.RefRGB = loaded.refImageRGB;
                testCase.RefGray = loaded.refImageGray;
            else
                [testCase.RefRGB, testCase.Spec] = generateFloorPlanSheet(testCase.Spec, tempdir);
                testCase.RefGray = uint8(round(0.2989*double(testCase.RefRGB(:,:,1)) + ...
                    0.5870*double(testCase.RefRGB(:,:,2)) + 0.1140*double(testCase.RefRGB(:,:,3))));
            end
        end
    end

    methods (Test)
        function testDirectDetectionAndWallLengthAccuracy(testCase)
            features = detectFloorPlanFeatures(testCase.RefRGB, testCase.Spec, ...
                struct('detectionMode', 'image'));

            testCase.verifyEqual(features.metrics.numWalls, 7);
            testCase.verifyEqual(features.metrics.numDoors, 4);
            testCase.verifyEqual(features.metrics.numWindows, 5);
            testCase.verifyEqual(features.metrics.numFurniture, 6);

            expectedTotalRealM = sum([testCase.Spec.walls.realLengthM]);
            testCase.verifyEqual(features.metrics.totalWallLengthRealM, expectedTotalRealM, ...
                'RelTol', 0.015);

            % Verify scaled realLengthM on every individual detected wall
            for i = 1:numel(features.walls)
                w = features.walls(i);
                testCase.verifyEqual(w.realLengthM, w.paperLengthM * testCase.Spec.scaleFactor, ...
                    'AbsTol', 1e-6);
            end

            % Verify expected furniture semantic labels exist
            detLabels = string({features.furniture.label});
            for lbl = ["Sofa", "CoffeeTable", "DiningTable", "KitchenCounter", "Bed", "Desk"]
                testCase.verifyTrue(any(detLabels == lbl), ...
                    sprintf('Expected furniture label "%s" not detected.', lbl));
            end
        end

        function testRectificationAndObliqueWarpDetection(testCase)
            % Invalid pose returns valid == false
            invalidPose = struct('valid', false);
            [~, okInvalid] = rectifyFloorPlan(testCase.RefRGB, invalidPose, testCase.Spec);
            testCase.verifyFalse(okInvalid);

            % Synthesize an oblique 1280x720 camera view
            frameOblique = synthesizeObliqueFrame(testCase.RefRGB, testCase.Spec, [1.0, 1.0, 1.0], 2.0);
            pose = estimateFloorPlanPose(frameOblique, testCase.RefGray, testCase.Intrinsics, ...
                testCase.Spec, struct('mode', 'auto'));
            testCase.verifyTrue(pose.valid);

            [rectImg, validRect] = rectifyFloorPlan(frameOblique, pose, testCase.Spec);
            testCase.verifyTrue(validRect);
            testCase.verifyEqual(size(rectImg), [testCase.Spec.imageSize(1), testCase.Spec.imageSize(2), 3]);
            testCase.verifyClass(rectImg, 'uint8');

            feats = detectFloorPlanFeatures(rectImg, testCase.Spec, struct('detectionMode', 'image'));
            testCase.verifyEqual(feats.metrics.numWalls, 7);
            testCase.verifyEqual(feats.metrics.numDoors, 4);
            testCase.verifyEqual(feats.metrics.numWindows, 5);
            testCase.verifyEqual(feats.metrics.numFurniture, 6);

            expectedTotalRealM = sum([testCase.Spec.walls.realLengthM]);
            testCase.verifyEqual(feats.metrics.totalWallLengthRealM, expectedTotalRealM, ...
                'RelTol', 0.02);
        end

        function testLightingInvarianceWarmCoolDim(testCase)
            % Test detection under oblique warp + Warm, Cool, and Dim lighting
            conditions = { ...
                'Warm', [1.22, 1.00, 0.72], 1.5; ...
                'Cool', [0.78, 0.98, 1.24], 1.5; ...
                'Dim',  [0.42, 0.42, 0.44], 1.5  ...
            };
            expectedTotalRealM = sum([testCase.Spec.walls.realLengthM]);

            for c = 1:size(conditions, 1)
                name = conditions{c, 1};
                tint = conditions{c, 2};
                noiseSigma = conditions{c, 3};

                frame = synthesizeObliqueFrame(testCase.RefRGB, testCase.Spec, tint, noiseSigma);
                pose = estimateFloorPlanPose(frame, testCase.RefGray, testCase.Intrinsics, ...
                    testCase.Spec, struct('mode', 'auto'));
                testCase.verifyTrue(pose.valid, sprintf('%s pose failed', name));

                [rectImg, validRect] = rectifyFloorPlan(frame, pose, testCase.Spec);
                testCase.verifyTrue(validRect, sprintf('%s rectify failed', name));

                feats = detectFloorPlanFeatures(rectImg, testCase.Spec, struct('detectionMode', 'image'));
                testCase.verifyEqual(feats.metrics.numWalls, 7, sprintf('%s wall count mismatch', name));
                testCase.verifyGreaterThanOrEqual(feats.metrics.numDoors, 4, sprintf('%s door count low', name));
                testCase.verifyGreaterThanOrEqual(feats.metrics.numWindows, 5, sprintf('%s window count low', name));
                testCase.verifyGreaterThanOrEqual(feats.metrics.numFurniture, 6, sprintf('%s furniture count low', name));
                testCase.verifyEqual(feats.metrics.totalWallLengthRealM, expectedTotalRealM, ...
                    'RelTol', 0.03, sprintf('%s totalWallLengthRealM out of tolerance', name));
            end
        end
    end
end

function frameRGB = synthesizeObliqueFrame(refRGB, spec, rgbGain, noiseSigma)
H = 720; W = 1280;
K = [900, 0, 640; 0, 900, 360; 0, 0, 1];
% Oblique camera pose looking down at the paper center
cX = spec.paperWidthM / 2;
cY = spec.paperHeightM / 2;
R = [1, 0, 0; 0, cosd(152), -sind(152); 0, sind(152), cosd(152)] * ...
    [cosd(8), -sind(8), 0; sind(8), cosd(8), 0; 0, 0, 1];
camPos = [cX - 0.02, cY - 0.20, 0.38]';
t = -R * camPos;
H_p2f = K * [R(:, 1), R(:, 2), t];

[uu, vv] = meshgrid(1:W, 1:H);
pixHom = [uu(:)'; vv(:)'; ones(1, H * W)];
pHom = H_p2f \ pixHom;
xp = pHom(1, :) ./ pHom(3, :);
yp = pHom(2, :) ./ pHom(3, :);
[uRef, vRef] = paperToImagePx([xp', yp'], spec);
inBounds = uRef >= 1 & uRef <= spec.imageSize(2) & vRef >= 1 & vRef <= spec.imageSize(1);

out = repmat([165, 130, 95], H * W, 1); % wood desk background
for ch = 1:3
    vals = interp2(double(refRGB(:, :, ch)), uRef(inBounds), vRef(inBounds), 'linear', 240);
    out(inBounds, ch) = vals;
end

% Apply lighting gain and subtle diagonal illumination gradient + Gaussian noise
grad = linspace(0.92, 1.06, W);
gradMat = repmat(grad, H, 1);
gradVec = gradMat(:);

rng(42);
for ch = 1:3
    out(:, ch) = out(:, ch) .* rgbGain(ch) .* gradVec + noiseSigma * randn(H * W, 1);
end
frameRGB = uint8(min(255, max(0, round(reshape(out, H, W, 3)))));
end
