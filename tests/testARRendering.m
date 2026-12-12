classdef testARRendering < matlab.unittest.TestCase
%TESTARRENDERING Unit tests for src/rendering/ (lighting estimation & 3D AR overlay).

    properties (Access = private)
        RepoRoot
        Spec
        Intrinsics
        PoseOblique
        FrameNeutral
    end

    methods (TestClassSetup)
        function setupTestData(testCase)
            testDir = fileparts(mfilename('fullpath'));
            testCase.RepoRoot = fileparts(testDir);
            addpath(genpath(fullfile(testCase.RepoRoot, 'src')));

            testCase.Spec = createDefaultFloorPlanSpec();
            testCase.Intrinsics = getCameraCalibration();

            % Construct a clean oblique pose looking at the paper center
            cX = testCase.Spec.paperWidthM / 2;
            cY = testCase.Spec.paperHeightM / 2;
            R = [1, 0, 0; 0, cosd(135), -sind(135); 0, sind(135), cosd(135)] * ...
                [cosd(18), -sind(18), 0; sind(18), cosd(18), 0; 0, 0, 1];
            camPos = [cX + 0.08, cY - 0.25, 0.26]';
            t = (-R * camPos)';
            K = double(testCase.Intrinsics.K);
            H_p2f = K * [R(:, 1), R(:, 2), t(:)];
            H_p2f = H_p2f / H_p2f(3, 3);

            testCase.PoseOblique = struct( ...
                'valid', true, ...
                'method', 'apriltag', ...
                'camExtrinsics', rigidtform3d(R, t), ...
                'R', R, ...
                't', t, ...
                'H_paperToFrame', H_p2f, ...
                'confidence', 0.98);

            testCase.FrameNeutral = makePaperFrame(720, 1280, H_p2f, testCase.Spec, [195, 195, 192]);
        end
    end

    methods (Test)
        function testLightingEstimationModes(testCase)
            % Neutral
            lNeutral = estimateSceneLighting(testCase.FrameNeutral, testCase.PoseOblique, testCase.Spec);
            testCase.verifyTrue(lNeutral.usedPaperROI);
            testCase.verifyEqual(lNeutral.colorTempLabel, 'Neutral');
            testCase.verifyGreaterThanOrEqual(lNeutral.ambientGain, 0.4);
            testCase.verifyLessThanOrEqual(lNeutral.ambientGain, 1.4);
            testCase.verifyEqual(mean(lNeutral.rgbTint), 1.0, 'AbsTol', 1e-6);

            % Warm
            frameWarm = makePaperFrame(720, 1280, testCase.PoseOblique.H_paperToFrame, testCase.Spec, [230, 185, 130]);
            lWarm = estimateSceneLighting(frameWarm, testCase.PoseOblique, testCase.Spec);
            testCase.verifyEqual(lWarm.colorTempLabel, 'Warm');
            testCase.verifyGreaterThan(lWarm.rgbTint(1), lWarm.rgbTint(3));

            % Cool
            frameCool = makePaperFrame(720, 1280, testCase.PoseOblique.H_paperToFrame, testCase.Spec, [145, 185, 230]);
            lCool = estimateSceneLighting(frameCool, testCase.PoseOblique, testCase.Spec);
            testCase.verifyEqual(lCool.colorTempLabel, 'Cool');
            testCase.verifyGreaterThan(lCool.rgbTint(3), lCool.rgbTint(1));

            % Dim
            frameDim = makePaperFrame(720, 1280, testCase.PoseOblique.H_paperToFrame, testCase.Spec, [55, 55, 55]);
            lDim = estimateSceneLighting(frameDim, testCase.PoseOblique, testCase.Spec);
            testCase.verifyEqual(lDim.colorTempLabel, 'Dim');
            testCase.verifyLessThan(lDim.ambientGain, 0.7);

            % Invalid pose fallback
            lFallback = estimateSceneLighting(frameWarm, struct('valid', false), testCase.Spec);
            testCase.verifyFalse(lFallback.usedPaperROI);
            testCase.verifyGreaterThan(lFallback.sampleCount, 0);
        end

        function test3DProjectionAndWallLengthLabels(testCase)
            lighting = estimateSceneLighting(testCase.FrameNeutral, testCase.PoseOblique, testCase.Spec);
            opts = struct('enableTransparency', true, 'showLabels', true, 'showHUD', true);

            [annotated, stats] = renderAROverlay(testCase.FrameNeutral, testCase.Intrinsics, ...
                testCase.PoseOblique, testCase.Spec, lighting, opts);

            testCase.verifyTrue(stats.rendered);
            testCase.verifyEqual(size(annotated), size(testCase.FrameNeutral));
            testCase.verifyClass(annotated, 'uint8');
            testCase.verifyGreaterThan(stats.numFacesDrawn, 50);
            testCase.verifyGreaterThanOrEqual(stats.numLabelsDrawn, 7);
            testCase.verifyGreaterThan(nnz(annotated ~= testCase.FrameNeutral), 5000);
        end

        function testTransparentOcclusionAlphaBlending(testCase)
            lighting = estimateSceneLighting(testCase.FrameNeutral, testCase.PoseOblique, testCase.Spec);

            optsTrans = struct('enableTransparency', true, 'showLabels', false, 'showHUD', false);
            [imgTrans, statsTrans] = renderAROverlay(testCase.FrameNeutral, testCase.Intrinsics, ...
                testCase.PoseOblique, testCase.Spec, lighting, optsTrans);

            optsOpaque = struct('enableTransparency', false, 'showLabels', false, 'showHUD', false);
            [imgOpaque, statsOpaque] = renderAROverlay(testCase.FrameNeutral, testCase.Intrinsics, ...
                testCase.PoseOblique, testCase.Spec, lighting, optsOpaque);

            testCase.verifyGreaterThan(statsTrans.numObscuringWalls, 0, ...
                'Oblique view should detect obscuring front walls.');
            testCase.verifyEqual(statsOpaque.numObscuringWalls, 0);

            % Rendered pixels must differ visibly between transparent and opaque modes
            diffPx = abs(double(imgTrans) - double(imgOpaque));
            testCase.verifyGreaterThan(nnz(max(diffPx, [], 3) > 5), 500);
        end

        function testInvalidPoseHUDFallback(testCase)
            badPose = struct('valid', false, 'method', 'none', 'confidence', 0);
            lighting = estimateSceneLighting(testCase.FrameNeutral, badPose, testCase.Spec);
            opts = struct('showHUD', true);

            [outFrame, stats] = renderAROverlay(testCase.FrameNeutral, testCase.Intrinsics, ...
                badPose, testCase.Spec, lighting, opts);

            testCase.verifyFalse(stats.rendered);
            testCase.verifyEqual(stats.numFacesDrawn, 0);
            testCase.verifyEqual(size(outFrame), size(testCase.FrameNeutral));
            % HUD modifies top-left corner while bottom-right stays untouched
            testCase.verifyGreaterThan(nnz(outFrame(1:150, 1:400, :) ~= testCase.FrameNeutral(1:150, 1:400, :)), 100);
            testCase.verifyEqual(outFrame(550:end, 900:end, :), testCase.FrameNeutral(550:end, 900:end, :));
        end
    end
end

function frameRGB = makePaperFrame(H, W, H_p2f, spec, paperRGB)
frameRGB = zeros(H, W, 3, 'uint8');
% Desk background slightly darker than paper
for ch = 1:3
    frameRGB(:, :, ch) = uint8(max(10, round(paperRGB(ch) * 0.55)));
end

[uu, vv] = meshgrid(1:W, 1:H);
pixHom = [uu(:)'; vv(:)'; ones(1, H * W)];
pHom = H_p2f \ pixHom;
xp = pHom(1, :) ./ pHom(3, :);
yp = pHom(2, :) ./ pHom(3, :);
inPaper = reshape((xp >= 0) & (xp <= spec.paperWidthM) & (yp >= 0) & (yp <= spec.paperHeightM), H, W);

for ch = 1:3
    plane = frameRGB(:, :, ch);
    plane(inPaper) = uint8(paperRGB(ch));
    frameRGB(:, :, ch) = plane;
end
end
