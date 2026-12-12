classdef testCalibrationAndPose < matlab.unittest.TestCase
%TESTCALIBRATIONANDPOSE Unit tests for src/calibration/ and src/pose/.

    properties (Access = private)
        RepoRoot
        Spec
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
                loaded = load(refMat, 'refImageGray');
                testCase.RefGray = loaded.refImageGray;
            else
                [refRGB, testCase.Spec] = generateFloorPlanSheet(testCase.Spec, tempdir);
                testCase.RefGray = rgb2grayCompat(refRGB);
            end
        end
    end

    methods (Test)
        function testDefaultAndCustomIntrinsics(testCase)
            intr = getCameraCalibration();
            testCase.verifyEqual(double(intr.ImageSize), [720, 1280]);
            testCase.verifyEqual(double(intr.FocalLength), [900, 900], 'AbsTol', 1e-9);
            testCase.verifyEqual(double(intr.PrincipalPoint), [640, 360], 'AbsTol', 1e-9);
            testCase.verifyEqual(double(intr.K), [900 0 640; 0 900 360; 0 0 1], 'AbsTol', 1e-9);

            % Rescale by image size
            intrHalf = getCameraCalibration([360, 640]);
            testCase.verifyEqual(double(intrHalf.ImageSize), [360, 640]);
            testCase.verifyEqual(double(intrHalf.FocalLength), [450, 450], 'AbsTol', 1e-9);
            testCase.verifyEqual(double(intrHalf.PrincipalPoint), [320, 180], 'AbsTol', 1e-9);

            % Save and reload from .mat with custom rescaling
            tmpMat = [tempname, '.mat'];
            cleanup = onCleanup(@() deleteIfExists(tmpMat)); %#ok<NASGU>
            intrinsics = intr; %#ok<NASGU>
            save(tmpMat, 'intrinsics');

            intrLoaded = getCameraCalibration(tmpMat, [480, 854]);
            testCase.verifyEqual(double(intrLoaded.ImageSize), [480, 854]);
            testCase.verifyEqual(double(intrLoaded.FocalLength(1)), 900 * (854 / 1280), 'AbsTol', 1e-6);
            testCase.verifyEqual(double(intrLoaded.FocalLength(2)), 900 * (480 / 720), 'AbsTol', 1e-6);
            testCase.verifyEqual(double(intrLoaded.PrincipalPoint(1)), 640 * (854 / 1280), 'AbsTol', 1e-6);
            testCase.verifyEqual(double(intrLoaded.PrincipalPoint(2)), 360 * (480 / 720), 'AbsTol', 1e-6);
        end

        function testCheckerboardCalibrationAccuracy(testCase)
            % Generate 6 synthetic oblique views of a 6x8 checkerboard (25 mm squares)
            squareSizeMm = 25;
            imgH = 480;
            imgW = 640;
            K_true = [600, 0, 320; 0, 600, 240; 0, 0, 1];
            [imgStack, boardSize] = synthesizeCheckerboardStack(6, 8, squareSizeMm, imgH, imgW, K_true);

            opts = struct('boardSize', boardSize);
            [intrEst, ~, reprojErr] = calibrateFromCheckerboard(imgStack, squareSizeMm, opts);

            focalEst = double(intrEst.FocalLength);
            ppEst = double(intrEst.PrincipalPoint);
            meanErr = mean(hypot(reprojErr(:, 1, :), reprojErr(:, 2, :)), 'all');

            testCase.verifyEqual(double(intrEst.ImageSize), [imgH, imgW]);
            testCase.verifyEqual(focalEst, [600, 600], 'RelTol', 0.03);
            testCase.verifyEqual(ppEst, [320, 240], 'AbsTol', 6.0);
            testCase.verifyLessThan(meanErr, 1.0);
        end

        function testAprilTagAndMarkerlessPose(testCase)
            [frameNeutral, gtPose] = getDemoFrameOrSynthesize(testCase.RepoRoot, testCase.Spec, testCase.RefGray, 10, false);

            % AprilTag mode
            poseTag = estimateFloorPlanPose(frameNeutral, testCase.RefGray, testCase.Intrinsics, ...
                testCase.Spec, struct('mode', 'apriltag'));
            testCase.verifyTrue(poseTag.valid);
            testCase.verifyEqual(poseTag.method, 'apriltag');
            testCase.verifyLessThan(poseTag.reprojectionErrorPx, 2.0);
            testCase.verifyEqual(size(poseTag.R), [3, 3]);
            testCase.verifyEqual(size(poseTag.t), [1, 3]);
            testCase.verifyEqual(size(poseTag.H_paperToFrame), [3, 3]);
            testCase.verifyGreaterThan(poseTag.confidence, 0.5);

            if ~isempty(gtPose)
                tErr = norm(poseTag.t - gtPose.t);
                rErrDeg = rad2deg(acos(min(1, max(-1, (trace(poseTag.R' * gtPose.R) - 1) / 2))));
                testCase.verifyLessThan(tErr, 0.015);
                testCase.verifyLessThan(rErrDeg, 2.0);
            end

            % Markerless mode
            poseML = estimateFloorPlanPose(frameNeutral, testCase.RefGray, testCase.Intrinsics, ...
                testCase.Spec, struct('mode', 'markerless'));
            testCase.verifyTrue(poseML.valid);
            testCase.verifyEqual(poseML.method, 'markerless');
            testCase.verifyGreaterThanOrEqual(poseML.inlierCount, 8);
            testCase.verifyLessThan(poseML.reprojectionErrorPx, 2.5);
        end

        function testOccludedAutoFallbackAndSmoothing(testCase)
            [framePrev, ~] = getDemoFrameOrSynthesize(testCase.RepoRoot, testCase.Spec, testCase.RefGray, 61, false);
            [frameOccl, ~] = getDemoFrameOrSynthesize(testCase.RepoRoot, testCase.Spec, testCase.RefGray, 68, true);

            % AprilTag must fail when tag is occluded
            poseTagFail = estimateFloorPlanPose(frameOccl, testCase.RefGray, testCase.Intrinsics, ...
                testCase.Spec, struct('mode', 'apriltag'));
            testCase.verifyFalse(poseTagFail.valid);

            % Auto mode must seamlessly fall back to markerless
            poseAuto = estimateFloorPlanPose(frameOccl, testCase.RefGray, testCase.Intrinsics, ...
                testCase.Spec, struct('mode', 'auto'));
            testCase.verifyTrue(poseAuto.valid);
            testCase.verifyEqual(poseAuto.method, 'markerless');
            testCase.verifyLessThan(poseAuto.reprojectionErrorPx, 2.5);

            % Temporal smoothing between frame 61 and frame 62 (or 68)
            posePrev = estimateFloorPlanPose(framePrev, testCase.RefGray, testCase.Intrinsics, ...
                testCase.Spec, struct('mode', 'auto'));
            testCase.verifyTrue(posePrev.valid);

            [frameNext, ~] = getDemoFrameOrSynthesize(testCase.RepoRoot, testCase.Spec, testCase.RefGray, 62, true);
            poseRaw = estimateFloorPlanPose(frameNext, testCase.RefGray, testCase.Intrinsics, ...
                testCase.Spec, struct('mode', 'auto'));
            testCase.verifyTrue(poseRaw.valid);

            alpha = 0.65;
            poseSmooth = estimateFloorPlanPose(frameNext, testCase.RefGray, testCase.Intrinsics, ...
                testCase.Spec, struct('mode', 'auto', 'prevPose', posePrev, 'smoothingAlpha', alpha));
            testCase.verifyTrue(poseSmooth.valid);

            expectedT = (1 - alpha) * posePrev.t + alpha * poseRaw.t;
            testCase.verifyEqual(poseSmooth.t, expectedT, 'AbsTol', 1e-4);
        end
    end
end

function [imgStack, boardSize] = synthesizeCheckerboardStack(nRows, nCols, squareMm, H, W, K)
boardSize = [nRows, nCols];
% Build crisp high-res checkerboard texture in mm: [-1 sq .. (nCols+1) sq] x [-1 sq .. (nRows+1) sq]
marginMm = squareMm;
xMin = -marginMm;
xMax = nCols * squareMm + marginMm;
yMin = -marginMm;
yMax = nRows * squareMm + marginMm;

% Center board at world origin in plane Z=0
cxB = (nCols * squareMm) / 2;
cyB = (nRows * squareMm) / 2;

poses = [ ...
    12,  -8,   3,  0,   0, 520; ...
   -15,  10,  -6, 15, -10, 540; ...
    18,  14,  10,-20,  15, 560; ...
   -10, -16, -12, 20,  10, 530; ...
     6,  18,  18,-15, -20, 550; ...
   -18,  -6,  -8, 10,  18, 570  ...
];

nViews = size(poses, 1);
imgStack = zeros(H, W, 3, nViews, 'uint8');
[uu, vv] = meshgrid(1:W, 1:H);
pixHom = [uu(:)'; vv(:)'; ones(1, H * W)];

for k = 1:nViews
    rx = poses(k, 1); ry = poses(k, 2); rz = poses(k, 3);
    t = poses(k, 4:6)';
    R = rotZ(rz) * rotY(ry) * rotX(rx);
    H_w2i = K * [R(:, 1), R(:, 2), t];
    wHom = H_w2i \ pixHom;
    xw = (wHom(1, :) ./ wHom(3, :)) + cxB;
    yw = (wHom(2, :) ./ wHom(3, :)) + cyB;

    inBoard = (xw >= 0) & (xw <= nCols * squareMm) & (yw >= 0) & (yw <= nRows * squareMm);
    inMargin = (xw >= xMin) & (xw <= xMax) & (yw >= yMin) & (yw <= yMax);

    colIdx = floor(xw / squareMm);
    rowIdx = floor(yw / squareMm);
    isBlack = inBoard & (mod(colIdx + rowIdx, 2) == 0);

    grayVal = 175 * ones(1, H * W); % neutral surround
    grayVal(inMargin) = 245;        % white paper margin around checkerboard
    grayVal(isBlack) = 20;          % dark squares

    img2D = uint8(reshape(grayVal, H, W));
    imgStack(:, :, :, k) = repmat(img2D, [1, 1, 3]);
end
end

function R = rotX(deg)
c = cosd(deg); s = sind(deg);
R = [1 0 0; 0 c -s; 0 s c];
end
function R = rotY(deg)
c = cosd(deg); s = sind(deg);
R = [c 0 s; 0 1 0; -s 0 c];
end
function R = rotZ(deg)
c = cosd(deg); s = sind(deg);
R = [c -s 0; s c 0; 0 0 1];
end

function [frameRGB, gtPose] = getDemoFrameOrSynthesize(repoRoot, spec, refGray, frameIdx, occludeTag)
vidPath = fullfile(repoRoot, 'assets', 'demo_floorplan_video.avi');
metaPath = fullfile(repoRoot, 'assets', 'demo_video_metadata.mat');
gtPose = [];
if isfile(vidPath) && isfile(metaPath)
    vr = VideoReader(vidPath);
    frameRGB = read(vr, frameIdx);
    m = load(metaPath);
    if isfield(m, 'meta')
        m = m.meta;
    end
    if isfield(m, 'frames') && frameIdx <= numel(m.frames)
        gtPose = m.frames(frameIdx);
    end
    return;
end

% Fallback synthesis if assets aren't present
H = 720; W = 1280;
K = [900 0 640; 0 900 360; 0 0 1];
R = rotX(155) * rotZ(10);
t = [-0.14; 0.08; 0.45];
H_p2f = K * [R(:, 1), R(:, 2), t];
frameRGB = warpRefToFrame(refGray, spec, H_p2f, H, W, occludeTag);
end

function frameRGB = warpRefToFrame(refGray, spec, H_p2f, H, W, occludeTag)
refRGB = repmat(refGray, [1, 1, 3]);
if occludeTag
    tl = paperToImagePx([spec.aprilTag.centerXY(1) - 0.03, spec.aprilTag.centerXY(2) + 0.03], spec);
    br = paperToImagePx([spec.aprilTag.centerXY(1) + 0.03, spec.aprilTag.centerXY(2) - 0.03], spec);
    refRGB(max(1,round(tl(2))):min(size(refRGB,1),round(br(2))), ...
           max(1,round(tl(1))):min(size(refRGB,2),round(br(1))), :) = 180;
end
[uu, vv] = meshgrid(1:W, 1:H);
pixHom = [uu(:)'; vv(:)'; ones(1, H * W)];
pHom = H_p2f \ pixHom;
xp = pHom(1, :) ./ pHom(3, :);
yp = pHom(2, :) ./ pHom(3, :);
[uRef, vRef] = paperToImagePx([xp', yp'], spec);
inBounds = uRef >= 1 & uRef <= spec.imageSize(2) & vRef >= 1 & vRef <= spec.imageSize(1);
out = 160 * ones(H * W, 3);
for ch = 1:3
    vals = interp2(double(refRGB(:, :, ch)), uRef(inBounds), vRef(inBounds), 'linear', 160);
    out(inBounds, ch) = vals;
end
frameRGB = uint8(reshape(out, H, W, 3));
end

function g = rgb2grayCompat(img)
if ndims(img) == 2
    g = uint8(img);
else
    g = uint8(round(0.2989 * double(img(:,:,1)) + 0.5870 * double(img(:,:,2)) + 0.1140 * double(img(:,:,3))));
end
end

function deleteIfExists(p)
if isfile(p), delete(p); end
end
