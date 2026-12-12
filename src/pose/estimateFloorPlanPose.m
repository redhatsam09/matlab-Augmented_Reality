function poseResult = estimateFloorPlanPose(frameRGB, refImageGray, intrinsics, spec, opts)
%ESTIMATEFLOORPLANPOSE Estimate 3D camera pose and planar homography for a floor-plan sheet.
%   poseResult = estimateFloorPlanPose(frameRGB, refImageGray, intrinsics, spec, opts)
%
%   Coordinate convention:
%     Paper lies on Z = 0 plane, origin (0,0,0) at bottom-left of paper
%     (width = spec.paperWidthM, height = spec.paperHeightM), +X right, +Y up,
%     +Z out of paper toward camera.
%
%   Inputs:
%     frameRGB     - H x W x 3 RGB or H x W grayscale camera frame
%     refImageGray - reference floor-plan image (grayscale or RGB)
%     intrinsics   - cameraIntrinsics object or compatible struct
%     spec         - floor plan specification struct (see createDefaultFloorPlanSpec)
%     opts         - optional struct:
%                      .mode ('auto' | 'apriltag' | 'markerless' | 'hybrid', default 'auto')
%                      .featureType ('SIFT' | 'ORB' | 'KAZE', default 'SIFT')
%                      .prevPose (previous poseResult struct for temporal smoothing)
%                      .smoothingAlpha (blend factor in (0,1], default 0.65 when prevPose valid)
%                      .maxReprojErrorPx (default 4.0)
%                      .minInliers (default 8)
%
%   Output struct poseResult:
%     .valid               - logical
%     .method              - 'apriltag' | 'markerless' | 'none'
%     .camExtrinsics       - rigidtform3d mapping paper world -> camera
%     .R                   - 3x3 rotation matrix (world -> camera)
%     .t                   - 1x3 translation vector (world -> camera)
%     .H_paperToFrame      - 3x3 homography mapping [x_paperM; y_paperM; 1] -> [u; v; 1]
%     .H_refToFrame        - projtform2d (when IPT licensed) or struct('A', H, 'T', H')
%     .inlierCount         - number of inlier correspondences (4 for AprilTag)
%     .reprojectionErrorPx - RMSE reprojection error in pixels
%     .confidence          - confidence score in [0, 1]

if nargin < 3 || isempty(intrinsics)
    intrinsics = getDefaultIntrinsicsFromFrame(frameRGB);
end
if nargin < 4 || isempty(spec)
    if exist('createDefaultFloorPlanSpec', 'file') == 2
        spec = createDefaultFloorPlanSpec();
    else
        spec = createFallbackSpec(refImageGray);
    end
end
if nargin < 5 || isempty(opts)
    opts = struct();
end

mode = lower(getOpt(opts, 'mode', 'auto'));
if ~ismember(mode, {'auto', 'apriltag', 'markerless', 'hybrid'})
    error('estimateFloorPlanPose:InvalidMode', ...
        'Unsupported opts.mode "%s". Use auto, apriltag, markerless, or hybrid.', mode);
end
opts.maxReprojErrorPx = getOpt(opts, 'maxReprojErrorPx', 4.0);
opts.minInliers = getOpt(opts, 'minInliers', 8);
opts.featureType = upper(getOpt(opts, 'featureType', 'SIFT'));

frameGrayU8 = toUint8Gray(frameRGB);
if isempty(refImageGray)
    refGrayU8 = uint8([]);
else
    refGrayU8 = toUint8Gray(refImageGray);
end

[M_paperToRef, M_refToPaper] = paperToRefMatrix(spec, size(refGrayU8));

poseResult = makeEmptyPoseResult();

tryAprilTag = ismember(mode, {'auto', 'apriltag', 'hybrid'});
tryMarkerless = ismember(mode, {'auto', 'markerless', 'hybrid'});

tagRes = makeEmptyPoseResult();
if tryAprilTag
    tagRes = estimatePoseAprilTag(frameGrayU8, refGrayU8, intrinsics, spec, M_refToPaper);
end

mlRes = makeEmptyPoseResult();
if tryMarkerless
    runMarkerless = true;
    if strcmp(mode, 'auto') && tagRes.valid && tagRes.reprojectionErrorPx <= 4.0
        runMarkerless = false;
    elseif strcmp(mode, 'hybrid') && tagRes.valid && tagRes.reprojectionErrorPx <= 3.0 && tagRes.confidence >= 0.85
        runMarkerless = false;
    end
    if runMarkerless && ~isempty(refGrayU8)
        mlRes = estimatePoseMarkerless(frameGrayU8, refGrayU8, intrinsics, M_paperToRef, M_refToPaper, opts);
    end
end

if tagRes.valid && (~mlRes.valid || strcmp(mode, 'apriltag') || tagRes.confidence >= mlRes.confidence)
    poseResult = tagRes;
elseif mlRes.valid
    poseResult = mlRes;
else
    return;
end

% Optional temporal pose smoothing when previous pose is available and close
if isfield(opts, 'prevPose') && isstruct(opts.prevPose) && ...
        isfield(opts.prevPose, 'valid') && opts.prevPose.valid
    alpha = getOpt(opts, 'smoothingAlpha', 0.65);
    if alpha > 0 && alpha < 1
        [R_s, t_s, applied] = smoothPoseWithPrev(poseResult.R, poseResult.t, opts.prevPose, alpha);
        if applied
            poseResult.R = R_s;
            poseResult.t = t_s;
            poseResult.camExtrinsics = rigidtform3d(R_s, t_s);
            H_p2f = double(intrinsics.K) * [R_s(:, 1), R_s(:, 2), t_s'];
            if abs(H_p2f(3, 3)) > 1e-12
                H_p2f = H_p2f / H_p2f(3, 3);
            end
            poseResult.H_paperToFrame = H_p2f;
            H_r2f = H_p2f * M_refToPaper;
            if abs(H_r2f(3, 3)) > 1e-12
                H_r2f = H_r2f / H_r2f(3, 3);
            end
            poseResult.H_refToFrame = wrapProjTform2d(H_r2f);
        end
    end
end
end

% =========================================================================
function res = estimatePoseAprilTag(frameGrayU8, refGrayU8, intrinsics, spec, M_refToPaper)
res = makeEmptyPoseResult();
if ~isfield(spec, 'aprilTag')
    return;
end

tagSpec = spec.aprilTag;
family = getOpt(tagSpec, 'family', 'tag36h11');
tagSize = double(getOpt(tagSpec, 'sizeM', 0.042));
centerXY = double(getOpt(tagSpec, 'centerXY', [0.045, 0.165]));
targetId = getOpt(tagSpec, 'id', 0);

halfS = tagSize / 2;
% Paper coordinates in readAprilTag corner order: [bottomLeft; bottomRight; topRight; topLeft]
tagPaperBL_BR_TR_TL = [ ...
    centerXY(1) - halfS, centerXY(2) - halfS; ...
    centerXY(1) + halfS, centerXY(2) - halfS; ...
    centerXY(1) + halfS, centerXY(2) + halfS; ...
    centerXY(1) - halfS, centerXY(2) + halfS  ...
];
tagWorld3D = [tagPaperBL_BR_TR_TL, zeros(4, 1)];

usedLicensed = false;
loc = [];
R = [];
t = [];
conf = 0;

if license('test', 'Video_and_Image_Blockset') && isa(intrinsics, 'cameraIntrinsics')
    try
        [ids, locs, poses] = readAprilTag(frameGrayU8, family, intrinsics, tagSize);
        if ~isempty(ids)
            matchIdx = find(ids == targetId, 1, 'first');
            if isempty(matchIdx) && isempty(targetId)
                matchIdx = 1;
            end
            if ~isempty(matchIdx)
                loc = double(locs(:, :, matchIdx));
                % Transform AprilTag frame (+X right, +Y down, +Z into paper, origin center)
                % to paper world frame (+X right, +Y up, +Z out of paper, origin bottom-left)
                R_tag = double(poses(matchIdx).R);
                t_tag = double(poses(matchIdx).Translation);
                C = diag([1, -1, -1]);
                R = R_tag * C;
                t = t_tag - (R * [centerXY(1); centerXY(2); 0])';
                conf = 0.95;
                usedLicensed = true;
            end
        end
    catch
        usedLicensed = false;
    end
end

if ~usedLicensed
    [found, detId, loc, conf] = detectAprilTagPure(frameGrayU8, refGrayU8, spec);
    if ~found || ( ~isempty(targetId) && detId ~= targetId )
        return;
    end
    H_p2f = computeDLT4(tagPaperBL_BR_TR_TL, loc);
    [R, t, ~] = decomposeHomographyPose(H_p2f, intrinsics, tagPaperBL_BR_TR_TL, loc);
else
    % Verify licensed readAprilTag alignment against corners and refine if needed
    uvCheck = projectPointsWithIntrinsics(tagWorld3D, R, t, intrinsics);
    errCheck = sqrt(mean(sum((uvCheck - loc).^2, 2)));
    if errCheck > 8.0
        H_p2f = computeDLT4(tagPaperBL_BR_TR_TL, loc);
        [R, t, ~] = decomposeHomographyPose(H_p2f, intrinsics, tagPaperBL_BR_TR_TL, loc);
    end
end

uvProj = projectPointsWithIntrinsics(tagWorld3D, R, t, intrinsics);
reprojErr = sqrt(mean(sum((uvProj - loc).^2, 2)));
if ~isfinite(reprojErr) || reprojErr > 12.0
    return;
end

H_p2f = double(intrinsics.K) * [R(:, 1), R(:, 2), t'];
if abs(H_p2f(3, 3)) > 1e-12
    H_p2f = H_p2f / H_p2f(3, 3);
end
H_r2f = H_p2f * M_refToPaper;
if abs(H_r2f(3, 3)) > 1e-12
    H_r2f = H_r2f / H_r2f(3, 3);
end

res.valid = true;
res.method = 'apriltag';
res.camExtrinsics = rigidtform3d(R, t);
res.R = R;
res.t = t;
res.H_paperToFrame = H_p2f;
res.H_refToFrame = wrapProjTform2d(H_r2f);
res.inlierCount = 4;
res.reprojectionErrorPx = reprojErr;
res.confidence = max(0.5, min(1.0, conf * exp(-reprojErr / 8.0)));
end

% =========================================================================
function res = estimatePoseMarkerless(frameGrayU8, refGrayU8, intrinsics, M_paperToRef, M_refToPaper, opts)
res = makeEmptyPoseResult();

ok = false;
H_r2f = eye(3);
matchedRefPts = zeros(0, 2);
matchedFramePts = zeros(0, 2);

if license('test', 'Video_and_Image_Blockset') && license('test', 'Image_Toolbox')
    try
        [ptsR, featR] = detectAndExtractCV(refGrayU8, opts.featureType);
        [ptsF, featF] = detectAndExtractCV(frameGrayU8, opts.featureType);
        if size(ptsR, 1) >= 8 && size(ptsF, 1) >= 8
            idxPairs = matchFeatures(featR, featF, 'Unique', true, 'MaxRatio', 0.78);
            if size(idxPairs, 1) >= opts.minInliers
                mRef = double(ptsR.Location(idxPairs(:, 1), :));
                mFrm = double(ptsF.Location(idxPairs(:, 2), :));
                [tform, inlIdx, status] = estgeotform2d(mRef, mFrm, 'projective', ...
                    'MaxDistance', opts.maxReprojErrorPx, 'Confidence', 99.0, 'MaxNumTrials', 2000);
                if status == 0 && nnz(inlIdx) >= opts.minInliers
                    H_r2f = double(tform.A);
                    matchedRefPts = mRef(inlIdx, :);
                    matchedFramePts = mFrm(inlIdx, :);
                    ok = true;
                end
            end
        end
    catch
        ok = false;
    end
end

if ~ok
    [ok, H_r2f, matchedRefPts, matchedFramePts, ~] = ...
        detectAndMatchFeaturesPure(refGrayU8, frameGrayU8, opts);
end

if ~ok || size(matchedRefPts, 1) < opts.minInliers
    return;
end

% Convert reference image coordinates -> paper meters
homP = M_refToPaper * [matchedRefPts'; ones(1, size(matchedRefPts, 1))];
paperPts2D = (homP(1:2, :) ./ homP(3, :))';

H_p2f = H_r2f * M_paperToRef;
if abs(H_p2f(3, 3)) > 1e-12
    H_p2f = H_p2f / H_p2f(3, 3);
end

[R, t, ~] = decomposeHomographyPose(H_p2f, intrinsics, paperPts2D, matchedFramePts);

world3D = [paperPts2D, zeros(size(paperPts2D, 1), 1)];
uvProj = projectPointsWithIntrinsics(world3D, R, t, intrinsics);
reprojErr = sqrt(mean(sum((uvProj - matchedFramePts).^2, 2)));
if ~isfinite(reprojErr) || reprojErr > max(8.0, 2.5 * opts.maxReprojErrorPx)
    return;
end

H_p2f = double(intrinsics.K) * [R(:, 1), R(:, 2), t'];
if abs(H_p2f(3, 3)) > 1e-12
    H_p2f = H_p2f / H_p2f(3, 3);
end
H_r2f = H_p2f * M_refToPaper;
if abs(H_r2f(3, 3)) > 1e-12
    H_r2f = H_r2f / H_r2f(3, 3);
end

nInl = size(matchedRefPts, 1);
inlierScore = min(1.0, nInl / 35.0);
errScore = exp(-reprojErr / 4.0);

res.valid = true;
res.method = 'markerless';
res.camExtrinsics = rigidtform3d(R, t);
res.R = R;
res.t = t;
res.H_paperToFrame = H_p2f;
res.H_refToFrame = wrapProjTform2d(H_r2f);
res.inlierCount = nInl;
res.reprojectionErrorPx = reprojErr;
res.confidence = max(0.1, min(0.95, 0.5 * inlierScore + 0.5 * errScore));
end

function [pts, feats] = detectAndExtractCV(imgGrayU8, featureType)
switch featureType
    case 'ORB'
        kpts = detectORBFeatures(imgGrayU8);
    case 'KAZE'
        kpts = detectKAZEFeatures(imgGrayU8);
    otherwise
        kpts = detectSIFTFeatures(imgGrayU8);
end
[feats, pts] = extractFeatures(imgGrayU8, kpts);
end

% =========================================================================
function [R_out, t_out, applied] = smoothPoseWithPrev(R_curr, t_curr, prevPose, alpha)
applied = false;
R_out = R_curr;
t_out = t_curr;
if ~isfield(prevPose, 'R') || ~isfield(prevPose, 't')
    return;
end
R_prev = double(prevPose.R);
t_prev = reshape(double(prevPose.t), 1, 3);

% Guard against smoothing across abrupt camera jumps or relocalizations
dT = norm(t_curr - t_prev);
dR = R_prev' * R_curr;
cosAng = max(-1, min(1, (trace(dR) - 1) / 2));
dAng = acos(cosAng);
if dT > 0.20 || dAng > deg2rad(25)
    return;
end

% Geodesic SLERP on SO(3)
if dAng < 1e-8
    R_out = R_curr;
else
    axis = [dR(3,2)-dR(2,3); dR(1,3)-dR(3,1); dR(2,1)-dR(1,2)] / (2 * sin(dAng));
    th = alpha * dAng;
    K = [0 -axis(3) axis(2); axis(3) 0 -axis(1); -axis(2) axis(1) 0];
    R_step = eye(3) + sin(th) * K + (1 - cos(th)) * (K * K);
    R_out = R_prev * R_step;
    [U, ~, V] = svd(R_out);
    R_out = U * diag([1, 1, det(U * V')]) * V';
end
t_out = (1 - alpha) * t_prev + alpha * t_curr;
applied = true;
end

function H = computeDLT4(pts1, pts2)
% Normalized 4-point DLT homography (well-conditioned across meters/pixels)
[p1n, T1] = normalize2DPts(pts1);
[p2n, T2] = normalize2DPts(pts2);
A = zeros(8, 9);
for k = 1:4
    x = p1n(k, 1); y = p1n(k, 2);
    u = p2n(k, 1); v = p2n(k, 2);
    A(2*k-1, :) = [-x -y -1 0 0 0 u*x u*y u];
    A(2*k,   :) = [0 0 0 -x -y -1 v*x v*y v];
end
[~, ~, V] = svd(A);
Hn = reshape(V(:, end), 3, 3)';
H = T2 \ Hn * T1;
if abs(H(3, 3)) > 1e-12
    H = H / H(3, 3);
end
end

function [pn, T] = normalize2DPts(pts)
mu = mean(pts, 1);
d = pts - mu;
md = mean(hypot(d(:, 1), d(:, 2)));
s = sqrt(2) / max(md, 1e-9);
T = [s, 0, -s*mu(1); 0, s, -s*mu(2); 0, 0, 1];
pn = d * s;
end

function tform = wrapProjTform2d(H)
if license('test', 'Image_Toolbox')
    tform = projtform2d(H);
else
    tform = struct('A', H, 'T', H');
end
end

function res = makeEmptyPoseResult()
res = struct( ...
    'valid', false, ...
    'method', 'none', ...
    'camExtrinsics', rigidtform3d(), ...
    'R', eye(3), ...
    't', [0, 0, 0], ...
    'H_paperToFrame', eye(3), ...
    'H_refToFrame', wrapProjTform2d(eye(3)), ...
    'inlierCount', 0, ...
    'reprojectionErrorPx', inf, ...
    'confidence', 0);
end

function g = toUint8Gray(img)
if ndims(img) == 3 && size(img, 3) >= 3
    I = double(img(:, :, 1:3));
    if max(I(:)) <= 1.0 && (isa(img, 'double') || isa(img, 'single'))
        I = I * 255.0;
    end
    g = uint8(round(0.298936 * I(:, :, 1) + 0.587043 * I(:, :, 2) + 0.114021 * I(:, :, 3)));
else
    I = double(img(:, :, 1));
    if max(I(:)) <= 1.0 && (isa(img, 'double') || isa(img, 'single'))
        I = I * 255.0;
    end
    g = uint8(round(I));
end
end

function intr = getDefaultIntrinsicsFromFrame(frameRGB)
H = size(frameRGB, 1);
W = size(frameRGB, 2);
if exist('getCameraCalibration', 'file') == 2
    intr = getCameraCalibration([H, W]);
else
    sf = sqrt((W / 1280) * (H / 720));
    fx = 900 * sf;
    fy = 900 * sf;
    cx = W / 2;
    cy = H / 2;
    K = [fx 0 cx; 0 fy cy; 0 0 1];
    intr = struct('FocalLength', [fx fy], 'PrincipalPoint', [cx cy], ...
        'ImageSize', [H W], 'RadialDistortion', [0 0], ...
        'TangentialDistortion', [0 0], 'Skew', 0, 'K', K, 'IntrinsicMatrix', K');
end
end

function spec = createFallbackSpec(refImg)
spec = struct( ...
    'paperWidthM', 0.297, ...
    'paperHeightM', 0.210, ...
    'imageSize', [size(refImg, 1), size(refImg, 2)], ...
    'aprilTag', struct('family', 'tag36h11', 'id', 0, 'sizeM', 0.042, 'centerXY', [0.045, 0.165]));
end

function val = getOpt(s, name, defaultVal)
if isstruct(s) && isfield(s, name) && ~isempty(s.(name))
    val = s.(name);
else
    val = defaultVal;
end
end
