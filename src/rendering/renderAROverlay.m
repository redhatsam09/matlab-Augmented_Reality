function [annotatedFrame, renderStats] = renderAROverlay(frameRGB, intrinsics, poseResult, features, lighting, opts)
%RENDERAROVERLAY Project and composite lighting-adapted 3D AR architecture onto frameRGB.
%   [annotatedFrame, renderStats] = renderAROverlay(frameRGB, intrinsics, poseResult, features, lighting, opts)
%   projects extruded 3D walls, doors, windows (with glass panes), furniture
%   blocks, wall length dimension labels, and a telemetry HUD directly onto
%   uint8 frameRGB using pure vectorized MATLAB rasterization (headless-safe).
%
%   Features:
%     - Depth-sorted painter's algorithm with automatic occlusion detection:
%       front walls obscuring interior walls or furniture are rendered with
%       smooth alpha blending (default alpha = 0.50).
%     - Scene lighting adaptation using lighting.ambientGain, lighting.rgbTint,
%       and directional surface normal shading.
%     - Compatible with both Computer Vision Toolbox (cameraIntrinsics,
%       world2img) and pure base MATLAB structs/rigidtform3d.
%
%   Inputs:
%       frameRGB   - HxWx3 RGB image (uint8 recommended)
%       intrinsics - cameraIntrinsics object or struct (.K, .FocalLength, .PrincipalPoint, .ImageSize)
%       poseResult - struct with .valid, .camExtrinsics (rigidtform3d or struct), .R, .t, .method, .confidence
%       features   - detected features struct (or spec struct) with .walls, .doors, .windows, .furniture
%       lighting   - (optional) struct from estimateSceneLighting
%       opts       - (optional) rendering options struct

tStart = tic;

% Normalize input frame to uint8 HxWx3
if isempty(frameRGB)
    annotatedFrame = zeros(1, 1, 3, 'uint8');
    renderStats = emptyStats(toc(tStart));
    return;
end
if ndims(frameRGB) == 2
    frameRGB = repmat(frameRGB, [1 1 3]);
end
if ~isa(frameRGB, 'uint8')
    if isfloat(frameRGB) && max(frameRGB(:)) <= 1.5
        frameRGB = uint8(round(min(1, max(0, frameRGB)) * 255));
    else
        frameRGB = uint8(frameRGB);
    end
end
[imgH, imgW, ~] = size(frameRGB);

% Default arguments
if nargin < 3 || isempty(poseResult)
    poseResult = struct('valid', false, 'method', 'none', 'confidence', 0);
end
if nargin < 4 || isempty(features)
    features = struct();
end
if nargin < 5 || isempty(lighting)
    lighting = struct('ambientGain', 1.0, 'rgbTint', [1 1 1], 'meanLuminance', 0.75, 'colorTempLabel', 'Neutral');
end
if nargin < 6 || isempty(opts)
    opts = struct();
end
opts = fillDefaultOpts(opts);

% Normalize lighting fields
ambientGain = getFieldOr(lighting, 'ambientGain', 1.0);
rgbTint = double(getFieldOr(lighting, 'rgbTint', [1 1 1]));
rgbTint = reshape(rgbTint, 1, 3);
meanLum = getFieldOr(lighting, 'meanLuminance', 0.75);
lightLabel = char(getFieldOr(lighting, 'colorTempLabel', 'Neutral'));

% Separate single-precision [0..255] channel buffers for fast ROI compositing
imgR = single(frameRGB(:,:,1));
imgG = single(frameRGB(:,:,2));
imgB = single(frameRGB(:,:,3));

% Feature counts for HUD
walls = getFieldOr(features, 'walls', struct([]));
doors = getFieldOr(features, 'doors', struct([]));
windows = getFieldOr(features, 'windows', struct([]));
furniture = getFieldOr(features, 'furniture', struct([]));
scaleFactor = getFieldOr(features, 'scaleFactor', opts.scaleFactor);

poseValid = isfield(poseResult, 'valid') && logical(poseResult.valid);
poseMethod = char(getFieldOr(poseResult, 'method', 'none'));
poseConf = double(getFieldOr(poseResult, 'confidence', 0));

if ~poseValid
    elapsed = toc(tStart);
    fpsVal = chooseDisplayFps(opts.fps, elapsed);
    if opts.showHUD
        [imgR, imgG, imgB] = drawTelemetryHUD(imgR, imgG, imgB, imgW, imgH, ...
            'NONE', 0, numel(walls), numel(doors), numel(windows), numel(furniture), ...
            lightLabel, meanLum, ambientGain, fpsVal, elapsed, 0, opts.enableTransparency);
    end
    annotatedFrame = cat(3, uint8(min(255, max(0, round(imgR)))), ...
                            uint8(min(255, max(0, round(imgG)))), ...
                            uint8(min(255, max(0, round(imgB)))));
    renderStats = struct( ...
        'rendered', false, ...
        'renderTimeSec', elapsed, ...
        'fps', fpsVal, ...
        'numFacesTotal', 0, ...
        'numFacesDrawn', 0, ...
        'numObscuringWalls', 0, ...
        'numLabelsDrawn', 0, ...
        'poseMethod', poseMethod, ...
        'lightingLabel', lightLabel);
    return;
end

% Extract camera intrinsics K (3x3) and extrinsics R (3x3), t (1x3)
K = extractK(intrinsics, imgW, imgH);
[R, t] = extractExtrinsics(poseResult);
P = K * [R, t(:)];

% Check if official CVT world2img is usable
useWorld2Img = false;
if license('test', 'Video_and_Image_Blockset') && isa(intrinsics, 'cameraIntrinsics')
    if isfield(poseResult, 'camExtrinsics') && isa(poseResult.camExtrinsics, 'rigidtform3d')
        useWorld2Img = true;
    end
end

% Directional light vector (normalized)
lightDir = double(opts.lightDir(:)');
lNorm = norm(lightDir);
if lNorm > 1e-6
    lightDir = lightDir / lNorm;
else
    lightDir = [0.45, 0.55, 0.70] / norm([0.45, 0.55, 0.70]);
end

%--------------------------------------------------------------------------
% Step 1: Occlusion Analysis (identify front walls obscuring rear elements)
%--------------------------------------------------------------------------
nWalls = numel(walls);
nDoors = numel(doors);
nWins = numel(windows);
nFurn = numel(furniture);

wallObscuring = false(nWalls, 1);
if opts.enableTransparency && nWalls > 0
    wallBBox = nan(nWalls, 4);   % [uMin, uMax, vMin, vMax]
    wallDepth = inf(nWalls, 1);
    for wi = 1:nWalls
        [uB, vB, zB, okB] = projectBoxBounds(wallCorners3D(walls(wi)), R, t, P, useWorld2Img, poseResult, intrinsics);
        if okB
            wallBBox(wi, :) = [uB(1), uB(2), vB(1), vB(2)];
            wallDepth(wi) = zB;
        end
    end

    % Collect 3D centers & bounding boxes of potential occluded interior targets
    nTargets = nFurn + nWalls + nDoors + nWins;
    tgtBBox = nan(nTargets, 4);
    tgtDepth = nan(nTargets, 1);
    tgtCenterW = nan(nTargets, 3);
    tgtIsWall = false(nTargets, 1);
    tgtWallIdx = zeros(nTargets, 1);
    idxT = 0;

    for fi = 1:nFurn
        idxT = idxT + 1;
        ptsF = furnitureFootprintCorners3D(furniture(fi));
        [uB, vB, zB, okB] = projectBoxBounds(ptsF, R, t, P, useWorld2Img, poseResult, intrinsics);
        if okB
            tgtBBox(idxT, :) = [uB(1), uB(2), vB(1), vB(2)];
            tgtDepth(idxT) = zB;
            tgtCenterW(idxT, :) = mean(ptsF, 1);
        end
    end
    for wi = 1:nWalls
        idxT = idxT + 1;
        tgtBBox(idxT, :) = wallBBox(wi, :);
        tgtDepth(idxT) = wallDepth(wi);
        wMid = 0.5 * (double(walls(wi).p1(:)') + double(walls(wi).p2(:)'));
        tgtCenterW(idxT, :) = [wMid, 0.5 * double(getFieldOr(walls(wi), 'heightM', 0.055))];
        tgtIsWall(idxT) = true;
        tgtWallIdx(idxT) = wi;
    end
    for di = 1:nDoors
        idxT = idxT + 1;
        ptsD = openingCorners3D(doors(di), 0, getFieldOr(doors(di),'heightM',0.042));
        [uB, vB, zB, okB] = projectBoxBounds(ptsD, R, t, P, useWorld2Img, poseResult, intrinsics);
        if okB
            tgtBBox(idxT, :) = [uB(1), uB(2), vB(1), vB(2)];
            tgtDepth(idxT) = zB;
            tgtCenterW(idxT, :) = mean(ptsD, 1);
        end
    end
    for wi = 1:nWins
        idxT = idxT + 1;
        ptsWn = openingCorners3D(windows(wi), getFieldOr(windows(wi),'sillHeightM',0.018), getFieldOr(windows(wi),'headHeightM',0.044));
        [uB, vB, zB, okB] = projectBoxBounds(ptsWn, R, t, P, useWorld2Img, poseResult, intrinsics);
        if okB
            tgtBBox(idxT, :) = [uB(1), uB(2), vB(1), vB(2)];
            tgtDepth(idxT) = zB;
            tgtCenterW(idxT, :) = mean(ptsWn, 1);
        end
    end

    for wi = 1:nWalls
        wb = wallBBox(wi, :);
        if any(isnan(wb))
            continue;
        end
        wp1 = double(walls(wi).p1(:)');
        wp2 = double(walls(wi).p2(:)');
        wVec = wp2 - wp1;
        wLen2 = dot(wVec, wVec);
        wHalfH = 0.5 * double(getFieldOr(walls(wi), 'heightM', 0.055));
        for ti = 1:nTargets
            if tgtIsWall(ti) && tgtWallIdx(ti) == wi
                continue;
            end
            tb = tgtBBox(ti, :);
            td = tgtDepth(ti);
            if any(isnan(tb)) || ~isfinite(td)
                continue;
            end
            ovX = min(wb(2), tb(2)) - max(wb(1), tb(1));
            ovY = min(wb(4), tb(4)) - max(wb(3), tb(3));
            if ovX > 6 && ovY > 6
                % Compare target depth against closest point on wall segment
                if wLen2 > 1e-8
                    sProj = min(1, max(0, dot(tgtCenterW(ti,1:2) - wp1, wVec) / wLen2));
                    wPt = [wp1 + sProj * wVec, wHalfH];
                else
                    wPt = [wp1, wHalfH];
                end
                wCam = (R * wPt')' + t;
                wdLocal = norm(wCam);
                if td > wdLocal + 0.006
                    wallObscuring(wi) = true;
                    break;
                end
            end
        end
    end
end
numObscuringWalls = nnz(wallObscuring);

%--------------------------------------------------------------------------
% Step 2: Assemble 3D Faces for Walls, Doors, Windows, Furniture
%--------------------------------------------------------------------------
maxFaces = nWalls * 5 + nDoors * 20 + nWins * 26 + nFurn * 30 + 16;
faces = repmat(struct( ...
    'vertsW', zeros(4,3), ...
    'normalW', [0 0 1], ...
    'baseRGB', [0.8 0.8 0.8], ...
    'alpha', 0.85, ...
    'edgeRGB', [0.15 0.15 0.18], ...
    'edgeWidth', 1, ...
    'cullBackface', true, ...
    'depthBias', 0), maxFaces, 1);
nFaces = 0;

wallLabels = repmat(struct('posW', [0 0 0], 'text', '', 'len', 0), nWalls, 1);
nWallLabels = 0;

% 2a. Walls
for wi = 1:nWalls
    w = walls(wi);
    p1 = double(w.p1(:)');
    p2 = double(w.p2(:)');
    L = hypot(p2(1) - p1(1), p2(2) - p1(2));
    if L < 1e-4
        continue;
    end
    h = double(getFieldOr(w, 'heightM', 0.055));
    th = double(getFieldOr(w, 'thicknessM', 0.005));
    if opts.enableTransparency && wallObscuring(wi)
        wAlpha = opts.obscuringWallAlpha;
        topAlpha = min(0.88, wAlpha + 0.25);
    elseif opts.enableTransparency
        wAlpha = opts.wallBaseAlpha;
        topAlpha = min(0.95, wAlpha + 0.07);
    else
        wAlpha = 0.92;
        topAlpha = 0.96;
    end

    uDir = (p2 - p1) / L;
    nDir = [-uDir(2), uDir(1)];
    ht = 0.5 * th;

    b1 = [p1 - ht * nDir, 0];
    b2 = [p2 - ht * nDir, 0];
    b3 = [p2 + ht * nDir, 0];
    b4 = [p1 + ht * nDir, 0];
    t1 = [b1(1:2), h];
    t2 = [b2(1:2), h];
    t3 = [b3(1:2), h];
    t4 = [b4(1:2), h];

    sideCol = [0.86, 0.85, 0.82];
    topCol  = [0.62, 0.66, 0.71];
    edgeCol = [0.16, 0.18, 0.22];

    % 4 side faces + 1 top cap (outward normals)
    nFaces = nFaces + 1;
    faces(nFaces) = makeFace([b1; b2; t2; t1], [-nDir, 0], sideCol, wAlpha, edgeCol, 1, true, 0);
    nFaces = nFaces + 1;
    faces(nFaces) = makeFace([b2; b3; t3; t2], [uDir, 0], sideCol, wAlpha, edgeCol, 1, true, 0);
    nFaces = nFaces + 1;
    faces(nFaces) = makeFace([b3; b4; t4; t3], [nDir, 0], sideCol, wAlpha, edgeCol, 1, true, 0);
    nFaces = nFaces + 1;
    faces(nFaces) = makeFace([b4; b1; t1; t4], [-uDir, 0], sideCol, wAlpha, edgeCol, 1, true, 0);
    nFaces = nFaces + 1;
    faces(nFaces) = makeFace([t1; t2; t3; t4], [0, 0, 1], topCol, topAlpha, edgeCol, 1, true, -2e-4);

    if opts.showLabels
        realLen = getFieldOr(w, 'realLengthM', []);
        if isempty(realLen)
            realLen = L * scaleFactor;
        end
        midXY = 0.5 * (p1 + p2);
        nWallLabels = nWallLabels + 1;
        if realLen < 1.0
            lblStr = sprintf('%.2f m', realLen);
        else
            lblStr = sprintf('%.1f m', realLen);
        end
        wallLabels(nWallLabels) = struct('posW', [midXY, h + 0.005], 'text', lblStr, 'len', realLen);
    end
end

% 2b. Doors (frame jambs, header lintel, angled open door panel)
doorArcSegs = [];
for di = 1:nDoors
    d = doors(di);
    ctr = double(d.center(:)');
    dw = double(getFieldOr(d, 'widthM', 0.018));
    dh = double(getFieldOr(d, 'heightM', 0.042));
    angDeg = double(getFieldOr(d, 'angleDeg', 0));
    thRad = deg2rad(angDeg);
    dVec = [cos(thRad), sin(thRad)];
    nVec = [-sin(thRad), cos(thRad)];

    jambW = min(0.0035, 0.18 * dw);
    frameD = 0.0072;
    jambCol = [0.46, 0.28, 0.15];
    leafCol = [0.78, 0.56, 0.32];
    edgeCol = [0.22, 0.14, 0.08];

    % Left jamb
    cL = ctr - (0.5 * dw - 0.5 * jambW) * dVec;
    [newF, nf] = buildOrientedBoxFaces(cL, [jambW, frameD], 0, dh, dVec, nVec, jambCol, 0.92, edgeCol, 1, -4e-4);
    faces(nFaces+1:nFaces+nf) = newF; nFaces = nFaces + nf;

    % Right jamb
    cR = ctr + (0.5 * dw - 0.5 * jambW) * dVec;
    [newF, nf] = buildOrientedBoxFaces(cR, [jambW, frameD], 0, dh, dVec, nVec, jambCol, 0.92, edgeCol, 1, -4e-4);
    faces(nFaces+1:nFaces+nf) = newF; nFaces = nFaces + nf;

    % Header lintel
    [newF, nf] = buildOrientedBoxFaces(ctr, [dw + 0.002, frameD + 0.001], max(0, dh - 0.004), dh + 0.002, dVec, nVec, jambCol, 0.94, edgeCol, 1, -5e-4);
    faces(nFaces+1:nFaces+nf) = newF; nFaces = nFaces + nf;

    % Hinged angled open door panel (swung open 48 deg)
    hingePt = ctr - (0.5 * dw - jambW) * dVec;
    leafLen = max(0.005, dw - 2 * jambW);
    openRad = thRad + deg2rad(48);
    oVec = [cos(openRad), sin(openRad)];
    onVec = [-sin(openRad), cos(openRad)];
    leafCtr = hingePt + 0.5 * leafLen * oVec;
    [newF, nf] = buildOrientedBoxFaces(leafCtr, [leafLen, 0.0024], 0.0005, max(0.005, dh - 0.004), oVec, onVec, leafCol, opts.doorAlpha, edgeCol, 1, -6e-4);
    faces(nFaces+1:nFaces+nf) = newF; nFaces = nFaces + nf;

    % Door swing arc on floor plane
    arcAngles = linspace(thRad, openRad, 9);
    arcPts = [hingePt(1) + leafLen * cos(arcAngles(:)), hingePt(2) + leafLen * sin(arcAngles(:)), repmat(0.001, 9, 1)];
    for ai = 1:8
        doorArcSegs = [doorArcSegs; arcPts(ai,:), arcPts(ai+1,:)]; %#ok<AGROW>
    end
end

% 2c. Windows (frame + mullions + semi-transparent glass pane)
for wi = 1:nWins
    wn = windows(wi);
    ctr = double(wn.center(:)');
    ww = double(getFieldOr(wn, 'widthM', 0.022));
    zSill = double(getFieldOr(wn, 'sillHeightM', 0.018));
    zHead = double(getFieldOr(wn, 'headHeightM', 0.044));
    if zHead <= zSill + 0.004
        zHead = zSill + 0.024;
    end
    angDeg = double(getFieldOr(wn, 'angleDeg', 0));
    thRad = deg2rad(angDeg);
    dVec = [cos(thRad), sin(thRad)];
    nVec = [-sin(thRad), cos(thRad)];

    frameD = 0.0074;
    mullW = min(0.003, 0.15 * ww);
    frameCol = [0.28, 0.34, 0.42];
    frameEdge = [0.14, 0.18, 0.22];
    glassCol = [0.42, 0.82, 0.98];
    glassEdge = [0.70, 0.92, 1.00];

    % Sill & head beams
    [newF, nf] = buildOrientedBoxFaces(ctr, [ww + 0.002, frameD], max(0, zSill - 0.0015), zSill + 0.0015, dVec, nVec, frameCol, 0.92, frameEdge, 1, -5e-4);
    faces(nFaces+1:nFaces+nf) = newF; nFaces = nFaces + nf;
    [newF, nf] = buildOrientedBoxFaces(ctr, [ww + 0.002, frameD], zHead - 0.0015, zHead + 0.0015, dVec, nVec, frameCol, 0.92, frameEdge, 1, -5e-4);
    faces(nFaces+1:nFaces+nf) = newF; nFaces = nFaces + nf;

    % Left, right, and center vertical mullions
    [newF, nf] = buildOrientedBoxFaces(ctr - (0.5*ww - 0.5*mullW)*dVec, [mullW, frameD], zSill, zHead, dVec, nVec, frameCol, 0.92, frameEdge, 1, -5e-4);
    faces(nFaces+1:nFaces+nf) = newF; nFaces = nFaces + nf;
    [newF, nf] = buildOrientedBoxFaces(ctr + (0.5*ww - 0.5*mullW)*dVec, [mullW, frameD], zSill, zHead, dVec, nVec, frameCol, 0.92, frameEdge, 1, -5e-4);
    faces(nFaces+1:nFaces+nf) = newF; nFaces = nFaces + nf;
    [newF, nf] = buildOrientedBoxFaces(ctr, [0.7*mullW, 0.6*frameD], zSill + 0.0015, zHead - 0.0015, dVec, nVec, frameCol, 0.90, frameEdge, 1, -5e-4);
    faces(nFaces+1:nFaces+nf) = newF; nFaces = nFaces + nf;

    % Semi-transparent glass pane (double-sided, no backface culling)
    gHalf = max(0.002, 0.5 * ww - mullW);
    g1 = [ctr - gHalf * dVec, zSill + 0.0015];
    g2 = [ctr + gHalf * dVec, zSill + 0.0015];
    g3 = [ctr + gHalf * dVec, zHead - 0.0015];
    g4 = [ctr - gHalf * dVec, zHead - 0.0015];
    nFaces = nFaces + 1;
    faces(nFaces) = makeFace([g1; g2; g3; g4], [nVec, 0], glassCol, opts.glassAlpha, glassEdge, 1, false, -3e-4);
end

% 2d. Furniture blocks (with shape specialization for sofa, bed, table)
furnLabels = repmat(struct('posW', [0 0 0], 'text', ''), nFurn, 1);
nFurnLabels = 0;
for fi = 1:nFurn
    fn = furniture(fi);
    ctr = double(fn.center(:)');
    sz = double(getFieldOr(fn, 'sizeXY', [0.025, 0.018]));
    sx = sz(1); sy = sz(2);
    fh = double(getFieldOr(fn, 'heightM', 0.016));
    angDeg = double(getFieldOr(fn, 'angleDeg', 0));
    lbl = char(getFieldOr(fn, 'label', 'Item'));
    col = double(getFieldOr(fn, 'colorRGB', [0.35, 0.58, 0.84]));
    if max(col) > 1.5
        col = col / 255.0;
    end
    col = min(1, max(0, reshape(col, 1, 3)));
    edgeCol = min(1, col * 0.45);

    thRad = deg2rad(angDeg);
    uVec = [cos(thRad), sin(thRad)];
    vVec = [-sin(thRad), cos(thRad)];
    fAlpha = opts.furnitureAlpha;

    lblLow = lower(lbl);
    if contains(lblLow, 'sofa') || contains(lblLow, 'couch')
        % Seat base + backrest + left/right armrests
        [newF, nf] = buildOrientedBoxFaces(ctr, [sx, sy], 0, 0.52 * fh, uVec, vVec, col, fAlpha, edgeCol, 1, 0);
        faces(nFaces+1:nFaces+nf) = newF; nFaces = nFaces + nf;
        backCol = min(1, col * 0.88);
        [newF, nf] = buildOrientedBoxFaces(ctr - 0.36 * sy * vVec, [sx, 0.28 * sy], 0.52 * fh, fh, uVec, vVec, backCol, fAlpha, edgeCol, 1, -0.025);
        faces(nFaces+1:nFaces+nf) = newF; nFaces = nFaces + nf;
        armW = 0.14 * sx;
        [newF, nf] = buildOrientedBoxFaces(ctr - (0.5*sx - 0.5*armW)*uVec + 0.12*sy*vVec, [armW, 0.72*sy], 0.52*fh, 0.78*fh, uVec, vVec, backCol, fAlpha, edgeCol, 1, -0.025);
        faces(nFaces+1:nFaces+nf) = newF; nFaces = nFaces + nf;
        [newF, nf] = buildOrientedBoxFaces(ctr + (0.5*sx - 0.5*armW)*uVec + 0.12*sy*vVec, [armW, 0.72*sy], 0.52*fh, 0.78*fh, uVec, vVec, backCol, fAlpha, edgeCol, 1, -0.025);
        faces(nFaces+1:nFaces+nf) = newF; nFaces = nFaces + nf;
    elseif contains(lblLow, 'bed')
        % Mattress + headboard + two pillows
        [newF, nf] = buildOrientedBoxFaces(ctr, [sx, sy], 0, 0.60 * fh, uVec, vVec, col, fAlpha, edgeCol, 1, 0);
        faces(nFaces+1:nFaces+nf) = newF; nFaces = nFaces + nf;
        hbCol = [0.42, 0.28, 0.18];
        [newF, nf] = buildOrientedBoxFaces(ctr - 0.43 * sy * vVec, [sx, 0.14 * sy], 0.60 * fh, fh, uVec, vVec, hbCol, fAlpha, edgeCol, 1, -0.025);
        faces(nFaces+1:nFaces+nf) = newF; nFaces = nFaces + nf;
        pilCol = [0.94, 0.94, 0.96];
        [newF, nf] = buildOrientedBoxFaces(ctr - 0.24*sy*vVec - 0.22*sx*uVec, [0.34*sx, 0.20*sy], 0.60*fh, 0.78*fh, uVec, vVec, pilCol, fAlpha, edgeCol, 1, -0.028);
        faces(nFaces+1:nFaces+nf) = newF; nFaces = nFaces + nf;
        [newF, nf] = buildOrientedBoxFaces(ctr - 0.24*sy*vVec + 0.22*sx*uVec, [0.34*sx, 0.20*sy], 0.60*fh, 0.78*fh, uVec, vVec, pilCol, fAlpha, edgeCol, 1, -0.028);
        faces(nFaces+1:nFaces+nf) = newF; nFaces = nFaces + nf;
    elseif contains(lblLow, 'table') || contains(lblLow, 'desk') || contains(lblLow, 'dining')
        % Tabletop + 4 corner legs
        [newF, nf] = buildOrientedBoxFaces(ctr, [sx, sy], 0.72 * fh, fh, uVec, vVec, col, fAlpha, edgeCol, 1, -0.025);
        faces(nFaces+1:nFaces+nf) = newF; nFaces = nFaces + nf;
        legCol = min(1, col * 0.75);
        legW = min(0.0035, 0.16 * min(sx, sy));
        ox = 0.5 * sx - 0.5 * legW;
        oy = 0.5 * sy - 0.5 * legW;
        legOffsets = [-ox -oy; ox -oy; ox oy; -ox oy];
        for li = 1:4
            lc = ctr + legOffsets(li,1)*uVec + legOffsets(li,2)*vVec;
            [newF, nf] = buildOrientedBoxFaces(lc, [legW, legW], 0, 0.72 * fh, uVec, vVec, legCol, fAlpha, edgeCol, 1, 0);
            faces(nFaces+1:nFaces+nf) = newF; nFaces = nFaces + nf;
        end
    else
        [newF, nf] = buildOrientedBoxFaces(ctr, [sx, sy], 0, fh, uVec, vVec, col, fAlpha, edgeCol, 1, 0);
        faces(nFaces+1:nFaces+nf) = newF; nFaces = nFaces + nf;
    end

    if opts.showFurnitureLabels && ~isempty(lbl)
        nFurnLabels = nFurnLabels + 1;
        furnLabels(nFurnLabels) = struct('posW', [ctr, fh + 0.004], 'text', lbl);
    end
end

faces = faces(1:nFaces);

%--------------------------------------------------------------------------
% Step 3: Backface Culling + Camera-Space Depth Sort (Painter's Algorithm)
%--------------------------------------------------------------------------
keepMask = false(nFaces, 1);
faceDepth = zeros(nFaces, 1);
faceCentroidCam = zeros(nFaces, 3);
faceNormalCam = zeros(nFaces, 3);

for fi = 1:nFaces
    vw = faces(fi).vertsW;
    cW = mean(vw, 1);
    cCam = (R * cW')' + t;
    nCam = (R * faces(fi).normalW')';

    if faces(fi).cullBackface
        % Camera sits at origin in cam coords; vector from face to camera is -cCam
        if dot(nCam, -cCam) <= 0
            continue;
        end
    end
    if cCam(3) <= 0.015
        continue;
    end
    keepMask(fi) = true;
    faceCentroidCam(fi, :) = cCam;
    faceNormalCam(fi, :) = nCam;
    faceDepth(fi) = norm(cCam) + faces(fi).depthBias;
end

activeIdx = find(keepMask);
[~, sortOrd] = sort(faceDepth(activeIdx), 'descend'); % Back-to-front
sortedIdx = activeIdx(sortOrd);

%--------------------------------------------------------------------------
% Step 4: Lighting Adaptation + Rasterize Faces Back-to-Front
%--------------------------------------------------------------------------
% Draw floor door swing arcs first (Z ~ 0)
if ~isempty(doorArcSegs)
    arcPts1 = projectPointsSafe(doorArcSegs(:, 1:3), R, t, P, useWorld2Img, poseResult, intrinsics);
    arcPts2 = projectPointsSafe(doorArcSegs(:, 4:6), R, t, P, useWorld2Img, poseResult, intrinsics);
    arcCol = single([230, 185, 72] .* rgbTint * ambientGain);
    arcCol = min(255, max(0, arcCol));
    for ai = 1:size(arcPts1, 1)
        if all(isfinite([arcPts1(ai,:), arcPts2(ai,:)]))
            [imgR, imgG, imgB] = drawLineAA(imgR, imgG, imgB, imgW, imgH, ...
                arcPts1(ai,1), arcPts1(ai,2), arcPts2(ai,1), arcPts2(ai,2), arcCol, 1, 0.75);
        end
    end
end

numFacesDrawn = 0;
for si = 1:numel(sortedIdx)
    fi = sortedIdx(si);
    f = faces(fi);

    % Clip polygon against camera near plane Z_cam >= 0.02 and project
    [uv, ok] = projectPolygonNearClip(f.vertsW, R, t, K, useWorld2Img, poseResult, intrinsics);
    if ~ok || size(uv, 1) < 3
        continue;
    end

    % Quick frustum cull
    if max(uv(:,1)) < 1 || min(uv(:,1)) > imgW || max(uv(:,2)) < 1 || min(uv(:,2)) > imgH
        continue;
    end

    % Lighting adaptation: ambientGain * rgbTint * directional shading
    nW = f.normalW;
    if ~f.cullBackface
        % Double-sided glass: reflect normal toward camera/light
        if dot(faceNormalCam(fi,:), -faceCentroidCam(fi,:)) < 0
            nW = -nW;
        end
    end
    ndotl = max(0, dot(nW, lightDir));
    shade = 0.62 + 0.38 * ndotl;
    litRGB = f.baseRGB .* rgbTint * (ambientGain * shade);
    litRGB255 = single(min(255, max(0, litRGB * 255.0)));

    % Rasterize filled polygon with smooth alpha compositing
    [imgR, imgG, imgB, filled] = fillConvexPolyAlpha(imgR, imgG, imgB, imgW, imgH, ...
        uv(:,1)', uv(:,2)', litRGB255, single(f.alpha));
    if filled
        numFacesDrawn = numFacesDrawn + 1;
    end

    % Crisp architectural edges
    if f.edgeWidth > 0 && ~isempty(f.edgeRGB)
        eCol = single(min(255, max(0, f.edgeRGB .* rgbTint * (ambientGain * 0.90) * 255.0)));
        eAlpha = min(0.95, f.alpha + 0.25);
        nv = size(uv, 1);
        for ei = 1:nv
            ej = mod(ei, nv) + 1;
            [imgR, imgG, imgB] = drawLineAA(imgR, imgG, imgB, imgW, imgH, ...
                uv(ei,1), uv(ei,2), uv(ej,1), uv(ej,2), eCol, f.edgeWidth, eAlpha);
        end
    end
end

%--------------------------------------------------------------------------
% Step 5: Wall Length Dimension Labels & Furniture Labels
%--------------------------------------------------------------------------
numLabelsDrawn = 0;
placedBoxes = zeros(0, 4);

if opts.showLabels && nWallLabels > 0
    wallLabels = wallLabels(1:nWallLabels);
    [~, lenOrd] = sort([wallLabels.len], 'descend');
    for li = 1:numel(lenOrd)
        wl = wallLabels(lenOrd(li));
        uvL = projectPointsSafe(wl.posW, R, t, P, useWorld2Img, poseResult, intrinsics);
        if all(isfinite(uvL)) && uvL(1) > 25 && uvL(1) < imgW - 25 && uvL(2) > 20 && uvL(2) < imgH - 20
            [imgR, imgG, imgB, drew, placedBoxes] = drawLabelBadge(imgR, imgG, imgB, imgW, imgH, ...
                uvL(1), uvL(2), wl.text, [245, 200, 75], placedBoxes, 1);
            if drew
                numLabelsDrawn = numLabelsDrawn + 1;
            end
        end
    end
end

if opts.showFurnitureLabels && nFurnLabels > 0
    for fi = 1:nFurnLabels
        fl = furnLabels(fi);
        uvL = projectPointsSafe(fl.posW, R, t, P, useWorld2Img, poseResult, intrinsics);
        if all(isfinite(uvL)) && uvL(1) > 25 && uvL(1) < imgW - 25 && uvL(2) > 20 && uvL(2) < imgH - 20
            [imgR, imgG, imgB, drew, placedBoxes] = drawLabelBadge(imgR, imgG, imgB, imgW, imgH, ...
                uvL(1), uvL(2), fl.text, [120, 210, 255], placedBoxes, 1);
            if drew
                numLabelsDrawn = numLabelsDrawn + 1;
            end
        end
    end
end

%--------------------------------------------------------------------------
% Step 6: Telemetry HUD & Output Packing
%--------------------------------------------------------------------------
elapsed = toc(tStart);
fpsVal = chooseDisplayFps(opts.fps, elapsed);

if opts.showHUD
    [imgR, imgG, imgB] = drawTelemetryHUD(imgR, imgG, imgB, imgW, imgH, ...
        poseMethod, poseConf, nWalls, nDoors, nWins, nFurn, ...
        lightLabel, meanLum, ambientGain, fpsVal, elapsed, numObscuringWalls, opts.enableTransparency);
end

annotatedFrame = cat(3, ...
    uint8(min(255, max(0, round(imgR)))), ...
    uint8(min(255, max(0, round(imgG)))), ...
    uint8(min(255, max(0, round(imgB)))));

renderStats = struct( ...
    'rendered', true, ...
    'renderTimeSec', elapsed, ...
    'fps', fpsVal, ...
    'numFacesTotal', nFaces, ...
    'numFacesDrawn', numFacesDrawn, ...
    'numObscuringWalls', numObscuringWalls, ...
    'numLabelsDrawn', numLabelsDrawn, ...
    'poseMethod', poseMethod, ...
    'lightingLabel', lightLabel);
end

%==========================================================================
% Helper: Defaults & Struct Extraction
%==========================================================================
function opts = fillDefaultOpts(opts)
defaults = struct( ...
    'enableTransparency', true, ...
    'wallBaseAlpha', 0.86, ...
    'obscuringWallAlpha', 0.50, ...
    'glassAlpha', 0.38, ...
    'furnitureAlpha', 0.88, ...
    'doorAlpha', 0.84, ...
    'showLabels', true, ...
    'showFurnitureLabels', true, ...
    'showHUD', true, ...
    'scaleFactor', 50, ...
    'fps', NaN, ...
    'lightDir', [0.45, 0.55, 0.70]);
fn = fieldnames(defaults);
for i = 1:numel(fn)
    if ~isfield(opts, fn{i}) || isempty(opts.(fn{i}))
        opts.(fn{i}) = defaults.(fn{i});
    end
end
end

function v = getFieldOr(s, fname, defaultVal)
if isstruct(s) && isfield(s, fname) && ~isempty(s.(fname))
    v = s.(fname);
else
    v = defaultVal;
end
end

function s = emptyStats(elapsed)
s = struct('rendered', false, 'renderTimeSec', elapsed, 'fps', 0, ...
    'numFacesTotal', 0, 'numFacesDrawn', 0, 'numObscuringWalls', 0, ...
    'numLabelsDrawn', 0, 'poseMethod', 'none', 'lightingLabel', 'Neutral');
end

function fpsVal = chooseDisplayFps(optFps, elapsed)
if ~isnan(optFps) && isfinite(optFps) && optFps > 0
    fpsVal = optFps;
else
    fpsVal = 1.0 / max(elapsed, 1e-4);
end
end

function K = extractK(intrinsics, imgW, imgH)
if isobject(intrinsics) || isstruct(intrinsics)
    if (isstruct(intrinsics) && isfield(intrinsics, 'K')) || (isobject(intrinsics) && isprop(intrinsics, 'K'))
        K = double(intrinsics.K);
        return;
    elseif (isstruct(intrinsics) && isfield(intrinsics, 'IntrinsicMatrix')) || (isobject(intrinsics) && isprop(intrinsics, 'IntrinsicMatrix'))
        K = double(intrinsics.IntrinsicMatrix)';
        return;
    elseif (isstruct(intrinsics) && isfield(intrinsics, 'FocalLength')) || (isobject(intrinsics) && isprop(intrinsics, 'FocalLength'))
        fl = double(intrinsics.FocalLength);
        if isscalar(fl), fl = [fl, fl]; end
        pp = double(intrinsics.PrincipalPoint);
        sk = 0;
        if (isstruct(intrinsics) && isfield(intrinsics, 'Skew')) || (isobject(intrinsics) && isprop(intrinsics, 'Skew'))
            sk = double(intrinsics.Skew);
        end
        K = [fl(1), sk, pp(1); 0, fl(2), pp(2); 0, 0, 1];
        return;
    end
end
% Fallback pinhole intrinsics
K = [900, 0, imgW / 2; 0, 900, imgH / 2; 0, 0, 1];
end

function [R, t] = extractExtrinsics(poseResult)
if isfield(poseResult, 'camExtrinsics') && ~isempty(poseResult.camExtrinsics)
    ce = poseResult.camExtrinsics;
    if isa(ce, 'rigidtform3d') || (isobject(ce) && isprop(ce, 'R') && isprop(ce, 'Translation'))
        R = double(ce.R);
        t = double(ce.Translation(:)');
        return;
    elseif isstruct(ce) && isfield(ce, 'R')
        R = double(ce.R);
        if isfield(ce, 'Translation')
            t = double(ce.Translation(:)');
        elseif isfield(ce, 't')
            t = double(ce.t(:)');
        else
            t = [0 0 0];
        end
        return;
    end
end
R = double(getFieldOr(poseResult, 'R', eye(3)));
t = double(reshape(getFieldOr(poseResult, 't', [0 0 0]), 1, 3));
end

%==========================================================================
% Helper: Geometry Construction
%==========================================================================
function f = makeFace(vertsW, normalW, baseRGB, alpha, edgeRGB, edgeWidth, cullBackface, depthBias)
nrm = norm(normalW);
if nrm > 1e-9
    normalW = normalW / nrm;
end
f = struct( ...
    'vertsW', vertsW, ...
    'normalW', normalW, ...
    'baseRGB', baseRGB, ...
    'alpha', alpha, ...
    'edgeRGB', edgeRGB, ...
    'edgeWidth', edgeWidth, ...
    'cullBackface', cullBackface, ...
    'depthBias', depthBias);
end

function [boxFaces, count] = buildOrientedBoxFaces(ctr, sizeUV, z0, z1, uVec, vVec, col, alpha, edgeCol, edgeWidth, depthBias)
hu = 0.5 * sizeUV(1);
hv = 0.5 * sizeUV(2);
p1 = ctr - hu * uVec - hv * vVec;
p2 = ctr + hu * uVec - hv * vVec;
p3 = ctr + hu * uVec + hv * vVec;
p4 = ctr - hu * uVec + hv * vVec;

b1 = [p1, z0]; b2 = [p2, z0]; b3 = [p3, z0]; b4 = [p4, z0];
t1 = [p1, z1]; t2 = [p2, z1]; t3 = [p3, z1]; t4 = [p4, z1];
topCol = min(1, col * 1.08);

boxFaces = [ ...
    makeFace([b1; b2; t2; t1], [-vVec, 0], col, alpha, edgeCol, edgeWidth, true, depthBias); ...
    makeFace([b2; b3; t3; t2], [ uVec, 0], col, alpha, edgeCol, edgeWidth, true, depthBias); ...
    makeFace([b3; b4; t4; t3], [ vVec, 0], col, alpha, edgeCol, edgeWidth, true, depthBias); ...
    makeFace([b4; b1; t1; t4], [-uVec, 0], col, alpha, edgeCol, edgeWidth, true, depthBias); ...
    makeFace([t1; t2; t3; t4], [0, 0, 1], topCol, min(1, alpha + 0.05), edgeCol, edgeWidth, true, depthBias - 1e-4) ...
];
count = 5;
end

function pts = wallCorners3D(w)
p1 = double(w.p1(:)');
p2 = double(w.p2(:)');
L = hypot(p2(1) - p1(1), p2(2) - p1(2));
if L < 1e-6
    pts = [p1, 0];
    return;
end
u = (p2 - p1) / L;
n = [-u(2), u(1)];
ht = 0.5 * double(getFieldOr(w, 'thicknessM', 0.005));
h = double(getFieldOr(w, 'heightM', 0.055));
c = [p1 - ht*n; p2 - ht*n; p2 + ht*n; p1 + ht*n];
pts = [c, zeros(4,1); c, repmat(h, 4, 1)];
end

function pts = furnitureFootprintCorners3D(fn)
ctr = double(fn.center(:)');
sz = double(getFieldOr(fn, 'sizeXY', [0.025, 0.018]));
fh = double(getFieldOr(fn, 'heightM', 0.016));
ang = deg2rad(double(getFieldOr(fn, 'angleDeg', 0)));
u = [cos(ang), sin(ang)];
v = [-sin(ang), cos(ang)];
hu = 0.5 * sz(1); hv = 0.5 * sz(2);
c = [ctr - hu*u - hv*v; ctr + hu*u - hv*v; ctr + hu*u + hv*v; ctr - hu*u + hv*v];
pts = [c, zeros(4,1); c, repmat(fh, 4, 1)];
end

function pts = openingCorners3D(op, z0, z1)
ctr = double(op.center(:)');
ww = double(getFieldOr(op, 'widthM', 0.020));
ang = deg2rad(double(getFieldOr(op, 'angleDeg', 0)));
dVec = [cos(ang), sin(ang)];
pA = ctr - 0.5 * ww * dVec;
pB = ctr + 0.5 * ww * dVec;
pts = [pA, z0; pB, z0; pB, z1; pA, z1];
end

%==========================================================================
% Helper: Projection & Near-Plane Clipping
%==========================================================================
function [uB, vB, meanDepth, ok] = projectBoxBounds(ptsW, R, t, P, useWorld2Img, poseResult, intrinsics)
camPts = ptsW * R' + t;
if all(camPts(:,3) <= 0.02)
    uB = [NaN NaN]; vB = [NaN NaN]; meanDepth = inf; ok = false;
    return;
end
valid = camPts(:,3) > 0.02;
ptsV = ptsW(valid, :);
uv = projectPointsSafe(ptsV, R, t, P, useWorld2Img, poseResult, intrinsics);
if isempty(uv) || any(~isfinite(uv(:)))
    uB = [NaN NaN]; vB = [NaN NaN]; meanDepth = inf; ok = false;
    return;
end
uB = [min(uv(:,1)), max(uv(:,1))];
vB = [min(uv(:,2)), max(uv(:,2))];
meanDepth = mean(sqrt(sum(camPts(valid, :).^2, 2)));
ok = true;
end

function uv = projectPointsSafe(ptsW, R, t, P, useWorld2Img, poseResult, intrinsics)
if isempty(ptsW)
    uv = zeros(0, 2);
    return;
end
if useWorld2Img
    camPts = ptsW * R' + t;
    if all(camPts(:,3) > 0.02)
        uv = world2img(ptsW, poseResult.camExtrinsics, intrinsics);
        return;
    end
end
hom = [ptsW, ones(size(ptsW, 1), 1)] * P';
z = hom(:, 3);
uv = nan(size(ptsW, 1), 2);
good = z > 0.015;
uv(good, 1) = hom(good, 1) ./ z(good);
uv(good, 2) = hom(good, 2) ./ z(good);
end

function [uv, ok] = projectPolygonNearClip(vertsW, R, t, K, useWorld2Img, poseResult, intrinsics)
zNear = 0.02;
camPts = vertsW * R' + t;
inFront = camPts(:, 3) >= zNear;
if ~any(inFront)
    uv = zeros(0, 2);
    ok = false;
    return;
end
if all(inFront)
    if useWorld2Img
        uv = world2img(vertsW, poseResult.camExtrinsics, intrinsics);
    else
        proj = camPts * K';
        uv = [proj(:,1) ./ proj(:,3), proj(:,2) ./ proj(:,3)];
    end
    ok = true;
    return;
end

% Sutherland-Hodgman clip against Z_cam >= zNear
n = size(camPts, 1);
clipped = zeros(2 * n, 3);
nc = 0;
for i = 1:n
    j = mod(i, n) + 1;
    pA = camPts(i, :);
    pB = camPts(j, :);
    inA = pA(3) >= zNear;
    inB = pB(3) >= zNear;
    if inA && inB
        nc = nc + 1; clipped(nc, :) = pB;
    elseif inA && ~inB
        alpha = (zNear - pA(3)) / (pB(3) - pA(3));
        nc = nc + 1; clipped(nc, :) = pA + alpha * (pB - pA);
    elseif ~inA && inB
        alpha = (zNear - pA(3)) / (pB(3) - pA(3));
        nc = nc + 1; clipped(nc, :) = pA + alpha * (pB - pA);
        nc = nc + 1; clipped(nc, :) = pB;
    end
end
if nc < 3
    uv = zeros(0, 2);
    ok = false;
    return;
end
clipped = clipped(1:nc, :);
proj = clipped * K';
uv = [proj(:,1) ./ proj(:,3), proj(:,2) ./ proj(:,3)];
ok = true;
end

%==========================================================================
% Helper: Pure-MATLAB Vectorized Rasterization & Line Drawing
%==========================================================================
function [imgR, imgG, imgB, filled] = fillConvexPolyAlpha(imgR, imgG, imgB, imgW, imgH, vx, vy, col255, alpha)
filled = false;
x0 = max(1, floor(min(vx)));
x1 = min(imgW, ceil(max(vx)));
y0 = max(1, floor(min(vy)));
y1 = min(imgH, ceil(max(vy)));
if x1 < x0 || y1 < y0
    return;
end

% Winding sign (signed 2x area)
vx2 = [vx(2:end), vx(1)];
vy2 = [vy(2:end), vy(1)];
area2 = sum(vx .* vy2 - vx2 .* vy);
if abs(area2) < 0.25
    return;
end
s = single(sign(area2));

gx = single(x0:x1);
gy = single((y0:y1)');
dx = single(vx2 - vx);
dy = single(vy2 - vy);

mask = true(numel(gy), numel(gx));
for e = 1:numel(vx)
    mask = mask & (s * (dx(e) * (gy - single(vy(e))) - dy(e) * (gx - single(vx(e)))) >= -1e-3);
end
if ~any(mask(:))
    return;
end

pR = imgR(y0:y1, x0:x1);
pG = imgG(y0:y1, x0:x1);
pB = imgB(y0:y1, x0:x1);

oneMinusA = single(1.0) - alpha;
pR(mask) = pR(mask) * oneMinusA + col255(1) * alpha;
pG(mask) = pG(mask) * oneMinusA + col255(2) * alpha;
pB(mask) = pB(mask) * oneMinusA + col255(3) * alpha;

imgR(y0:y1, x0:x1) = pR;
imgG(y0:y1, x0:x1) = pG;
imgB(y0:y1, x0:x1) = pB;
filled = true;
end

function [imgR, imgG, imgB] = drawLineAA(imgR, imgG, imgB, imgW, imgH, x1, y1, x2, y2, col255, widthPx, alpha)
if ~isfinite(x1) || ~isfinite(y1) || ~isfinite(x2) || ~isfinite(y2)
    return;
end
% Quick bbox reject
if max(x1, x2) < 1 || min(x1, x2) > imgW || max(y1, y2) < 1 || min(y1, y2) > imgH
    return;
end
% Clip excessively far coordinates to avoid huge linspace allocation
dx = x2 - x1;
dy = y2 - y1;
len = max(abs(dx), abs(dy));
if len > 4 * max(imgW, imgH)
    [x1, y1, x2, y2, vis] = clipLineRect(x1, y1, x2, y2, 1, imgW, 1, imgH);
    if ~vis
        return;
    end
    dx = x2 - x1;
    dy = y2 - y1;
    len = max(abs(dx), abs(dy));
end

nSteps = max(2, ceil(len) + 1);
t = linspace(0, 1, nSteps);
px = round(x1 + t * dx);
py = round(y1 + t * dy);

if widthPx >= 2
    px = [px, px + 1, px];
    py = [py, py, py + 1];
end

valid = px >= 1 & px <= imgW & py >= 1 & py <= imgH;
if ~any(valid)
    return;
end
px = px(valid);
py = py(valid);
idx = unique(py + (px - 1) * imgH);

a = single(alpha);
oneMinusA = single(1.0) - a;
imgR(idx) = imgR(idx) * oneMinusA + col255(1) * a;
imgG(idx) = imgG(idx) * oneMinusA + col255(2) * a;
imgB(idx) = imgB(idx) * oneMinusA + col255(3) * a;
end

function [x1, y1, x2, y2, vis] = clipLineRect(x1, y1, x2, y2, xmin, xmax, ymin, ymax)
% Liang-Barsky clipping
dx = x2 - x1;
dy = y2 - y1;
p = [-dx, dx, -dy, dy];
q = [x1 - xmin, xmax - x1, y1 - ymin, ymax - y1];
u1 = 0; u2 = 1;
for i = 1:4
    if p(i) == 0
        if q(i) < 0
            vis = false; return;
        end
    else
        r = q(i) / p(i);
        if p(i) < 0
            if r > u2, vis = false; return; end
            if r > u1, u1 = r; end
        else
            if r < u1, vis = false; return; end
            if r < u2, u2 = r; end
        end
    end
end
nx1 = x1 + u1 * dx; ny1 = y1 + u1 * dy;
nx2 = x1 + u2 * dx; ny2 = y1 + u2 * dy;
x1 = nx1; y1 = ny1; x2 = nx2; y2 = ny2;
vis = true;
end

function [imgR, imgG, imgB] = drawFilledRectAlpha(imgR, imgG, imgB, imgW, imgH, x0, y0, x1, y1, col255, alpha)
x0 = max(1, round(x0)); x1 = min(imgW, round(x1));
y0 = max(1, round(y0)); y1 = min(imgH, round(y1));
if x1 < x0 || y1 < y0
    return;
end
a = single(alpha);
oneMinusA = single(1.0) - a;
imgR(y0:y1, x0:x1) = imgR(y0:y1, x0:x1) * oneMinusA + col255(1) * a;
imgG(y0:y1, x0:x1) = imgG(y0:y1, x0:x1) * oneMinusA + col255(2) * a;
imgB(y0:y1, x0:x1) = imgB(y0:y1, x0:x1) * oneMinusA + col255(3) * a;
end

%==========================================================================
% Helper: Pure-MATLAB 5x7 Bitmap Text, Label Badges & HUD
%==========================================================================
function [imgR, imgG, imgB, drew, placedBoxes] = drawLabelBadge(imgR, imgG, imgB, imgW, imgH, cx, cy, txt, accent255, placedBoxes, scale)
drew = false;
txt = upper(char(txt));
if isempty(txt), return; end

charW = 6 * scale;
charH = 7 * scale;
padX = 4 * scale;
padY = 3 * scale;
boxW = numel(txt) * charW - scale + 2 * padX;
boxH = charH + 2 * padY;

x0 = round(cx - 0.5 * boxW);
y0 = round(cy - 0.5 * boxH);
x1 = x0 + boxW - 1;
y1 = y0 + boxH - 1;

if x0 < 4 || x1 > imgW - 4 || y0 < 4 || y1 > imgH - 4
    return;
end

% Avoid overlapping an existing label badge
for bi = 1:size(placedBoxes, 1)
    pb = placedBoxes(bi, :);
    if min(x1, pb(3)) > max(x0, pb(1)) - 4 && min(y1, pb(4)) > max(y0, pb(2)) - 4
        return;
    end
end

[imgR, imgG, imgB] = drawFilledRectAlpha(imgR, imgG, imgB, imgW, imgH, x0, y0, x1, y1, single([18 22 30]), 0.80);
% Thin accent bar on left edge + subtle top border
[imgR, imgG, imgB] = drawFilledRectAlpha(imgR, imgG, imgB, imgW, imgH, x0, y0, x0 + 1, y1, single(accent255), 0.95);
[imgR, imgG, imgB] = drawLineAA(imgR, imgG, imgB, imgW, imgH, x0, y0, x1, y0, single(accent255), 1, 0.70);
[imgR, imgG, imgB] = drawTextBitmap(imgR, imgG, imgB, imgW, imgH, x0 + padX, y0 + padY, txt, single([248 250 252]), scale);

placedBoxes = [placedBoxes; x0, y0, x1, y1];
drew = true;
end

function [imgR, imgG, imgB] = drawTelemetryHUD(imgR, imgG, imgB, imgW, imgH, poseMethod, poseConf, nW, nD, nWin, nF, lightLabel, meanLum, ambGain, fpsVal, elapsed, nObsc, transpOn)
scale = 1;
if imgW >= 1600
    scale = 2;
end
confPct = min(100, max(0, round(poseConf * 100)));
transpStr = 'OFF';
if transpOn, transpStr = sprintf('ON (%d WALLS)', nObsc); end

lines = { ...
    sprintf('POSE: %s  CONF: %d%%', upper(poseMethod), confPct), ...
    sprintf('WALLS:%d  DOORS:%d  WIN:%d  FURN:%d', nW, nD, nWin, nF), ...
    sprintf('LIGHT: %s  LUM:%.2f  GAIN:%.2f', upper(lightLabel), meanLum, ambGain), ...
    sprintf('FPS: %.1f (%.1f MS)  OCCL:%s', fpsVal, elapsed * 1000, transpStr) ...
};

maxChars = max(cellfun(@numel, lines));
padX = 10 * scale;
padY = 8 * scale;
lineStep = 11 * scale;
panelW = maxChars * 6 * scale + 2 * padX;
panelH = numel(lines) * lineStep + 2 * padY - 3 * scale;

x0 = 12; y0 = 12;
x1 = min(imgW - 4, x0 + panelW);
y1 = min(imgH - 4, y0 + panelH);
if x1 <= x0 + 20 || y1 <= y0 + 20
    return;
end

[imgR, imgG, imgB] = drawFilledRectAlpha(imgR, imgG, imgB, imgW, imgH, x0, y0, x1, y1, single([14 19 28]), 0.78);
[imgR, imgG, imgB] = drawFilledRectAlpha(imgR, imgG, imgB, imgW, imgH, x0, y0, x0 + 3 * scale, y1, single([56 189 248]), 0.95);
[imgR, imgG, imgB] = drawLineAA(imgR, imgG, imgB, imgW, imgH, x0, y0, x1, y0, single([70 130 180]), 1, 0.85);
[imgR, imgG, imgB] = drawLineAA(imgR, imgG, imgB, imgW, imgH, x0, y1, x1, y1, single([70 130 180]), 1, 0.85);

lineColors = {[110 231 183], [226 232 240], [253 224 110], [147 197 253]};
for li = 1:numel(lines)
    ly = y0 + padY + (li - 1) * lineStep;
    [imgR, imgG, imgB] = drawTextBitmap(imgR, imgG, imgB, imgW, imgH, x0 + padX, ly, lines{li}, single(lineColors{li}), scale);
end
end

function [imgR, imgG, imgB] = drawTextBitmap(imgR, imgG, imgB, imgW, imgH, xStart, yStart, txt, col255, scale)
persistent glyphMap
if isempty(glyphMap)
    glyphMap = buildBitmapFont();
end

txt = upper(char(txt));
curX = round(xStart);
y0 = round(yStart);
stepX = 6 * scale;

for ci = 1:numel(txt)
    ch = txt(ci);
    if isKey(glyphMap, ch)
        g = glyphMap(ch);
    else
        g = glyphMap(' ');
    end
    if scale > 1
        g = repelem(g, scale, scale);
    end
    [gh, gw] = size(g);
    if curX >= 1 && curX + gw - 1 <= imgW && y0 >= 1 && y0 + gh - 1 <= imgH
        [rr, cc] = find(g);
        if ~isempty(rr)
            idx = (y0 + rr - 1) + (curX + cc - 2) * imgH;
            imgR(idx) = col255(1);
            imgG(idx) = col255(2);
            imgB(idx) = col255(3);
        end
    end
    curX = curX + stepX;
end
end

function m = buildBitmapFont()
% 5x7 uppercase + numeric + punctuation bitmap glyphs (each row 5 bits)
raw = { ...
    ' ', [0 0 0 0 0 0 0]; ...
    '0', [14 17 19 21 25 17 14]; ...
    '1', [4 12 4 4 4 4 14]; ...
    '2', [14 17 1 2 4 8 31]; ...
    '3', [30 1 1 14 1 1 30]; ...
    '4', [2 6 10 18 31 2 2]; ...
    '5', [31 16 30 1 1 17 14]; ...
    '6', [6 8 16 30 17 17 14]; ...
    '7', [31 1 2 4 8 8 8]; ...
    '8', [14 17 17 14 17 17 14]; ...
    '9', [14 17 17 15 1 2 12]; ...
    'A', [14 17 17 31 17 17 17]; ...
    'B', [30 17 17 30 17 17 30]; ...
    'C', [14 17 16 16 16 17 14]; ...
    'D', [28 18 17 17 17 18 28]; ...
    'E', [31 16 16 30 16 16 31]; ...
    'F', [31 16 16 30 16 16 16]; ...
    'G', [14 17 16 23 17 17 15]; ...
    'H', [17 17 17 31 17 17 17]; ...
    'I', [14 4 4 4 4 4 14]; ...
    'J', [7 2 2 2 2 18 12]; ...
    'K', [17 18 20 24 20 18 17]; ...
    'L', [16 16 16 16 16 16 31]; ...
    'M', [17 27 21 21 17 17 17]; ...
    'N', [17 25 21 19 17 17 17]; ...
    'O', [14 17 17 17 17 17 14]; ...
    'P', [30 17 17 30 16 16 16]; ...
    'Q', [14 17 17 17 21 18 13]; ...
    'R', [30 17 17 30 20 18 17]; ...
    'S', [15 16 16 14 1 1 30]; ...
    'T', [31 4 4 4 4 4 4]; ...
    'U', [17 17 17 17 17 17 14]; ...
    'V', [17 17 17 17 17 10 4]; ...
    'W', [17 17 17 21 21 27 17]; ...
    'X', [17 17 10 4 10 17 17]; ...
    'Y', [17 17 10 4 4 4 4]; ...
    'Z', [31 1 2 4 8 16 31]; ...
    '.', [0 0 0 0 0 12 12]; ...
    ',', [0 0 0 0 0 4 8]; ...
    ':', [0 12 12 0 12 12 0]; ...
    '-', [0 0 0 14 0 0 0]; ...
    '+', [0 4 4 31 4 4 0]; ...
    '/', [1 1 2 4 8 16 16]; ...
    '(', [2 4 8 8 8 4 2]; ...
    ')', [8 4 2 2 2 4 8]; ...
    '%', [25 25 2 4 8 19 19]; ...
    '|', [4 4 4 4 4 4 4]; ...
    '_', [0 0 0 0 0 0 31] ...
};

m = containers.Map('KeyType', 'char', 'ValueType', 'any');
bits = [16 8 4 2 1];
for i = 1:size(raw, 1)
    rows = raw{i, 2};
    mat = false(7, 5);
    for r = 1:7
        mat(r, :) = bitand(rows(r), bits) > 0;
    end
    m(raw{i, 1}) = mat;
end
end
