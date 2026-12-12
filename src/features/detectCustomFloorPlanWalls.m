function features = detectCustomFloorPlanWalls(imgOrSheetRGB, customSpec, opts)
%DETECTCUSTOMFLOORPLANWALLS Detect structural walls on arbitrary 2D floor plans.
%   features = detectCustomFloorPlanWalls(imgOrSheetRGB, customSpec, opts)
%
%   Works on both raw custom floor-plan images (minimalist B&W CAD, detailed
%   textured CAD with drop shadows/furniture/trees, and hand-sketched plans
%   with double-line walls and text labels) and prepared A4 sheets produced by
%   prepareCustomFloorPlanSheet (respecting customSpec.floorPlanBoundsM and
%   excluding AprilTag/title-block regions).
%
%   Inputs:
%     imgOrSheetRGB - HxWx3 RGB or HxW grayscale image (uint8 or double)
%     customSpec    - Optional spec struct (.paperWidthM, .paperHeightM,
%                     .imageSize, .scaleFactor, .floorPlanBoundsM, .aprilTag)
%     opts          - Optional options struct:
%                     .scaleFactor       (default from customSpec or 50)
%                     .wallHeightM       (default 0.055)
%                     .wallThicknessM    (default 0.005)
%                     .snapAngleTolDeg   (default 5.0)
%                     .mergeAngleTolDeg  (default 5.0)
%                     .mergePerpTolM     (default 0.004)
%                     .doubleWallMaxSepM (default 0.009)
%                     .mergeGapM         (default 0.005)
%                     .minWallLengthM    (default 0.015)
%
%   Output:
%     features - Standard struct (.walls, .doors, .windows, .furniture, .metrics)
%                directly compatible with renderAROverlay.

tStart = tic;

if nargin < 2 || isempty(customSpec)
    customSpec = struct();
end
if nargin < 3 || isempty(opts)
    opts = struct();
end

imgD = normalizeImageRGB(imgOrSheetRGB);
[H, W, ~] = size(imgD);
specLocal = buildLocalSpec(customSpec, H, W);
opts = applyDefaultCustomOpts(opts, specLocal);

% Build ROI mask (covers floorPlanBoundsM if present, else full image, minus AprilTag)
[roiMask, roiBoxPx] = buildCustomRoiMask(H, W, specLocal);

% Crop to ROI bounding box for resolution-independent processing
r1 = roiBoxPx(1); r2 = roiBoxPx(2);
c1 = roiBoxPx(3); c2 = roiBoxPx(4);
roiImg = imgD(r1:r2, c1:c2, :);
roiSubMask = roiMask(r1:r2, c1:c2);
[roiH, roiW, ~] = size(roiImg);

% Normalize local illumination/background (rejects concrete texture & soft shadows)
roiNorm = normalizeLocalPaper(roiImg);
lum = 0.2989 * roiNorm(:, :, 1) + 0.5870 * roiNorm(:, :, 2) + 0.1140 * roiNorm(:, :, 3);
chroma = max(roiNorm, [], 3) - min(roiNorm, [], 3);

% Work at normalized scale (~850 px max dimension on ROI) for consistent morphology
workScale = min(1.0, 850.0 / max(roiH, roiW));
workH = max(32, round(roiH * workScale));
workW = max(32, round(roiW * workScale));
if workScale < 0.99
    lumWork = imresize(lum, [workH, workW], 'bilinear');
    chromaWork = imresize(chroma, [workH, workW], 'bilinear');
    maskWork = imresize(roiSubMask, [workH, workW], 'nearest');
else
    workScale = 1.0;
    lumWork = lum;
    chromaWork = chroma;
    maskWork = roiSubMask;
end

% Adaptive dark-ink threshold (separates dark structural ink from gray shadows/furniture)
inkThresh = estimateDarkInkThreshold(lumWork(maskWork));
inkMask = maskWork & (lumWork < inkThresh) & (chromaWork < 0.30);

% Measure stroke-width survival under radius-2 morphological opening:
% Solid thick walls (CAD) have solidRatio >> 0.40; double-line sketches have < 0.40.
opened2 = morphCleanMask(inkMask, 'open', 2, 0);
solidRatio = nnz(opened2) / max(1, nnz(inkMask));
isSolidWalls = solidRatio >= 0.40;

% Scale geometric tolerances relative to actual floor-plan ROI span so raw
% images and A4-placed sheets (where floorplan is ~0.16 m wide) behave identically
roiWidthM  = (c2 - c1 + 1) * (specLocal.paperWidthM / W);
roiHeightM = (r2 - r1 + 1) * (specLocal.paperHeightM / H);
roiSpanM   = max(0.05, min(roiWidthM, roiHeightM));
optsEff = scaleOptsToRoi(opts, roiSpanM);

if isSolidWalls
    segsPaper = extractSolidWallSegments(opened2, specLocal, r1, c1, workScale, optsEff);
else
    % Re-extract sketch ink directly at ~600 px with relaxed threshold to
    % preserve thin anti-aliased strokes after sheet resampling (no shadows)
    sketchScale = min(1.0, 600.0 / max(roiH, roiW));
    sH = max(32, round(roiH * sketchScale));
    sW = max(32, round(roiW * sketchScale));
    if sketchScale < 0.99
        lumSketch = imresize(lum, [sH, sW], 'bilinear');
        chromaSketch = imresize(chroma, [sH, sW], 'bilinear');
        maskSketch = imresize(roiSubMask, [sH, sW], 'nearest');
    else
        sketchScale = 1.0;
        lumSketch = lum;
        chromaSketch = chroma;
        maskSketch = roiSubMask;
    end
    sketchThresh = min(0.62, max(0.48, estimateOtsuRaw(lumSketch(maskSketch)) * 0.95));
    inkSketch = maskSketch & (lumSketch < sketchThresh) & (chromaSketch < 0.35);
    segsPaper = extractSketchWallSegments(inkSketch, specLocal, r1, c1, sketchScale, optsEff);
end

% Build canonical walls struct array
walls = buildWallsStruct(segsPaper, opts.wallHeightM, opts.wallThicknessM, opts.scaleFactor, optsEff.minWallLengthM);

emptyDoors = struct('center', {}, 'widthM', {}, 'angleDeg', {}, 'heightM', {});
emptyWin   = struct('center', {}, 'widthM', {}, 'sillHeightM', {}, 'headHeightM', {}, 'angleDeg', {});
emptyFurn  = struct('bbox', {}, 'center', {}, 'sizeXY', {}, 'heightM', {}, 'angleDeg', {}, 'label', {}, 'colorRGB', {});

if isempty(walls)
    totalRealLen = 0;
else
    totalRealLen = sum([walls.realLengthM]);
end

metrics = struct( ...
    'numWalls', numel(walls), ...
    'numDoors', 0, ...
    'numWindows', 0, ...
    'numFurniture', 0, ...
    'totalWallLengthRealM', totalRealLen, ...
    'detectionTimeSec', toc(tStart));

features = struct( ...
    'walls', walls, ...
    'doors', emptyDoors, ...
    'windows', emptyWin, ...
    'furniture', emptyFurn, ...
    'metrics', metrics);
end

% =========================================================================
% Solid-Wall Path (Minimalist & Detailed Textured CAD)
% =========================================================================

function segsPaper = extractSolidWallSegments(openedMask, spec, rOff, cOff, workScale, opts)
[wH, wW] = size(openedMask);
minAreaPx = max(20, round(0.00012 * wH * wW));
cleanMask = morphCleanMask(openedMask, 'none', 0, minAreaPx);

if ~any(cleanMask(:))
    segsPaper = zeros(0, 4);
    return;
end

centerline = thinBinaryMask(cleanMask);

maxDim = max(wH, wW);
fillGapPx = max(2, round(0.007 * maxDim));
minLenPx  = max(7, round(0.028 * maxDim));

rawLines = detectLinesCV(centerline, ...
    'Theta', -90:0.5:89.5, ...
    'NumPeaks', 120, ...
    'ThresholdRatio', 0.05, ...
    'FillGap', fillGapPx, ...
    'MinLength', minLenPx, ...
    'NHoodSize', [15, 7]);

if isempty(rawLines)
    segsPaper = zeros(0, 4);
    return;
end

% Filter out hallucinated lines that cross empty gaps without ink support
rawLines = filterSupportedLines(rawLines, cleanMask, 0.70, 2);
if isempty(rawLines)
    segsPaper = zeros(0, 4);
    return;
end

segs = linesToPaperSegments(rawLines, spec, rOff, cOff, workScale);
segs = snapOrthogonalSegments(segs, opts.snapAngleTolDeg);
segsPaper = mergeCollinearSegments(segs, opts.mergeAngleTolDeg, opts.mergePerpTolM, min(opts.mergeGapM, 0.0025));
end

% =========================================================================
% Double-Stroke / Sketch Path (Hand-Sketched Plans with Text & Furniture)
% =========================================================================

function segsPaper = extractSketchWallSegments(inkMask, spec, rOff, cOff, workScale, opts)
[wH, wW] = size(inkMask);
maxDim = max(wH, wW);

% Keep only the connected structural wall graph(s); removes text, title
% underline, small plants, and isolated furniture inside rooms.
stats = extractRegionsCV(inkMask, 25);
if isempty(stats)
    segsPaper = zeros(0, 4);
    return;
end

areas = [stats.Area];
maxArea = max(areas);
minDiagPx = max(24, 0.10 * maxDim);
minCompArea = max(80, 0.12 * maxArea);

structMask = false(wH, wW);
for k = 1:numel(stats)
    bb = stats(k).BoundingBox; % [x y w h]
    diagLen = hypot(bb(3), bb(4));
    % Structural wall networks span 2D space in both X and Y; rejects 1D text underlines
    if diagLen >= minDiagPx && min(bb(3), bb(4)) >= 0.04 * maxDim && stats(k).Area >= minCompArea
        structMask(stats(k).PixelIdxList) = true;
    end
end

if ~any(structMask(:))
    structMask = inkMask;
end

centerline = thinBinaryMask(structMask);

fillGapPx = max(2, round(0.008 * maxDim));
minLenPx  = max(14, round(0.042 * maxDim));

rawLines = detectLinesCV(centerline, ...
    'Theta', -90:0.5:89.5, ...
    'NumPeaks', 160, ...
    'ThresholdRatio', 0.06, ...
    'FillGap', fillGapPx, ...
    'MinLength', minLenPx, ...
    'NHoodSize', [5, 7]);

if isempty(rawLines)
    segsPaper = zeros(0, 4);
    return;
end

% Reject lines crossing empty white space (kills diagonal false positives)
rawLines = filterSupportedLines(rawLines, structMask, 0.65, 2);
if isempty(rawLines)
    segsPaper = zeros(0, 4);
    return;
end

segs = linesToPaperSegments(rawLines, spec, rOff, cOff, workScale);
segs = snapOrthogonalSegments(segs, opts.snapAngleTolDeg);

% Keep primarily orthogonal architectural walls (+-6 deg)
isOrtho = isNearOrthogonal(segs, 6.0);
segs = segs(isOrtho, :);
if isempty(segs)
    segsPaper = zeros(0, 4);
    return;
end

% Merge strictly collinear pieces of the same stroke first
segsCol = mergeCollinearSegments(segs, opts.mergeAngleTolDeg, opts.sketchColTolM, opts.sketchGapM);

% Merge parallel double-line wall strokes into their centerlines
[segsMerged, pairCounts] = mergeDoubleStrokeWalls(segsCol, opts.mergeAngleTolDeg, ...
    opts.doubleWallMaxSepM, opts.sketchGapM);

% Keep paired double-line walls (pairCount >= 2) plus long structural exterior segments
keep = false(size(segsMerged, 1), 1);
for k = 1:size(segsMerged, 1)
    len = hypot(segsMerged(k, 3) - segsMerged(k, 1), segsMerged(k, 4) - segsMerged(k, 2));
    if pairCounts(k) >= 2 && len >= opts.minWallLengthM
        keep(k) = true;
    elseif len >= opts.singleKeepLenM
        keep(k) = true;
    end
end
segsPaper = segsMerged(keep, :);
end

function supported = filterSupportedLines(rawLines, mask, minRatio, tolPx)
% Verify that at least minRatio of samples along each segment lie on/near mask
[H, W] = size(mask);
[gx, gy] = meshgrid(-tolPx:tolPx, -tolPx:tolPx);
kern = double((gx.^2 + gy.^2) <= (tolPx + 0.25)^2);
dilMask = conv2(double(mask), kern, 'same') > 0.5;

keep = false(numel(rawLines), 1);
for k = 1:numel(rawLines)
    p1 = double(rawLines(k).point1);
    p2 = double(rawLines(k).point2);
    lenPx = hypot(p2(1) - p1(1), p2(2) - p1(2));
    nS = max(8, ceil(lenPx));
    ts = linspace(0, 1, nS);
    xs = min(W, max(1, round(p1(1) + ts * (p2(1) - p1(1)))));
    ys = min(H, max(1, round(p1(2) + ts * (p2(2) - p1(2)))));
    idx = ys + (xs - 1) * H;
    if mean(dilMask(idx)) >= minRatio
        keep(k) = true;
    end
end
supported = rawLines(keep);
end

function maskOrtho = isNearOrthogonal(segs, tolDeg)
n = size(segs, 1);
maskOrtho = false(n, 1);
for k = 1:n
    ang = mod(atan2d(segs(k, 4) - segs(k, 2), segs(k, 3) - segs(k, 1)), 180);
    if ang <= tolDeg || ang >= (180 - tolDeg) || abs(ang - 90) <= tolDeg
        maskOrtho(k) = true;
    end
end
end

function [merged, pairCounts] = mergeDoubleStrokeWalls(segs, angleTolDeg, maxSepM, maxGapM)
n = size(segs, 1);
if n == 0
    merged = zeros(0, 4);
    pairCounts = zeros(0, 1);
    return;
end

angs = zeros(n, 1);
lens = zeros(n, 1);
for k = 1:n
    dx = segs(k, 3) - segs(k, 1);
    dy = segs(k, 4) - segs(k, 2);
    lens(k) = hypot(dx, dy);
    angs(k) = mod(atan2d(dy, dx), 180);
    if angs(k) >= 180 - 1e-6
        angs(k) = 0;
    end
end

[~, order] = sort(lens, 'descend');
used = false(n, 1);
mergedList = zeros(n, 4);
pairList = zeros(n, 1);
mCount = 0;

for idx = 1:n
    seed = order(idx);
    if used(seed)
        continue;
    end

    ang0 = angs(seed);
    u0 = [cosd(ang0), sind(ang0)];
    n0 = [-u0(2), u0(1)];
    p1s = segs(seed, 1:2);
    p2s = segs(seed, 3:4);
    tSeedMin = min(dot(p1s, u0), dot(p2s, u0));
    tSeedMax = max(dot(p1s, u0), dot(p2s, u0));
    rhoSeed = dot(0.5 * (p1s + p2s), n0);

    members = seed;
    for j = 1:n
        if used(j) || j == seed
            continue;
        end
        dAng = abs(angs(j) - ang0);
        dAng = min(dAng, 180 - dAng);
        if dAng > angleTolDeg
            continue;
        end
        p1 = segs(j, 1:2);
        p2 = segs(j, 3:4);
        rhoJ = dot(0.5 * (p1 + p2), n0);
        dPerp = abs(rhoJ - rhoSeed);
        if dPerp > maxSepM
            continue;
        end
        tjMin = min(dot(p1, u0), dot(p2, u0));
        tjMax = max(dot(p1, u0), dot(p2, u0));
        overlap = min(tSeedMax, tjMax) - max(tSeedMin, tjMin);
        minLen = min(tSeedMax - tSeedMin, tjMax - tjMin);
        % Either substantial parallel overlap (double-line wall) or collinear continuation
        if overlap >= 0.25 * minLen || (dPerp <= 0.0025 && overlap >= -maxGapM)
            members(end + 1) = j; %#ok<AGROW>
        end
    end

    % Compute centerline across unique stroke sides
    rhos = zeros(numel(members), 1);
    tIntervals = zeros(numel(members), 2);
    for m = 1:numel(members)
        k = members(m);
        p1 = segs(k, 1:2);
        p2 = segs(k, 3:4);
        rhos(m) = dot(0.5 * (p1 + p2), n0);
        t1 = dot(p1, u0); t2 = dot(p2, u0);
        tIntervals(m, :) = [min(t1, t2), max(t1, t2)];
    end

    % Average between min and max perpendicular stroke offsets to land on wall centerline
    rhoCenter = 0.5 * (min(rhos) + max(rhos));
    hasParallelTwin = (max(rhos) - min(rhos)) >= 0.0012;

    [~, tOrd] = sort(tIntervals(:, 1));
    tIntervals = tIntervals(tOrd, :);
    curStart = tIntervals(1, 1);
    curEnd = tIntervals(1, 2);

    for m = 2:size(tIntervals, 1)
        if tIntervals(m, 1) - curEnd <= maxGapM * 1.5
            curEnd = max(curEnd, tIntervals(m, 2));
        else
            mCount = mCount + 1;
            mergedList(mCount, :) = [curStart * u0 + rhoCenter * n0, curEnd * u0 + rhoCenter * n0];
            pairList(mCount) = 1 + double(hasParallelTwin);
            curStart = tIntervals(m, 1);
            curEnd = tIntervals(m, 2);
        end
    end
    mCount = mCount + 1;
    mergedList(mCount, :) = [curStart * u0 + rhoCenter * n0, curEnd * u0 + rhoCenter * n0];
    pairList(mCount) = 1 + double(hasParallelTwin);
    used(members) = true;
end

merged = mergedList(1:mCount, :);
pairCounts = pairList(1:mCount);
end

% =========================================================================
% Geometry, Preprocessing & Spec Helpers
% =========================================================================

function segs = linesToPaperSegments(rawLines, spec, rOff, cOff, workScale)
n = numel(rawLines);
segs = zeros(n, 4);
for k = 1:n
    p1roi = (double(rawLines(k).point1) - 0.5) / workScale + 0.5;
    p2roi = (double(rawLines(k).point2) - 0.5) / workScale + 0.5;
    p1Full = [p1roi(1) + cOff - 1, p1roi(2) + rOff - 1];
    p2Full = [p2roi(1) + cOff - 1, p2roi(2) + rOff - 1];
    [~, ~, ptsPaper] = paperPxTransform([p1Full; p2Full], 'px2paper', spec);
    segs(k, :) = [ptsPaper(1, :), ptsPaper(2, :)];
end
end

function segs = snapOrthogonalSegments(segs, tolDeg)
for k = 1:size(segs, 1)
    p1 = segs(k, 1:2);
    p2 = segs(k, 3:4);
    dx = p2(1) - p1(1);
    dy = p2(2) - p1(2);
    len = hypot(dx, dy);
    if len < 1e-9
        continue;
    end
    ang = mod(atan2d(dy, dx), 180);
    mid = 0.5 * (p1 + p2);
    if ang <= tolDeg || ang >= (180 - tolDeg)
        segs(k, :) = [mid(1) - 0.5*len, mid(2), mid(1) + 0.5*len, mid(2)];
    elseif abs(ang - 90) <= tolDeg
        segs(k, :) = [mid(1), mid(2) - 0.5*len, mid(1), mid(2) + 0.5*len];
    end
end
end

function merged = mergeCollinearSegments(segs, angleTolDeg, perpTolM, maxGapM)
n = size(segs, 1);
if n <= 1
    merged = segs;
    return;
end

angs = zeros(n, 1);
lens = zeros(n, 1);
for k = 1:n
    dx = segs(k, 3) - segs(k, 1);
    dy = segs(k, 4) - segs(k, 2);
    lens(k) = hypot(dx, dy);
    angs(k) = mod(atan2d(dy, dx), 180);
    if angs(k) >= 180 - 1e-6
        angs(k) = 0;
    end
end

[~, order] = sort(lens, 'descend');
used = false(n, 1);
mergedList = zeros(n, 4);
mCount = 0;

for idx = 1:n
    seed = order(idx);
    if used(seed)
        continue;
    end
    ang0 = angs(seed);
    u0 = [cosd(ang0), sind(ang0)];
    n0 = [-u0(2), u0(1)];
    rho0 = dot(0.5 * (segs(seed, 1:2) + segs(seed, 3:4)), n0);

    members = [];
    for j = 1:n
        if used(j)
            continue;
        end
        dAng = abs(angs(j) - ang0);
        dAng = min(dAng, 180 - dAng);
        if dAng > angleTolDeg
            continue;
        end
        p1 = segs(j, 1:2);
        p2 = segs(j, 3:4);
        if max(abs(dot(p1, n0) - rho0), abs(dot(p2, n0) - rho0)) <= perpTolM
            members(end + 1) = j; %#ok<AGROW>
        end
    end

    wSum = sum(lens(members));
    rhoMean = 0;
    tIntervals = zeros(numel(members), 2);
    for m = 1:numel(members)
        k = members(m);
        p1 = segs(k, 1:2);
        p2 = segs(k, 3:4);
        rhoMean = rhoMean + (lens(k) / wSum) * dot(0.5 * (p1 + p2), n0);
        t1 = dot(p1, u0); t2 = dot(p2, u0);
        tIntervals(m, :) = [min(t1, t2), max(t1, t2)];
    end

    [~, tOrd] = sort(tIntervals(:, 1));
    tIntervals = tIntervals(tOrd, :);
    curStart = tIntervals(1, 1);
    curEnd = tIntervals(1, 2);
    for m = 2:size(tIntervals, 1)
        if tIntervals(m, 1) - curEnd <= maxGapM
            curEnd = max(curEnd, tIntervals(m, 2));
        else
            mCount = mCount + 1;
            mergedList(mCount, :) = [curStart * u0 + rhoMean * n0, curEnd * u0 + rhoMean * n0];
            curStart = tIntervals(m, 1);
            curEnd = tIntervals(m, 2);
        end
    end
    mCount = mCount + 1;
    mergedList(mCount, :) = [curStart * u0 + rhoMean * n0, curEnd * u0 + rhoMean * n0];
    used(members) = true;
end
merged = mergedList(1:mCount, :);
end

function walls = buildWallsStruct(segs, wallHeightM, wallThicknessM, scaleFactor, minWallLengthM)
emptyWalls = struct('p1', {}, 'p2', {}, 'heightM', {}, 'thicknessM', {}, ...
    'paperLengthM', {}, 'realLengthM', {}, 'midpoint', {});
if isempty(segs)
    walls = emptyWalls;
    return;
end
n = size(segs, 1);
wallsCell = cell(n, 1);
outCount = 0;
for k = 1:n
    p1 = segs(k, 1:2);
    p2 = segs(k, 3:4);
    paperLen = hypot(p2(1) - p1(1), p2(2) - p1(2));
    if paperLen < minWallLengthM
        continue;
    end
    if p1(1) > p2(1) + 1e-6 || (abs(p1(1) - p2(1)) <= 1e-6 && p1(2) > p2(2))
        tmp = p1; p1 = p2; p2 = tmp;
    end
    outCount = outCount + 1;
    wallsCell{outCount} = struct( ...
        'p1', p1, 'p2', p2, ...
        'heightM', wallHeightM, 'thicknessM', wallThicknessM, ...
        'paperLengthM', paperLen, 'realLengthM', paperLen * scaleFactor, ...
        'midpoint', 0.5 * (p1 + p2));
end
if outCount == 0
    walls = emptyWalls;
else
    walls = vertcat(wallsCell{1:outCount});
end
end

function imgD = normalizeImageRGB(img)
if isempty(img)
    error('detectCustomFloorPlanWalls:EmptyImage', 'Input image cannot be empty.');
end
if ndims(img) == 2
    img = repmat(img, [1, 1, 3]);
elseif size(img, 3) > 3
    img = img(:, :, 1:3);
end
if isinteger(img)
    imgD = double(img) / double(intmax(class(img)));
else
    imgD = double(img);
    if max(imgD(:)) > 1.0 + 1e-6
        imgD = imgD / 255.0;
    end
end
imgD = min(1.0, max(0.0, imgD));
end

function specLocal = buildLocalSpec(customSpec, H, W)
specLocal = customSpec;
specLocal.imageSize = [H, W];
if ~isfield(specLocal, 'paperWidthM') || isempty(specLocal.paperWidthM)
    specLocal.paperWidthM = 0.297;
end
if ~isfield(specLocal, 'paperHeightM') || isempty(specLocal.paperHeightM)
    specLocal.paperHeightM = specLocal.paperWidthM * (H / W);
end
if ~isfield(specLocal, 'scaleFactor') || isempty(specLocal.scaleFactor)
    specLocal.scaleFactor = 50;
end
end

function opts = applyDefaultCustomOpts(opts, spec)
defaults = struct( ...
    'scaleFactor', double(spec.scaleFactor), ...
    'wallHeightM', 0.055, ...
    'wallThicknessM', 0.005, ...
    'snapAngleTolDeg', 5.0, ...
    'mergeAngleTolDeg', 5.0, ...
    'mergePerpTolM', 0.004, ...
    'doubleWallMaxSepM', 0.009, ...
    'mergeGapM', 0.005, ...
    'minWallLengthM', 0.010);
flds = fieldnames(defaults);
for k = 1:numel(flds)
    fn = flds{k};
    if ~isfield(opts, fn) || isempty(opts.(fn))
        opts.(fn) = defaults.(fn);
    end
end
end

function optsEff = scaleOptsToRoi(opts, roiSpanM)
optsEff = opts;
optsEff.mergePerpTolM     = min(opts.mergePerpTolM, 0.015 * roiSpanM);
optsEff.mergeGapM         = min(opts.mergeGapM, 0.012 * roiSpanM);
optsEff.doubleWallMaxSepM = min(opts.doubleWallMaxSepM, 0.026 * roiSpanM);
optsEff.minWallLengthM    = min(opts.minWallLengthM, max(0.004, 0.034 * roiSpanM));
optsEff.sketchColTolM     = 0.008 * roiSpanM;
optsEff.sketchGapM        = 0.014 * roiSpanM;
optsEff.singleKeepLenM    = 0.15 * roiSpanM;
end

function [roiMask, boxPx] = buildCustomRoiMask(H, W, spec)
roiMask = true(H, W);
r1 = 1; r2 = H; c1 = 1; c2 = W;

boundsRect = [];
if isfield(spec, 'placedBoundsM') && numel(spec.placedBoundsM) == 4
    boundsRect = double(spec.placedBoundsM);
elseif isfield(spec, 'floorPlanBoundsM') && numel(spec.floorPlanBoundsM) == 4
    boundsRect = double(spec.floorPlanBoundsM);
end

if ~isempty(boundsRect)
    padM = 0.002;
    fbCorners = [boundsRect(1) - padM, boundsRect(2) - padM; ...
                 boundsRect(3) + padM, boundsRect(4) + padM];
    [~, ~, fbPx] = paperPxTransform(fbCorners, 'paper2px', spec);
    c1 = max(1, floor(min(fbPx(:, 1))));
    c2 = min(W, ceil(max(fbPx(:, 1))));
    r1 = max(1, floor(min(fbPx(:, 2))));
    r2 = min(H, ceil(max(fbPx(:, 2))));
    bMask = false(H, W);
    bMask(r1:r2, c1:c2) = true;
    roiMask = roiMask & bMask;
end

if isfield(spec, 'aprilTag') && ~isempty(spec.aprilTag) && ...
        isfield(spec.aprilTag, 'centerXY') && isfield(spec.aprilTag, 'sizeM')
    cXY = double(spec.aprilTag.centerXY);
    halfSz = 0.5 * double(spec.aprilTag.sizeM) + 0.006;
    tagCorners = [cXY(1) - halfSz, cXY(2) - halfSz; ...
                  cXY(1) + halfSz, cXY(2) + halfSz];
    [~, ~, tagPx] = paperPxTransform(tagCorners, 'paper2px', spec);
    tc1 = max(1, floor(min(tagPx(:, 1))));
    tc2 = min(W, ceil(max(tagPx(:, 1))));
    tr1 = max(1, floor(min(tagPx(:, 2))));
    tr2 = min(H, ceil(max(tagPx(:, 2))));
    roiMask(tr1:tr2, tc1:tc2) = false;
end
boxPx = [r1, r2, c1, c2];
end

function imgNorm = normalizeLocalPaper(imgD)
[H, W, ~] = size(imgD);
nGridR = 12; nGridC = 16; blkH = 10; blkW = 10;
small = imresize(imgD, [nGridR * blkH, nGridC * blkW], 'bilinear');
gridWhite = zeros(nGridR, nGridC, 3);
for ch = 1:3
    chBlk = reshape(small(:, :, ch), blkH, nGridR, blkW, nGridC);
    chFlat = reshape(permute(chBlk, [1, 3, 2, 4]), blkH * blkW, nGridR, nGridC);
    chSorted = sort(chFlat, 1);
    pIdx = max(1, round(0.85 * (blkH * blkW)));
    gridWhite(:, :, ch) = squeeze(chSorted(pIdx, :, :));
end
k3 = [0.25, 0.5, 0.25];
kern = k3' * k3;
for ch = 1:3
    plane = gridWhite(:, :, ch);
    medP = median(plane(:));
    plane = max(plane, 0.35 * medP);
    pad = [plane(1,1), plane(1,:), plane(1,end); ...
           plane(:,1), plane,      plane(:,end); ...
           plane(end,1), plane(end,:), plane(end,end)];
    gridWhite(:, :, ch) = conv2(pad, kern, 'valid');
end
whiteMap = imresize(gridWhite, [H, W], 'bilinear');
imgNorm = min(1.0, max(0.0, imgD ./ max(0.15, whiteMap)));
end

function thresh = estimateDarkInkThreshold(lumVals)
% Pure-MATLAB Otsu threshold capped at 0.46 to isolate dark ink from gray shadows
otsu = estimateOtsuRaw(lumVals);
thresh = min(0.46, max(0.30, otsu * 0.88));
end

function otsu = estimateOtsuRaw(lumVals)
if isempty(lumVals)
    otsu = 0.45;
    return;
end
edges = linspace(0, 1, 257);
counts = histcounts(lumVals(:), edges);
total = sum(counts);
if total == 0
    otsu = 0.45;
    return;
end
centers = 0.5 * (edges(1:end-1) + edges(2:end));
wB = cumsum(counts);
wF = total - wB;
sumAll = sum(counts .* centers);
sumB = cumsum(counts .* centers);
valid = (wB > 0) & (wF > 0);
if ~any(valid)
    otsu = 0.45;
    return;
end
mB = sumB(valid) ./ wB(valid);
mF = (sumAll - sumB(valid)) ./ wF(valid);
between = wB(valid) .* wF(valid) .* (mB - mF).^2;
[~, idx] = max(between);
validCenters = centers(valid);
otsu = validCenters(idx);
end
