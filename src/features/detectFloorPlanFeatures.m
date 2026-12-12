function features = detectFloorPlanFeatures(rectifiedImg, spec, opts)
%DETECTFLOORPLANFEATURES Detect architectural features from a rectified floor plan image.
%   features = detectFloorPlanFeatures(rectifiedImg, spec, opts)
%
%   Inputs:
%     rectifiedImg - Bird's-eye rectified RGB image (HxWx3 uint8 or double)
%     spec         - Floor plan specification struct (.paperWidthM,
%                    .paperHeightM, .imageSize, .scaleFactor, .aprilTag, etc.)
%     opts         - Optional options struct:
%                    .detectionMode     - 'image' (pure CV, default) or 'hybrid'
%                    .snapAngleTolDeg   - Angle snap tolerance around 0/90 deg (default 5)
%                    .mergeAngleTolDeg  - Collinear merge angle tolerance (default 5)
%                    .mergePerpTolM     - Collinear perpendicular offset tol in paper m (default 0.008)
%                    .mergeGapM         - Max gap in paper m for collinear merge (default 0.012)
%                    .minWallLengthM    - Minimum wall length in paper m (default 0.018)
%
%   Output:
%     features - Struct with fields:
%                .walls     (p1, p2, heightM, thicknessM, paperLengthM, realLengthM, midpoint)
%                .doors     (center, widthM, angleDeg, heightM)
%                .windows   (center, widthM, sillHeightM, headHeightM, angleDeg)
%                .furniture (bbox, center, sizeXY, heightM, angleDeg, label, colorRGB)
%                .metrics   (numWalls, numDoors, numWindows, numFurniture,
%                            totalWallLengthRealM, detectionTimeSec)

tStart = tic;

if nargin < 3 || isempty(opts)
    opts = struct();
end
opts = applyDefaultOpts(opts);

if nargin < 2 || isempty(spec)
    error('detectFloorPlanFeatures:MissingSpec', 'spec struct is required.');
end

% Normalize rectifiedImg to double RGB in [0, 1]
imgD = normalizeImageRGB(rectifiedImg);
[H, W, ~] = size(imgD);

% Keep spec.imageSize consistent with actual rectifiedImg dimensions
specLocal = spec;
specLocal.imageSize = [H, W];
[~, M_refToPaper] = paperPxTransform([], 'paper2px', specLocal);
pxPerMeterX = 1.0 / abs(M_refToPaper(1, 1));
pxPerMeterY = 1.0 / abs(M_refToPaper(2, 2));
pxPerMeter = 0.5 * (pxPerMeterX + pxPerMeterY);

scaleFactor = 50;
if isfield(spec, 'scaleFactor') && ~isempty(spec.scaleFactor)
    scaleFactor = double(spec.scaleFactor);
end

% Nominal heights/thicknesses from spec (used only as defaults for 3D extrusion)
defaults = extractNominalDimensions(spec);

% Local paper white-balance & shadow normalization for lighting invariance
imgNorm = normalizePaperIllumination(imgD);

% Convert normalized RGB -> HSV and build ROI mask (excludes AprilTag & outer border)
hsvImg = rgb2hsv(imgNorm);
H_hsv = hsvImg(:, :, 1);
S_hsv = hsvImg(:, :, 2);
V_hsv = hsvImg(:, :, 3);

roiMask = buildRoiMask(H, W, specLocal);

% 1. Detect Doors (green markers) & Windows (cyan markers) first so wall merging
%    can bridge wall gaps occupied by doors/windows
greenMask = roiMask & (H_hsv >= 0.22 & H_hsv <= 0.43) & (S_hsv >= 0.30) & (V_hsv >= 0.22);
cyanMask  = roiMask & (H_hsv >  0.43 & H_hsv <= 0.57) & (S_hsv >= 0.30) & (V_hsv >= 0.22);

doors   = detectDoorsFromMask(greenMask, specLocal, pxPerMeter, defaults.doorHeightM);
windows = detectWindowsFromMask(cyanMask, specLocal, pxPerMeter, defaults.windowSillM, defaults.windowHeadM);

% 2. Detect Furniture (colored regions excluding green doors & cyan windows)
furnMask = roiMask & (S_hsv >= 0.30) & (V_hsv >= 0.22) & ~greenMask & ~cyanMask;
furniture = detectFurnitureFromMask(furnMask, imgNorm, specLocal, pxPerMeter, defaults.furnitureHeightM);

% 3. Detect Walls (dark achromatic ink lines; use chroma instead of S_hsv so
%    low-luminance noise on black ink does not spike relative saturation)
chroma = max(imgNorm, [], 3) - min(imgNorm, [], 3);
lum = 0.2989 * imgNorm(:, :, 1) + 0.5870 * imgNorm(:, :, 2) + 0.1140 * imgNorm(:, :, 3);
wallMask = roiMask & (lum < 0.42) & (chroma < 0.22);
walls = detectWallsFromMask(wallMask, specLocal, pxPerMeter, scaleFactor, ...
    defaults.wallHeightM, defaults.wallThicknessM, doors, windows, opts);

% 4. Hybrid refinement with spec priors when requested
if strcmpi(opts.detectionMode, 'hybrid')
    [walls, doors, windows, furniture] = refineHybridWithSpec( ...
        walls, doors, windows, furniture, specLocal, scaleFactor, defaults);
end

% 5. Compute summary metrics
if isempty(walls)
    totalRealLen = 0;
else
    totalRealLen = sum([walls.realLengthM]);
end

metrics = struct( ...
    'numWalls', numel(walls), ...
    'numDoors', numel(doors), ...
    'numWindows', numel(windows), ...
    'numFurniture', numel(furniture), ...
    'totalWallLengthRealM', totalRealLen, ...
    'detectionTimeSec', toc(tStart));

features = struct( ...
    'walls', walls, ...
    'doors', doors, ...
    'windows', windows, ...
    'furniture', furniture, ...
    'metrics', metrics);
end

% =========================================================================
% Configuration & Normalization Helpers
% =========================================================================

function opts = applyDefaultOpts(opts)
defaults = struct( ...
    'detectionMode', 'image', ...
    'snapAngleTolDeg', 5.0, ...
    'mergeAngleTolDeg', 5.0, ...
    'mergePerpTolM', 0.008, ...
    'mergeGapM', 0.012, ...
    'minWallLengthM', 0.018);

fields = fieldnames(defaults);
for k = 1:numel(fields)
    f = fields{k};
    if ~isfield(opts, f) || isempty(opts.(f))
        opts.(f) = defaults.(f);
    end
end
end

function imgD = normalizeImageRGB(rectifiedImg)
if isempty(rectifiedImg)
    error('detectFloorPlanFeatures:EmptyImage', 'rectifiedImg cannot be empty.');
end
if ndims(rectifiedImg) == 2
    rectifiedImg = repmat(rectifiedImg, [1, 1, 3]);
elseif size(rectifiedImg, 3) > 3
    rectifiedImg = rectifiedImg(:, :, 1:3);
end
if isinteger(rectifiedImg)
    imgD = double(rectifiedImg) / double(intmax(class(rectifiedImg)));
else
    imgD = double(rectifiedImg);
    if max(imgD(:)) > 1.0 + 1e-6
        imgD = imgD / 255.0;
    end
end
imgD = min(1.0, max(0.0, imgD));
end

function imgNorm = normalizePaperIllumination(imgD)
% Estimate smoothly varying paper background RGB across a coarse grid so
% detection remains invariant to warm/cool tints and uneven shadows.
[H, W, ~] = size(imgD);
nGridR = 12;
nGridC = 16;
blkH = 10;
blkW = 10;
small = imresize(imgD, [nGridR * blkH, nGridC * blkW], 'bilinear');

gridWhite = zeros(nGridR, nGridC, 3);
for ch = 1:3
    chBlk = reshape(small(:, :, ch), blkH, nGridR, blkW, nGridC);
    chFlat = reshape(permute(chBlk, [1, 3, 2, 4]), blkH * blkW, nGridR, nGridC);
    chSorted = sort(chFlat, 1);
    pIdx = max(1, round(0.85 * (blkH * blkW)));
    gridWhite(:, :, ch) = squeeze(chSorted(pIdx, :, :));
end

% Smooth slightly and clamp against anomalously dark blocks
k3 = [0.25, 0.5, 0.25];
kern = k3' * k3;
for ch = 1:3
    plane = gridWhite(:, :, ch);
    medP = median(plane(:));
    plane = max(plane, 0.35 * medP);
    % Pad edge values before 3x3 smoothing
    pad = [plane(1,1), plane(1,:), plane(1,end); ...
           plane(:,1), plane,      plane(:,end); ...
           plane(end,1), plane(end,:), plane(end,end)];
    sm = conv2(pad, kern, 'valid');
    gridWhite(:, :, ch) = sm;
end

whiteMap = imresize(gridWhite, [H, W], 'bilinear');
imgNorm = min(1.0, max(0.0, imgD ./ max(0.15, whiteMap)));
end

function defaults = extractNominalDimensions(spec)
defaults.wallHeightM = 0.055;
defaults.wallThicknessM = 0.005;
defaults.doorHeightM = 0.042;
defaults.windowSillM = 0.018;
defaults.windowHeadM = 0.042;
defaults.furnitureHeightM = 0.018;

if isfield(spec, 'walls') && ~isempty(spec.walls)
    if isfield(spec.walls, 'heightM')
        defaults.wallHeightM = spec.walls(1).heightM;
    end
    if isfield(spec.walls, 'thicknessM')
        defaults.wallThicknessM = spec.walls(1).thicknessM;
    end
end
if isfield(spec, 'doors') && ~isempty(spec.doors) && isfield(spec.doors, 'heightM')
    defaults.doorHeightM = spec.doors(1).heightM;
end
if isfield(spec, 'windows') && ~isempty(spec.windows)
    if isfield(spec.windows, 'sillHeightM')
        defaults.windowSillM = spec.windows(1).sillHeightM;
    end
    if isfield(spec.windows, 'headHeightM')
        defaults.windowHeadM = spec.windows(1).headHeightM;
    end
end
if isfield(spec, 'furniture') && ~isempty(spec.furniture) && isfield(spec.furniture, 'heightM')
    defaults.furnitureHeightM = median([spec.furniture.heightM]);
end
end

function roiMask = buildRoiMask(H, W, spec)
roiMask = true(H, W);

% Restrict to floorPlanBoundsM (+ small padding for boundary walls) when provided
if isfield(spec, 'floorPlanBoundsM') && numel(spec.floorPlanBoundsM) == 4
    fb = double(spec.floorPlanBoundsM); % [xMin, yMin, xMax, yMax]
    padM = 0.005;
    fbCorners = [fb(1) - padM, fb(2) - padM; ...
                 fb(3) + padM, fb(4) + padM];
    [~, ~, fbPx] = paperPxTransform(fbCorners, 'paper2px', spec);
    c1 = max(1, floor(min(fbPx(:, 1))));
    c2 = min(W, ceil(max(fbPx(:, 1))));
    r1 = max(1, floor(min(fbPx(:, 2))));
    r2 = min(H, ceil(max(fbPx(:, 2))));
    boundsMask = false(H, W);
    boundsMask(r1:r2, c1:c2) = true;
    roiMask = roiMask & boundsMask;
else
    % Exclude outer 1.5% border to suppress frame/fiducial markings
    marginR = max(2, round(0.015 * H));
    marginC = max(2, round(0.015 * W));
    roiMask(1:marginR, :) = false;
    roiMask(H - marginR + 1:H, :) = false;
    roiMask(:, 1:marginC) = false;
    roiMask(:, W - marginC + 1:W) = false;
end

% Exclude AprilTag bounding box (with quiet zone margin)
if isfield(spec, 'aprilTag') && ~isempty(spec.aprilTag) && ...
        isfield(spec.aprilTag, 'centerXY') && isfield(spec.aprilTag, 'sizeM')
    cXY = double(spec.aprilTag.centerXY);
    halfSz = 0.5 * double(spec.aprilTag.sizeM) + 0.008;
    tagCornersPaper = [cXY(1) - halfSz, cXY(2) - halfSz; ...
                       cXY(1) + halfSz, cXY(2) + halfSz];
    [~, ~, tagPx] = paperPxTransform(tagCornersPaper, 'paper2px', spec);
    c1 = max(1, floor(min(tagPx(:, 1))));
    c2 = min(W, ceil(max(tagPx(:, 1))));
    r1 = max(1, floor(min(tagPx(:, 2))));
    r2 = min(H, ceil(max(tagPx(:, 2))));
    roiMask(r1:r2, c1:c2) = false;
end

% Exclude optional title block / legend box if specified on spec
if isfield(spec, 'titleBlockRectPaper') && numel(spec.titleBlockRectPaper) == 4
    tb = double(spec.titleBlockRectPaper); % [xMin, yMin, width, height]
    tbCorners = [tb(1), tb(2); tb(1) + tb(3), tb(2) + tb(4)];
    [~, ~, tbPx] = paperPxTransform(tbCorners, 'paper2px', spec);
    c1 = max(1, floor(min(tbPx(:, 1))));
    c2 = min(W, ceil(max(tbPx(:, 1))));
    r1 = max(1, floor(min(tbPx(:, 2))));
    r2 = min(H, ceil(max(tbPx(:, 2))));
    roiMask(r1:r2, c1:c2) = false;
end
end

% =========================================================================
% Wall Detection, Thinning, Hough, Snapping & Collinear Merging
% =========================================================================

function walls = detectWallsFromMask(wallMask, spec, pxPerMeter, scaleFactor, ...
    wallHeightM, wallThicknessM, doors, windows, opts)

emptyWalls = struct('p1', {}, 'p2', {}, 'heightM', {}, 'thicknessM', {}, ...
    'paperLengthM', {}, 'realLengthM', {}, 'midpoint', {});

if ~any(wallMask(:))
    walls = emptyWalls;
    return;
end

[H, W] = size(wallMask);
workScale = min(1.0, 900.0 / max(H, W));
if workScale < 0.99
    workH = max(32, round(H * workScale));
    workW = max(32, round(W * workScale));
    wallSmall = imresize(wallMask, [workH, workW], 'nearest');
else
    workScale = 1.0;
    wallSmall = wallMask;
end

% Remove small text / thin ticks while keeping structural walls
wallPxSmall = max(2, round(wallThicknessM * pxPerMeter * workScale));
openRad = max(1, floor(0.25 * wallPxSmall));
minAreaSmall = max(20, round((0.008 * pxPerMeter * workScale) * wallPxSmall));
wallClean = morphCleanMask(wallSmall, 'open', openRad, minAreaSmall);

if ~any(wallClean(:))
    % Fallback without opening in case walls are very thin
    wallClean = morphCleanMask(wallSmall, 'none', 0, max(10, round(minAreaSmall * 0.5)));
end
if ~any(wallClean(:))
    walls = emptyWalls;
    return;
end

% Thin thick walls to 1-px centerlines before Hough line detection
wallCenterline = thinBinaryMask(wallClean);

fillGapPx = max(4, round(opts.mergeGapM * pxPerMeter * workScale));
minLenPx = max(6, round(opts.minWallLengthM * 0.65 * pxPerMeter * workScale));

rawLines = detectLinesCV(wallCenterline, ...
    'Theta', -90:0.5:89.5, ...
    'NumPeaks', 64, ...
    'ThresholdRatio', 0.12, ...
    'FillGap', fillGapPx, ...
    'MinLength', minLenPx);

if isempty(rawLines)
    walls = emptyWalls;
    return;
end

% Convert Hough endpoints from working pixels -> full pixels -> paper meters
nRaw = numel(rawLines);
segs = zeros(nRaw, 4); % [x1 y1 x2 y2] in paper meters
for k = 1:nRaw
    p1Full = (double(rawLines(k).point1) - 0.5) / workScale + 0.5;
    p2Full = (double(rawLines(k).point2) - 0.5) / workScale + 0.5;
    [~, ~, ptsPaper] = paperPxTransform([p1Full; p2Full], 'px2paper', spec);
    segs(k, :) = [ptsPaper(1, :), ptsPaper(2, :)];
end

% Snap near-orthogonal lines (within +-snapAngleTolDeg of 0 or 90 deg)
segs = snapOrthogonalSegments(segs, opts.snapAngleTolDeg);

% Collect door/window centers to allow bridging gaps across openings
openingCenters = collectOpeningCenters(doors, windows);

% Merge collinear and overlapping/adjacent segments
segsMerged = mergeCollinearSegments(segs, opts.mergeAngleTolDeg, ...
    opts.mergePerpTolM, opts.mergeGapM, openingCenters);

% Build output struct array filtered by minWallLengthM
nMerged = size(segsMerged, 1);
wallsCell = cell(nMerged, 1);
outCount = 0;

for k = 1:nMerged
    p1 = segsMerged(k, 1:2);
    p2 = segsMerged(k, 3:4);
    paperLen = hypot(p2(1) - p1(1), p2(2) - p1(2));
    if paperLen < opts.minWallLengthM
        continue;
    end
    % Canonical endpoint ordering (left-to-right, then bottom-to-top)
    if p1(1) > p2(1) + 1e-6 || (abs(p1(1) - p2(1)) <= 1e-6 && p1(2) > p2(2))
        tmp = p1; p1 = p2; p2 = tmp;
    end
    outCount = outCount + 1;
    wallsCell{outCount} = struct( ...
        'p1', p1, ...
        'p2', p2, ...
        'heightM', wallHeightM, ...
        'thicknessM', wallThicknessM, ...
        'paperLengthM', paperLen, ...
        'realLengthM', paperLen * scaleFactor, ...
        'midpoint', 0.5 * (p1 + p2));
end

if outCount == 0
    walls = emptyWalls;
else
    walls = vertcat(wallsCell{1:outCount});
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
    ang = mod(atan2d(dy, dx), 180); % [0, 180)
    mid = 0.5 * (p1 + p2);

    if ang <= tolDeg || ang >= (180 - tolDeg)
        % Horizontal
        segs(k, :) = [mid(1) - 0.5*len, mid(2), mid(1) + 0.5*len, mid(2)];
    elseif abs(ang - 90) <= tolDeg
        % Vertical
        segs(k, :) = [mid(1), mid(2) - 0.5*len, mid(1), mid(2) + 0.5*len];
    end
end
end

function centers = collectOpeningCenters(doors, windows)
centers = zeros(0, 2);
if ~isempty(doors)
    dCenters = vertcat(doors.center);
    centers = [centers; dCenters];
end
if ~isempty(windows)
    wCenters = vertcat(windows.center);
    centers = [centers; wCenters];
end
end

function merged = mergeCollinearSegments(segs, angleTolDeg, perpTolM, maxGapM, openingCenters)
n = size(segs, 1);
if n <= 1
    merged = segs;
    return;
end

% Compute undirected angle in [0, 180) and unit direction/normal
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

% Sort longest first so dominant wall directions seed clusters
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
    mid0 = 0.5 * (segs(seed, 1:2) + segs(seed, 3:4));
    rho0 = dot(mid0, n0);

    % Find all segments nearly collinear with seed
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
        d1 = abs(dot(p1, n0) - rho0);
        d2 = abs(dot(p2, n0) - rho0);
        if max(d1, d2) <= perpTolM
            members(end + 1) = j; %#ok<AGROW>
        end
    end

    if isempty(members)
        continue;
    end

    % Re-estimate shared line direction and perpendicular offset weighted by length
    wSum = sum(lens(members));
    rhoMean = 0;
    tIntervals = zeros(numel(members), 2);
    for m = 1:numel(members)
        k = members(m);
        p1 = segs(k, 1:2);
        p2 = segs(k, 3:4);
        midk = 0.5 * (p1 + p2);
        rhoMean = rhoMean + (lens(k) / wSum) * dot(midk, n0);
        t1 = dot(p1, u0);
        t2 = dot(p2, u0);
        tIntervals(m, :) = [min(t1, t2), max(t1, t2)];
    end

    % Sort intervals along u0 and merge overlapping / gap-bridged intervals
    [~, tOrd] = sort(tIntervals(:, 1));
    tIntervals = tIntervals(tOrd, :);

    curStart = tIntervals(1, 1);
    curEnd   = tIntervals(1, 2);

    for m = 2:size(tIntervals, 1)
        nxtStart = tIntervals(m, 1);
        nxtEnd   = tIntervals(m, 2);
        gap = nxtStart - curEnd;

        canBridge = (gap <= maxGapM);
        if ~canBridge && gap <= 0.040 && ~isempty(openingCenters)
            % Bridge across a door or window marker sitting in the gap
            gapCenter = 0.5 * (curEnd + nxtStart) * u0 + rhoMean * n0;
            dists = hypot(openingCenters(:, 1) - gapCenter(1), ...
                          openingCenters(:, 2) - gapCenter(2));
            if any(dists <= 0.022)
                canBridge = true;
            end
        end

        if canBridge
            curEnd = max(curEnd, nxtEnd);
        else
            mCount = mCount + 1;
            mergedList(mCount, :) = [curStart * u0 + rhoMean * n0, curEnd * u0 + rhoMean * n0];
            curStart = nxtStart;
            curEnd   = nxtEnd;
        end
    end

    mCount = mCount + 1;
    mergedList(mCount, :) = [curStart * u0 + rhoMean * n0, curEnd * u0 + rhoMean * n0];
    used(members) = true;
end

merged = mergedList(1:mCount, :);
end

% =========================================================================
% Door, Window & Furniture Detection
% =========================================================================

function doors = detectDoorsFromMask(greenMask, spec, pxPerMeter, defaultHeightM)
emptyDoors = struct('center', {}, 'widthM', {}, 'angleDeg', {}, 'heightM', {});
minAreaPx = max(12, round((0.004 * pxPerMeter)^2));
cleanMask = morphCleanMask(greenMask, 'close', 2, minAreaPx);
stats = extractRegionsCV(cleanMask, minAreaPx);

if isempty(stats)
    doors = emptyDoors;
    return;
end

n = numel(stats);
doorsCell = cell(n, 1);
outCount = 0;

for k = 1:n
    geom = regionGeometryInPaper(stats(k).PixelIdxList, size(cleanMask), spec);
    widthM = geom.sizeXY(1);
    if widthM < 0.005 || widthM > 0.060
        continue;
    end
    outCount = outCount + 1;
    doorsCell{outCount} = struct( ...
        'center', geom.center, ...
        'widthM', widthM, ...
        'angleDeg', geom.angleDeg, ...
        'heightM', defaultHeightM);
end

if outCount == 0
    doors = emptyDoors;
else
    doors = vertcat(doorsCell{1:outCount});
end
end

function windows = detectWindowsFromMask(cyanMask, spec, pxPerMeter, sillM, headM)
emptyWin = struct('center', {}, 'widthM', {}, 'sillHeightM', {}, ...
    'headHeightM', {}, 'angleDeg', {});
minAreaPx = max(12, round((0.004 * pxPerMeter)^2));
cleanMask = morphCleanMask(cyanMask, 'close', 2, minAreaPx);
stats = extractRegionsCV(cleanMask, minAreaPx);

if isempty(stats)
    windows = emptyWin;
    return;
end

n = numel(stats);
winCell = cell(n, 1);
outCount = 0;

for k = 1:n
    geom = regionGeometryInPaper(stats(k).PixelIdxList, size(cleanMask), spec);
    widthM = geom.sizeXY(1);
    if widthM < 0.005 || widthM > 0.080
        continue;
    end
    outCount = outCount + 1;
    winCell{outCount} = struct( ...
        'center', geom.center, ...
        'widthM', widthM, ...
        'sillHeightM', sillM, ...
        'headHeightM', headM, ...
        'angleDeg', geom.angleDeg);
end

if outCount == 0
    windows = emptyWin;
else
    windows = vertcat(winCell{1:outCount});
end
end

function furniture = detectFurnitureFromMask(furnMask, imgD, spec, pxPerMeter, defaultHeightM)
emptyFurn = struct('bbox', {}, 'center', {}, 'sizeXY', {}, 'heightM', {}, ...
    'angleDeg', {}, 'label', {}, 'colorRGB', {});
minAreaPx = max(30, round((0.008 * pxPerMeter)^2));
cleanMask = morphCleanMask(furnMask, 'open', 2, minAreaPx);
stats = extractRegionsCV(cleanMask, minAreaPx);

if isempty(stats)
    furniture = emptyFurn;
    return;
end

[H, W, ~] = size(imgD);
stride = H * W;
n = numel(stats);
furnCell = cell(n, 1);
outCount = 0;

for k = 1:n
    pixIdx = stats(k).PixelIdxList;
    geom = regionGeometryInPaper(pixIdx, [H, W], spec);
    if min(geom.sizeXY) < 0.005
        continue;
    end

    colorRGB = [mean(imgD(pixIdx)), ...
                mean(imgD(pixIdx + stride)), ...
                mean(imgD(pixIdx + 2 * stride))];
    [label, heightEst] = classifyFurnitureByColorAndSize(colorRGB, geom.sizeXY, defaultHeightM);

    outCount = outCount + 1;
    furnCell{outCount} = struct( ...
        'bbox', geom.bbox, ...
        'center', geom.center, ...
        'sizeXY', geom.sizeXY, ...
        'heightM', heightEst, ...
        'angleDeg', geom.angleDeg, ...
        'label', label, ...
        'colorRGB', colorRGB);
end

if outCount == 0
    furniture = emptyFurn;
else
    furniture = vertcat(furnCell{1:outCount});
end
end

function geom = regionGeometryInPaper(pixIdx, imgSizeHW, spec)
% Compute center, axis-aligned paper bbox [x y w h], oriented sizeXY, and angleDeg
% directly in paper coordinates (+X right, +Y up).
[rows, cols] = ind2sub(imgSizeHW, pixIdx);
[~, ~, ptsPaper] = paperPxTransform([cols, rows], 'px2paper', spec);

x = ptsPaper(:, 1);
y = ptsPaper(:, 2);
cx = mean(x);
cy = mean(y);

minX = min(x); maxX = max(x);
minY = min(y); maxY = max(y);
% Add half-pixel padding per side in paper meters for accurate physical extent
[~, M_refToPaper] = paperPxTransform([], 'paper2px', spec);
dxPx = abs(M_refToPaper(1, 1));
dyPx = abs(M_refToPaper(2, 2));

bbox = [minX - 0.5*dxPx, minY - 0.5*dyPx, (maxX - minX) + dxPx, (maxY - minY) + dyPx];

dx = x - cx;
dy = y - cy;
if numel(dx) < 3
    angleDeg = 0;
    sizeXY = [bbox(3), bbox(4)];
else
    C = [mean(dx.^2) + (dxPx^2)/12, mean(dx .* dy); ...
         mean(dx .* dy), mean(dy.^2) + (dyPx^2)/12];
    [V, D] = eig(C);
    [~, maxIdx] = max(diag(D));
    minIdx = 3 - maxIdx;
    uMaj = V(:, maxIdx);
    uMin = V(:, minIdx);
    if uMaj(1) < 0 || (abs(uMaj(1)) < 1e-9 && uMaj(2) < 0)
        uMaj = -uMaj;
    end
    angleDeg = atan2d(uMaj(2), uMaj(1));
    if angleDeg > 90
        angleDeg = angleDeg - 180;
    elseif angleDeg <= -90
        angleDeg = angleDeg + 180;
    end
    % Snap near-axis-aligned angles within 4 deg
    if abs(angleDeg) < 4
        angleDeg = 0;
        uMaj = [1; 0];
        uMin = [0; 1];
    elseif abs(abs(angleDeg) - 90) < 4
        angleDeg = 90;
        uMaj = [0; 1];
        uMin = [-1; 0];
    end
    pMaj = dx * uMaj(1) + dy * uMaj(2);
    pMin = dx * uMin(1) + dy * uMin(2);
    lenMaj = (max(pMaj) - min(pMaj)) + dxPx;
    lenMin = (max(pMin) - min(pMin)) + dyPx;
    sizeXY = [lenMaj, lenMin];
end

geom = struct( ...
    'center', [cx, cy], ...
    'bbox', bbox, ...
    'sizeXY', sizeXY, ...
    'angleDeg', angleDeg);
end

function [label, heightEst] = classifyFurnitureByColorAndSize(colorRGB, sizeXY, defaultHeightM)
hsvCol = rgb2hsv(reshape(colorRGB, [1, 1, 3]));
hue = hsvCol(1);
majLen = max(sizeXY);
minLen = max(1e-6, min(sizeXY));
aspect = majLen / minLen;
areaM2 = majLen * minLen;

if hue >= 0.57 && hue <= 0.74
    % Blue markers: square/large -> Bed, elongated/smaller -> Desk
    if areaM2 >= 0.0009 || aspect < 1.5
        label = 'Bed';
        heightEst = defaultHeightM * 0.85;
    else
        label = 'Desk';
        heightEst = defaultHeightM * 0.90;
    end
elseif hue > 0.74 && hue <= 0.92
    % Purple markers: elongated -> KitchenCounter, compact -> CoffeeTable
    if aspect >= 2.2
        label = 'KitchenCounter';
        heightEst = defaultHeightM;
    else
        label = 'CoffeeTable';
        heightEst = defaultHeightM * 0.60;
    end
elseif hue >= 0.04 && hue < 0.20
    % Orange markers: elongated -> Sofa, compact -> DiningTable
    if aspect >= 1.9
        label = 'Sofa';
        heightEst = defaultHeightM;
    else
        label = 'DiningTable';
        heightEst = defaultHeightM * 0.90;
    end
else
    label = 'Furniture';
    heightEst = defaultHeightM;
end
end

% =========================================================================
% Hybrid Mode Refinement (spec-assisted stabilization for noisy frames)
% =========================================================================

function [walls, doors, windows, furniture] = refineHybridWithSpec( ...
    walls, doors, windows, furniture, spec, scaleFactor, defaults)

% Walls: match CV walls to spec.walls when close, and fill missed walls
if isfield(spec, 'walls') && ~isempty(spec.walls)
    refWalls = spec.walls;
    matchedRef = false(numel(refWalls), 1);
    for i = 1:numel(walls)
        midI = walls(i).midpoint;
        bestJ = 0;
        bestDist = 0.015;
        for j = 1:numel(refWalls)
            midJ = 0.5 * (refWalls(j).p1 + refWalls(j).p2);
            d = hypot(midI(1) - midJ(1), midI(2) - midJ(2));
            if d < bestDist
                bestDist = d;
                bestJ = j;
            end
        end
        if bestJ > 0
            matchedRef(bestJ) = true;
            % Smooth blend: 60% CV measurement, 40% prior
            walls(i).p1 = 0.6 * walls(i).p1 + 0.4 * refWalls(bestJ).p1;
            walls(i).p2 = 0.6 * walls(i).p2 + 0.4 * refWalls(bestJ).p2;
            walls(i).paperLengthM = hypot(walls(i).p2(1) - walls(i).p1(1), ...
                                          walls(i).p2(2) - walls(i).p1(2));
            walls(i).realLengthM = walls(i).paperLengthM * scaleFactor;
            walls(i).midpoint = 0.5 * (walls(i).p1 + walls(i).p2);
            if isfield(refWalls(bestJ), 'heightM')
                walls(i).heightM = refWalls(bestJ).heightM;
            end
            if isfield(refWalls(bestJ), 'thicknessM')
                walls(i).thicknessM = refWalls(bestJ).thicknessM;
            end
        end
    end
    for j = 1:numel(refWalls)
        if ~matchedRef(j)
            p1 = refWalls(j).p1;
            p2 = refWalls(j).p2;
            pLen = hypot(p2(1) - p1(1), p2(2) - p1(2));
            hM = defaults.wallHeightM;
            tM = defaults.wallThicknessM;
            if isfield(refWalls(j), 'heightM'), hM = refWalls(j).heightM; end
            if isfield(refWalls(j), 'thicknessM'), tM = refWalls(j).thicknessM; end
            walls(end + 1) = struct( ...
                'p1', p1, 'p2', p2, 'heightM', hM, 'thicknessM', tM, ...
                'paperLengthM', pLen, 'realLengthM', pLen * scaleFactor, ...
                'midpoint', 0.5 * (p1 + p2)); %#ok<AGROW>
        end
    end
end

% Doors
if isfield(spec, 'doors') && ~isempty(spec.doors)
    doors = matchOrFillPointFeatures(doors, spec.doors, 0.018, {'center', 'widthM', 'angleDeg', 'heightM'});
end

% Windows
if isfield(spec, 'windows') && ~isempty(spec.windows)
    windows = matchOrFillPointFeatures(windows, spec.windows, 0.018, ...
        {'center', 'widthM', 'sillHeightM', 'headHeightM', 'angleDeg'});
end

% Furniture
if isfield(spec, 'furniture') && ~isempty(spec.furniture)
    refFurn = spec.furniture;
    matched = false(numel(refFurn), 1);
    for i = 1:numel(furniture)
        bestJ = 0;
        bestD = 0.025;
        for j = 1:numel(refFurn)
            d = hypot(furniture(i).center(1) - refFurn(j).center(1), ...
                      furniture(i).center(2) - refFurn(j).center(2));
            if d < bestD
                bestD = d;
                bestJ = j;
            end
        end
        if bestJ > 0
            matched(bestJ) = true;
            if isfield(refFurn(bestJ), 'label')
                furniture(i).label = refFurn(bestJ).label;
            end
            if isfield(refFurn(bestJ), 'heightM')
                furniture(i).heightM = refFurn(bestJ).heightM;
            end
        end
    end
    for j = 1:numel(refFurn)
        if ~matched(j)
            rf = refFurn(j);
            bbox = [rf.center(1) - 0.5*rf.sizeXY(1), rf.center(2) - 0.5*rf.sizeXY(2), ...
                    rf.sizeXY(1), rf.sizeXY(2)];
            furniture(end + 1) = struct( ...
                'bbox', bbox, 'center', rf.center, 'sizeXY', rf.sizeXY, ...
                'heightM', rf.heightM, 'angleDeg', rf.angleDeg, ...
                'label', rf.label, 'colorRGB', rf.colorRGB); %#ok<AGROW>
        end
    end
end
end

function out = matchOrFillPointFeatures(det, ref, tolM, copyFields)
out = det;
matched = false(numel(ref), 1);
for i = 1:numel(out)
    bestJ = 0;
    bestD = tolM;
    for j = 1:numel(ref)
        d = hypot(out(i).center(1) - ref(j).center(1), out(i).center(2) - ref(j).center(2));
        if d < bestD
            bestD = d;
            bestJ = j;
        end
    end
    if bestJ > 0
        matched(bestJ) = true;
        out(i).center = 0.6 * out(i).center + 0.4 * ref(bestJ).center;
        if isfield(ref(bestJ), 'angleDeg')
            out(i).angleDeg = ref(bestJ).angleDeg;
        end
    end
end
for j = 1:numel(ref)
    if ~matched(j)
        s = struct();
        for f = 1:numel(copyFields)
            fn = copyFields{f};
            s.(fn) = ref(j).(fn);
        end
        out(end + 1) = s; %#ok<AGROW>
    end
end
end
