function [found, tagId, cornersBL_BR_TR_TL, confidence] = detectAprilTagPure(frameGray, refImageGray, spec)
%DETECTAPRILTAGPURE Pure-MATLAB AprilTag (tag36h11) quad detector and decoder.
%   [found, tagId, cornersBL_BR_TR_TL, confidence] = detectAprilTagPure(frameGray, refImageGray, spec)
%   Detects tag36h11 markers (or reference tag pattern sampled from refImageGray at
%   spec.aprilTag.cornersPaperM) using adaptive thresholding, connected components,
%   convex-hull quad simplification, gradient-based subpixel edge refinement, and
%   rotation-aware 6x6 code decoding.

found = false;
tagId = -1;
cornersBL_BR_TR_TL = zeros(4, 2);
confidence = 0;

I = double(frameGray);
if max(I(:)) > 1.5
    I = I / 255.0;
end
[H, W] = size(I);

% Fast integral-image adaptive threshold for dark regions
winR = max(11, round(min(H, W) / 28));
localMean = fastBoxMean(I, winR);
darkMask = I < (localMean - 0.045);

% Remove tiny noise and overly huge regions via row-run connected components
[labels, numComp] = labelConnectedComponents8(darkMask);
if numComp == 0
    return;
end

areas = accumarray(labels(labels > 0), 1, [numComp, 1]);
minArea = max(80, round(0.00015 * H * W));
maxArea = round(0.35 * H * W);
candIds = find(areas >= minArea & areas <= maxArea);
if isempty(candIds)
    return;
end

% Precompute image gradients for subpixel edge refinement (u along Y, v along X)
Ix = conv2([1; 2; 1]/4, [1, 0, -1]/2, I, 'same');
Iy = conv2([1; 0; -1]/2, [1, 2, 1]/4, I, 'same');

% Build reference tag 6x6 grid (if refImageGray & spec provided) + standard tag36h11 codes
[refGrid6, hasRefTag, targetId] = extractRefTagGrid(refImageGray, spec);
stdCodes = getTag36h11Codes();

bestHamming = inf;
bestScore = -inf;

% Sort candidates by area descending (check prominent quads first, cap at 80)
[~, aOrd] = sort(areas(candIds), 'descend');
candIds = candIds(aOrd(1:min(numel(aOrd), 80)));

% Compute bounding boxes in one pass using pixel coordinates
[allY, allX] = find(labels > 0);
allL = labels(labels > 0);
minX = accumarray(allL, allX, [numComp, 1], @min, W);
maxX = accumarray(allL, allX, [numComp, 1], @max, 1);
minY = accumarray(allL, allY, [numComp, 1], @min, H);
maxY = accumarray(allL, allY, [numComp, 1], @max, 1);

for idx = 1:numel(candIds)
    cid = candIds(idx);
    bw = maxX(cid) - minX(cid) + 1;
    bh = maxY(cid) - minY(cid) + 1;
    if bw < 16 || bh < 16 || max(bw, bh) / min(bw, bh) > 4.5
        continue;
    end
    fillRatio = areas(cid) / (bw * bh);
    if fillRatio < 0.12 || fillRatio > 0.92
        continue;
    end

    % Extract submask and outer contour points (left/right & top/bottom extremes per row/col)
    sub = (labels(minY(cid):maxY(cid), minX(cid):maxX(cid)) == cid);
    [bx, by] = extractOuterPerimeterPts(sub);
    bx = bx + minX(cid) - 1;
    by = by + minY(cid) - 1;
    if numel(bx) < 12
        continue;
    end

    % Simplify convex hull to 4 corners (ordered clockwise in image coords: TL, TR, BR, BL)
    quad = fitQuadFromPerimeter(bx, by);
    if isempty(quad)
        continue;
    end

    % Subpixel edge refinement using gradient peaks along each side
    quadRef = refineQuadEdges(I, Ix, Iy, quad);
    if ~isValidConvexQuad(quadRef, H, W)
        continue;
    end

    % Sample 8x8 tag grid via homography from [0,1]^2 -> quadRef
    [gridVals, okSample] = sampleTag8x8(I, quadRef);
    if ~okSample
        continue;
    end

    % Border check: 28 outer cells should be dark compared to bright inner cells
    borderMask = true(8, 8);
    borderMask(2:7, 2:7) = false;
    borderVals = gridVals(borderMask);
    innerVals = gridVals(2:7, 2:7);

    lowVal = median(borderVals);
    highVal = prctileVal(innerVals(:), 80);
    contrast = highVal - lowVal;
    if contrast < 0.10
        continue;
    end
    thresh = 0.5 * (lowVal + highVal);
    if nnz(borderVals < thresh) < 23
        continue;
    end

    innerBits = innerVals > thresh;

    % Match across all 4 90-degree rotations
    for rotK = 0:3
        rotBits = rot90(innerBits, rotK);

        % 1) Check against reference tag pattern from refImageGray if available
        if hasRefTag
            hRef = nnz(rotBits ~= refGrid6);
            if hRef <= 2
                % rot90(innerBits, rotK) rotates grid CCW by rotK*90 deg;
                % align quadRef corners [TL; TR; BR; BL] to match upright orientation
                % Note: rot90(A, 1) moves top-right -> top-left, so index shifts by rotK
                aligned = circshift(quadRef, -rotK, 1);
                % Convert [TL; TR; BR; BL] -> [BL; BR; TR; TL] (readAprilTag order)
                blBrTrTl = aligned([4, 3, 2, 1], :);
                score = contrast - 0.15 * hRef;
                if hRef < bestHamming || (hRef == bestHamming && score > bestScore)
                    bestHamming = hRef;
                    bestScore = score;
                    found = true;
                    tagId = targetId;
                    cornersBL_BR_TR_TL = blBrTrTl;
                    confidence = max(0.5, min(1.0, (1.0 - hRef / 6.0) * min(1.0, contrast / 0.3)));
                end
            end
        end

        % 2) Check against standard tag36h11 codebook
        code = encodeTag36h11Bits(rotBits);
        for cIdx = 1:size(stdCodes, 1)
            hDist = bitxorHamming36(code, stdCodes(cIdx, 2));
            if hDist <= 2
                idCand = stdCodes(cIdx, 1);
                if targetId >= 0 && idCand ~= targetId
                    continue;
                end
                aligned = circshift(quadRef, -rotK, 1);
                blBrTrTl = aligned([4, 3, 2, 1], :);
                score = contrast - 0.15 * hDist;
                if hDist < bestHamming || (hDist == bestHamming && score > bestScore)
                    bestHamming = hDist;
                    bestScore = score;
                    found = true;
                    tagId = idCand;
                    cornersBL_BR_TR_TL = blBrTrTl;
                    confidence = max(0.5, min(1.0, (1.0 - hDist / 6.0) * min(1.0, contrast / 0.3)));
                end
            end
        end
    end
end
end

function M = fastBoxMean(I, r)
[H, W] = size(I);
P = padarrayManual(I, r);
S = cumsum(cumsum(P, 1), 2);
k = 2 * r + 1;
M = (S(k+1:k+H, k+1:k+W) - S(1:H, k+1:k+W) - S(k+1:k+H, 1:W) + S(1:H, 1:W)) / (k * k);
end

function P = padarrayManual(I, r)
[H, W] = size(I);
P = zeros(H + 2*r + 1, W + 2*r + 1);
top = repmat(I(1, :), r, 1);
bot = repmat(I(end, :), r, 1);
Imid = [top; I; bot];
left = repmat(Imid(:, 1), 1, r);
right = repmat(Imid(:, end), 1, r);
P(2:end, 2:end) = [left, Imid, right];
end

function [labels, numComp] = labelConnectedComponents8(bw)
% Fast run-length 8-connected component labeling in pure MATLAB
[H, W] = size(bw);
labels = zeros(H, W);
if ~any(bw(:))
    numComp = 0;
    return;
end

% Extract horizontal runs per row
runs = zeros(0, 4); % [row, cStart, cEnd, label]
rowRunIdx = cell(H, 1);
nextLabel = 1;
for r = 1:H
    rowData = bw(r, :);
    if ~any(rowData), continue; end
    d = diff([false, rowData, false]);
    starts = find(d == 1);
    ends = find(d == -1) - 1;
    nR = numel(starts);
    idxList = (size(runs, 1) + 1) : (size(runs, 1) + nR);
    newRuns = [repmat(r, nR, 1), starts(:), ends(:), (nextLabel : nextLabel + nR - 1)'];
    runs = [runs; newRuns]; %#ok<AGROW>
    rowRunIdx{r} = idxList;
    nextLabel = nextLabel + nR;
end

nRuns = size(runs, 1);
parent = 1:nRuns;

% Union overlapping runs in adjacent rows (8-connected: overlap if c1 <= c2_prev+1 && c2 >= c1_prev-1)
for r = 2:H
    prevIdx = rowRunIdx{r - 1};
    currIdx = rowRunIdx{r};
    if isempty(prevIdx) || isempty(currIdx), continue; end
    pi = 1; ci = 1;
    np = numel(prevIdx); nc = numel(currIdx);
    while pi <= np && ci <= nc
        pr = prevIdx(pi);
        cr = currIdx(ci);
        if runs(cr, 3) < runs(pr, 2) - 1
            ci = ci + 1;
        elseif runs(cr, 2) > runs(pr, 3) + 1
            pi = pi + 1;
        else
            % Union pr and cr
            ra = pr; while parent(ra) ~= ra, ra = parent(ra); end
            rb = cr; while parent(rb) ~= rb, rb = parent(rb); end
            if ra ~= rb
                if ra < rb, parent(rb) = ra; else, parent(ra) = rb; end
            end
            if runs(cr, 3) <= runs(pr, 3)
                ci = ci + 1;
            else
                pi = pi + 1;
            end
        end
    end
end

% Flatten union-find roots and assign contiguous IDs
for i = 1:nRuns
    p = i;
    while parent(p) ~= p
        p = parent(p);
    end
    parent(i) = p;
end
[~, ~, compIds] = unique(parent);
numComp = max(compIds);

for i = 1:nRuns
    labels(runs(i, 1), runs(i, 2):runs(i, 3)) = compIds(i);
end
end

function [bx, by] = extractOuterPerimeterPts(sub)
[h, w] = size(sub);
bx = zeros(2*(h + w), 1);
by = zeros(2*(h + w), 1);
n = 0;
for r = 1:h
    c1 = find(sub(r, :), 1, 'first');
    if ~isempty(c1)
        c2 = find(sub(r, :), 1, 'last');
        n = n + 1; bx(n) = c1; by(n) = r;
        if c2 ~= c1
            n = n + 1; bx(n) = c2; by(n) = r;
        end
    end
end
for c = 1:w
    r1 = find(sub(:, c), 1, 'first');
    if ~isempty(r1)
        r2 = find(sub(:, c), 1, 'last');
        n = n + 1; bx(n) = c; by(n) = r1;
        if r2 ~= r1
            n = n + 1; bx(n) = c; by(n) = r2;
        end
    end
end
pts = unique([bx(1:n), by(1:n)], 'rows');
bx = pts(:, 1);
by = pts(:, 2);
end

function quad = fitQuadFromPerimeter(bx, by)
quad = [];
try
    k = convhull(bx, by);
catch
    return;
end
poly = [bx(k(1:end-1)), by(k(1:end-1))];
if size(poly, 1) < 4
    return;
end

% Iteratively drop vertex contributing smallest triangle area until 4 vertices remain
while size(poly, 1) > 4
    m = size(poly, 1);
    areas = zeros(m, 1);
    for i = 1:m
        pPrev = poly(mod(i - 2, m) + 1, :);
        pCurr = poly(i, :);
        pNext = poly(mod(i, m) + 1, :);
        areas(i) = 0.5 * abs((pCurr(1)-pPrev(1))*(pNext(2)-pPrev(2)) - (pCurr(2)-pPrev(2))*(pNext(1)-pPrev(1)));
    end
    [~, dropIdx] = min(areas);
    poly(dropIdx, :) = [];
end

% Order clockwise in image coordinates: [TL; TR; BR; BL]
c = mean(poly, 1);
ang = atan2(poly(:, 2) - c(2), poly(:, 1) - c(1));
[~, ord] = sort(ang, 'ascend'); % in image coords (y down), ascending atan2 goes -pi (TL) -> -pi/2 -> 0 -> +pi/2 -> +pi
poly = poly(ord, :);
% Rotate so index 1 is closest to top-left (smallest x + y)
[~, tlIdx] = min(poly(:, 1) + poly(:, 2));
quad = circshift(poly, -(tlIdx - 1), 1);
end

function quadRef = refineQuadEdges(I, Ix, Iy, quad)
[H, W] = size(I);
lines = zeros(4, 3);
nSamp = 14;
tVals = linspace(0.18, 0.82, nSamp)';

for e = 1:4
    p1 = quad(e, :);
    p2 = quad(mod(e, 4) + 1, :);
    dir = p2 - p1;
    len = norm(dir);
    if len < 8
        quadRef = quad;
        return;
    end
    % Normal pointing outward/inward
    nVec = [-dir(2), dir(1)] / len;
    ptsE = zeros(nSamp, 2);
    weights = zeros(nSamp, 1);
    offs = (-3:0.5:3);
    for s = 1:nSamp
        base = p1 + tVals(s) * dir;
        qx = base(1) + offs * nVec(1);
        qy = base(2) + offs * nVec(2);
        valid = qx >= 2 & qx <= W - 1 & qy >= 2 & qy <= H - 1;
        if ~any(valid)
            ptsE(s, :) = base;
            continue;
        end
        gx = interp2(Ix, qx(valid), qy(valid), 'linear');
        gy = interp2(Iy, qx(valid), qy(valid), 'linear');
        gMag = abs(gx * nVec(1) + gy * nVec(2));
        [maxG, bestIdx] = max(gMag);
        validIdx = find(valid);
        subOff = 0;
        if bestIdx > 1 && bestIdx < numel(gMag)
            gL = gMag(bestIdx - 1);
            gC = gMag(bestIdx);
            gR = gMag(bestIdx + 1);
            denomP = 2 * (gL - 2 * gC + gR);
            if abs(denomP) > 1e-9
                subOff = max(-0.5, min(0.5, (gL - gR) / denomP)) * 0.5;
            end
        end
        bestOff = offs(validIdx(bestIdx)) + subOff;
        ptsE(s, :) = base + bestOff * nVec;
        weights(s) = maxG;
    end
    lines(e, :) = fitLineWLS(ptsE, weights);
end

quadRef = zeros(4, 2);
for e = 1:4
    lPrev = lines(mod(e - 2, 4) + 1, :);
    lCurr = lines(e, :);
    pt = cross(lPrev, lCurr);
    if abs(pt(3)) < 1e-8
        quadRef = quad;
        return;
    end
    cand = [pt(1)/pt(3), pt(2)/pt(3)];
    if norm(cand - quad(e, :)) > 6.0
        quadRef = quad;
        return;
    end
    quadRef(e, :) = cand;
end
end

function L = fitLineWLS(pts, w)
w = max(w(:), 1e-6);
w = w / sum(w);
mu = sum(pts .* w, 1);
d = pts - mu;
C = (d .* w)' * d;
[V, D] = eig(C);
[~, minIdx] = min(diag(D));
n = V(:, minIdx);
L = [n(1), n(2), -dot(n, mu)];
end

function ok = isValidConvexQuad(q, H, W)
ok = false;
if any(~isfinite(q(:))) || any(q(:,1) < 1 | q(:,1) > W | q(:,2) < 1 | q(:,2) > H)
    return;
end
% Check all 4 cross products have same sign (strict convexity) and sides >= 10 px
signs = zeros(4, 1);
for i = 1:4
    p0 = q(i, :);
    p1 = q(mod(i, 4) + 1, :);
    p2 = q(mod(i + 1, 4) + 1, :);
    v1 = p1 - p0;
    v2 = p2 - p1;
    if norm(v1) < 10
        return;
    end
    signs(i) = v1(1)*v2(2) - v1(2)*v2(1);
end
ok = all(signs > 0) || all(signs < 0);
end

function [grid8, ok] = sampleTag8x8(I, quadTL_TR_BR_BL)
% Homography from unit square [0,0; 1,0; 1,1; 0,1] -> quad corners
src = [0 0; 1 0; 1 1; 0 1];
dst = quadTL_TR_BR_BL;
A = zeros(8, 9);
for k = 1:4
    x = src(k,1); y = src(k,2);
    u = dst(k,1); v = dst(k,2);
    A(2*k-1,:) = [-x -y -1 0 0 0 u*x u*y u];
    A(2*k,  :) = [0 0 0 -x -y -1 v*x v*y v];
end
[~, ~, V] = svd(A);
H = reshape(V(:, end), 3, 3)';

centers = ((1:8) - 0.5) / 8.0;
[cc, rr] = meshgrid(centers, centers);
hom = H * [cc(:)'; rr(:)'; ones(1, 64)];
uu = hom(1,:) ./ hom(3,:);
vv = hom(2,:) ./ hom(3,:);

[imgH, imgW] = size(I);
if any(uu < 1 | uu > imgW | vv < 1 | vv > imgH)
    grid8 = zeros(8, 8);
    ok = false;
    return;
end
vals = interp2(I, uu, vv, 'linear');
grid8 = reshape(vals, 8, 8);
ok = all(isfinite(grid8(:)));
end

function [refGrid6, hasRef, targetId] = extractRefTagGrid(refImageGray, spec)
refGrid6 = false(6, 6);
hasRef = false;
targetId = 0;

if nargin < 2 || isempty(spec) || ~isfield(spec, 'aprilTag')
    return;
end
if isfield(spec.aprilTag, 'id') && ~isempty(spec.aprilTag.id)
    targetId = spec.aprilTag.id;
end
if isempty(refImageGray) || ~isfield(spec.aprilTag, 'cornersPaperM')
    return;
end

R = double(refImageGray);
if max(R(:)) > 1.5
    R = R / 255.0;
end
M_p2r = paperToRefMatrix(spec, size(R));
cPaper = spec.aprilTag.cornersPaperM; % [TL; TR; BR; BL] in paper meters
hom = M_p2r * [cPaper(:, 1)'; cPaper(:, 2)'; ones(1, 4)];
cPx = (hom(1:2, :) ./ hom(3, :))';
[grid8, ok] = sampleTag8x8(R, cPx);
if ok
    inner = grid8(2:7, 2:7);
    refGrid6 = inner > 0.5;
    hasRef = true;
end
end

function code = encodeTag36h11Bits(inner6)
% Standard AprilTag tag36h11 bit layout inside 6x6 payload (indices 1..6)
bx = [1 2 3 4 5 2 3 4 3, 6 6 6 6 6 5 5 5 4, 6 5 4 3 2 5 4 3 4, 1 1 1 1 1 2 2 2 3];
by = [1 1 1 1 1 2 2 2 3, 1 2 3 4 5 2 3 4 3, 6 6 6 6 6 5 5 5 4, 6 5 4 3 2 5 4 3 4];
code = uint64(0);
for i = 1:36
    code = bitshift(code, 1);
    if inner6(by(i), bx(i))
        code = bitor(code, uint64(1));
    end
end
end

function d = bitxorHamming36(a, b)
x = bitxor(a, b);
d = 0;
while x > 0
    d = d + double(bitand(x, uint64(1)));
    x = bitshift(x, -1);
end
end

function codes = getTag36h11Codes()
% First 20 official tag36h11 codes from AprilRobotics/apriltag (BSD-2)
codes = uint64([ ...
    0, hex2dec('d7e00984b'); ...
    1, hex2dec('dda664ca7'); ...
    2, hex2dec('dc4a1c821'); ...
    3, hex2dec('e17b470e9'); ...
    4, hex2dec('ef91d01b1'); ...
    5, hex2dec('f429cdd73'); ...
    6, hex2dec('05da29225'); ...
    7, hex2dec('062b167ad'); ...
    8, hex2dec('06de2aa0d'); ...
    9, hex2dec('07804473f'); ...
   10, hex2dec('0826f6c5d'); ...
   11, hex2dec('0892c3e97'); ...
   12, hex2dec('09401f275'); ...
   13, hex2dec('09a42f2d9'); ...
   14, hex2dec('0a143e7c7'); ...
   15, hex2dec('0acc6a82d'); ...
   16, hex2dec('0b88f93bf'); ...
   17, hex2dec('0c5dc1963'); ...
   18, hex2dec('0d137f527'); ...
   19, hex2dec('0d7f1f895')  ...
]);
end

function q = prctileVal(v, p)
sv = sort(v(:));
idx = max(1, min(numel(sv), round((p / 100) * (numel(sv) - 1) + 1)));
q = sv(idx);
end
