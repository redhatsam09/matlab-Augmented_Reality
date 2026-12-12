function [corners, boardSize, ok] = detectCheckerboardCornersPure(imgGray, expectedBoardSize)
%DETECTCHECKERBOARDCORNERSPURE Pure-MATLAB checkerboard internal corner detector.
%   [corners, boardSize, ok] = detectCheckerboardCornersPure(imgGray, expectedBoardSize)
%   Detects saddle X-corners using Hessian determinant + cornerSubPix refinement,
%   then grows a 2D lattice to recover ordered [N x 2] image corners and boardSize.
%   expectedBoardSize (optional) is [numSquareRows, numSquareCols] (or [cornerRows, cornerCols]).

if nargin < 2
    expectedBoardSize = [];
end

corners = zeros(0, 2);
boardSize = [0, 0];
ok = false;

I = double(imgGray);
if max(I(:)) > 1.5
    I = I / 255.0;
end
[H, W] = size(I);

% Smooth image and compute second-order derivatives (Hessian) for saddle detection
sigma = 1.6;
halfW = ceil(3 * sigma);
x = -halfW:halfW;
g = exp(-0.5 * (x / sigma).^2);
g = g / sum(g);
dg = -(x / sigma^2) .* g;
d2g = ((x.^2 / sigma^4) - 1 / sigma^2) .* g;

% Note: conv2(u, v, I, 'same') applies u along dim 1 (Y) and v along dim 2 (X)
Is = conv2(g, g, I, 'same');
Ix = conv2(g, dg, I, 'same');
Iy = conv2(dg, g, I, 'same');
Ixx = conv2(g, d2g, I, 'same');
Iyy = conv2(d2g, g, I, 'same');
Ixy = conv2(dg, dg, I, 'same');

% Saddle response: at checkerboard X-corners det(Hessian) < 0 and |trace| is small
detH = Ixx .* Iyy - Ixy.^2;
traceH = Ixx + Iyy;
saddle = max(0, -detH - 0.15 * (traceH.^2));

% Suppress border artifacts
margin = max(6, round(min(H, W) * 0.02));
saddle([1:margin, H-margin+1:H], :) = 0;
saddle(:, [1:margin, W-margin+1:W]) = 0;

maxS = max(saddle(:));
if maxS <= 1e-10
    return;
end

% Non-maximum suppression in 7x7 window via separable 1D sliding max
nmsR = 3;
localMax = saddle;
for r = -nmsR:nmsR
    if r ~= 0
        shifted = circshift(saddle, [r, 0]);
        localMax = max(localMax, shifted);
    end
end
localMax2 = localMax;
for c = -nmsR:nmsR
    if c ~= 0
        shifted = circshift(localMax, [0, c]);
        localMax2 = max(localMax2, shifted);
    end
end

candMask = (saddle == localMax2) & (saddle > 0.08 * maxS);
[ys, xs] = find(candMask);
scores = saddle(candMask);
if numel(xs) < 6
    return;
end

% Keep top 250 strongest candidates
[~, order] = sort(scores, 'descend');
keepN = min(numel(order), 250);
xs = xs(order(1:keepN));
ys = ys(order(1:keepN));

% Sub-pixel refinement (gradient orthogonality / cornerSubPix)
pts = zeros(keepN, 2);
win = 4;
for k = 1:keepN
    px = xs(k);
    py = ys(k);
    for iter = 1:6
        cx = round(px);
        cy = round(py);
        if cx - win < 2 || cx + win > W - 1 || cy - win < 2 || cy + win > H - 1
            break;
        end
        [gxGrid, gyGrid] = meshgrid((cx-win):(cx+win), (cy-win):(cy+win));
        gxPatch = Ix(cy-win:cy+win, cx-win:cx+win);
        gyPatch = Iy(cy-win:cy+win, cx-win:cx+win);
        % Weight toward center
        wPatch = exp(-0.5 * (((gxGrid - px).^2 + (gyGrid - py).^2) / (win * 0.6)^2));
        gxV = gxPatch(:) .* wPatch(:);
        gyV = gyPatch(:) .* wPatch(:);
        A11 = sum(gxV .* gxPatch(:));
        A12 = sum(gxV .* gyPatch(:));
        A22 = sum(gyV .* gyPatch(:));
        M = [A11, A12; A12, A22];
        if rcond(M) < 1e-6
            break;
        end
        rhs = [sum(gxV .* (gxPatch(:) .* gxGrid(:) + gyPatch(:) .* gyGrid(:))); ...
               sum(gyV .* (gxPatch(:) .* gxGrid(:) + gyPatch(:) .* gyGrid(:)))];
        pNew = M \ rhs;
        if norm(pNew - [px; py]) > 2.0
            break;
        end
        px = pNew(1);
        py = pNew(2);
    end
    pts(k, :) = [px, py];
end

% Deduplicate points closer than 5 px
keepMask = true(size(pts, 1), 1);
for i = 1:size(pts, 1)
    if ~keepMask(i), continue; end
    d = hypot(pts(:, 1) - pts(i, 1), pts(:, 2) - pts(i, 2));
    d(1:i) = inf;
    keepMask(d < 5.0) = false;
end
pts = pts(keepMask, :);

% Filter out outer L-corners and edges using ChESS ring symmetry (period pi)
ang16 = (0:15) * (2 * pi / 16);
ringR = 5.0;
dxR = ringR * cos(ang16);
dyR = ringR * sin(ang16);
isXCorner = false(size(pts, 1), 1);
for i = 1:size(pts, 1)
    qx = pts(i, 1) + dxR;
    qy = pts(i, 2) + dyR;
    if any(qx < 2 | qx > W - 1 | qy < 2 | qy > H - 1)
        continue;
    end
    v = interp2(Is, qx, qy, 'linear');
    contrast = max(v) - min(v);
    if contrast < 0.08
        continue;
    end
    sumResp = sum(abs((v(1:4) + v(9:12)) - (v(5:8) + v(13:16))));
    diffResp = sum(abs(v(1:8) - v(9:16)));
    % At a true X-corner, opposite samples match (diffResp ~ 0) and 90-deg shifted pairs differ
    if (sumResp - diffResp) > 1.2 * contrast
        isXCorner(i) = true;
    end
end
pts = pts(isXCorner, :);
if size(pts, 1) < 6
    return;
end

% Grow 2D grid from central candidate
medPt = median(pts, 1);
[~, seedIdx] = min(sum((pts - medPt).^2, 2));

% Find two nearly-orthogonal lattice basis vectors from seed neighbors
dSeed = hypot(pts(:, 1) - pts(seedIdx, 1), pts(:, 2) - pts(seedIdx, 2));
dSeed(seedIdx) = inf;
[~, nnOrder] = sort(dSeed, 'ascend');
p0 = pts(seedIdx, :);

v1 = pts(nnOrder(1), :) - p0;
len1 = norm(v1);
if len1 < 8
    return;
end

v2 = [];
for m = 2:min(8, numel(nnOrder))
    candV = pts(nnOrder(m), :) - p0;
    lenC = norm(candV);
    if lenC < 0.55 * len1 || lenC > 1.85 * len1
        continue;
    end
    cosAng = abs(dot(v1, candV)) / (len1 * lenC);
    if cosAng < 0.55
        v2 = candV;
        break;
    end
end
if isempty(v2)
    return;
end

% Ensure right-handed screen basis: v1 roughly +x, v2 roughly +y
if abs(v1(1)) < abs(v2(1))
    tmp = v1; v1 = v2; v2 = tmp;
end
if v1(1) < 0, v1 = -v1; end
if v2(2) < 0, v2 = -v2; end

% BFS lattice growth with local step adaptation
maxGrid = 40;
gridIdx = zeros(2*maxGrid+1, 2*maxGrid+1);
off = maxGrid + 1;
gridIdx(off, off) = seedIdx;
visited = false(size(pts, 1), 1);
visited(seedIdx) = true;

queue = [0, 0];
qHead = 1;
dirs = [1 0; -1 0; 0 1; 0 -1];
tolRatio = 0.35;

while qHead <= size(queue, 1)
    gi = queue(qHead, 1);
    gj = queue(qHead, 2);
    qHead = qHead + 1;
    currIdx = gridIdx(off + gi, off + gj);
    currPt = pts(currIdx, :);

    for dIdx = 1:4
        di = dirs(dIdx, 1);
        dj = dirs(dIdx, 2);
        ni = gi + di;
        nj = gj + dj;
        if abs(ni) > maxGrid || abs(nj) > maxGrid
            continue;
        end
        if gridIdx(off + ni, off + nj) ~= 0
            continue;
        end

        % Estimate local step from already-placed opposite neighbor if available
        prevI = gi - di;
        prevJ = gj - dj;
        if abs(prevI) <= maxGrid && abs(prevJ) <= maxGrid && gridIdx(off + prevI, off + prevJ) ~= 0
            step = currPt - pts(gridIdx(off + prevI, off + prevJ), :);
        else
            step = di * v1 + dj * v2;
        end
        predPt = currPt + step;
        dists = hypot(pts(:, 1) - predPt(1), pts(:, 2) - predPt(2));
        dists(visited) = inf;
        [minD, bestPt] = min(dists);
        if minD < tolRatio * norm(step)
            gridIdx(off + ni, off + nj) = bestPt;
            visited(bestPt) = true;
            queue(end+1, :) = [ni, nj]; %#ok<AGROW>
        end
    end
end

[rOccupied, cOccupied] = find(gridIdx > 0);
if numel(rOccupied) < 6
    return;
end

rMin = min(rOccupied); rMax = max(rOccupied);
cMin = min(cOccupied); cMax = max(cOccupied);
subGrid = gridIdx(rMin:rMax, cMin:cMax);

% Trim incomplete outer border rows/cols if spurious edge points appeared
while size(subGrid, 1) > 2 && nnz(subGrid(1, :)) < 0.7 * size(subGrid, 2)
    subGrid(1, :) = [];
end
while size(subGrid, 1) > 2 && nnz(subGrid(end, :)) < 0.7 * size(subGrid, 2)
    subGrid(end, :) = [];
end
while size(subGrid, 2) > 2 && nnz(subGrid(:, 1)) < 0.7 * size(subGrid, 1)
    subGrid(:, 1) = [];
end
while size(subGrid, 2) > 2 && nnz(subGrid(:, end)) < 0.7 * size(subGrid, 1)
    subGrid(:, end) = [];
end

if any(subGrid(:) == 0)
    return;
end

[nCornerCols, nCornerRows] = size(subGrid); % note: i (dim1) runs along v1 (+x), j (dim2) along v2 (+y)
% Re-orient so output matches MATLAB detectCheckerboardPoints:
% [nRows, nCols] where dim1 is Y-rows, dim2 is X-cols, ordered column-major (Y fastest)
corners = zeros(nCornerRows * nCornerCols, 2);
idx = 1;
for c = 1:nCornerCols
    for r = 1:nCornerRows
        corners(idx, :) = pts(subGrid(c, r), :);
        idx = idx + 1;
    end
end
boardSize = [nCornerRows + 1, nCornerCols + 1];

if ~isempty(expectedBoardSize)
    expC = expectedBoardSize - 1;
    if isequal([nCornerRows, nCornerCols], expC)
        ok = true;
    elseif isequal([nCornerCols, nCornerRows], expC)
        % Transpose lattice to match requested orientation
        subT = subGrid';
        corners = zeros(nCornerRows * nCornerCols, 2);
        idx = 1;
        for c = 1:size(subT, 1)
            for r = 1:size(subT, 2)
                corners(idx, :) = pts(subT(c, r), :);
                idx = idx + 1;
            end
        end
        boardSize = expectedBoardSize;
        ok = true;
    else
        ok = (nCornerRows >= 3 && nCornerCols >= 3);
    end
else
    ok = (nCornerRows >= 3 && nCornerCols >= 3);
end
end
