function stats = extractRegionsCV(bw, minAreaPx)
%EXTRACTREGIONSCV Connected-component region properties with pure-MATLAB fallback.
%   stats = extractRegionsCV(bw, minAreaPx) returns a struct array with
%   fields: Area, Centroid, BoundingBox, MajorAxisLength, MinorAxisLength,
%   Orientation, PixelIdxList.

bw = logical(bw);
if nargin < 2 || isempty(minAreaPx)
    minAreaPx = 1;
end

if ~any(bw(:))
    stats = emptyStatsStruct();
    return;
end

if license('test', 'Image_Toolbox') == 1
    cc = bwconncomp(bw, 8);
    if cc.NumObjects == 0
        stats = emptyStatsStruct();
        return;
    end
    raw = regionprops(cc, 'Area', 'Centroid', 'BoundingBox', ...
        'MajorAxisLength', 'MinorAxisLength', 'Orientation', 'PixelIdxList');
    keep = [raw.Area] >= minAreaPx;
    stats = raw(keep);
    if isempty(stats)
        stats = emptyStatsStruct();
    end
    return;
end

% Pure-MATLAB 8-connected components using run-length / union-find labeling
[H, W] = size(bw);
labels = labelConnected8(bw);
maxLbl = max(labels(:));
if maxLbl == 0
    stats = emptyStatsStruct();
    return;
end

fgIdx = find(labels > 0);
fgLbl = labels(fgIdx);

% Group pixel indices by label
[sortedLbl, order] = sort(fgLbl);
sortedIdx = fgIdx(order);
boundaries = [1; find(diff(sortedLbl) ~= 0) + 1; numel(sortedLbl) + 1];

nComp = numel(boundaries) - 1;
stats = repmat(emptyStatsStruct(), nComp, 1);
outCount = 0;

for c = 1:nComp
    i1 = boundaries(c);
    i2 = boundaries(c+1) - 1;
    area = i2 - i1 + 1;
    if area < minAreaPx
        continue;
    end

    pixIdx = sortedIdx(i1:i2);
    [rows, cols] = ind2sub([H, W], pixIdx);

    cx = mean(cols);
    cy = mean(rows);
    minC = min(cols);
    maxC = max(cols);
    minR = min(rows);
    maxR = max(rows);
    bbox = [minC - 0.5, minR - 0.5, maxC - minC + 1, maxR - minR + 1];

    % Second central moments matching regionprops ellipse convention
    dx = cols - cx;
    dy = rows - cy;
    uxx = mean(dx.^2) + 1/12;
    uyy = mean(dy.^2) + 1/12;
    uxy = mean(dx .* dy);

    common = sqrt((uxx - uyy)^2 + 4 * uxy^2);
    majorLen = 2 * sqrt(2) * sqrt(max(0, uxx + uyy + common));
    minorLen = 2 * sqrt(2) * sqrt(max(0, uxx + uyy - common));

    if uxx > uyy
        num = uyy - uxx + common;
        den = 2 * uxy;
    else
        num = 2 * uxy;
        den = uxx - uyy + common;
    end
    if abs(num) < 1e-12 && abs(den) < 1e-12
        orientDeg = 0;
    else
        orientDeg = atan2d(num, den);
    end
    % Wrap to (-90, 90]
    if orientDeg > 90
        orientDeg = orientDeg - 180;
    elseif orientDeg <= -90
        orientDeg = orientDeg + 180;
    end

    outCount = outCount + 1;
    stats(outCount).Area = area;
    stats(outCount).Centroid = [cx, cy];
    stats(outCount).BoundingBox = bbox;
    stats(outCount).MajorAxisLength = majorLen;
    stats(outCount).MinorAxisLength = minorLen;
    stats(outCount).Orientation = orientDeg;
    stats(outCount).PixelIdxList = pixIdx;
end

if outCount == 0
    stats = emptyStatsStruct();
else
    stats = stats(1:outCount);
end
end

function s = emptyStatsStruct()
s = struct('Area', {}, 'Centroid', {}, 'BoundingBox', {}, ...
    'MajorAxisLength', {}, 'MinorAxisLength', {}, ...
    'Orientation', {}, 'PixelIdxList', {});
end

function labels = labelConnected8(bw)
% Fast run-based two-pass 8-connected components labeling (column-major).
[H, W] = size(bw);
labels = zeros(H, W, 'int32');

% Find vertical foreground runs per column
bwPad = [false(1, W); bw; false(1, W)];
d = diff(int8(bwPad), 1, 1);
runStarts = find(d == 1);
runEnds = find(d == -1) - 1;
if isempty(runStarts)
    return;
end

[rStart, cStart] = ind2sub([H + 1, W], runStarts);
[rEnd, ~] = ind2sub([H + 1, W], runEnds);
nRuns = numel(rStart);
parent = int32(1:nRuns);

% Index runs per column
colRunStart = zeros(W, 1, 'int32');
colRunEnd = zeros(W, 1, 'int32');
for k = 1:nRuns
    col = cStart(k);
    if colRunStart(col) == 0
        colRunStart(col) = k;
    end
    colRunEnd(col) = k;
end

% Union adjacent runs between column c-1 and column c (8-connected)
for col = 2:W
    if colRunStart(col) == 0 || colRunStart(col - 1) == 0
        continue;
    end
    i = colRunStart(col - 1);
    iMax = colRunEnd(col - 1);
    j = colRunStart(col);
    jMax = colRunEnd(col);
    while i <= iMax && j <= jMax
        % 8-connected overlap if rStart(i) <= rEnd(j)+1 and rStart(j) <= rEnd(i)+1
        if rStart(i) <= rEnd(j) + 1 && rStart(j) <= rEnd(i) + 1
            % Union i and j
            ri = i;
            while parent(ri) ~= ri
                parent(ri) = parent(parent(ri));
                ri = parent(ri);
            end
            rj = j;
            while parent(rj) ~= rj
                parent(rj) = parent(parent(rj));
                rj = parent(rj);
            end
            if ri ~= rj
                if ri < rj
                    parent(rj) = ri;
                else
                    parent(ri) = rj;
                end
            end
        end
        if rEnd(i) < rEnd(j)
            i = i + 1;
        else
            j = j + 1;
        end
    end
end

% Flatten parent pointers and assign compact labels
rootMap = zeros(nRuns, 1, 'int32');
nextLbl = int32(0);
runLbl = zeros(nRuns, 1, 'int32');
for k = 1:nRuns
    r = k;
    while parent(r) ~= r
        r = parent(r);
    end
    parent(k) = r;
    if rootMap(r) == 0
        nextLbl = nextLbl + 1;
        rootMap(r) = nextLbl;
    end
    runLbl(k) = rootMap(r);
end

% Paint labels into matrix
for k = 1:nRuns
    labels(rStart(k):rEnd(k), cStart(k)) = runLbl(k);
end
end
