function lines = detectLinesCV(bwEdge, varargin)
%DETECTLINESCV Hough transform + peak detection + segment extraction with IPT fallback.
%   lines = detectLinesCV(bwEdge, 'Theta', -90:0.5:89.5, 'NumPeaks', 40, ...
%                         'ThresholdRatio', 0.25, 'FillGap', 15, 'MinLength', 20)
%   Returns struct array with fields: point1, point2, theta, rho.

p = inputParser;
addParameter(p, 'Theta', -90:0.5:89.5);
addParameter(p, 'NumPeaks', 50);
addParameter(p, 'ThresholdRatio', 0.20);
addParameter(p, 'FillGap', 15);
addParameter(p, 'MinLength', 20);
addParameter(p, 'RhoResolution', 1);
addParameter(p, 'NHoodSize', []);
parse(p, varargin{:});
opt = p.Results;

bwEdge = logical(bwEdge);
if ~any(bwEdge(:))
    lines = struct('point1', {}, 'point2', {}, 'theta', {}, 'rho', {});
    return;
end

if license('test', 'Image_Toolbox') == 1
    [H, theta, rho] = hough(bwEdge, 'Theta', opt.Theta, 'RhoResolution', opt.RhoResolution);
    thresh = max(1, ceil(opt.ThresholdRatio * max(H(:))));
    if isempty(opt.NHoodSize)
        peaks = houghpeaks(H, opt.NumPeaks, 'Threshold', thresh);
    else
        peaks = houghpeaks(H, opt.NumPeaks, 'Threshold', thresh, 'NHoodSize', opt.NHoodSize);
    end
    if isempty(peaks)
        lines = struct('point1', {}, 'point2', {}, 'theta', {}, 'rho', {});
    else
        lines = houghlines(bwEdge, theta, rho, peaks, ...
            'FillGap', opt.FillGap, 'MinLength', opt.MinLength);
    end
    return;
end

% Pure-MATLAB Standard Hough Transform
theta = opt.Theta(:)';
[H_img, W_img] = size(bwEdge);
D = hypot(H_img - 1, W_img - 1);
rhoStep = opt.RhoResolution;
nRhoHalf = ceil(D / rhoStep);
rho = (-nRhoHalf:nRhoHalf) * rhoStep;
nRho = numel(rho);
nTheta = numel(theta);

[rows, cols] = find(bwEdge);
% Match IPT 0-based pixel coordinate convention for Hough equation
x0 = double(cols - 1);
y0 = double(rows - 1);

cosT = cosd(theta);
sinT = sind(theta);

% Accumulate in chunks to bound memory on large masks
H = zeros(nRho, nTheta);
chunkSize = 50000;
nPts = numel(x0);
for s = 1:chunkSize:nPts
    e = min(nPts, s + chunkSize - 1);
    rVals = x0(s:e) * cosT + y0(s:e) * sinT;
    rIdx = round(rVals / rhoStep) + nRhoHalf + 1;
    valid = rIdx >= 1 & rIdx <= nRho;
    for t = 1:nTheta
        vt = rIdx(valid(:, t), t);
        if ~isempty(vt)
            H(:, t) = H(:, t) + accumarray(vt, 1, [nRho, 1]);
        end
    end
end

% Peak detection with non-maximum suppression neighborhood
maxH = max(H(:));
if maxH == 0
    lines = struct('point1', {}, 'point2', {}, 'theta', {}, 'rho', {});
    return;
end
thresh = max(2, ceil(opt.ThresholdRatio * maxH));
if isempty(opt.NHoodSize)
    nhoodSize = 2 * floor(size(H) / 50) + 1;
    nhoodSize = max(nhoodSize, [5, 5]);
else
    nhoodSize = opt.NHoodSize;
end
halfR = floor(nhoodSize(1) / 2);
halfT = floor(nhoodSize(2) / 2);

Hwork = H;
peaks = zeros(opt.NumPeaks, 2);
nFound = 0;
while nFound < opt.NumPeaks
    [pkVal, linIdx] = max(Hwork(:));
    if pkVal < thresh
        break;
    end
    [rPk, tPk] = ind2sub(size(Hwork), linIdx);
    nFound = nFound + 1;
    peaks(nFound, :) = [rPk, tPk];

    rLo = max(1, rPk - halfR);
    rHi = min(nRho, rPk + halfR);
    tLo = tPk - halfT;
    tHi = tPk + halfT;
    Hwork(rLo:rHi, max(1, tLo):min(nTheta, tHi)) = 0;
    % Wrap around theta boundary (anti-symmetric in rho at +-90 deg)
    if tLo < 1
        wrapT = nTheta + (tLo:0);
        rAnti = max(1, min(nRho, (nRho + 1 - rHi):(nRho + 1 - rLo)));
        Hwork(rAnti, wrapT) = 0;
    end
    if tHi > nTheta
        wrapT = (nTheta+1:tHi) - nTheta;
        rAnti = max(1, min(nRho, (nRho + 1 - rHi):(nRho + 1 - rLo)));
        Hwork(rAnti, wrapT) = 0;
    end
end
peaks = peaks(1:nFound, :);

if isempty(peaks)
    lines = struct('point1', {}, 'point2', {}, 'theta', {}, 'rho', {});
    return;
end

% Extract line segments for each peak
linesCell = cell(nFound, 1);
lineCount = 0;
rhoTol = max(1.5, 1.5 * rhoStep);

for k = 1:nFound
    rVal = rho(peaks(k, 1));
    tVal = theta(peaks(k, 2));
    cT = cosd(tVal);
    sT = sind(tVal);

    dist = abs(x0 * cT + y0 * sT - rVal);
    onLine = find(dist <= rhoTol);
    if numel(onLine) < 2
        continue;
    end

    % Project onto unit tangent vector [-sT, cT]
    proj = -x0(onLine) * sT + y0(onLine) * cT;
    [projSorted, ord] = sort(proj);
    ptsSorted = [cols(onLine(ord)), rows(onLine(ord))];

    % Split into segments wherever gap > FillGap
    gaps = diff(projSorted);
    breakIdx = [0; find(gaps > opt.FillGap); numel(projSorted)];

    for b = 1:(numel(breakIdx) - 1)
        i1 = breakIdx(b) + 1;
        i2 = breakIdx(b + 1);
        if i2 <= i1
            continue;
        end
        p1 = double(ptsSorted(i1, :));
        p2 = double(ptsSorted(i2, :));
        segLen = hypot(p2(1) - p1(1), p2(2) - p1(2));
        if segLen >= opt.MinLength
            lineCount = lineCount + 1;
            linesCell{lineCount} = struct( ...
                'point1', p1, ...
                'point2', p2, ...
                'theta', tVal, ...
                'rho', rVal);
        end
    end
end

if lineCount == 0
    lines = struct('point1', {}, 'point2', {}, 'theta', {}, 'rho', {});
else
    lines = vertcat(linesCell{1:lineCount});
end
end
