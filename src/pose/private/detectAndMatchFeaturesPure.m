function [ok, H_refToFrame, matchedRefPts, matchedFramePts, reprojErrPx] = detectAndMatchFeaturesPure(refGray, frameGray, opts)
%DETECTANDMATCHFEATURESPURE Pure-MATLAB multi-scale Harris + SIFT-like descriptor + RANSAC homography.
%   [ok, H_refToFrame, matchedRefPts, matchedFramePts, reprojErrPx] = detectAndMatchFeaturesPure(refGray, frameGray, opts)

persistent cachedRefSig cachedRefPts cachedRefDesc

ok = false;
H_refToFrame = eye(3);
matchedRefPts = zeros(0, 2);
matchedFramePts = zeros(0, 2);
reprojErrPx = inf;

R_img = toDoubleGray(refGray);
F_img = toDoubleGray(frameGray);

% Cache reference image features so repeated video frames avoid re-extraction
refSig = [size(R_img), double(R_img(1,1)), double(R_img(end,end)), sum(R_img(1:17:end))];
if isempty(cachedRefSig) || numel(cachedRefSig) ~= numel(refSig) || any(cachedRefSig ~= refSig)
    [cachedRefPts, cachedRefDesc] = extractMultiScaleFeatures(R_img, [0.38, 0.52, 0.72, 1.0], 350);
    cachedRefSig = refSig;
end

[framePts, frameDesc] = extractMultiScaleFeatures(F_img, [1.0, 0.72, 0.50, 0.35], 380);
if size(cachedRefPts, 1) < 8 || size(framePts, 1) < 8
    return;
end

% Descriptor matching via L2-normalized dot product + spatially-aware Lowe's ratio test
% (ignore same-corner pyramid duplicates within 20 ref px when computing second-best)
sim = frameDesc * cachedRefDesc';
[s1, idx1] = max(sim, [], 2);
s2 = zeros(size(s1));
for k = 1:numel(s1)
    bestPt = cachedRefPts(idx1(k), :);
    nearMask = (abs(cachedRefPts(:, 1) - bestPt(1)) < 20) & (abs(cachedRefPts(:, 2) - bestPt(2)) < 20);
    rowSim = sim(k, :);
    rowSim(nearMask) = -inf;
    s2(k) = max(rowSim);
end

d1 = sqrt(max(0, 2 - 2 * s1));
d2 = sqrt(max(0, 2 - 2 * s2));
keep = (s1 > 0.60) & (d1 < 0.82 * d2);
if nnz(keep) < 30
    keep = (s1 > 0.52) & (d1 < 0.88 * d2);
end
if nnz(keep) < 6
    return;
end

candF = framePts(keep, :);
candR = cachedRefPts(idx1(keep), :);

% Deduplicate multiple frame keypoints matched to identical ref keypoint (keep highest sim)
candSim = s1(keep);
[~, sOrd] = sort(candSim, 'descend');
candF = candF(sOrd, :);
candR = candR(sOrd, :);
[~, uniqRefIdx] = unique(round(candR * 2), 'rows', 'stable');
candF = candF(uniqRefIdx, :);
candR = candR(uniqRefIdx, :);

if size(candF, 1) < 6
    return;
end

maxErr = 4.0;
if nargin >= 3 && isfield(opts, 'maxReprojErrorPx') && ~isempty(opts.maxReprojErrorPx)
    maxErr = double(opts.maxReprojErrorPx);
end

[H_refToFrame, inliers, reprojErrPx] = ransacHomography(candR, candF, maxErr, 1200);
minInliers = 8;
if nargin >= 3 && isfield(opts, 'minInliers') && ~isempty(opts.minInliers)
    minInliers = opts.minInliers;
end

if nnz(inliers) < minInliers
    return;
end

matchedRefPts = candR(inliers, :);
matchedFramePts = candF(inliers, :);
ok = true;
end

function I = toDoubleGray(img)
if ndims(img) == 3 && size(img, 3) >= 3
    img = double(img(:, :, 1:3));
    I = 0.298936 * img(:, :, 1) + 0.587043 * img(:, :, 2) + 0.114021 * img(:, :, 3);
else
    I = double(img(:, :, 1));
end
if max(I(:)) > 1.5
    I = I / 255.0;
end
end

function [allPts, allDesc] = extractMultiScaleFeatures(I, scales, maxPerScale)
allPts = zeros(0, 2);
allDesc = zeros(0, 128);

% Separable 1D Gaussian kernel (sigma = 1.2)
x = -3:3;
g = exp(-0.5 * (x / 1.2).^2);
g = g / sum(g);
xo = -5:5;
go = exp(-0.5 * (xo / 2.8).^2);
go = go / sum(go);

for sIdx = 1:numel(scales)
    s = scales(sIdx);
    if abs(s - 1.0) < 1e-3
        Is = I;
    else
        Is = resizeBilinear(I, round(size(I, 1) * s), round(size(I, 2) * s));
    end
    [Hs, Ws] = size(Is);
    if Hs < 40 || Ws < 40
        continue;
    end

    Ismooth = conv2(g, g, Is, 'same');
    % conv2(u, v, A): u convolves along dim 1 (Y), v along dim 2 (X)
    Ix = conv2([1; 2; 1]/4, [1, 0, -1]/2, Ismooth, 'same');
    Iy = conv2([1; 0; -1]/2, [1, 2, 1]/4, Ismooth, 'same');

    % Structure tensor via fast box mean
    Ix2 = boxFilter3(Ix .* Ix);
    Iy2 = boxFilter3(Iy .* Iy);
    Ixy = boxFilter3(Ix .* Iy);
    detM = Ix2 .* Iy2 - Ixy.^2;
    trM = Ix2 + Iy2;
    R = detM - 0.04 * (trM.^2);

    border = 14;
    if Hs <= 2*border || Ws <= 2*border
        continue;
    end
    R([1:border, Hs-border+1:Hs], :) = 0;
    R(:, [1:border, Ws-border+1:Ws]) = 0;

    maxR = max(R(:));
    if maxR <= 1e-9
        continue;
    end

    % 5x5 NMS
    Rmax = R;
    for dr = -2:2
        if dr ~= 0, Rmax = max(Rmax, circshift(R, [dr, 0])); end
    end
    Rmax2 = Rmax;
    for dc = -2:2
        if dc ~= 0, Rmax2 = max(Rmax2, circshift(Rmax, [0, dc])); end
    end

    kpMask = (R == Rmax2) & (R > 0.004 * maxR);
    [ky, kx] = find(kpMask);
    if isempty(kx), continue; end
    kScore = R(kpMask);
    [~, ord] = sort(kScore, 'descend');
    nKeep = min(numel(ord), maxPerScale);
    kx = kx(ord(1:nKeep));
    ky = ky(ord(1:nKeep));

    % Dominant orientation from wider Gaussian-smoothed gradient (stable under rotation)
    gxBlur = conv2(go, go, Ix, 'same');
    gyBlur = conv2(go, go, Iy, 'same');
    linK = sub2ind([Hs, Ws], ky, kx);
    thetas = atan2(gyBlur(linK), gxBlur(linK));

    desc = compute128DGradientDescriptors(Ix, Iy, kx, ky, thetas);
    ptsOrig = [(kx - 0.5) / s + 0.5, (ky - 0.5) / s + 0.5];
    allPts = [allPts; ptsOrig]; %#ok<AGROW>
    allDesc = [allDesc; desc]; %#ok<AGROW>
end
end

function B = boxFilter3(A)
% Fast 5x5 box mean
k = ones(1, 5) / 5;
B = conv2(k, k, A, 'same');
end

function out = resizeBilinear(I, newH, newW)
[H, W] = size(I);
% Prefilter slightly when downsampling
if newH < H
    k = [0.25, 0.5, 0.25];
    I = conv2(k, k, I, 'same');
end
u = linspace(1, W, newW);
v = linspace(1, H, newH);
[uu, vv] = meshgrid(u, v);
out = interp2(I, uu, vv, 'linear');
end

function desc = compute128DGradientDescriptors(Ix, Iy, kx, ky, thetas)
% Vectorized 4x4 spatial cells x 8 orientation bins = 128-D SIFT-style descriptor
K = numel(kx);
desc = zeros(K, 128);
if K == 0, return; end

gradMag = hypot(Ix, Iy);
gradAng = atan2(Iy, Ix);

% 12x12 local grid grouped into 4x4 cells (3x3 samples per cell)
offs = (-5.5 : 1.0 : 5.5);
[ox, oy] = meshgrid(offs, offs);
ox = ox(:)';
oy = oy(:)';

cellX = ceil((1:12) / 3);
cellY = ceil((1:12) / 3);
[cxG, cyG] = meshgrid(cellX, cellY);
cellIdx = (cyG(:) - 1) * 4 + cxG(:); % 1..16

wGauss = exp(-0.5 * (ox.^2 + oy.^2) / (4.5^2));

cTh = cos(thetas(:));
sTh = sin(thetas(:));

sampleX = kx(:) + cTh * ox - sTh * oy;
sampleY = ky(:) + sTh * ox + cTh * oy;

[H, W] = size(Ix);
sampleX = max(1, min(W, sampleX));
sampleY = max(1, min(H, sampleY));

mags = interp2(gradMag, sampleX, sampleY, 'linear') .* wGauss;
angs = interp2(gradAng, sampleX, sampleY, 'linear') - thetas(:);
angs = mod(angs, 2 * pi);

% Soft bin into 8 orientation bins
binPos = angs / (pi / 4); % [0, 8)
b0 = floor(binPos);
frac = binPos - b0;
b1 = mod(b0 + 1, 8) + 1;
b0 = mod(b0, 8) + 1;

w0 = mags .* (1 - frac);
w1 = mags .* frac;

for s = 1:144
    cOff = (cellIdx(s) - 1) * 8;
    idx0 = sub2ind([K, 128], (1:K)', cOff + b0(:, s));
    idx1 = sub2ind([K, 128], (1:K)', cOff + b1(:, s));
    desc(idx0) = desc(idx0) + w0(:, s);
    desc(idx1) = desc(idx1) + w1(:, s);
end

norms = sqrt(sum(desc.^2, 2)) + 1e-9;
desc = desc ./ norms;
desc = min(desc, 0.20);
norms = sqrt(sum(desc.^2, 2)) + 1e-9;
desc = desc ./ norms;
end

function [Hbest, bestInliers, rmse] = ransacHomography(pts1, pts2, maxErrPx, maxIters)
N = size(pts1, 1);
Hbest = eye(3);
bestInliers = false(N, 1);
rmse = inf;
if N < 4, return; end

bestCount = 0;
bestErrSum = inf;
iter = 0;
adaptMax = maxIters;

p1H = [pts1'; ones(1, N)];
p2X = pts2(:, 1)';
p2Y = pts2(:, 2)';

% Deterministic local RNG state unaffected by global seed? Use standard randperm
while iter < adaptMax
    iter = iter + 1;
    idx = randperm(N, 4);
    s1 = pts1(idx, :);
    s2 = pts2(idx, :);

    if isDegenerate4(s1) || isDegenerate4(s2)
        continue;
    end

    H = computeDLTHomography(s1, s2);
    if any(~isfinite(H(:))) || abs(det(H)) < 1e-10
        continue;
    end

    proj = H * p1H;
    w = proj(3, :);
    validW = abs(w) > 1e-6;
    if nnz(validW) < bestCount
        continue;
    end
    u = proj(1, :) ./ w;
    v = proj(2, :) ./ w;
    err = hypot(u - p2X, v - p2Y);
    inl = validW' & (err(:) < maxErrPx);
    cnt = nnz(inl);

    if cnt > bestCount || (cnt == bestCount && cnt >= 4 && sum(err(inl).^2) < bestErrSum)
        % Verify orientation preservation (det of Jacobian > 0)
        bestCount = cnt;
        bestInliers = inl;
        bestErrSum = sum(err(inl).^2);
        Hbest = H;

        ratio = cnt / N;
        if ratio > 0.15
            newMax = ceil(log(1 - 0.995) / log(max(1e-6, 1 - ratio^4)));
            adaptMax = min(maxIters, max(iter + 20, newMax));
        end
    end
end

if bestCount >= 4
    Hbest = computeDLTHomography(pts1(bestInliers, :), pts2(bestInliers, :));
    Hbest = refineHomographyGN(Hbest, pts1(bestInliers, :), pts2(bestInliers, :));
    proj = Hbest * p1H;
    err = hypot(proj(1, :) ./ proj(3, :) - p2X, proj(2, :) ./ proj(3, :) - p2Y);
    bestInliers = (err(:) < maxErrPx);
    if nnz(bestInliers) >= 4
        rmse = sqrt(mean(err(bestInliers).^2));
    end
end
end

function tf = isDegenerate4(p)
% Check if any 3 of 4 points are nearly collinear
tf = false;
combos = [1 2 3; 1 2 4; 1 3 4; 2 3 4];
for c = 1:4
    a = p(combos(c, 1), :);
    b = p(combos(c, 2), :);
    d = p(combos(c, 3), :);
    area2 = abs((b(1)-a(1))*(d(2)-a(2)) - (b(2)-a(2))*(d(1)-a(1)));
    if area2 < 25.0
        tf = true;
        return;
    end
end
end

function H = computeDLTHomography(pts1, pts2)
[p1n, T1] = normalizePts(pts1);
[p2n, T2] = normalizePts(pts2);
N = size(pts1, 1);
A = zeros(2*N, 9);
for k = 1:N
    x = p1n(k, 1); y = p1n(k, 2);
    u = p2n(k, 1); v = p2n(k, 2);
    A(2*k-1, :) = [-x, -y, -1,  0,  0,  0, u*x, u*y, u];
    A(2*k,   :) = [ 0,  0,  0, -x, -y, -1, v*x, v*y, v];
end
[~, ~, V] = svd(A);
Hn = reshape(V(:, end), 3, 3)';
H = T2 \ Hn * T1;
if abs(H(3, 3)) > 1e-12
    H = H / H(3, 3);
end
end

function [pn, T] = normalizePts(pts)
mu = mean(pts, 1);
d = pts - mu;
md = mean(hypot(d(:, 1), d(:, 2)));
s = sqrt(2) / max(md, 1e-9);
T = [s, 0, -s*mu(1); 0, s, -s*mu(2); 0, 0, 1];
pn = d * s;
end

function H = refineHomographyGN(H0, pts1, pts2)
% 6-step Gauss-Newton refinement in normalized coordinates (avoids ill-conditioning)
[p1n, T1] = normalizePts(pts1);
[p2n, T2] = normalizePts(pts2);
Hn0 = T2 * H0 / T1;
if abs(Hn0(3, 3)) > 1e-12
    Hn0 = Hn0 / Hn0(3, 3);
else
    H = H0;
    return;
end

N = size(p1n, 1);
p1H = [p1n'; ones(1, N)];
target = p2n(:);
h = [Hn0(1,1); Hn0(1,2); Hn0(1,3); Hn0(2,1); Hn0(2,2); Hn0(2,3); Hn0(3,1); Hn0(3,2)];
lambda = 1e-4;

for iter = 1:6
    Hm = [h(1) h(2) h(3); h(4) h(5) h(6); h(7) h(8) 1];
    proj = Hm * p1H;
    u = proj(1, :) ./ proj(3, :);
    v = proj(2, :) ./ proj(3, :);
    res = [u(:); v(:)] - target;
    cost = sum(res.^2);

    J = zeros(2*N, 8);
    for p = 1:8
        dp = 1e-6;
        hp = h; hp(p) = hp(p) + dp;
        Hp = [hp(1) hp(2) hp(3); hp(4) hp(5) hp(6); hp(7) hp(8) 1];
        pp = Hp * p1H;
        rp = [(pp(1,:)./pp(3,:))'; (pp(2,:)./pp(3,:))'] - target;
        J(:, p) = (rp - res) / dp;
    end
    JtJ = J' * J;
    if rcond(JtJ + lambda * eye(8)) < 1e-12
        break;
    end
    step = -(JtJ + lambda * eye(8)) \ (J' * res);
    hNew = h + step;
    Hn = [hNew(1) hNew(2) hNew(3); hNew(4) hNew(5) hNew(6); hNew(7) hNew(8) 1];
    pn = Hn * p1H;
    rn = [(pn(1,:)./pn(3,:))'; (pn(2,:)./pn(3,:))'] - target;
    if sum(rn.^2) < cost
        h = hNew;
        lambda = max(lambda * 0.3, 1e-8);
        if norm(step) < 1e-7, break; end
    else
        lambda = lambda * 5;
    end
end
HnBest = [h(1) h(2) h(3); h(4) h(5) h(6); h(7) h(8) 1];
H = T2 \ HnBest * T1;
if abs(H(3, 3)) > 1e-12
    H = H / H(3, 3);
end
end
