function [intrinsics, camParams, reprojectionErrors] = estimateCameraParamsPure(imagePoints, worldPoints, imageSize, opts)
%ESTIMATECAMERAPARAMSPURE Pure-MATLAB Zhang planar camera calibration + LM refinement.
%   [intrinsics, camParams, reprojectionErrors] = estimateCameraParamsPure(imagePoints, worldPoints, imageSize, opts)
%   imagePoints: [N x 2 x M], worldPoints: [N x 2], imageSize: [H, W].

[N, ~, M] = size(imagePoints);
if M < 2
    error('calibrateFromCheckerboard:InsufficientViews', ...
        'At least 2 valid checkerboard views are required for calibration.');
end

% 1. Estimate normalized DLT homography for each view (world XY -> image uv)
Hs = zeros(3, 3, M);
for k = 1:M
    Hs(:, :, k) = computeNormalizedHomography(worldPoints, imagePoints(:, :, k));
end

% 2. Solve Zhang's V*b = 0 for intrinsic matrix K
V = zeros(2 * M, 6);
for k = 1:M
    H = Hs(:, :, k);
    V(2*k - 1, :) = zhangVij(H, 1, 2);
    V(2*k, :)     = zhangVij(H, 1, 1) - zhangVij(H, 2, 2);
end
[~, ~, Vsvd] = svd(V);
b = Vsvd(:, end);
% B = [B11 B12 B13; B12 B22 B23; B13 B23 B33]
B11 = b(1); B12 = b(2); B22 = b(3); B13 = b(4); B23 = b(5); B33 = b(6);

denom = B11 * B22 - B12^2;
cy = (B12 * B13 - B11 * B23) / denom;
lambda = B33 - (B13^2 + cy * (B12 * B13 - B11 * B23)) / B11;
if lambda / B11 < 0
    b = -b;
    B11 = b(1); B12 = b(2); B22 = b(3); B13 = b(4); B23 = b(5); B33 = b(6);
    cy = (B12 * B13 - B11 * B23) / denom;
    lambda = B33 - (B13^2 + cy * (B12 * B13 - B11 * B23)) / B11;
end
fx = sqrt(max(1e-6, lambda / B11));
fy = sqrt(max(1e-6, lambda * B11 / denom));
if opts.estimateSkew
    skew = -B12 * fx^2 * fy / lambda;
else
    skew = 0;
end
cx = skew * cy / fy - B13 * fx^2 / lambda;

% Fallback to reasonable center-image initialization if degenerate views occur
if ~isfinite(fx) || ~isfinite(fy) || fx < 50 || fy < 50 || fx > 20000 || fy > 20000
    fx = max(imageSize);
    fy = fx;
    cx = imageSize(2) / 2;
    cy = imageSize(1) / 2;
    skew = 0;
end

K0 = [fx, skew, cx; 0, fy, cy; 0, 0, 1];

% 3. Initial extrinsics per view
rvecs = zeros(3, M);
tvecs = zeros(3, M);
for k = 1:M
    [Rk, tk] = decomposeHomography(Hs(:, :, k), K0);
    rvecs(:, k) = rotMatToRodrigues(Rk);
    tvecs(:, k) = tk(:);
end

% 4. Nonlinear Levenberg-Marquardt refinement over [fx, fy, cx, cy, k1, k2, rvecs, tvecs]
nRad = min(2, opts.numRadialDistortionCoefficients);
theta = [fx; fy; cx; cy; zeros(nRad, 1); rvecs(:); tvecs(:)];
world3 = [worldPoints, zeros(N, 1)];

lambdaLM = 1e-3;
res = computeResiduals(theta, nRad, M, world3, imagePoints);
cost = sum(res.^2);
nP = numel(theta);

for iter = 1:40
    J = zeros(numel(res), nP);
    for p = 1:nP
        dp = max(1e-6, abs(theta(p)) * 1e-6);
        thP = theta;
        thP(p) = thP(p) + dp;
        J(:, p) = (computeResiduals(thP, nRad, M, world3, imagePoints) - res) / dp;
    end
    H_lm = J' * J;
    g_lm = J' * res;
    step = -(H_lm + lambdaLM * diag(max(diag(H_lm), 1e-6))) \ g_lm;
    thetaNew = theta + step;
    resNew = computeResiduals(thetaNew, nRad, M, world3, imagePoints);
    costNew = sum(resNew.^2);
    if costNew < cost
        relImpr = (cost - costNew) / max(cost, 1e-12);
        theta = thetaNew;
        res = resNew;
        cost = costNew;
        lambdaLM = max(lambdaLM * 0.3, 1e-9);
        if relImpr < 1e-9 || norm(step) < 1e-7
            break;
        end
    else
        lambdaLM = min(lambdaLM * 5.0, 1e6);
    end
end

fx = theta(1);
fy = theta(2);
cx = theta(3);
cy = theta(4);
radDist = [0, 0];
if nRad >= 1, radDist(1) = theta(5); end
if nRad >= 2, radDist(2) = theta(6); end

idx0 = 4 + nRad;
rvecsOpt = reshape(theta(idx0 + 1 : idx0 + 3*M), 3, M);
tvecsOpt = reshape(theta(idx0 + 3*M + 1 : idx0 + 6*M), 3, M);

rotMats = zeros(3, 3, M);
transVecs = zeros(M, 3);
reprojectionErrors = zeros(N, 2, M);
for k = 1:M
    Rk = rodriguesToRotMat(rvecsOpt(:, k));
    tk = tvecsOpt(:, k)';
    rotMats(:, :, k) = Rk;
    transVecs(k, :) = tk;
    projPts = projectPoints(world3, Rk, tk, fx, fy, cx, cy, radDist);
    reprojectionErrors(:, :, k) = imagePoints(:, :, k) - projPts;
end

intrinsics = makeIntrinsics([fx, fy], [cx, cy], imageSize, radDist, [0, 0], skew);
errNorms = sqrt(sum(reprojectionErrors.^2, 2));
camParams = struct( ...
    'Intrinsics', intrinsics, ...
    'RotationMatrices', rotMats, ...
    'TranslationVectors', transVecs, ...
    'ReprojectionErrors', reprojectionErrors, ...
    'MeanReprojectionError', mean(errNorms(:)), ...
    'NumPatterns', M, ...
    'WorldPoints', worldPoints, ...
    'WorldUnits', opts.worldUnits);
end

function res = computeResiduals(theta, nRad, M, world3, imagePoints)
fx = theta(1); fy = theta(2); cx = theta(3); cy = theta(4);
rad = [0, 0];
if nRad >= 1, rad(1) = theta(5); end
if nRad >= 2, rad(2) = theta(6); end
idx0 = 4 + nRad;
rvecs = reshape(theta(idx0 + 1 : idx0 + 3*M), 3, M);
tvecs = reshape(theta(idx0 + 3*M + 1 : idx0 + 6*M), 3, M);
N = size(world3, 1);
res = zeros(2 * N * M, 1);
pos = 1;
for k = 1:M
    Rk = rodriguesToRotMat(rvecs(:, k));
    proj = projectPoints(world3, Rk, tvecs(:, k)', fx, fy, cx, cy, rad);
    diff = proj - imagePoints(:, :, k);
    res(pos : pos + 2*N - 1) = diff(:);
    pos = pos + 2*N;
end
end

function uv = projectPoints(world3, R, t, fx, fy, cx, cy, rad)
P = world3 * R' + t;
z = P(:, 3);
z(abs(z) < 1e-9) = 1e-9;
xn = P(:, 1) ./ z;
yn = P(:, 2) ./ z;
r2 = xn.^2 + yn.^2;
distFactor = 1 + rad(1) * r2 + rad(2) * (r2.^2);
xd = xn .* distFactor;
yd = yn .* distFactor;
uv = [fx * xd + cx, fy * yd + cy];
end

function v = zhangVij(H, i, j)
hi = H(:, i);
hj = H(:, j);
v = [hi(1)*hj(1), hi(1)*hj(2)+hi(2)*hj(1), hi(2)*hj(2), ...
     hi(3)*hj(1)+hi(1)*hj(3), hi(3)*hj(2)+hi(2)*hj(3), hi(3)*hj(3)];
end

function H = computeNormalizedHomography(pts1, pts2)
[p1n, T1] = normalize2D(pts1);
[p2n, T2] = normalize2D(pts2);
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

function [pn, T] = normalize2D(pts)
mu = mean(pts, 1);
d = pts - mu;
meanDist = mean(sqrt(sum(d.^2, 2)));
s = sqrt(2) / max(meanDist, 1e-9);
T = [s, 0, -s*mu(1); 0, s, -s*mu(2); 0, 0, 1];
pn = d * s;
end

function [R, t] = decomposeHomography(H, K)
Hn = K \ H;
if Hn(3, 3) < 0
    Hn = -Hn;
end
h1 = Hn(:, 1);
h2 = Hn(:, 2);
h3 = Hn(:, 3);
s = 2 / (norm(h1) + norm(h2));
r1 = s * h1;
r2 = s * h2;
r3 = cross(r1, r2);
[U, ~, V] = svd([r1, r2, r3]);
R = U * diag([1, 1, det(U * V')]) * V';
t = (s * h3)';
end

function rvec = rotMatToRodrigues(R)
tr = max(-1, min(1, (trace(R) - 1) / 2));
theta = acos(tr);
if theta < 1e-8
    rvec = [0; 0; 0];
else
    w = [R(3,2)-R(2,3); R(1,3)-R(3,1); R(2,1)-R(1,2)] / (2 * sin(theta));
    rvec = theta * w;
end
end

function R = rodriguesToRotMat(rvec)
theta = norm(rvec);
if theta < 1e-10
    R = eye(3);
    return;
end
k = rvec / theta;
K = [0, -k(3), k(2); k(3), 0, -k(1); -k(2), k(1), 0];
R = eye(3) + sin(theta) * K + (1 - cos(theta)) * (K * K);
end
