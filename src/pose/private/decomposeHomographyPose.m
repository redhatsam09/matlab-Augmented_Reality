function [R, t, reprojErrPx] = decomposeHomographyPose(H_paperToFrame, intrinsics, paperPts2D, imgPts2D)
%DECOMPOSEHOMOGRAPHYPOSE Decompose planar homography (paper Z=0 -> image) into rigid pose and refine.
%   [R, t, reprojErrPx] = decomposeHomographyPose(H_paperToFrame, intrinsics, paperPts2D, imgPts2D)

K = double(intrinsics.K);
Hn = K \ double(H_paperToFrame);

% Ensure paper origin/center lies in front of camera (t_z > 0)
if Hn(3, 3) < 0
    Hn = -Hn;
end

h1 = Hn(:, 1);
h2 = Hn(:, 2);
h3 = Hn(:, 3);

s = 2 / max(norm(h1) + norm(h2), 1e-12);
r1 = s * h1;
r2 = s * h2;
r3 = cross(r1, r2);
[U, ~, V] = svd([r1, r2, r3]);
R = U * diag([1, 1, det(U * V')]) * V';
t = (s * h3)';

% Ensure Z-component of camera position relative to paper is positive
if t(3) < 0
    R(:, 1:2) = -R(:, 1:2);
    t = -t;
end

if nargin >= 4 && size(paperPts2D, 1) >= 4
    [R, t, reprojErrPx] = refinePlanarPoseLM(paperPts2D, imgPts2D, intrinsics, R, t);
else
    reprojErrPx = 0;
end
end

function [R, t, rmse] = refinePlanarPoseLM(paperPts2D, imgPts2D, intrinsics, R0, t0)
%REFINEPLANARPOSELM Nonlinear Levenberg-Marquardt refinement of planar pose (R, t).
N = size(paperPts2D, 1);
world3 = [double(paperPts2D), zeros(N, 1)];
target = double(imgPts2D);

rvec = rotToRodrigues(R0);
theta = [rvec(:); t0(:)];
res = evalResiduals(theta, world3, target, intrinsics);
cost = sum(res.^2);
lambda = 1e-3;

for iter = 1:12
    J = zeros(2 * N, 6);
    for p = 1:6
        dp = 1e-6;
        thP = theta;
        thP(p) = thP(p) + dp;
        J(:, p) = (evalResiduals(thP, world3, target, intrinsics) - res) / dp;
    end
    H_lm = J' * J;
    g_lm = J' * res;
    step = -(H_lm + lambda * diag(max(diag(H_lm), 1e-6))) \ g_lm;
    thetaNew = theta + step;
    resNew = evalResiduals(thetaNew, world3, target, intrinsics);
    costNew = sum(resNew.^2);
    if costNew < cost
        impr = (cost - costNew) / max(cost, 1e-12);
        theta = thetaNew;
        res = resNew;
        cost = costNew;
        lambda = max(lambda * 0.3, 1e-9);
        if impr < 1e-8 || norm(step) < 1e-7
            break;
        end
    else
        lambda = min(lambda * 5.0, 1e5);
    end
end

R = rodriguesToRot(theta(1:3));
t = theta(4:6)';
errPerPt = sqrt(sum(reshape(res, N, 2).^2, 2));
rmse = sqrt(mean(errPerPt.^2));
end

function res = evalResiduals(theta, world3, target, intrinsics)
R = rodriguesToRot(theta(1:3));
t = theta(4:6)';
uv = projectPointsWithIntrinsics(world3, R, t, intrinsics);
diff = uv - target;
res = diff(:);
end

function rvec = rotToRodrigues(R)
tr = max(-1, min(1, (trace(R) - 1) / 2));
th = acos(tr);
if th < 1e-8
    rvec = [0; 0; 0];
else
    w = [R(3,2)-R(2,3); R(1,3)-R(3,1); R(2,1)-R(1,2)] / (2 * sin(th));
    rvec = th * w;
end
end

function R = rodriguesToRot(rvec)
th = norm(rvec);
if th < 1e-10
    R = eye(3);
    return;
end
k = rvec / th;
K = [0, -k(3), k(2); k(3), 0, -k(1); -k(2), k(1), 0];
R = eye(3) + sin(th) * K + (1 - cos(th)) * (K * K);
end
