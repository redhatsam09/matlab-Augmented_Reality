function [uv, inFront] = projectPointsWithIntrinsics(world3D, R, t, intrinsics)
%PROJECTPOINTSWITHINTRINSICS Project Nx3 world points to Nx2 image coordinates.
%   Uses world2img when Computer Vision Toolbox is licensed, else vectorized
%   K * (R * P' + t') with radial/tangential distortion.

t = reshape(double(t), 1, 3);
R = double(R);
world3D = double(world3D);

if license('test', 'Video_and_Image_Blockset') && isa(intrinsics, 'cameraIntrinsics')
    tform = rigidtform3d(R, t);
    [uv, validIdx] = world2img(world3D, tform, intrinsics);
    inFront = validIdx;
    return;
end

P_cam = world3D * R' + t;
z = P_cam(:, 3);
inFront = z > 1e-6;
zSafe = z;
zSafe(abs(zSafe) < 1e-6) = 1e-6;

xn = P_cam(:, 1) ./ zSafe;
yn = P_cam(:, 2) ./ zSafe;

rad = [0, 0, 0];
if isfield(intrinsics, 'RadialDistortion') || isprop(intrinsics, 'RadialDistortion')
    rIn = double(intrinsics.RadialDistortion);
    rad(1:min(3, numel(rIn))) = rIn(1:min(3, numel(rIn)));
end
tanD = [0, 0];
if isfield(intrinsics, 'TangentialDistortion') || isprop(intrinsics, 'TangentialDistortion')
    tIn = double(intrinsics.TangentialDistortion);
    if numel(tIn) >= 2
        tanD = tIn(1:2);
    end
end

r2 = xn.^2 + yn.^2;
radialScale = 1 + rad(1)*r2 + rad(2)*(r2.^2) + rad(3)*(r2.^3);
xd = xn .* radialScale + 2*tanD(1)*(xn.*yn) + tanD(2)*(r2 + 2*xn.^2);
yd = yn .* radialScale + tanD(1)*(r2 + 2*yn.^2) + 2*tanD(2)*(xn.*yn);

K = double(intrinsics.K);
uv = [K(1,1)*xd + K(1,2)*yd + K(1,3), K(2,2)*yd + K(2,3)];
end
