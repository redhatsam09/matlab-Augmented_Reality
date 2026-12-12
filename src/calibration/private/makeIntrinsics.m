function intrinsics = makeIntrinsics(focalLength, principalPoint, imageSize, radialDistortion, tangentialDistortion, skew)
%MAKEINTRINSICS Construct cameraIntrinsics object (when CVT licensed) or compatible struct.
%   intrinsics = makeIntrinsics(focalLength, principalPoint, imageSize, radialDistortion, tangentialDistortion, skew)

if nargin < 4 || isempty(radialDistortion)
    radialDistortion = [0, 0];
end
if nargin < 5 || isempty(tangentialDistortion)
    tangentialDistortion = [0, 0];
end
if nargin < 6 || isempty(skew)
    skew = 0;
end

focalLength = double(reshape(focalLength, 1, []));
if isscalar(focalLength)
    focalLength = [focalLength, focalLength];
end
principalPoint = double(reshape(principalPoint, 1, 2));
imageSize = double(reshape(imageSize, 1, 2));
radialDistortion = double(reshape(radialDistortion, 1, []));
tangentialDistortion = double(reshape(tangentialDistortion, 1, 2));
skew = double(skew(1));

if license('test', 'Video_and_Image_Blockset')
    intrinsics = cameraIntrinsics(focalLength, principalPoint, imageSize, ...
        'RadialDistortion', radialDistortion, ...
        'TangentialDistortion', tangentialDistortion, ...
        'Skew', skew);
else
    fx = focalLength(1);
    fy = focalLength(2);
    cx = principalPoint(1);
    cy = principalPoint(2);
    K = [fx, skew, cx; ...
          0,   fy, cy; ...
          0,    0,  1];
    intrinsics = struct( ...
        'FocalLength', focalLength, ...
        'PrincipalPoint', principalPoint, ...
        'ImageSize', imageSize, ...
        'RadialDistortion', radialDistortion, ...
        'TangentialDistortion', tangentialDistortion, ...
        'Skew', skew, ...
        'K', K, ...
        'IntrinsicMatrix', K');
end
end
