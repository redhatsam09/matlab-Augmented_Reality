function intrinsics = getCameraCalibration(sourceOrImageSize, customImageSize)
%GETCAMERACALIBRATION Load camera calibration from .mat file or return calibrated defaults.
%   intrinsics = getCameraCalibration()
%       Returns default 1280x720 cameraIntrinsics ([900 900], [640 360], [720 1280])
%       or a compatible struct when Computer Vision Toolbox license is inactive.
%
%   intrinsics = getCameraCalibration(imageSize)
%       Returns default intrinsics scaled to [height, width] = imageSize.
%
%   intrinsics = getCameraCalibration(matFilePath)
%   intrinsics = getCameraCalibration(matFilePath, customImageSize)
%       Loads cameraIntrinsics, cameraParameters.Intrinsics, or intrinsics struct
%       from matFilePath, optionally rescaling to customImageSize [H, W].
%
%   intrinsics = getCameraCalibration(existingIntrinsics, customImageSize)
%       Normalizes/rescales an existing cameraIntrinsics, cameraParameters, or struct.

defaultSize = [720, 1280];
defaultFocal = [900, 900];
defaultPrincipal = [640, 360];

if nargin < 1 || isempty(sourceOrImageSize)
    intrinsics = makeIntrinsics(defaultFocal, defaultPrincipal, defaultSize);
    return;
end

if nargin < 2
    customImageSize = [];
end

if isnumeric(sourceOrImageSize)
    targetSize = double(reshape(sourceOrImageSize(1:2), 1, 2));
    sx = targetSize(2) / defaultSize(2);
    sy = targetSize(1) / defaultSize(1);
    sf = sqrt(sx * sy);
    focal = defaultFocal * sf;
    pp = [defaultPrincipal(1) * sx, defaultPrincipal(2) * sy];
    intrinsics = makeIntrinsics(focal, pp, targetSize);
    return;
end

if ischar(sourceOrImageSize) || (isstring(sourceOrImageSize) && isscalar(sourceOrImageSize))
    matPath = char(sourceOrImageSize);
    if ~isfile(matPath)
        error('getCameraCalibration:FileNotFound', 'Calibration file not found: %s', matPath);
    end
    prevWarn = warning('off', 'all');
    cleanupObj = onCleanup(@() warning(prevWarn)); %#ok<NASGU>
    loaded = load(matPath);
    rawObj = extractIntrinsicsFromStruct(loaded);
else
    rawObj = sourceOrImageSize;
end

[focal, pp, imgSize, radDist, tanDist, skew] = unpackIntrinsics(rawObj);

if ~isempty(customImageSize)
    targetSize = double(reshape(customImageSize(1:2), 1, 2));
    if any(imgSize <= 0)
        imgSize = targetSize;
    end
    sx = targetSize(2) / imgSize(2);
    sy = targetSize(1) / imgSize(1);
    focal = [focal(1) * sx, focal(2) * sy];
    pp = [pp(1) * sx, pp(2) * sy];
    skew = skew * sx;
    imgSize = targetSize;
end

intrinsics = makeIntrinsics(focal, pp, imgSize, radDist, tanDist, skew);
end

function obj = extractIntrinsicsFromStruct(S)
%EXTRACTINTRINSICSFROMSTRUCT Locate intrinsics or cameraParameters inside loaded MAT struct.
candidateOrder = {'intrinsics', 'cameraIntrinsics', 'camIntrinsics', ...
                  'camParams', 'cameraParams', 'calibration'};
for i = 1:numel(candidateOrder)
    key = candidateOrder{i};
    if isfield(S, key)
        obj = S.(key);
        return;
    end
end
fields = fieldnames(S);
for i = 1:numel(fields)
    val = S.(fields{i});
    if isstruct(val) || isobject(val)
        obj = val;
        return;
    end
end
error('getCameraCalibration:InvalidMatFile', 'No cameraIntrinsics or cameraParameters found in MAT file.');
end

function [focal, pp, imgSize, radDist, tanDist, skew] = unpackIntrinsics(obj)
%UNPACKINTRINSICS Extract intrinsic parameters from cameraIntrinsics, cameraParameters, or struct.
if (isstruct(obj) && isfield(obj, 'Intrinsics')) || (isobject(obj) && isprop(obj, 'Intrinsics'))
    obj = obj.Intrinsics;
end

if hasFieldOrProp(obj, 'FocalLength') && hasFieldOrProp(obj, 'PrincipalPoint')
    focal = double(obj.FocalLength);
    pp = double(obj.PrincipalPoint);
    if hasFieldOrProp(obj, 'ImageSize') && ~isempty(obj.ImageSize)
        imgSize = double(obj.ImageSize);
    else
        imgSize = [720, 1280];
    end
elseif hasFieldOrProp(obj, 'IntrinsicMatrix')
    K = double(obj.IntrinsicMatrix)';
    focal = [K(1, 1), K(2, 2)];
    pp = [K(1, 3), K(2, 3)];
    imgSize = [720, 1280];
elseif hasFieldOrProp(obj, 'K')
    K = double(obj.K);
    focal = [K(1, 1), K(2, 2)];
    pp = [K(1, 3), K(2, 3)];
    imgSize = [720, 1280];
else
    error('getCameraCalibration:UnsupportedObject', 'Unsupported calibration object format.');
end

radDist = [0, 0];
if hasFieldOrProp(obj, 'RadialDistortion') && ~isempty(obj.RadialDistortion)
    radDist = double(obj.RadialDistortion);
end

tanDist = [0, 0];
if hasFieldOrProp(obj, 'TangentialDistortion') && ~isempty(obj.TangentialDistortion)
    tanDist = double(obj.TangentialDistortion);
end

skew = 0;
if hasFieldOrProp(obj, 'Skew') && ~isempty(obj.Skew)
    skew = double(obj.Skew);
elseif hasFieldOrProp(obj, 'K') && ~isempty(obj.K)
    skew = double(obj.K(1, 2));
end
end

function tf = hasFieldOrProp(obj, name)
tf = (isstruct(obj) && isfield(obj, name)) || (isobject(obj) && isprop(obj, name));
end
