function [sheetRGB, customSpec, refMatPath] = prepareCustomFloorPlanSheet(inputImagePath, outDir, opts)
%PREPARECUSTOMFLOORPLANSHEET Place an external 2D floor plan image onto an A4 AR tracking sheet.
%   [sheetRGB, customSpec, refMatPath] = prepareCustomFloorPlanSheet(inputImagePath)
%   [sheetRGB, customSpec, refMatPath] = prepareCustomFloorPlanSheet(inputImagePath, outDir, opts)
%
%   Places an arbitrary external 2D floor plan image onto a clean A4 landscape
%   sheet (0.297 x 0.210 m, [1240 1754] px) inside floorPlanBoundsM =
%   [0.090, 0.025, 0.275, 0.185], preserving aspect ratio, with tag36h11 ID 0
%   AprilTag, title block, scale bar, and corner fiducials.
%
%   If outDir is non-empty, saves <baseName>_printable.png and
%   <baseName>_reference.mat in outDir.

if nargin < 2
    outDir = '';
end
if nargin < 3 || isempty(opts)
    opts = struct();
end

specOpts = struct();
if isfield(opts, 'dpi') && ~isempty(opts.dpi)
    specOpts.dpi = opts.dpi;
end
if isfield(opts, 'scaleFactor') && ~isempty(opts.scaleFactor)
    specOpts.scaleFactor = opts.scaleFactor;
end
baseSpec = createDefaultFloorPlanSpec(specOpts);

boundsM = getOpt(opts, 'floorPlanBoundsM', [0.090, 0.025, 0.275, 0.185]);
wallHeightM = getOpt(opts, 'wallHeightM', 0.055);
wallThicknessM = getOpt(opts, 'wallThicknessM', 0.005);

% Build compatible customSpec
customSpec = baseSpec;
customSpec.floorPlanBoundsM = boundsM;
customSpec.isCustom = true;
customSpec.wallHeightM = wallHeightM;
customSpec.wallThicknessM = wallThicknessM;
customSpec.walls = baseSpec.walls(1:0);
customSpec.doors = baseSpec.doors(1:0);
customSpec.windows = baseSpec.windows(1:0);
customSpec.furniture = baseSpec.furniture(1:0);

% Load and normalize input image (handling RGB, grayscale, indexed, and alpha transparency)
if ischar(inputImagePath) || isstring(inputImagePath)
    imgPathStr = char(inputImagePath);
    if ~exist(imgPathStr, 'file')
        error('prepareCustomFloorPlanSheet:FileNotFound', ...
            'Input floor plan image not found: %s', imgPathStr);
    end
    [~, defaultBaseName, ~] = fileparts(imgPathStr);
    [rawImg, map, alpha] = imread(imgPathStr);
    customSpec.sourceImagePath = imgPathStr;
else
    defaultBaseName = 'custom_floorplan';
    rawImg = inputImagePath;
    map = [];
    alpha = [];
    customSpec.sourceImagePath = '';
end

baseName = getOpt(opts, 'baseName', defaultBaseName);
srcRGB = normalizeInputImage(rawImg, map, alpha, customSpec.colors.background);

% Render A4 sheet chrome (background, blueprint grid, borders, fiducials, AprilTag ID 0, title block)
subLabel = upper(regexprep(baseName, '^floorplan_', ''));
[sheetRGB, aprilTagGrid8x8] = renderSheetChrome(customSpec, 'CUSTOM PLAN', subLabel);

% Fit custom image inside floorPlanBoundsM preserving aspect ratio
tlBoxPx = paperToImagePx([boundsM(1), boundsM(4)], customSpec); % top-left of box (xMin, yMax)
brBoxPx = paperToImagePx([boundsM(3), boundsM(2)], customSpec); % bottom-right of box (xMax, yMin)

uBoxMin = max(1, round(tlBoxPx(1)));
uBoxMax = min(customSpec.imageSize(2), round(brBoxPx(1)));
vBoxMin = max(1, round(tlBoxPx(2)));
vBoxMax = min(customSpec.imageSize(1), round(brBoxPx(2)));

boxW = uBoxMax - uBoxMin + 1;
boxH = vBoxMax - vBoxMin + 1;

srcH = size(srcRGB, 1);
srcW = size(srcRGB, 2);
fitScale = min(boxW / srcW, boxH / srcH);
dstW = max(1, round(srcW * fitScale));
dstH = max(1, round(srcH * fitScale));

u0 = uBoxMin + floor((boxW - dstW) / 2);
v0 = vBoxMin + floor((boxH - dstH) / 2);
u1 = u0 + dstW - 1;
v1 = v0 + dstH - 1;

resizedRGB = resizeImagePure(srcRGB, dstH, dstW);
sheetRGB(v0:v1, u0:u1, :) = resizedRGB;

% Exact placed bounds in paper meters
blPlacedM = imagePxToPaper([u0 - 0.5, v1 + 0.5], customSpec);
trPlacedM = imagePxToPaper([u1 + 0.5, v0 - 0.5], customSpec);
customSpec.placedBoundsM = [blPlacedM(1), blPlacedM(2), trPlacedM(1), trPlacedM(2)];

% Save outputs if outDir is non-empty
refMatPath = '';
if ~isempty(outDir)
    if ~exist(outDir, 'dir')
        mkdir(outDir);
    end
    pngPath = fullfile(outDir, [baseName '_printable.png']);
    refMatPath = fullfile(outDir, [baseName '_reference.mat']);

    imwrite(sheetRGB, pngPath);
    customSpec.referenceImagePath = pngPath;

    spec = customSpec; %#ok<NASGU>
    refImageRGB = sheetRGB; %#ok<NASGU>
    refImageGray = rgb2gray(sheetRGB);
    save(refMatPath, 'spec', 'customSpec', 'refImageRGB', 'refImageGray', 'aprilTagGrid8x8');

    if license('test', 'Video_and_Image_Blockset')
        try
            [ids, ~] = readAprilTag(refImageGray, customSpec.aprilTag.family);
            if ~ismember(customSpec.aprilTag.id, ids)
                warning('prepareCustomFloorPlanSheet:AprilTagCheck', ...
                    'readAprilTag did not detect expected tag ID %d.', customSpec.aprilTag.id);
            end
        catch ME
            warning('prepareCustomFloorPlanSheet:AprilTagCheck', ...
                'readAprilTag check failed: %s', ME.message);
        end
    end
else
    customSpec.referenceImagePath = customSpec.sourceImagePath;
end

end

% =========================================================================
% Helper functions
% =========================================================================

function rgbU8 = normalizeInputImage(rawImg, map, alpha, bgCol)
if ~isempty(map)
    idx = double(rawImg) + 1;
    [h, w] = size(rawImg);
    rgbD = zeros(h, w, 3);
    for ch = 1:3
        rgbD(:, :, ch) = reshape(map(idx(:), ch), [h, w]) * 255;
    end
else
    if isinteger(rawImg)
        maxVal = double(intmax(class(rawImg)));
        rgbD = double(rawImg) * (255 / maxVal);
    else
        rgbD = double(rawImg);
        if max(rgbD(:)) <= 1.0 + 1e-6
            rgbD = rgbD * 255;
        end
    end
    if ndims(rgbD) == 2 || size(rgbD, 3) == 1
        rgbD = repmat(rgbD(:, :, 1), [1, 1, 3]);
    elseif size(rgbD, 3) > 3
        rgbD = rgbD(:, :, 1:3);
    end
end

if ~isempty(alpha)
    if isinteger(alpha)
        aMax = double(intmax(class(alpha)));
        aNorm = double(alpha) / aMax;
    else
        aNorm = double(alpha);
        if max(aNorm(:)) > 1.0
            aNorm = aNorm / 255;
        end
    end
    aNorm = min(1, max(0, aNorm));
    bgD = double(bgCol);
    for ch = 1:3
        rgbD(:, :, ch) = aNorm .* rgbD(:, :, ch) + (1 - aNorm) .* bgD(ch);
    end
end

rgbU8 = uint8(min(255, max(0, round(rgbD))));
end

function outU8 = resizeImagePure(srcU8, dstH, dstW)
srcH = size(srcU8, 1);
srcW = size(srcU8, 2);
if srcH == dstH && srcW == dstW
    outU8 = srcU8;
    return;
end

if license('test', 'Image_Toolbox')
    outU8 = imresize(srcU8, [dstH, dstW], 'bilinear');
    return;
end

% Pure-MATLAB bilinear resampling with mild prefilter when downscaling
srcD = double(srcU8);
if dstH < srcH * 0.85 || dstW < srcW * 0.85
    k = [1 2 1; 2 4 2; 1 2 1] / 16;
    for ch = 1:3
        srcD(:, :, ch) = conv2(srcD(:, :, ch), k, 'same');
    end
end

uq = linspace(1, srcW, dstW);
vq = linspace(1, srcH, dstH);
[uu, vv] = meshgrid(uq, vq);

outD = zeros(dstH, dstW, 3);
for ch = 1:3
    outD(:, :, ch) = interp2(srcD(:, :, ch), uu, vv, 'linear');
end
outU8 = uint8(min(255, max(0, round(outD))));
end

function val = getOpt(s, field, defaultVal)
if isfield(s, field) && ~isempty(s.(field))
    val = s.(field);
else
    val = defaultVal;
end
end
