function [intrinsics, camParams, reprojectionErrors] = calibrateFromCheckerboard(imageSource, squareSizeMm, opts)
%CALIBRATEFROMCHECKERBOARD Programmatic checkerboard camera calibration.
%   [intrinsics, camParams, reprojectionErrors] = calibrateFromCheckerboard(imageSource, squareSizeMm, opts)
%
%   Mirrors the MATLAB Camera Calibrator App workflow for automated use and testing.
%   Uses detectCheckerboardPoints + estimateCameraParameters when Computer Vision
%   Toolbox license is active, and falls back to a pure-MATLAB Zhang planar
%   calibrator with saddle corner detection and Levenberg-Marquardt refinement.
%
%   Inputs:
%     imageSource  - cellstr/string array of image paths, directory path, or
%                    H x W x C x N image stack.
%     squareSizeMm - checkerboard square size in millimeters (default: 25).
%     opts         - optional struct with fields:
%                      boardSize ([squareRows, squareCols], optional)
%                      estimateSkew (logical, default false)
%                      numRadialDistortionCoefficients (2 or 3, default 2)
%                      estimateTangentialDistortion (logical, default false)
%                      worldUnits (default 'millimeters')
%
%   Outputs:
%     intrinsics         - cameraIntrinsics (or compatible struct)
%     camParams          - cameraParameters (or compatible struct)
%     reprojectionErrors - [N x 2 x M] reprojection error vectors in pixels

if nargin < 2 || isempty(squareSizeMm)
    squareSizeMm = 25;
end
if nargin < 3 || isempty(opts)
    opts = struct();
end

if ~isfield(opts, 'boardSize'), opts.boardSize = []; end
if ~isfield(opts, 'estimateSkew'), opts.estimateSkew = false; end
if ~isfield(opts, 'numRadialDistortionCoefficients'), opts.numRadialDistortionCoefficients = 2; end
if ~isfield(opts, 'estimateTangentialDistortion'), opts.estimateTangentialDistortion = false; end
if ~isfield(opts, 'worldUnits'), opts.worldUnits = 'millimeters'; end

[imagesGray, imagePaths, imageSize] = loadImageStack(imageSource);

if license('test', 'Video_and_Image_Blockset')
    if ~isempty(imagePaths)
        [imagePoints, boardSize, imagesUsed] = detectCheckerboardPoints(imagePaths);
    else
        [imagePoints, boardSize, imagesUsed] = detectCheckerboardPoints(imagesGray);
    end
    if isempty(imagePoints) || nnz(imagesUsed) < 2
        error('calibrateFromCheckerboard:DetectionFailed', ...
            'Failed to detect at least 2 valid checkerboard patterns.');
    end
    worldPoints = generateCheckerboardPoints(boardSize, squareSizeMm);
    camParams = estimateCameraParameters(imagePoints, worldPoints, ...
        'ImageSize', imageSize, ...
        'NumRadialDistortionCoefficients', opts.numRadialDistortionCoefficients, ...
        'EstimateSkew', opts.estimateSkew, ...
        'EstimateTangentialDistortion', opts.estimateTangentialDistortion, ...
        'WorldUnits', opts.worldUnits);
    intrinsics = camParams.Intrinsics;
    reprojectionErrors = camParams.ReprojectionErrors;
    return;
end

% Pure-MATLAB fallback path
numImgs = size(imagesGray, 3);
allCorners = cell(1, numImgs);
boardSizes = zeros(numImgs, 2);
validMask = false(1, numImgs);

for k = 1:numImgs
    [pts, bSize, ok] = detectCheckerboardCornersPure(imagesGray(:, :, k), opts.boardSize);
    if ok
        allCorners{k} = pts;
        boardSizes(k, :) = bSize;
        validMask(k) = true;
    end
end

validIdx = find(validMask);
if numel(validIdx) < 2
    error('calibrateFromCheckerboard:DetectionFailed', ...
        'Pure-MATLAB detector found fewer than 2 valid checkerboards (%d/%d).', ...
        numel(validIdx), numImgs);
end

% Keep views matching the dominant detected boardSize
if ~isempty(opts.boardSize)
    targetBoard = opts.boardSize;
else
    [uBoards, ~, ic] = unique(boardSizes(validIdx, :), 'rows');
    counts = accumarray(ic, 1);
    [~, bestB] = max(counts);
    targetBoard = uBoards(bestB, :);
end

keepIdx = validIdx(boardSizes(validIdx, 1) == targetBoard(1) & boardSizes(validIdx, 2) == targetBoard(2));
if numel(keepIdx) < 2
    error('calibrateFromCheckerboard:ConsistentBoardNotFound', ...
        'Fewer than 2 views shared consistent boardSize [%d %d].', targetBoard(1), targetBoard(2));
end

nCorners = (targetBoard(1) - 1) * (targetBoard(2) - 1);
imagePoints = zeros(nCorners, 2, numel(keepIdx));
for i = 1:numel(keepIdx)
    imagePoints(:, :, i) = allCorners{keepIdx(i)};
end

% World coordinates matching MATLAB generateCheckerboardPoints order
[gx, gy] = meshgrid(0:(targetBoard(2)-2), 0:(targetBoard(1)-2));
worldPoints = [gx(:), gy(:)] * double(squareSizeMm);

[intrinsics, camParams, reprojectionErrors] = estimateCameraParamsPure( ...
    imagePoints, worldPoints, imageSize, opts);
end

function [imagesGray, imagePaths, imageSize] = loadImageStack(imageSource)
imagePaths = {};
if ischar(imageSource) || (isstring(imageSource) && isscalar(imageSource))
    p = char(imageSource);
    if isfolder(p)
        exts = {'*.png', '*.jpg', '*.jpeg', '*.bmp', '*.tif'};
        files = [];
        for e = 1:numel(exts)
            files = [files; dir(fullfile(p, exts{e}))]; %#ok<AGROW>
        end
        imagePaths = arrayfun(@(f) fullfile(f.folder, f.name), files, 'UniformOutput', false);
    else
        imagePaths = {p};
    end
elseif iscellstr(imageSource) || isstring(imageSource)
    imagePaths = cellstr(imageSource(:));
elseif isnumeric(imageSource)
    if ndims(imageSource) == 3
        % Either HxWxN grayscale or HxWx3 single RGB image
        if size(imageSource, 3) == 3
            imagesGray = rgb2graySafe(imageSource);
        else
            imagesGray = double(imageSource);
        end
    elseif ndims(imageSource) == 4
        N = size(imageSource, 4);
        imagesGray = zeros(size(imageSource, 1), size(imageSource, 2), N);
        for k = 1:N
            imagesGray(:, :, k) = rgb2graySafe(imageSource(:, :, :, k));
        end
    else
        error('calibrateFromCheckerboard:InvalidInput', 'Unsupported numeric image array.');
    end
    imageSize = [size(imagesGray, 1), size(imagesGray, 2)];
    return;
else
    error('calibrateFromCheckerboard:InvalidInput', 'Unsupported imageSource type.');
end

if isempty(imagePaths)
    error('calibrateFromCheckerboard:NoImages', 'No checkerboard images found.');
end

firstImg = rgb2graySafe(imread(imagePaths{1}));
[H, W] = size(firstImg);
imageSize = [H, W];
imagesGray = zeros(H, W, numel(imagePaths));
imagesGray(:, :, 1) = firstImg;
for k = 2:numel(imagePaths)
    imagesGray(:, :, k) = rgb2graySafe(imread(imagePaths{k}));
end
end

function g = rgb2graySafe(I)
if ndims(I) == 3 && size(I, 3) >= 3
    I = double(I(:, :, 1:3));
    g = 0.298936 * I(:, :, 1) + 0.587043 * I(:, :, 2) + 0.114021 * I(:, :, 3);
else
    g = double(I(:, :, 1));
end
if max(g(:)) > 1.5
    g = g / 255.0;
end
end
