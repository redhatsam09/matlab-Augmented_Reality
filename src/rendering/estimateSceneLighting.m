function lighting = estimateSceneLighting(frameRGB, poseResult, spec)
%ESTIMATESCENELIGHTING Estimate scene ambient gain, color balance, and temperature.
%   lighting = estimateSceneLighting(frameRGB, poseResult, spec) samples the
%   visible floor-plan paper sheet (when a valid pose is available) and the
%   surrounding frame in frameRGB to estimate scene lighting parameters for
%   photorealistic AR overlay adaptation.
%
%   Inputs:
%       frameRGB   - HxWx3 RGB image (uint8, uint16, or floating-point [0,1])
%       poseResult - (optional) struct from estimateFloorPlanPose containing
%                    .valid, .H_paperToFrame, .camExtrinsics / .R, .t
%       spec       - (optional) floor plan specification struct containing
%                    .paperWidthM, .paperHeightM
%
%   Outputs:
%       lighting   - struct with fields:
%           .ambientGain    - scalar multiplier in [0.4, 1.4]
%           .rgbTint        - 1x3 normalized RGB color balance (mean == 1)
%           .meanLuminance  - scalar perceptual luminance in [0, 1]
%           .colorTempLabel - 'Warm' | 'Neutral' | 'Cool' | 'Dim'
%           .paperWhiteRGB  - 1x3 estimated illuminant color on white paper
%           .sampleCount    - number of pixels sampled on paper/frame
%           .usedPaperROI   - logical indicating whether paper region was used

if nargin < 2
    poseResult = struct();
end
if nargin < 3 || isempty(spec)
    spec = struct();
end

paperW = 0.297;
paperH = 0.210;
if isfield(spec, 'paperWidthM') && ~isempty(spec.paperWidthM)
    paperW = double(spec.paperWidthM);
end
if isfield(spec, 'paperHeightM') && ~isempty(spec.paperHeightM)
    paperH = double(spec.paperHeightM);
end

% Normalize input image to [0, 1] double
if isempty(frameRGB)
    lighting = defaultLighting();
    return;
end
if ndims(frameRGB) == 2
    frameRGB = repmat(frameRGB, [1 1 3]);
end
if isa(frameRGB, 'uint8')
    imgD = double(frameRGB) / 255.0;
elseif isa(frameRGB, 'uint16')
    imgD = double(frameRGB) / 65535.0;
else
    imgD = double(frameRGB);
    if max(imgD(:)) > 1.5
        imgD = imgD / 255.0;
    end
end
imgD = min(1.0, max(0.0, imgD));
[imgH, imgW, ~] = size(imgD);

% Subsample whole frame for scene-wide luminance context
stepY = max(1, floor(imgH / 60));
stepX = max(1, floor(imgW / 80));
scenePatch = imgD(1:stepY:end, 1:stepX:end, :);
sceneRGB = reshape(scenePatch, [], 3);
sceneLumVec = 0.2126 * sceneRGB(:,1) + 0.7152 * sceneRGB(:,2) + 0.0722 * sceneRGB(:,3);
sceneLum = mean(sceneLumVec);

% Try sampling a grid across the paper sheet using poseResult.H_paperToFrame
paperSamples = [];
usedPaperROI = false;

isPoseValid = isstruct(poseResult) && isfield(poseResult, 'valid') && logical(poseResult.valid);
if isPoseValid && isfield(poseResult, 'H_paperToFrame') && ~isempty(poseResult.H_paperToFrame)
    Hmat = poseResult.H_paperToFrame;
    if ~isnumeric(Hmat) && isprop(Hmat, 'A')
        Hmat = Hmat.A;
    end
    Hmat = double(Hmat);
    if isequal(size(Hmat), [3 3]) && all(isfinite(Hmat(:)))
        % 24x16 grid inside [5%..95%] of the paper sheet
        gx = linspace(0.05 * paperW, 0.95 * paperW, 24);
        gy = linspace(0.05 * paperH, 0.95 * paperH, 16);
        [XX, YY] = meshgrid(gx, gy);
        ptsPaper = [XX(:), YY(:), ones(numel(XX), 1)];
        uvHom = ptsPaper * Hmat';
        validZ = abs(uvHom(:,3)) > 1e-6;
        if any(validZ)
            u = round(uvHom(validZ, 1) ./ uvHom(validZ, 3));
            v = round(uvHom(validZ, 2) ./ uvHom(validZ, 3));
            inBounds = u >= 1 & u <= imgW & v >= 1 & v <= imgH;
            if nnz(inBounds) >= 16
                u = u(inBounds);
                v = v(inBounds);
                linIdx = v + (u - 1) * imgH;
                planeSize = imgH * imgW;
                paperSamples = [imgD(linIdx), imgD(linIdx + planeSize), imgD(linIdx + 2 * planeSize)];
                usedPaperROI = true;
            end
        end
    end
end

if ~usedPaperROI
    % Fallback: sample central 50% of the image (likely containing the paper/subject)
    r1 = max(1, round(0.25 * imgH));
    r2 = min(imgH, round(0.75 * imgH));
    c1 = max(1, round(0.25 * imgW));
    c2 = min(imgW, round(0.75 * imgW));
    sy = max(1, floor((r2 - r1 + 1) / 20));
    sx = max(1, floor((c2 - c1 + 1) / 24));
    centerPatch = imgD(r1:sy:r2, c1:sx:c2, :);
    paperSamples = reshape(centerPatch, [], 3);
end

sampleCount = size(paperSamples, 1);
if sampleCount == 0
    lighting = defaultLighting();
    return;
end

% Isolate unprinted bright paper pixels (upper 35% luminance, excluding clipped saturation)
sampleLum = 0.2126 * paperSamples(:,1) + 0.7152 * paperSamples(:,2) + 0.0722 * paperSamples(:,3);
sortedLum = sort(sampleLum);
q65Idx = max(1, min(sampleCount, ceil(0.65 * sampleCount)));
threshLum = sortedLum(q65Idx);

whiteMask = sampleLum >= threshLum & sampleLum <= 0.995;
if nnz(whiteMask) < max(4, round(0.1 * sampleCount))
    whiteMask = sampleLum >= threshLum;
end
if ~any(whiteMask)
    whiteMask = true(sampleCount, 1);
end

paperWhiteRGB = mean(paperSamples(whiteMask, :), 1);
paperLum = mean(sampleLum(whiteMask));

% Blend paper illuminance with overall scene luminance
if usedPaperROI
    meanLuminance = 0.75 * paperLum + 0.25 * sceneLum;
else
    meanLuminance = 0.60 * paperLum + 0.40 * sceneLum;
end
meanLuminance = min(1.0, max(0.0, meanLuminance));

% Map luminance to ambientGain in [0.4, 1.4] centered around typical 0.72 neutral paper
ambientGain = meanLuminance / 0.72;
ambientGain = min(1.4, max(0.4, ambientGain));

% Normalized RGB color balance (illuminant tint)
meanChannel = mean(paperWhiteRGB);
if meanChannel < 1e-4
    rgbTint = [1.0, 1.0, 1.0];
else
    rgbTint = paperWhiteRGB / meanChannel;
    rgbTint = min(1.55, max(0.55, rgbTint));
    rgbTint = rgbTint / mean(rgbTint);
end

% Classify color temperature / lighting condition
rbDiff = rgbTint(1) - rgbTint(3);
if meanLuminance < 0.42 || paperLum < 0.44
    colorTempLabel = 'Dim';
elseif rbDiff > 0.08
    colorTempLabel = 'Warm';
elseif rbDiff < -0.08
    colorTempLabel = 'Cool';
else
    colorTempLabel = 'Neutral';
end

lighting = struct( ...
    'ambientGain', ambientGain, ...
    'rgbTint', rgbTint, ...
    'meanLuminance', meanLuminance, ...
    'colorTempLabel', colorTempLabel, ...
    'paperWhiteRGB', paperWhiteRGB, ...
    'sampleCount', sampleCount, ...
    'usedPaperROI', usedPaperROI);
end

function lighting = defaultLighting()
lighting = struct( ...
    'ambientGain', 1.0, ...
    'rgbTint', [1.0, 1.0, 1.0], ...
    'meanLuminance', 0.75, ...
    'colorTempLabel', 'Neutral', ...
    'paperWhiteRGB', [0.85, 0.85, 0.85], ...
    'sampleCount', 0, ...
    'usedPaperROI', false);
end
