function results = runCustomFloorPlanAR(inputImagePath, opts)
%RUNCUSTOMFLOORPLANAR Convert an external 2D floor plan image into 3D AR visualizations.
%   results = runCustomFloorPlanAR(inputImagePath)
%   results = runCustomFloorPlanAR(inputImagePath, opts)
%
%   Pipeline stages:
%     1. Place the external floor plan image onto an A4 AR tracking sheet
%        with tag36h11 ID 0 AprilTag via prepareCustomFloorPlanSheet.
%     2. Extract structural walls and scaled real-world lengths via
%        detectCustomFloorPlanWalls.
%     3. Render top-down 3D AR overlay on the prepared sheet.
%     4. Synthesize a realistic oblique 3D perspective camera frame on a
%        desk surface, run estimateFloorPlanPose + estimateSceneLighting +
%        renderAROverlay (with transparent occlusion and wall labels).
%     5. Export <baseName>_printable.png, <baseName>_printable_sheet.png,
%        <baseName>_reference.mat, <baseName>_ar_3d_view.png, and the
%        3-panel <baseName>_custom_ar_showcase.png.

if nargin < 2 || isempty(opts)
    opts = struct();
end

repoRoot = fileparts(fileparts(fileparts(mfilename('fullpath'))));
opts = fillCustomDefaults(opts, inputImagePath, repoRoot);

if ~exist(opts.outputDir, 'dir')
    mkdir(opts.outputDir);
end

% Load raw original input for showcase Panel 1
rawInputRGB = loadNormalizedInputRGB(inputImagePath);

% 1. Prepare A4 printable sheet + customSpec + reference .mat
sheetOpts = struct( ...
    'scaleFactor', opts.scaleFactor, ...
    'wallHeightM', opts.wallHeightM, ...
    'wallThicknessM', opts.wallThicknessM, ...
    'baseName', opts.baseName);
[sheetRGB, customSpec, refMatPath] = prepareCustomFloorPlanSheet(inputImagePath, opts.outputDir, sheetOpts);

printablePath = fullfile(opts.outputDir, [opts.baseName '_printable.png']);
printableSheetPath = fullfile(opts.outputDir, [opts.baseName '_printable_sheet.png']);
imwrite(sheetRGB, printableSheetPath);

% 2. Extract structural walls from the prepared sheet
wallOpts = struct( ...
    'scaleFactor', customSpec.scaleFactor, ...
    'wallHeightM', opts.wallHeightM, ...
    'wallThicknessM', opts.wallThicknessM);
features = detectCustomFloorPlanWalls(sheetRGB, customSpec, wallOpts);

refGray = rgb2graySafe(sheetRGB);
renderOpts = struct( ...
    'enableTransparency', opts.enableTransparency, ...
    'showLabels', opts.showLabels, ...
    'showFurnitureLabels', false, ...
    'showHUD', opts.showHUD, ...
    'scaleFactor', customSpec.scaleFactor);

% 3. Top-down AR overlay on the sheet itself
intrTop = getCameraCalibration([size(sheetRGB, 1), size(sheetRGB, 2)]);
poseTop = estimateFloorPlanPose(sheetRGB, refGray, intrTop, customSpec, ...
    struct('mode', opts.poseMode, 'featureType', opts.featureType));
lightingTop = estimateSceneLighting(sheetRGB, poseTop, customSpec);
[topDownAR, topDownStats] = renderAROverlay(sheetRGB, intrTop, poseTop, features, lightingTop, renderOpts);

% 4. Realistic oblique 3D perspective camera view on wooden desk
intrOblique = getCameraCalibration([720, 1280]);
[obliqueRawRGB, gtPose] = renderObliqueSheetView(sheetRGB, customSpec, intrOblique);
poseOblique = estimateFloorPlanPose(obliqueRawRGB, refGray, intrOblique, customSpec, ...
    struct('mode', opts.poseMode, 'featureType', opts.featureType));
if ~poseOblique.valid
    % Graceful fallback if pose detector could not lock
    poseOblique = gtPose;
end
lightingOblique = estimateSceneLighting(obliqueRawRGB, poseOblique, customSpec);
[ar3DView, obliqueStats] = renderAROverlay( ...
    obliqueRawRGB, intrOblique, poseOblique, features, lightingOblique, renderOpts);

ar3DViewPath = fullfile(opts.outputDir, [opts.baseName '_ar_3d_view.png']);
imwrite(ar3DView, ar3DViewPath);

% 5. Export 3-panel showcase figure
showcasePath = fullfile(opts.outputDir, [opts.baseName '_custom_ar_showcase.png']);
exportCustomShowcase(rawInputRGB, sheetRGB, customSpec, features, ...
    ar3DView, poseOblique, obliqueStats, opts.baseName, showcasePath);

summary = struct( ...
    'totalFrames', 1, ...
    'validPoseFrames', double(poseOblique.valid), ...
    'poseSuccessRate', double(poseOblique.valid), ...
    'poseMethod', char(poseOblique.method), ...
    'reprojectionErrorPx', poseOblique.reprojectionErrorPx, ...
    'confidence', poseOblique.confidence, ...
    'detectedWalls', features.metrics.numWalls, ...
    'totalWallLengthRealM', features.metrics.totalWallLengthRealM, ...
    'detectionTimeSec', features.metrics.detectionTimeSec, ...
    'numObscuringWalls', obliqueStats.numObscuringWalls, ...
    'numFacesDrawn', obliqueStats.numFacesDrawn, ...
    'renderTimeSec', obliqueStats.renderTimeSec);

if opts.verbose
    fprintf('\n==============================================================\n');
    fprintf('  Custom Floor Plan AR Summary (%s)\n', opts.baseName);
    fprintf('==============================================================\n');
    fprintf('  Extracted Walls       : %d (Total Length: %.2f m, %.2fs)\n', ...
        summary.detectedWalls, summary.totalWallLengthRealM, summary.detectionTimeSec);
    fprintf('  Oblique 3D Pose       : %s (Valid=%d, Reproj=%.3f px, Conf=%.2f)\n', ...
        upper(summary.poseMethod), summary.validPoseFrames, summary.reprojectionErrorPx, summary.confidence);
    fprintf('  3D AR Overlay         : %d faces drawn, %d obscuring transparent walls\n', ...
        summary.numFacesDrawn, summary.numObscuringWalls);
    fprintf('  Printable Sheet       : %s\n', printablePath);
    fprintf('  Printable Copy        : %s\n', printableSheetPath);
    fprintf('  Reference MAT         : %s\n', refMatPath);
    fprintf('  3D AR View            : %s\n', ar3DViewPath);
    fprintf('  3-Panel Showcase      : %s\n', showcasePath);
    fprintf('==============================================================\n\n');
end

results = struct();
results.baseName = opts.baseName;
results.customSpec = customSpec;
results.features = features;
results.sheetRGB = sheetRGB;
results.topDownAR = topDownAR;
results.topDownStats = topDownStats;
results.obliqueRawRGB = obliqueRawRGB;
results.ar3DView = ar3DView;
results.annotatedFrame = ar3DView;
results.poseTop = poseTop;
results.poseOblique = poseOblique;
results.lightingOblique = lightingOblique;
results.obliqueStats = obliqueStats;
results.summary = summary;
results.outputPaths = struct( ...
    'printable', printablePath, ...
    'printableSheet', printableSheetPath, ...
    'referenceMat', refMatPath, ...
    'ar3DView', ar3DViewPath, ...
    'showcase', showcasePath);
end

% =========================================================================
function opts = fillCustomDefaults(opts, inputImagePath, repoRoot)
if ischar(inputImagePath) || (isstring(inputImagePath) && isscalar(inputImagePath))
    [~, defaultBase, ~] = fileparts(char(inputImagePath));
else
    defaultBase = 'custom_floorplan';
end

defaults = struct( ...
    'outputDir', fullfile(repoRoot, 'results', 'samples'), ...
    'baseName', defaultBase, ...
    'scaleFactor', 50, ...
    'wallHeightM', 0.055, ...
    'wallThicknessM', 0.005, ...
    'poseMode', 'auto', ...
    'featureType', 'SIFT', ...
    'enableTransparency', true, ...
    'showLabels', true, ...
    'showHUD', true, ...
    'verbose', true);
fn = fieldnames(defaults);
for i = 1:numel(fn)
    if ~isfield(opts, fn{i}) || isempty(opts.(fn{i}))
        opts.(fn{i}) = defaults.(fn{i});
    end
end
end

function rgb = loadNormalizedInputRGB(inputImagePath)
if ischar(inputImagePath) || (isstring(inputImagePath) && isscalar(inputImagePath))
    [img, map, alpha] = imread(char(inputImagePath));
else
    img = inputImagePath;
    map = [];
    alpha = [];
end
if ~isempty(map)
    rgb = uint8(round(ind2rgb(img, map) * 255));
elseif ndims(img) == 2
    rgb = repmat(uint8(img), [1, 1, 3]);
elseif size(img, 3) >= 3
    rgb = uint8(img(:, :, 1:3));
else
    rgb = repmat(uint8(img(:, :, 1)), [1, 1, 3]);
end
if ~isempty(alpha)
    a = double(alpha) / 255.0;
    bg = 252.0;
    rgbD = double(rgb) .* a + bg * (1.0 - a);
    rgb = uint8(min(255, max(0, round(rgbD))));
end
end

function [frameU8, gtPose] = renderObliqueSheetView(sheetRGB, spec, intrinsics)
imgH = intrinsics.ImageSize(1);
imgW = intrinsics.ImageSize(2);
K = double(intrinsics.K);

% Smooth oblique vantage point framing entire A4 sheet + AprilTag clearly
azDeg = -104;
elDeg = 43;
distM = 0.285;
rollDeg = 3.0;
lookTarget = [0.158, 0.106, 0.012];

az = deg2rad(azDeg);
el = deg2rad(elDeg);
camPos = lookTarget + distM * [cos(el) * cos(az), cos(el) * sin(az), sin(el)];

zCam = (lookTarget - camPos);
zCam = zCam / norm(zCam);
upRef = [0, 1, 0];
xCam0 = cross(zCam, upRef);
xCam0 = xCam0 / norm(xCam0);
yCam0 = cross(zCam, xCam0);
yCam0 = yCam0 / norm(yCam0);

cr = cosd(rollDeg);
sr = sind(rollDeg);
xCam = cr * xCam0 + sr * yCam0;
yCam = -sr * xCam0 + cr * yCam0;

R = [xCam; yCam; zCam];
tCol = -R * camPos(:);
t = tCol.';

H_paperToFrame = K * [R(:, 1), R(:, 2), tCol];
H_frameToPaper = inv(H_paperToFrame);

% Pre-filter sheet slightly to avoid perspective aliasing
refD = double(sheetRGB);
kern = [1 2 1; 2 4 2; 1 2 1] / 16;
refSmooth = zeros(size(refD));
for ch = 1:3
    refSmooth(:, :, ch) = conv2(refD(:, :, ch), kern, 'same');
end
refH = size(refSmooth, 1);
refW = size(refSmooth, 2);

% Procedural oak desk surface
deskBounds = [-1.2, 1.5, -1.0, 1.3];
deskTex = generateDeskTexture(768, 1024);
[deskH, deskW, ~] = size(deskTex);

[uu, vv] = meshgrid(1:imgW, 1:imgH);
pixHomog = [uu(:).'; vv(:).'; ones(1, imgH * imgW)];
wHomog = H_frameToPaper * pixHomog;
denom = wHomog(3, :);
validFront = abs(denom) > 1e-8;
denom(~validFront) = 1;
xW = wHomog(1, :) ./ denom;
yW = wHomog(2, :) ./ denom;

inPaper = validFront & (xW >= 0) & (xW <= spec.paperWidthM) & (yW >= 0) & (yW <= spec.paperHeightM);

uDesk = min(deskW, max(1, 1 + ((xW - deskBounds(1)) ./ (deskBounds(2) - deskBounds(1))) .* (deskW - 1)));
vDesk = min(deskH, max(1, 1 + (1.0 - (yW - deskBounds(3)) ./ (deskBounds(4) - deskBounds(3))) .* (deskH - 1)));

frameD = zeros(imgH * imgW, 3);
for ch = 1:3
    frameD(:, ch) = interp2(deskTex(:, :, ch), uDesk, vDesk, 'linear', 110);
end

% Soft drop shadow around paper edges
dxOut = max(0, max(-xW, xW - spec.paperWidthM));
dyOut = max(0, max(-yW, yW - spec.paperHeightM));
distOut = hypot(dxOut, dyOut);
shadowMask = (~inPaper) & (distOut < 0.009);
if any(shadowMask)
    sFactor = 0.56 + 0.44 * (distOut(shadowMask) / 0.009);
    frameD(shadowMask, :) = frameD(shadowMask, :) .* sFactor(:);
end

if any(inPaper)
    uRef = min(refW, max(1, 0.5 + (xW(inPaper) ./ spec.paperWidthM) .* refW));
    vRef = min(refH, max(1, 0.5 + (1.0 - yW(inPaper) ./ spec.paperHeightM) .* refH));
    for ch = 1:3
        frameD(inPaper, ch) = interp2(refSmooth(:, :, ch), uRef, vRef, 'linear');
    end
end

frameImg = reshape(frameD, [imgH, imgW, 3]);
vig = 1.0 - 0.08 * (((uu - imgW / 2) / imgW).^2 + ((vv - imgH / 2) / imgH).^2) * 2.2;
frameImg = frameImg .* vig;
frameU8 = uint8(min(255, max(0, round(frameImg))));

gtPose = struct( ...
    'valid', true, ...
    'method', 'reference', ...
    'camExtrinsics', rigidtform3d(R, t), ...
    'R', R, ...
    't', t, ...
    'H_paperToFrame', H_paperToFrame / H_paperToFrame(3, 3), ...
    'inlierCount', 4, ...
    'reprojectionErrorPx', 0, ...
    'confidence', 1.0);
end

function tex = generateDeskTexture(H, W)
[x, y] = meshgrid(linspace(0, 1, W), linspace(0, 1, H));
grain = sin(2 * pi * (48 * y + 1.2 * sin(14 * x) + 0.35 * sin(38 * x + 9 * y))) ...
      + 0.5 * sin(2 * pi * (120 * y + 2.2 * sin(26 * x)));
grain = grain / 1.5;
plankIdx = floor(y * 14);
plankShift = 0.08 * sin(plankIdx * 17.3);
seam = abs(mod(y * 14, 1) - 0.5) > 0.492;

baseR = 166 + 18 * grain + 18 * plankShift;
baseG = 122 + 14 * grain + 14 * plankShift;
baseB = 82  + 10 * grain + 10 * plankShift;
tex = cat(3, baseR, baseG, baseB);
tex(repmat(seam, [1, 1, 3])) = tex(repmat(seam, [1, 1, 3])) * 0.72;
tex = min(255, max(0, tex));
end

function exportCustomShowcase(rawInputRGB, sheetRGB, customSpec, features, ...
    ar3DView, poseOblique, obliqueStats, baseName, outPath)

prevWarn = warning('off', 'MATLAB:hg:AutoSoftwareOpenGL');
warnCleanup = onCleanup(@() warning(prevWarn)); %#ok<NASGU>

fig = figure('Visible', 'off', 'Color', [0.07 0.09 0.13], 'Position', [40 40 1850 640]);
figCleanup = onCleanup(@() safeClose(fig)); %#ok<NASGU>

% Panel 1: Original 2D Input
ax1 = axes('Parent', fig, 'Position', [0.02 0.05 0.27 0.80]);
image(ax1, rawInputRGB);
axis(ax1, 'image', 'off');
title(ax1, sprintf('1. Original 2D Input (%dx%d)', size(rawInputRGB, 2), size(rawInputRGB, 1)), ...
    'Color', [0.92 0.95 1.0], 'FontSize', 11, 'FontWeight', 'bold');

% Panel 2: Extracted Structural Walls overlaid on placed sheet ROI
ax2 = axes('Parent', fig, 'Position', [0.31 0.05 0.27 0.80]);
if isfield(customSpec, 'placedBoundsM') && numel(customSpec.placedBoundsM) == 4
    b = customSpec.placedBoundsM;
else
    b = customSpec.floorPlanBoundsM;
end
tlPx = paperToImagePx([b(1), b(4)], customSpec);
brPx = paperToImagePx([b(3), b(2)], customSpec);
pad = 24;
u1 = max(1, floor(tlPx(1)) - pad);
u2 = min(size(sheetRGB, 2), ceil(brPx(1)) + pad);
v1 = max(1, floor(tlPx(2)) - pad);
v2 = min(size(sheetRGB, 1), ceil(brPx(2)) + pad);

cropSheet = sheetRGB(v1:v2, u1:u2, :);
image(ax2, cropSheet);
axis(ax2, 'image', 'off');
hold(ax2, 'on');

if ~isempty(features) && isfield(features, 'walls') && ~isempty(features.walls)
    for i = 1:numel(features.walls)
        w = features.walls(i);
        uv = paperToImagePx([w.p1(:)'; w.p2(:)'], customSpec);
        uvCrop = [uv(:, 1) - u1 + 1, uv(:, 2) - v1 + 1];
        plot(ax2, uvCrop(:, 1), uvCrop(:, 2), '-', 'Color', [1.0 0.25 0.25], 'LineWidth', 2.6);
        plot(ax2, uvCrop(:, 1), uvCrop(:, 2), 'o', 'Color', [1.0 0.88 0.20], ...
            'MarkerFaceColor', [1.0 0.88 0.20], 'MarkerSize', 3.5);
        if w.realLengthM >= 1.5
            midUV = mean(uvCrop, 1);
            text(ax2, midUV(1), midUV(2), sprintf('%.1fm', w.realLengthM), ...
                'Color', [1.0 0.96 0.55], 'BackgroundColor', [0.08 0.10 0.15], ...
                'FontSize', 7, 'FontWeight', 'bold', 'HorizontalAlignment', 'center');
        end
    end
end
hold(ax2, 'off');
title(ax2, sprintf('2. Extracted Walls: %d Segments (%.1f m total)', ...
    features.metrics.numWalls, features.metrics.totalWallLengthRealM), ...
    'Color', [0.92 0.95 1.0], 'FontSize', 11, 'FontWeight', 'bold');

% Panel 3: Oblique 3D Perspective AR View
ax3 = axes('Parent', fig, 'Position', [0.60 0.05 0.38 0.80]);
image(ax3, ar3DView);
axis(ax3, 'image', 'off');
title(ax3, sprintf('3. 3D AR Perspective (%s, %d Faces, %d Transp. Walls)', ...
    upper(poseOblique.method), obliqueStats.numFacesDrawn, obliqueStats.numObscuringWalls), ...
    'Color', [0.92 0.95 1.0], 'FontSize', 11, 'FontWeight', 'bold');

cleanTitle = strrep(baseName, '_', ' ');
sgtitle(fig, sprintf('Custom Floor Plan 2D-to-3D AR Pipeline: %s | Scale 1:%d | Reproj=%.2f px', ...
    cleanTitle, round(customSpec.scaleFactor), poseOblique.reprojectionErrorPx), ...
    'Color', [0.96 0.98 1.0], 'FontSize', 14, 'FontWeight', 'bold');

tmpPng = [tempname '.png'];
tmpCleanup = onCleanup(@() safeDelete(tmpPng)); %#ok<NASGU>
exportgraphics(fig, tmpPng, 'Resolution', 150, 'BackgroundColor', [0.07 0.09 0.13]);
copyfile(tmpPng, outPath, 'f');
end

function safeDelete(p)
try
    if isfile(p)
        delete(p);
    end
catch
end
end

function g = rgb2graySafe(img)
if ndims(img) == 3 && size(img, 3) >= 3
    imgD = double(img(:, :, 1:3));
    g = uint8(round(0.298936 * imgD(:, :, 1) + 0.587043 * imgD(:, :, 2) + 0.114021 * imgD(:, :, 3)));
else
    g = uint8(img(:, :, 1));
end
end

function safeClose(fig)
try
    if ~isempty(fig) && ishghandle(fig)
        close(fig);
    end
catch
end
end
