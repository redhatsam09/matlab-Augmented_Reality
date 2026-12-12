function showcasePaths = saveShowcaseImages(results, outDir)
%SAVESHOWCASEIMAGES Generate high-resolution showcase PNG figures in results/.
%   showcasePaths = saveShowcaseImages(results)
%   showcasePaths = saveShowcaseImages(results, outDir)
%
%   Saves:
%     - showcase_overview.png
%     - showcase_lighting_comparison.png
%     - showcase_occlusion_transparency.png
%     - showcase_feature_detection.png
%     - showcase_pose_modes.png

if nargin < 2 || isempty(outDir)
    repoRoot = fileparts(fileparts(fileparts(mfilename('fullpath'))));
    outDir = fullfile(repoRoot, 'results');
end
if ~exist(outDir, 'dir')
    mkdir(outDir);
end

prevWarn = warning('off', 'MATLAB:hg:AutoSoftwareOpenGL');
warnCleanup = onCleanup(@() warning(prevWarn)); %#ok<NASGU>

showcasePaths = struct();
showcasePaths.overview = generateOverviewShowcase(results, outDir);
showcasePaths.lightingComparison = generateLightingShowcase(results, outDir);
showcasePaths.occlusionTransparency = generateOcclusionShowcase(results, outDir);
showcasePaths.featureDetection = generateFeatureShowcase(results, outDir);
showcasePaths.poseModes = generatePoseModesShowcase(results, outDir);
end

% =========================================================================
function outPath = generateOverviewShowcase(results, outDir)
outPath = fullfile(outDir, 'showcase_overview.png');
samples = results.samples;
snap = chooseBestSnapshot(samples, {'overview', 'neutral', 'oblique', 'warm', 'apriltag', 'occluded'});

fig = figure('Visible', 'off', 'Color', [0.07 0.09 0.13], 'Position', [50 50 1600 920]);
figCleanup = onCleanup(@() safeClose(fig)); %#ok<NASGU>

if ~isempty(snap)
    % 2x2 hero layout: Input Frame | Rectified 2D Plan | 3D AR Overlay | Occluded Fallback
    ax1 = subplot(2, 2, 1, 'Parent', fig);
    displayImage(ax1, snap.rawFrame, sprintf('1. Raw Camera Frame (Frame %d)', snap.frameIdx));

    ax2 = subplot(2, 2, 2, 'Parent', fig);
    if ~isempty(results.rectifiedImg)
        displayImage(ax2, results.rectifiedImg, '2. Perspective-Rectified 2D Floor Plan');
    else
        displayImage(ax2, snap.rawFrame, '2. Input Floor Plan View');
    end

    ax3 = subplot(2, 2, 3, 'Parent', fig);
    displayImage(ax3, snap.annotatedFrame, ...
        sprintf('3. 3D AR Visualization (%s Lighting, %d Faces)', snap.lighting.colorTempLabel, snap.renderStats.numFacesDrawn));

    ax4 = subplot(2, 2, 4, 'Parent', fig);
    if ~isempty(samples.occluded)
        displayImage(ax4, samples.occluded.annotatedFrame, ...
            sprintf('4. AprilTag Occluded -> Markerless Fallback (Frame %d)', samples.occluded.frameIdx));
    elseif ~isempty(samples.oblique)
        displayImage(ax4, samples.oblique.annotatedFrame, ...
            sprintf('4. Oblique Occlusion-Aware Transparency (%d Obscuring Walls)', samples.oblique.stat.numObscuringWalls));
    else
        displayImage(ax4, snap.annotatedFrame, '4. AR Overlay Output');
    end
else
    ax = axes(fig);
    if isfield(results, 'annotatedFrame') && ~isempty(results.annotatedFrame)
        displayImage(ax, results.annotatedFrame, 'AR Floor Plan Output');
    end
end

s = results.summary;
sgtitle(fig, sprintf('2D-to-3D Floor Plan AR Visualizer | %d Walls (%.2f m, %.2f%% err) | %.1f%% Pose Tracked | %.1f FPS Steady-State', ...
    s.detectedWalls, s.totalWallLengthRealM, s.wallLengthErrorPct, 100 * s.poseSuccessRate, s.steadyStateFPS), ...
    'Color', [0.95 0.97 1.0], 'FontSize', 14, 'FontWeight', 'bold');

exportFigureSafe(fig, outPath);
end

% =========================================================================
function outPath = generateLightingShowcase(results, outDir)
outPath = fullfile(outDir, 'showcase_lighting_comparison.png');
samples = results.samples;
fallback = chooseBestSnapshot(samples, {'neutral', 'overview', 'warm', 'cool', 'dim'});

panels = { ...
    'neutral', 'Neutral Daylight'; ...
    'warm',    'Warm Tungsten'; ...
    'cool',    'Cool Overcast / LED'; ...
    'dim',     'Dim Directional Shadow' ...
};

fig = figure('Visible', 'off', 'Color', [0.07 0.09 0.13], 'Position', [50 50 1500 900]);
figCleanup = onCleanup(@() safeClose(fig)); %#ok<NASGU>

for i = 1:4
    key = panels{i, 1};
    baseTitle = panels{i, 2};
    snap = samples.(key);
    if isempty(snap)
        snap = fallback;
    end
    ax = subplot(2, 2, i, 'Parent', fig);
    if ~isempty(snap)
        L = snap.lighting;
        tStr = sprintf('%s (Frame %d) | Lum=%.2f Gain=%.2f Tint=[%.2f %.2f %.2f]', ...
            baseTitle, snap.frameIdx, L.meanLuminance, L.ambientGain, L.rgbTint(1), L.rgbTint(2), L.rgbTint(3));
        displayImage(ax, snap.annotatedFrame, tStr);
    else
        axis(ax, 'off');
    end
end

sgtitle(fig, 'Scene Lighting Adaptation Across Neutral, Warm, Cool, and Dim Shadow Phases', ...
    'Color', [0.95 0.97 1.0], 'FontSize', 14, 'FontWeight', 'bold');

exportFigureSafe(fig, outPath);
end

% =========================================================================
function outPath = generateOcclusionShowcase(results, outDir)
outPath = fullfile(outDir, 'showcase_occlusion_transparency.png');
samples = results.samples;
snap = chooseBestSnapshot(samples, {'oblique', 'overview', 'neutral', 'warm', 'cool'});

fig = figure('Visible', 'off', 'Color', [0.07 0.09 0.13], 'Position', [50 50 1600 620]);
figCleanup = onCleanup(@() safeClose(fig)); %#ok<NASGU>

if ~isempty(snap)
    renderBase = struct( ...
        'showLabels', true, ...
        'showFurnitureLabels', true, ...
        'showHUD', true, ...
        'scaleFactor', results.spec.scaleFactor);

    optsOpaque = renderBase;
    optsOpaque.enableTransparency = false;
    [imgOpaque, statsOpaque] = renderAROverlay( ...
        snap.rawFrame, results.intrinsics, snap.poseResult, snap.features, snap.lighting, optsOpaque);

    optsTransp = renderBase;
    optsTransp.enableTransparency = true;
    [imgTransp, statsTransp] = renderAROverlay( ...
        snap.rawFrame, results.intrinsics, snap.poseResult, snap.features, snap.lighting, optsTransp);

    ax1 = subplot(1, 2, 1, 'Parent', fig);
    displayImage(ax1, imgOpaque, ...
        sprintf('Opaque Walls (enableTransparency = false, %d Faces)', statsOpaque.numFacesDrawn));

    ax2 = subplot(1, 2, 2, 'Parent', fig);
    displayImage(ax2, imgTransp, ...
        sprintf('Occlusion-Aware Transparency (alpha=0.50 on %d Obscuring Walls)', statsTransp.numObscuringWalls));
end

sgtitle(fig, 'Automatic Depth-Sorted Occlusion Detection & Wall Transparency', ...
    'Color', [0.95 0.97 1.0], 'FontSize', 14, 'FontWeight', 'bold');

exportFigureSafe(fig, outPath);
end

% =========================================================================
function outPath = generateFeatureShowcase(results, outDir)
outPath = fullfile(outDir, 'showcase_feature_detection.png');
spec = results.spec;
features = results.features;
rectImg = results.rectifiedImg;

if isempty(rectImg) && isfield(results, 'samples') && ~isempty(results.samples.neutral)
    [rectImg, ~] = rectifyFloorPlan(results.samples.neutral.rawFrame, results.samples.neutral.poseResult, spec);
end

fig = figure('Visible', 'off', 'Color', [0.07 0.09 0.13], 'Position', [50 50 1600 580]);
figCleanup = onCleanup(@() safeClose(fig)); %#ok<NASGU>

if ~isempty(rectImg)
    ax1 = subplot(1, 2, 1, 'Parent', fig);
    displayImage(ax1, rectImg, 'Rectified Top-Down Floor Plan (Homography Warp)');

    ax2 = subplot(1, 2, 2, 'Parent', fig);
    image(ax2, rectImg);
    axis(ax2, 'image', 'off');
    hold(ax2, 'on');

    % Overlay detected walls + real-world length labels
    if ~isempty(features) && isfield(features, 'walls') && ~isempty(features.walls)
        for i = 1:numel(features.walls)
            w = features.walls(i);
            uv = paperToImagePx([w.p1(:)'; w.p2(:)'], spec);
            plot(ax2, uv(:, 1), uv(:, 2), '-', 'Color', [1.0 0.25 0.25], 'LineWidth', 3.0);
            plot(ax2, uv(:, 1), uv(:, 2), 'o', 'Color', [1.0 0.85 0.20], ...
                'MarkerFaceColor', [1.0 0.85 0.20], 'MarkerSize', 5);
            midUV = mean(uv, 1);
            % Offset wall length label inside top walls to avoid window badges
            dyLabel = -20;
            if abs(uv(1, 2) - uv(2, 2)) < 25 && midUV(2) < spec.imageSize(1) * 0.35
                dyLabel = 22;
            end
            text(ax2, midUV(1), midUV(2) + dyLabel, sprintf('%.2fm', w.realLengthM), ...
                'Color', [1.0 0.95 0.45], 'BackgroundColor', [0.08 0.10 0.15], ...
                'FontSize', 8, 'FontWeight', 'bold', 'HorizontalAlignment', 'center');
        end
    end

    % Overlay detected doors (green circles)
    if ~isempty(features) && isfield(features, 'doors') && ~isempty(features.doors)
        for i = 1:numel(features.doors)
            d = features.doors(i);
            uv = paperToImagePx(d.center(:)', spec);
            plot(ax2, uv(1), uv(2), 's', 'Color', [0.1 0.95 0.35], ...
                'MarkerSize', 12, 'LineWidth', 2.2);
            text(ax2, uv(1), uv(2) + 22, sprintf('D%d', i), ...
                'Color', [0.3 1.0 0.5], 'BackgroundColor', [0.06 0.12 0.08], ...
                'FontSize', 8, 'FontWeight', 'bold', 'HorizontalAlignment', 'center');
        end
    end

    % Overlay detected windows (cyan diamonds)
    if ~isempty(features) && isfield(features, 'windows') && ~isempty(features.windows)
        for i = 1:numel(features.windows)
            wn = features.windows(i);
            uv = paperToImagePx(wn.center(:)', spec);
            plot(ax2, uv(1), uv(2), 'd', 'Color', [0.0 0.90 1.0], ...
                'MarkerSize', 11, 'LineWidth', 2.2);
            text(ax2, uv(1), uv(2) - 22, sprintf('W%d', i), ...
                'Color', [0.3 0.95 1.0], 'BackgroundColor', [0.05 0.11 0.15], ...
                'FontSize', 8, 'FontWeight', 'bold', 'HorizontalAlignment', 'center');
        end
    end

    % Overlay detected furniture boxes + semantic labels
    if ~isempty(features) && isfield(features, 'furniture') && ~isempty(features.furniture)
        for i = 1:numel(features.furniture)
            f = features.furniture(i);
            hw = f.sizeXY(1) / 2;
            hh = f.sizeXY(2) / 2;
            ca = cosd(f.angleDeg);
            sa = sind(f.angleDeg);
            localC = [-hw -hh; hw -hh; hw hh; -hw hh; -hw -hh];
            rotC = localC * [ca sa; -sa ca] + f.center(:)';
            uvBox = paperToImagePx(rotC, spec);
            plot(ax2, uvBox(:, 1), uvBox(:, 2), '-', 'Color', [1.0 0.65 0.15], 'LineWidth', 2.2);
            cUV = paperToImagePx(f.center(:)', spec);
            lbl = 'Furniture';
            if isfield(f, 'label') && ~isempty(f.label)
                lbl = char(f.label);
            end
            text(ax2, cUV(1), cUV(2), lbl, 'Color', [1.0 1.0 1.0], ...
                'BackgroundColor', [0.15 0.10 0.05], 'FontSize', 8, ...
                'FontWeight', 'bold', 'HorizontalAlignment', 'center');
        end
    end
    hold(ax2, 'off');

    s = results.summary;
    title(ax2, sprintf('CV Detections: %d Walls (%.2f m, %.2f%% err), %d Doors, %d Windows, %d Furniture', ...
        s.detectedWalls, s.totalWallLengthRealM, s.wallLengthErrorPct, ...
        s.detectedDoors, s.detectedWindows, s.detectedFurniture), ...
        'Color', [0.92 0.95 1.0], 'FontSize', 11, 'FontWeight', 'bold');
end

sgtitle(fig, 'Rectified Computer Vision Feature Extraction (Hough Walls + Color/PCA Openings & Furniture)', ...
    'Color', [0.95 0.97 1.0], 'FontSize', 14, 'FontWeight', 'bold');

exportFigureSafe(fig, outPath);
end

% =========================================================================
function outPath = generatePoseModesShowcase(results, outDir)
outPath = fullfile(outDir, 'showcase_pose_modes.png');
samples = results.samples;
fs = results.frameStats;

fig = figure('Visible', 'off', 'Color', [0.07 0.09 0.13], 'Position', [50 50 1550 920]);
figCleanup = onCleanup(@() safeClose(fig)); %#ok<NASGU>

tagSnap = chooseBestSnapshot(samples, {'apriltag', 'neutral', 'overview'});
occSnap = chooseBestSnapshot(samples, {'occluded', 'warm', 'cool'});

ax1 = subplot(2, 2, 1, 'Parent', fig);
if ~isempty(tagSnap)
    displayImage(ax1, tagSnap.annotatedFrame, ...
        sprintf('AprilTag Pose (Frame %d, Reproj=%.2f px, Conf=%.0f%%)', ...
        tagSnap.frameIdx, tagSnap.stat.reprojectionErrorPx, 100 * tagSnap.stat.confidence));
else
    axis(ax1, 'off');
end

ax2 = subplot(2, 2, 2, 'Parent', fig);
if ~isempty(occSnap)
    displayImage(ax2, occSnap.annotatedFrame, ...
        sprintf('Occluded Tag -> Markerless SIFT Fallback (Frame %d, %d Inliers, Reproj=%.2f px)', ...
        occSnap.frameIdx, occSnap.stat.inlierCount, occSnap.stat.reprojectionErrorPx));
else
    axis(ax2, 'off');
end

ax3 = subplot(2, 1, 2, 'Parent', fig);
set(ax3, 'Color', [0.10 0.13 0.18], 'XColor', [0.85 0.88 0.92], 'YColor', [0.85 0.88 0.92]);
hold(ax3, 'on');
grid(ax3, 'on');
set(ax3, 'GridColor', [0.28 0.32 0.40], 'GridAlpha', 0.45);

idx = [fs.frameIdx];
hasGT = isfield(results.summary, 'hasGroundTruth') && results.summary.hasGroundTruth;
if hasGT
    yVals = [fs.transErrMm];
    yLabelTxt = 'Camera Translation Error (mm)';
else
    yVals = [fs.reprojectionErrorPx];
    yLabelTxt = 'Reprojection RMSE (px)';
end

yMaxVal = max([1.0, max(yVals(isfinite(yVals)))]);
ylim(ax3, [0, yMaxVal * 1.25]);
occMask = [fs.tagOccluded] | strcmpi({fs.poseMethod}, 'markerless');
if any(occMask)
    occIdx = idx(occMask);
    yTop = yMaxVal * 1.25;
    patch(ax3, [min(occIdx)-0.5, max(occIdx)+0.5, max(occIdx)+0.5, min(occIdx)-0.5], ...
        [0, 0, yTop, yTop], [0.95 0.65 0.15], 'FaceAlpha', 0.18, 'EdgeColor', 'none', ...
        'DisplayName', 'AprilTag Occluded (Markerless Fallback)');
end

tagMask = strcmpi({fs.poseMethod}, 'apriltag') & [fs.valid];
mlMask = strcmpi({fs.poseMethod}, 'markerless') & [fs.valid];

plot(ax3, idx, yVals, '-', 'Color', [0.55 0.78 0.98], 'LineWidth', 1.6, 'DisplayName', 'Pose Trajectory');
if any(tagMask)
    plot(ax3, idx(tagMask), yVals(tagMask), 'o', 'Color', [0.25 0.90 0.55], ...
        'MarkerFaceColor', [0.25 0.90 0.55], 'MarkerSize', 4.5, 'DisplayName', 'AprilTag Mode');
end
if any(mlMask)
    plot(ax3, idx(mlMask), yVals(mlMask), 's', 'Color', [1.0 0.72 0.20], ...
        'MarkerFaceColor', [1.0 0.72 0.20], 'MarkerSize', 5.5, 'DisplayName', 'Markerless Fallback');
end

if hasGT
    yyaxis(ax3, 'right');
    rotVals = [fs.rotErrDeg];
    plot(ax3, idx, rotVals, '--', 'Color', [0.96 0.45 0.60], 'LineWidth', 1.3, 'DisplayName', 'Rotation Error (deg)');
    ylim(ax3, [0, max([0.5, max(rotVals(isfinite(rotVals)))]) * 1.25]);
    ylabel(ax3, 'Rotation Error (deg)', 'Color', [0.96 0.55 0.68]);
    set(ax3, 'YColor', [0.96 0.55 0.68]);
    yyaxis(ax3, 'left');
end
set(ax3, 'YColor', [0.75 0.88 1.0]);

xlabel(ax3, 'Video Frame Index', 'Color', [0.90 0.92 0.96], 'FontSize', 11);
ylabel(ax3, yLabelTxt, 'Color', [0.75 0.88 1.0], 'FontSize', 11);
title(ax3, 'Per-Frame Pose Accuracy Across Camera Orbit, Varying Lighting & AprilTag Occlusion', ...
    'Color', [0.92 0.95 1.0], 'FontSize', 11, 'FontWeight', 'bold');
lg = legend(ax3, 'Location', 'northwest', 'NumColumns', 2, 'TextColor', [0.92 0.95 1.0], 'Color', [0.12 0.15 0.22]);
lg.EdgeColor = [0.35 0.40 0.50];
hold(ax3, 'off');

sgtitle(fig, 'Hybrid Pose Tracking: Fiducial AprilTag + Seamless Markerless SIFT Fallback', ...
    'Color', [0.95 0.97 1.0], 'FontSize', 14, 'FontWeight', 'bold');

exportFigureSafe(fig, outPath);
end

% =========================================================================
function snap = chooseBestSnapshot(samples, keys)
snap = [];
if isempty(samples) || ~isstruct(samples)
    return;
end
for i = 1:numel(keys)
    k = keys{i};
    if isfield(samples, k) && ~isempty(samples.(k))
        snap = samples.(k);
        return;
    end
end
end

function displayImage(ax, img, titleText)
image(ax, img);
axis(ax, 'image', 'off');
title(ax, titleText, 'Color', [0.92 0.95 1.0], 'FontSize', 11, 'FontWeight', 'bold');
end

function safeClose(fig)
try
    if ~isempty(fig) && ishghandle(fig)
        close(fig);
    end
catch
end
end

function exportFigureSafe(fig, outPath)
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
