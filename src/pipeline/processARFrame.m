function [annotatedFrame, frameInfo, state] = processARFrame(frameRGB, state, opts)
%PROCESSARFRAME Process one RGB camera frame through the complete AR pipeline.
%   [annotatedFrame, frameInfo, state] = processARFrame(frameRGB, state, opts)
%
%   Executes:
%     1. Camera pose estimation (estimateFloorPlanPose) with optional
%        temporal smoothing (state.prevPose).
%     2. Planar rectification (rectifyFloorPlan) and 2D floor plan feature
%        detection (detectFloorPlanFeatures) on the first valid frame and
%        periodically every opts.redetectInterval frames (caching features
%        in state.cachedFeatures for real-time frame rates).
%     3. Scene lighting estimation (estimateSceneLighting).
%     4. Lighting-adapted, occlusion-aware 3D AR rendering (renderAROverlay).
%
%   Inputs:
%     frameRGB - HxWx3 RGB frame (uint8 or double)
%     state    - Persistent pipeline state struct (pass struct() on frame 1)
%     opts     - Optional struct with fields:
%                  poseMode           ('auto'|'apriltag'|'markerless'|'hybrid')
%                  detectionMode      ('image'|'hybrid')
%                  featureType        ('SIFT'|'ORB'|'KAZE')
%                  smoothingAlpha     (default 0.65)
%                  redetectInterval   (default 25 frames; 1 = every frame)
%                  enableTransparency (default true)
%                  showLabels         (default true)
%                  showFurnitureLabels(default true)
%                  showHUD            (default true)
%                  fps                (optional HUD FPS override, default NaN)
%
%   Outputs:
%     annotatedFrame - HxWx3 uint8 frame with 3D AR overlay and telemetry HUD
%     frameInfo      - Per-frame telemetry, pose, features, lighting, and timings
%     state          - Updated pipeline state for subsequent frames

tFrameStart = tic;

if nargin < 2 || isempty(state)
    state = struct();
end
if nargin < 3 || isempty(opts)
    opts = struct();
end

opts = fillProcessDefaults(opts);
state = ensureInitializedState(state, frameRGB);
state.frameCount = state.frameCount + 1;

% 1. Pose Estimation (with temporal smoothing when prevPose is valid)
tPoseStart = tic;
poseOpts = struct( ...
    'mode', opts.poseMode, ...
    'featureType', opts.featureType, ...
    'smoothingAlpha', opts.smoothingAlpha);
if isfield(state, 'prevPose') && isstruct(state.prevPose) && ...
        isfield(state.prevPose, 'valid') && state.prevPose.valid
    poseOpts.prevPose = state.prevPose;
end
poseResult = estimateFloorPlanPose(frameRGB, state.refImageGray, state.intrinsics, state.spec, poseOpts);
poseSec = toc(tPoseStart);

if poseResult.valid
    state.prevPose = poseResult;
end

% 2. Rectification & Floor Plan Feature Detection (cached across frames)
rectifySec = 0;
featureSec = 0;
rectifiedValid = false;
featuresUpdated = false;

needFeatures = isempty(state.cachedFeatures) || state.lastFeatureFrame == 0;
periodicRedetect = isfinite(opts.redetectInterval) && opts.redetectInterval >= 1 && ...
    (state.frameCount - state.lastFeatureFrame >= opts.redetectInterval);

if poseResult.valid && (needFeatures || (periodicRedetect && poseResult.reprojectionErrorPx <= 1.5))
    tRectStart = tic;
    [rectifiedImg, rectifiedValid] = rectifyFloorPlan(frameRGB, poseResult, state.spec);
    rectifySec = toc(tRectStart);

    if rectifiedValid
        tFeatStart = tic;
        detOpts = struct('detectionMode', opts.detectionMode);
        detFeatures = detectFloorPlanFeatures(rectifiedImg, state.spec, detOpts);
        featureSec = toc(tFeatStart);

        if shouldAcceptDetection(state.cachedFeatures, detFeatures)
            state.cachedFeatures = detFeatures;
            state.lastFeatureFrame = state.frameCount;
            state.lastRectifiedImg = rectifiedImg;
            featuresUpdated = true;
        else
            % Keep existing higher-quality cached features and reset timer
            state.lastFeatureFrame = state.frameCount;
        end
    end
end

activeFeatures = state.cachedFeatures;
if isempty(activeFeatures)
    activeFeatures = struct('walls', struct([]), 'doors', struct([]), ...
        'windows', struct([]), 'furniture', struct([]));
end

% 3. Scene Lighting Estimation
tLightStart = tic;
lighting = estimateSceneLighting(frameRGB, poseResult, state.spec);
lightingSec = toc(tLightStart);

% 4. 3D AR Overlay Rendering
tRenderStart = tic;
renderOpts = struct( ...
    'enableTransparency', opts.enableTransparency, ...
    'showLabels', opts.showLabels, ...
    'showFurnitureLabels', opts.showFurnitureLabels, ...
    'showHUD', opts.showHUD, ...
    'scaleFactor', state.spec.scaleFactor, ...
    'fps', opts.fps);
[annotatedFrame, renderStats] = renderAROverlay( ...
    frameRGB, state.intrinsics, poseResult, activeFeatures, lighting, renderOpts);
renderSec = toc(tRenderStart);

totalSec = toc(tFrameStart);

frameInfo = struct();
frameInfo.frameIdx = state.frameCount;
frameInfo.poseResult = poseResult;
frameInfo.rectifiedValid = rectifiedValid;
frameInfo.featuresUpdated = featuresUpdated;
frameInfo.features = activeFeatures;
frameInfo.lighting = lighting;
frameInfo.renderStats = renderStats;
frameInfo.timings = struct( ...
    'poseSec', poseSec, ...
    'rectifySec', rectifySec, ...
    'featureSec', featureSec, ...
    'lightingSec', lightingSec, ...
    'renderSec', renderSec, ...
    'totalSec', totalSec);
end

% =========================================================================
function opts = fillProcessDefaults(opts)
defaults = struct( ...
    'poseMode', 'auto', ...
    'detectionMode', 'image', ...
    'featureType', 'SIFT', ...
    'smoothingAlpha', 0.65, ...
    'redetectInterval', 25, ...
    'enableTransparency', true, ...
    'showLabels', true, ...
    'showFurnitureLabels', true, ...
    'showHUD', true, ...
    'fps', NaN);
fn = fieldnames(defaults);
for k = 1:numel(fn)
    if ~isfield(opts, fn{k}) || isempty(opts.(fn{k}))
        opts.(fn{k}) = defaults.(fn{k});
    end
end
end

function state = ensureInitializedState(state, frameRGB)
if ~isfield(state, 'frameCount') || isempty(state.frameCount)
    state.frameCount = 0;
end
if ~isfield(state, 'lastFeatureFrame') || isempty(state.lastFeatureFrame)
    state.lastFeatureFrame = 0;
end
if ~isfield(state, 'cachedFeatures')
    state.cachedFeatures = [];
end
if ~isfield(state, 'lastRectifiedImg')
    state.lastRectifiedImg = uint8([]);
end
if ~isfield(state, 'prevPose')
    state.prevPose = [];
end
if ~isfield(state, 'spec') || isempty(state.spec)
    state.spec = createDefaultFloorPlanSpec();
end
if ~isfield(state, 'refImageGray') || isempty(state.refImageGray)
    repoRoot = fileparts(fileparts(fileparts(mfilename('fullpath'))));
    refMat = fullfile(repoRoot, 'assets', 'floorplan_reference.mat');
    if isfile(refMat)
        loaded = load(refMat, 'refImageGray');
        if isfield(loaded, 'refImageGray')
            state.refImageGray = loaded.refImageGray;
        end
    end
    if (~isfield(state, 'refImageGray') || isempty(state.refImageGray)) && ...
            isfield(state.spec, 'referenceImagePath') && isfile(state.spec.referenceImagePath)
        refRGB = imread(state.spec.referenceImagePath);
        state.refImageGray = rgb2graySafe(refRGB);
    end
    if ~isfield(state, 'refImageGray') || isempty(state.refImageGray)
        [refRGB, state.spec] = generateFloorPlanSheet(state.spec, fullfile(repoRoot, 'assets'));
        state.refImageGray = rgb2graySafe(refRGB);
    end
end
if ~isfield(state, 'intrinsics') || isempty(state.intrinsics)
    [H, W, ~] = size(frameRGB);
    state.intrinsics = getCameraCalibration([H, W]);
end
end

function tf = shouldAcceptDetection(prevFeat, newFeat)
if isempty(prevFeat)
    tf = true;
    return;
end
pm = prevFeat.metrics;
nm = newFeat.metrics;
prevCount = pm.numWalls + pm.numDoors + pm.numWindows + pm.numFurniture;
newCount = nm.numWalls + nm.numDoors + nm.numWindows + nm.numFurniture;

if nm.numWalls < 3
    tf = false;
elseif newCount > prevCount
    tf = true;
elseif newCount < prevCount
    tf = false;
else
    % Same primitive count: only replace if wall length isn't clipped/shortened
    tf = nm.totalWallLengthRealM >= 0.98 * pm.totalWallLengthRealM;
end
end

function g = rgb2graySafe(img)
if ndims(img) == 3 && size(img, 3) >= 3
    imgD = double(img(:, :, 1:3));
    if max(imgD(:)) <= 1.0 && (isa(img, 'double') || isa(img, 'single'))
        imgD = imgD * 255.0;
    end
    g = uint8(round(0.298936 * imgD(:, :, 1) + 0.587043 * imgD(:, :, 2) + 0.114021 * imgD(:, :, 3)));
else
    g = uint8(img(:, :, 1));
end
end
