function results = runARPipeline(inputSource, opts)
%RUNARPIPELINE Run the full AR floor plan pipeline on a video file, image, or frame set.
%   results = runARPipeline(inputSource)
%   results = runARPipeline(inputSource, opts)
%
%   Inputs:
%     inputSource - Path to a video (.avi/.mp4/.mov) or image (.png/.jpg/.tif),
%                   HxWx3 RGB image, HxWx3xN stack, or cell array of frames.
%     opts        - Optional struct with fields:
%                     poseMode           ('auto'|'apriltag'|'markerless'|'hybrid', default 'auto')
%                     detectionMode      ('image'|'hybrid', default 'image')
%                     featureType        ('SIFT'|'ORB'|'KAZE', default 'SIFT')
%                     smoothingAlpha     (default 0.65)
%                     redetectInterval   (default 25)
%                     maxFrames          (default inf)
%                     outputVideoPath    (default '')
%                     outputImagePath    (default '')
%                     metadataPath       (optional ground-truth .mat path)
%                     calibrationPath    (optional intrinsics .mat path)
%                     intrinsics         (optional cameraIntrinsics/struct)
%                     spec               (optional floor plan spec struct)
%                     refImageGray       (optional reference sheet grayscale)
%                     showUI             (default false)
%                     enableTransparency (default true)
%                     showLabels         (default true)
%                     showFurnitureLabels(default true)
%                     showHUD            (default true)
%                     verbose            (default true)
%
%   Output:
%     results - Struct containing summary metrics, per-frame telemetry
%               (frameStats), detected features, rectifiedImg, output paths,
%               and captured key frames (samples).

if nargin < 2 || isempty(opts)
    opts = struct();
end
opts = fillPipelineDefaults(opts);

repoRoot = fileparts(fileparts(fileparts(mfilename('fullpath'))));
[spec, refImageRGB, refImageGray] = loadReferenceData(repoRoot, opts);

% Determine input source type and frame reader
[inputType, readerObj, singleFrame, frameCell, totalAvailable, videoFPS] = resolveInputSource(inputSource);
numToProcess = min(totalAvailable, opts.maxFrames);
if numToProcess < 1
    error('runARPipeline:NoFrames', 'Input source contains zero frames.');
end

% Load optional ground-truth metadata (e.g., assets/demo_video_metadata.mat)
gtFrames = [];
gtIntrinsics = [];
if ~isempty(opts.metadataPath) && isfile(opts.metadataPath)
    metaLoaded = load(opts.metadataPath);
    if isfield(metaLoaded, 'frames')
        gtFrames = metaLoaded.frames;
    end
    if isfield(metaLoaded, 'intrinsics')
        gtIntrinsics = metaLoaded.intrinsics;
    end
end

% Read first frame to get exact dimensions for intrinsics calibration
firstFrame = readNextFrame(inputType, readerObj, singleFrame, frameCell, 1);
[frameH, frameW, ~] = size(firstFrame);

intrinsics = resolveIntrinsics(opts, gtIntrinsics, [frameH, frameW]);

% Prepare pipeline state
state = struct();
state.spec = spec;
state.refImageGray = refImageGray;
state.refImageRGB = refImageRGB;
state.intrinsics = intrinsics;
state.frameCount = 0;
state.lastFeatureFrame = 0;
state.cachedFeatures = [];
state.lastRectifiedImg = uint8([]);
state.prevPose = [];

% Prepare VideoWriter if requested for multi-frame video output
vw = [];
outVideoPath = '';
tmpVideoPath = '';
if strcmp(inputType, 'video') || (numToProcess > 1 && ~isempty(opts.outputVideoPath))
    if ~isempty(opts.outputVideoPath)
        outVideoPath = opts.outputVideoPath;
        outFolder = fileparts(outVideoPath);
        if ~isempty(outFolder) && ~exist(outFolder, 'dir')
            mkdir(outFolder);
        end
        tmpVideoPath = [tempname '.avi'];
        vw = VideoWriter(tmpVideoPath, 'Motion JPEG AVI');
        vw.FrameRate = videoFPS;
        vw.Quality = 92;
        open(vw);
        vwCleanup = onCleanup(@() safeCloseVideoWriter(vw, tmpVideoPath)); %#ok<NASGU>
    end
end

% Prepare optional live UI figure
uiFig = [];
uiImgHandle = [];
if opts.showUI
    uiFig = figure('Name', 'AR Floor Plan Visualizer', 'NumberTitle', 'off');
    ax = axes(uiFig);
    uiImgHandle = image(ax, firstFrame);
    axis(ax, 'image', 'off');
    title(ax, 'AR Floor Plan Pipeline');
    drawnow;
    figCleanup = onCleanup(@() safeCloseFigure(uiFig)); %#ok<NASGU>
end

statTemplate = struct( ...
    'frameIdx', 0, ...
    'valid', false, ...
    'poseMethod', 'none', ...
    'confidence', 0, ...
    'reprojectionErrorPx', inf, ...
    'inlierCount', 0, ...
    'lightingLabel', 'Neutral', ...
    'meanLuminance', 0, ...
    'ambientGain', 1, ...
    'numWalls', 0, ...
    'numDoors', 0, ...
    'numWindows', 0, ...
    'numFurniture', 0, ...
    'numObscuringWalls', 0, ...
    'numFacesDrawn', 0, ...
    'featuresUpdated', false, ...
    'poseSec', 0, ...
    'rectifySec', 0, ...
    'featureSec', 0, ...
    'lightingSec', 0, ...
    'renderSec', 0, ...
    'totalTimeSec', 0, ...
    'transErrMm', NaN, ...
    'rotErrDeg', NaN, ...
    'tagOccluded', false);
frameStats = repmat(statTemplate, numToProcess, 1);

samples = struct();
samples.neutral = [];
samples.warm = [];
samples.cool = [];
samples.dim = [];
samples.apriltag = [];
samples.occluded = [];
samples.oblique = [];
samples.overview = [];
samples.maxObscuringWalls = -1;
samples.annotatedImage = uint8([]);
samples.rawImage = uint8([]);

procOpts = struct( ...
    'poseMode', opts.poseMode, ...
    'detectionMode', opts.detectionMode, ...
    'featureType', opts.featureType, ...
    'smoothingAlpha', opts.smoothingAlpha, ...
    'redetectInterval', opts.redetectInterval, ...
    'enableTransparency', opts.enableTransparency, ...
    'showLabels', opts.showLabels, ...
    'showFurnitureLabels', opts.showFurnitureLabels, ...
    'showHUD', opts.showHUD);

if opts.verbose
    fprintf('[Pipeline] Processing %d frame(s) [pose=%s, detect=%s]...\n', ...
        numToProcess, opts.poseMode, opts.detectionMode);
end

lastAnnotated = uint8([]);
for k = 1:numToProcess
    if k == 1
        frameRGB = firstFrame;
    else
        frameRGB = readNextFrame(inputType, readerObj, singleFrame, frameCell, k);
    end
    if isempty(frameRGB)
        frameStats = frameStats(1:(k - 1));
        break;
    end

    [annotatedFrame, info, state] = processARFrame(frameRGB, state, procOpts);
    lastAnnotated = annotatedFrame;

    if ~isempty(vw)
        writeVideo(vw, annotatedFrame);
    end

    if opts.showUI && ~isempty(uiFig) && ishghandle(uiFig)
        set(uiImgHandle, 'CData', annotatedFrame);
        drawnow limitrate;
    end

    % Record per-frame telemetry
    fs = statTemplate;
    fs.frameIdx = k;
    fs.valid = logical(info.poseResult.valid);
    fs.poseMethod = char(info.poseResult.method);
    fs.confidence = info.poseResult.confidence;
    fs.reprojectionErrorPx = info.poseResult.reprojectionErrorPx;
    fs.inlierCount = info.poseResult.inlierCount;
    fs.lightingLabel = char(info.lighting.colorTempLabel);
    fs.meanLuminance = info.lighting.meanLuminance;
    fs.ambientGain = info.lighting.ambientGain;
    fs.numWalls = numel(info.features.walls);
    fs.numDoors = numel(info.features.doors);
    fs.numWindows = numel(info.features.windows);
    fs.numFurniture = numel(info.features.furniture);
    fs.numObscuringWalls = info.renderStats.numObscuringWalls;
    fs.numFacesDrawn = info.renderStats.numFacesDrawn;
    fs.featuresUpdated = info.featuresUpdated;
    fs.poseSec = info.timings.poseSec;
    fs.rectifySec = info.timings.rectifySec;
    fs.featureSec = info.timings.featureSec;
    fs.lightingSec = info.timings.lightingSec;
    fs.renderSec = info.timings.renderSec;
    fs.totalTimeSec = info.timings.totalSec;

    if ~isempty(gtFrames) && k <= numel(gtFrames)
        gt = gtFrames(k);
        if isfield(gt, 'tagOccluded')
            fs.tagOccluded = logical(gt.tagOccluded);
        end
        if fs.valid && isfield(gt, 'R') && isfield(gt, 't')
            [fs.transErrMm, fs.rotErrDeg] = computePoseErrors(info.poseResult.R, info.poseResult.t, gt.R, gt.t);
        end
    end
    frameStats(k) = fs;

    % Capture representative frames for showcase visualization
    samples = updateSampleSnapshots(samples, k, frameRGB, annotatedFrame, info, fs);
end

if ~isempty(vw)
    safeCloseVideoWriter(vw, '');
    vw = [];
    if ~isempty(tmpVideoPath) && isfile(tmpVideoPath)
        copyfile(tmpVideoPath, outVideoPath, 'f');
        delete(tmpVideoPath);
        tmpVideoPath = '';
    end
end

if numToProcess == 1
    samples.rawImage = firstFrame;
    samples.annotatedImage = lastAnnotated;
end

% Save single annotated image if requested
outImagePath = '';
if ~isempty(opts.outputImagePath) && ~isempty(lastAnnotated)
    outImagePath = opts.outputImagePath;
    outImgDir = fileparts(outImagePath);
    if ~isempty(outImgDir) && ~exist(outImgDir, 'dir')
        mkdir(outImgDir);
    end
    imwrite(lastAnnotated, outImagePath);
end

summary = buildSummaryMetrics(frameStats, state.cachedFeatures, spec);

results = struct();
results.inputType = inputType;
results.numFramesProcessed = numel(frameStats);
results.outputVideoPath = outVideoPath;
results.outputImagePath = outImagePath;
results.annotatedFrame = lastAnnotated;
results.spec = spec;
results.intrinsics = intrinsics;
results.features = state.cachedFeatures;
results.rectifiedImg = state.lastRectifiedImg;
results.frameStats = frameStats;
results.summary = summary;
results.samples = samples;

if opts.verbose
    printSummary(summary, outVideoPath, outImagePath);
end
end

% =========================================================================
function opts = fillPipelineDefaults(opts)
defaults = struct( ...
    'poseMode', 'auto', ...
    'detectionMode', 'image', ...
    'featureType', 'SIFT', ...
    'smoothingAlpha', 0.65, ...
    'redetectInterval', 25, ...
    'maxFrames', inf, ...
    'outputVideoPath', '', ...
    'outputImagePath', '', ...
    'metadataPath', '', ...
    'calibrationPath', '', ...
    'intrinsics', [], ...
    'spec', [], ...
    'refImageGray', [], ...
    'showUI', false, ...
    'enableTransparency', true, ...
    'showLabels', true, ...
    'showFurnitureLabels', true, ...
    'showHUD', true, ...
    'verbose', true);
fn = fieldnames(defaults);
for i = 1:numel(fn)
    if ~isfield(opts, fn{i}) || isempty(opts.(fn{i}))
        opts.(fn{i}) = defaults.(fn{i});
    end
end
end

function [spec, refImageRGB, refImageGray] = loadReferenceData(repoRoot, opts)
spec = opts.spec;
refImageRGB = [];
refImageGray = opts.refImageGray;

assetsDir = fullfile(repoRoot, 'assets');
refMat = fullfile(assetsDir, 'floorplan_reference.mat');
if (isempty(spec) || isempty(refImageGray)) && isfile(refMat)
    loaded = load(refMat);
    if isempty(spec) && isfield(loaded, 'spec')
        spec = loaded.spec;
    end
    if isfield(loaded, 'refImageRGB')
        refImageRGB = loaded.refImageRGB;
    end
    if isempty(refImageGray) && isfield(loaded, 'refImageGray')
        refImageGray = loaded.refImageGray;
    end
end

if isempty(spec)
    spec = createDefaultFloorPlanSpec();
end
if isempty(refImageGray)
    if isfield(spec, 'referenceImagePath') && isfile(spec.referenceImagePath)
        refImageRGB = imread(spec.referenceImagePath);
    else
        [refImageRGB, spec] = generateFloorPlanSheet(spec, assetsDir);
    end
    if ndims(refImageRGB) == 3 && size(refImageRGB, 3) >= 3
        refImageGray = uint8(round(0.298936 * double(refImageRGB(:,:,1)) + ...
            0.587043 * double(refImageRGB(:,:,2)) + 0.114021 * double(refImageRGB(:,:,3))));
    else
        refImageGray = uint8(refImageRGB);
    end
end
end

function [inputType, readerObj, singleFrame, frameCell, totalAvailable, fps] = resolveInputSource(inputSource)
readerObj = [];
singleFrame = [];
frameCell = {};
fps = 24;

if ischar(inputSource) || (isstring(inputSource) && isscalar(inputSource))
    p = char(inputSource);
    if ~isfile(p)
        error('runARPipeline:FileNotFound', 'Input file not found: %s', p);
    end
    [~, ~, ext] = fileparts(p);
    ext = lower(ext);
    if ismember(ext, {'.avi', '.mp4', '.mov', '.m4v', '.wmv', '.mkv'})
        inputType = 'video';
        readerObj = VideoReader(p);
        fps = readerObj.FrameRate;
        if isempty(fps) || ~isfinite(fps) || fps <= 0
            fps = 24;
        end
        totalAvailable = max(1, floor(readerObj.Duration * fps));
        if isprop(readerObj, 'NumFrames') && ~isempty(readerObj.NumFrames) && readerObj.NumFrames > 0
            totalAvailable = readerObj.NumFrames;
        end
    else
        inputType = 'image';
        singleFrame = imread(p);
        totalAvailable = 1;
    end
elseif isnumeric(inputSource)
    if ndims(inputSource) <= 3
        inputType = 'image';
        singleFrame = inputSource;
        totalAvailable = 1;
    elseif ndims(inputSource) == 4
        inputType = 'stack';
        totalAvailable = size(inputSource, 4);
        frameCell = cell(1, totalAvailable);
        for k = 1:totalAvailable
            frameCell{k} = inputSource(:, :, :, k);
        end
    else
        error('runARPipeline:InvalidInput', 'Unsupported numeric array dimensions.');
    end
elseif iscell(inputSource)
    inputType = 'stack';
    frameCell = inputSource;
    totalAvailable = numel(frameCell);
else
    error('runARPipeline:InvalidInput', 'Unsupported inputSource type.');
end
end

function frame = readNextFrame(inputType, readerObj, singleFrame, frameCell, idx)
switch inputType
    case 'video'
        if hasFrame(readerObj)
            frame = readFrame(readerObj);
        else
            frame = [];
        end
    case 'image'
        if idx == 1
            frame = singleFrame;
        else
            frame = [];
        end
    case 'stack'
        if idx <= numel(frameCell)
            frame = frameCell{idx};
        else
            frame = [];
        end
end
end

function intrinsics = resolveIntrinsics(opts, gtIntrinsics, imgSize)
if ~isempty(opts.calibrationPath)
    intrinsics = getCameraCalibration(opts.calibrationPath, imgSize);
elseif ~isempty(opts.intrinsics)
    intrinsics = getCameraCalibration(opts.intrinsics, imgSize);
elseif ~isempty(gtIntrinsics)
    intrinsics = getCameraCalibration(gtIntrinsics, imgSize);
else
    intrinsics = getCameraCalibration(imgSize);
end
end

function [transErrMm, rotErrDeg] = computePoseErrors(R_est, t_est, R_gt, t_gt)
cEst = -double(R_est)' * double(t_est(:));
cGt = -double(R_gt)' * double(t_gt(:));
transErrMm = norm(cEst - cGt) * 1000.0;
dR = double(R_gt)' * double(R_est);
cosAng = max(-1.0, min(1.0, (trace(dR) - 1.0) / 2.0));
rotErrDeg = rad2deg(acos(cosAng));
end

function samples = updateSampleSnapshots(samples, k, rawFrame, annFrame, info, fs)
if ~fs.valid
    return;
end
snap = struct( ...
    'frameIdx', k, ...
    'rawFrame', rawFrame, ...
    'annotatedFrame', annFrame, ...
    'poseResult', info.poseResult, ...
    'features', info.features, ...
    'lighting', info.lighting, ...
    'renderStats', info.renderStats, ...
    'stat', fs);

lbl = lower(fs.lightingLabel);
if strcmp(lbl, 'neutral') && (isempty(samples.neutral) || k == 15)
    samples.neutral = snap;
elseif strcmp(lbl, 'warm') && (isempty(samples.warm) || k == 38)
    samples.warm = snap;
elseif strcmp(lbl, 'cool') && ~fs.tagOccluded && (isempty(samples.cool) || k == 55)
    samples.cool = snap;
elseif strcmp(lbl, 'dim') && (isempty(samples.dim) || k == 88)
    samples.dim = snap;
end

if strcmpi(fs.poseMethod, 'apriltag') && (isempty(samples.apriltag) || k == 15)
    samples.apriltag = snap;
end
if (fs.tagOccluded || strcmpi(fs.poseMethod, 'markerless')) && (isempty(samples.occluded) || k == 68)
    samples.occluded = snap;
end
if fs.numObscuringWalls > samples.maxObscuringWalls || (fs.numObscuringWalls == samples.maxObscuringWalls && k <= 30)
    samples.maxObscuringWalls = fs.numObscuringWalls;
    samples.oblique = snap;
end
if isempty(samples.overview) || (k >= 12 && k <= 26 && fs.numObscuringWalls >= 2)
    if isempty(samples.overview) || fs.numObscuringWalls >= samples.overview.stat.numObscuringWalls
        samples.overview = snap;
    end
end
end

function summary = buildSummaryMetrics(frameStats, cachedFeatures, spec)
n = numel(frameStats);
validMask = [frameStats.valid];
nValid = nnz(validMask);

summary = struct();
summary.totalFrames = n;
summary.validPoseFrames = nValid;
summary.poseSuccessRate = nValid / max(1, n);
summary.apriltagFrames = nnz(validMask & strcmpi({frameStats.poseMethod}, 'apriltag'));
summary.markerlessFrames = nnz(validMask & strcmpi({frameStats.poseMethod}, 'markerless'));
summary.meanConfidence = meanOrNaN([frameStats(validMask).confidence]);
summary.meanReprojErrorPx = meanOrNaN([frameStats(validMask).reprojectionErrorPx]);

totalTimes = [frameStats.totalTimeSec];
poseTimes = [frameStats.poseSec];
renderTimes = [frameStats.renderSec];
steadyMask = ~[frameStats.featuresUpdated];

summary.meanFrameTimeSec = meanOrNaN(totalTimes);
summary.meanProcessingFPS = 1.0 / max(1e-6, summary.meanFrameTimeSec);
summary.meanPoseTimeSec = meanOrNaN(poseTimes);
summary.meanRenderTimeSec = meanOrNaN(renderTimes);
if any(steadyMask)
    summary.steadyStateFrameTimeSec = meanOrNaN(totalTimes(steadyMask));
else
    summary.steadyStateFrameTimeSec = summary.meanFrameTimeSec;
end
summary.steadyStateFPS = 1.0 / max(1e-6, summary.steadyStateFrameTimeSec);
summary.renderOnlyFPS = 1.0 / max(1e-6, summary.meanRenderTimeSec);

% Ground-truth accuracy metrics (if metadata was supplied)
transErrs = [frameStats.transErrMm];
rotErrs = [frameStats.rotErrDeg];
gtValid = validMask & isfinite(transErrs);
if any(gtValid)
    summary.hasGroundTruth = true;
    summary.meanTransErrMm = mean(transErrs(gtValid));
    summary.medianTransErrMm = median(transErrs(gtValid));
    summary.meanRotErrDeg = mean(rotErrs(gtValid));
    summary.medianRotErrDeg = median(rotErrs(gtValid));

    occMask = [frameStats.tagOccluded];
    summary.occludedFrames = nnz(occMask);
    summary.occludedValidFrames = nnz(occMask & validMask);
    if summary.occludedFrames > 0
        summary.occludedFallbackRate = summary.occludedValidFrames / summary.occludedFrames;
    else
        summary.occludedFallbackRate = NaN;
    end
else
    summary.hasGroundTruth = false;
    summary.meanTransErrMm = NaN;
    summary.medianTransErrMm = NaN;
    summary.meanRotErrDeg = NaN;
    summary.medianRotErrDeg = NaN;
    summary.occludedFrames = 0;
    summary.occludedValidFrames = 0;
    summary.occludedFallbackRate = NaN;
end

% Feature accuracy metrics
expectedWallLen = sum([spec.walls.realLengthM]);
summary.expectedWallLengthRealM = expectedWallLen;
if ~isempty(cachedFeatures) && isfield(cachedFeatures, 'walls')
    summary.detectedWalls = numel(cachedFeatures.walls);
    summary.detectedDoors = numel(cachedFeatures.doors);
    summary.detectedWindows = numel(cachedFeatures.windows);
    summary.detectedFurniture = numel(cachedFeatures.furniture);
    if ~isempty(cachedFeatures.walls)
        summary.totalWallLengthRealM = sum([cachedFeatures.walls.realLengthM]);
    else
        summary.totalWallLengthRealM = 0;
    end
    summary.wallLengthErrorPct = 100.0 * abs(summary.totalWallLengthRealM - expectedWallLen) / max(1e-6, expectedWallLen);
else
    summary.detectedWalls = 0;
    summary.detectedDoors = 0;
    summary.detectedWindows = 0;
    summary.detectedFurniture = 0;
    summary.totalWallLengthRealM = 0;
    summary.wallLengthErrorPct = 100.0;
end
end

function m = meanOrNaN(v)
v = v(isfinite(v));
if isempty(v)
    m = NaN;
else
    m = mean(v);
end
end

function printSummary(s, outVideoPath, outImagePath)
fprintf('\n==============================================================\n');
fprintf('  AR Floor Plan Pipeline Summary\n');
fprintf('==============================================================\n');
fprintf('  Frames Processed      : %d (Valid Pose: %d, %.1f%%)\n', ...
    s.totalFrames, s.validPoseFrames, 100 * s.poseSuccessRate);
fprintf('  Pose Methods          : AprilTag=%d, Markerless=%d\n', ...
    s.apriltagFrames, s.markerlessFrames);
fprintf('  Mean Reproj Error     : %.3f px (Conf: %.2f)\n', ...
    s.meanReprojErrorPx, s.meanConfidence);
if s.hasGroundTruth
    fprintf('  GT Translation Error  : %.2f mm mean (%.2f mm median)\n', ...
        s.meanTransErrMm, s.medianTransErrMm);
    fprintf('  GT Rotation Error     : %.3f deg mean (%.3f deg median)\n', ...
        s.meanRotErrDeg, s.medianRotErrDeg);
    if s.occludedFrames > 0
        fprintf('  Occluded Fallback     : %d/%d frames tracked (%.1f%%)\n', ...
            s.occludedValidFrames, s.occludedFrames, 100 * s.occludedFallbackRate);
    end
end
fprintf('  Detected Features     : %d walls, %d doors, %d windows, %d furniture\n', ...
    s.detectedWalls, s.detectedDoors, s.detectedWindows, s.detectedFurniture);
fprintf('  Total Wall Length     : %.2f m (expected %.2f m, err %.3f%%)\n', ...
    s.totalWallLengthRealM, s.expectedWallLengthRealM, s.wallLengthErrorPct);
fprintf('  Pipeline Throughput   : %.1f FPS overall | %.1f FPS steady-state | %.1f FPS render\n', ...
    s.meanProcessingFPS, s.steadyStateFPS, s.renderOnlyFPS);
if ~isempty(outVideoPath)
    fprintf('  Output Video          : %s\n', outVideoPath);
end
if ~isempty(outImagePath)
    fprintf('  Output Image          : %s\n', outImagePath);
end
fprintf('==============================================================\n\n');
end

function safeCloseVideoWriter(vw, tmpPath)
try
    if ~isempty(vw)
        close(vw);
    end
catch
end
if nargin >= 2 && ~isempty(tmpPath) && isfile(tmpPath)
    try
        delete(tmpPath);
    catch
    end
end
end

function safeCloseFigure(fig)
try
    if ~isempty(fig) && ishghandle(fig)
        close(fig);
    end
catch
end
end
