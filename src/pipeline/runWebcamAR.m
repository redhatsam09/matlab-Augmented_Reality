function results = runWebcamAR(opts)
%RUNWEBCAMAR Run real-time 2D-to-3D AR floor plan tracking on a live webcam feed.
%   results = runWebcamAR()
%   results = runWebcamAR(opts)
%
%   Checks for MATLAB Support Package for USB Webcams and connected camera
%   hardware. If none is available (e.g., headless environments), exits
%   cleanly with clear setup instructions.
%
%   Optional opts struct fields:
%     cameraIndex        (integer or camera name, default 1)
%     calibrationPath    (path to camera calibration .mat, default '')
%     poseMode           ('auto'|'apriltag'|'markerless'|'hybrid', default 'auto')
%     detectionMode      ('image'|'hybrid', default 'image')
%     featureType        ('SIFT'|'ORB'|'KAZE', default 'SIFT')
%     redetectInterval   (default 30 frames)
%     smoothingAlpha     (default 0.65)
%     maxFrames          (default inf)
%     enableTransparency (default true)
%     showLabels         (default true)
%     showHUD            (default true)

if nargin < 1 || isempty(opts)
    opts = struct();
end
opts = fillWebcamDefaults(opts);

results = struct( ...
    'status', 'uninitialized', ...
    'framesProcessed', 0, ...
    'validPoseFrames', 0, ...
    'meanFPS', 0, ...
    'message', '');

% 1. Check webcam support package and connected hardware gracefully
if exist('webcam', 'file') ~= 2 && exist('webcamlist', 'file') ~= 2
    msg = buildNoWebcamHelp('MATLAB Support Package for USB Webcams (webcam / webcamlist) is not installed.');
    fprintf('%s\n', msg);
    results.status = 'no_webcam_support';
    results.message = msg;
    return;
end

camList = {};
try
    camList = webcamlist;
catch ME
    msg = buildNoWebcamHelp(sprintf('Unable to query webcam devices (%s).', ME.message));
    fprintf('%s\n', msg);
    results.status = 'no_webcam';
    results.message = msg;
    return;
end

if isempty(camList)
    msg = buildNoWebcamHelp('No webcam hardware detected on this system.');
    fprintf('%s\n', msg);
    results.status = 'no_webcam';
    results.message = msg;
    return;
end

% 2. Connect to selected camera
cam = [];
try
    if ischar(opts.cameraIndex) || isstring(opts.cameraIndex)
        cam = webcam(char(opts.cameraIndex));
    else
        idx = max(1, min(numel(camList), round(double(opts.cameraIndex))));
        cam = webcam(idx);
    end
catch ME
    msg = buildNoWebcamHelp(sprintf('Failed to open webcam (%s).', ME.message));
    fprintf('%s\n', msg);
    results.status = 'webcam_open_failed';
    results.message = msg;
    return;
end
camCleanup = onCleanup(@() safeClearCam(cam)); %#ok<NASGU>

% 3. Grab initial frame and initialize pipeline state
firstFrame = snapshot(cam);
[H, W, ~] = size(firstFrame);

repoRoot = fileparts(fileparts(fileparts(mfilename('fullpath'))));
assetsDir = fullfile(repoRoot, 'assets');
refMat = fullfile(assetsDir, 'floorplan_reference.mat');
spec = createDefaultFloorPlanSpec();
refImageGray = uint8([]);
if isfile(refMat)
    loaded = load(refMat, 'spec', 'refImageGray');
    if isfield(loaded, 'spec'), spec = loaded.spec; end
    if isfield(loaded, 'refImageGray'), refImageGray = loaded.refImageGray; end
end
if isempty(refImageGray)
    [refRGB, spec] = generateFloorPlanSheet(spec, assetsDir);
    refImageGray = uint8(round(0.298936 * double(refRGB(:,:,1)) + ...
        0.587043 * double(refRGB(:,:,2)) + 0.114021 * double(refRGB(:,:,3))));
end

if ~isempty(opts.calibrationPath)
    intrinsics = getCameraCalibration(opts.calibrationPath, [H, W]);
else
    intrinsics = getCameraCalibration([H, W]);
end

state = struct( ...
    'spec', spec, ...
    'refImageGray', refImageGray, ...
    'intrinsics', intrinsics, ...
    'frameCount', 0, ...
    'lastFeatureFrame', 0, ...
    'cachedFeatures', [], ...
    'lastRectifiedImg', uint8([]), ...
    'prevPose', []);

% 4. Create interactive figure with clean close and key-quit handling
stopFlag = false;
fig = figure('Name', 'Live Webcam 2D-to-3D Floor Plan AR (Press Q or close window to stop)', ...
    'NumberTitle', 'off', ...
    'CloseRequestFcn', @onCloseRequest, ...
    'KeyPressFcn', @onKeyPress);
figCleanup = onCleanup(@() safeCloseFig(fig)); %#ok<NASGU>

ax = axes(fig);
imgHandle = image(ax, firstFrame);
axis(ax, 'image', 'off');
title(ax, 'Initializing Live AR Tracking...');
drawnow;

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

framesProcessed = 0;
validPoseFrames = 0;
tLoopStart = tic;

while ~stopFlag && ishghandle(fig) && framesProcessed < opts.maxFrames
    frameRGB = snapshot(cam);
    framesProcessed = framesProcessed + 1;

    elapsed = max(1e-4, toc(tLoopStart));
    procOpts.fps = framesProcessed / elapsed;

    [annotatedFrame, info, state] = processARFrame(frameRGB, state, procOpts);
    if info.poseResult.valid
        validPoseFrames = validPoseFrames + 1;
    end

    if ishghandle(fig) && ishghandle(imgHandle)
        set(imgHandle, 'CData', annotatedFrame);
        title(ax, sprintf('Live AR | Pose: %s (Conf %.0f%%) | %.1f FPS | Press Q to quit', ...
            upper(info.poseResult.method), 100 * info.poseResult.confidence, procOpts.fps));
        drawnow limitrate;
    end
end

totalSec = max(1e-4, toc(tLoopStart));
results.status = 'completed';
results.framesProcessed = framesProcessed;
results.validPoseFrames = validPoseFrames;
results.meanFPS = framesProcessed / totalSec;
results.message = sprintf('Processed %d webcam frames at %.1f FPS (%d valid poses).', ...
    framesProcessed, results.meanFPS, validPoseFrames);
fprintf('%s\n', results.message);

    function onCloseRequest(~, ~)
        stopFlag = true;
        delete(fig);
    end

    function onKeyPress(~, evt)
        if ismember(lower(evt.Key), {'q', 'escape'})
            stopFlag = true;
        end
    end
end

% =========================================================================
function opts = fillWebcamDefaults(opts)
defaults = struct( ...
    'cameraIndex', 1, ...
    'calibrationPath', '', ...
    'poseMode', 'auto', ...
    'detectionMode', 'image', ...
    'featureType', 'SIFT', ...
    'redetectInterval', 30, ...
    'smoothingAlpha', 0.65, ...
    'maxFrames', inf, ...
    'enableTransparency', true, ...
    'showLabels', true, ...
    'showFurnitureLabels', true, ...
    'showHUD', true);
fn = fieldnames(defaults);
for i = 1:numel(fn)
    if ~isfield(opts, fn{i}) || isempty(opts.(fn{i}))
        opts.(fn{i}) = defaults.(fn{i});
    end
end
end

function msg = buildNoWebcamHelp(reason)
msg = sprintf([ ...
    '\n[Webcam Mode] %s\n' ...
    'To use live webcam AR:\n' ...
    '  1. Install "MATLAB Support Package for USB Webcams" via Add-On Explorer.\n' ...
    '  2. Print assets/floorplan_printable.png on A4 landscape paper.\n' ...
    '  3. Connect a USB camera (or stream from MATLAB Mobile / IP camera).\n' ...
    '  4. Run: runProject(''webcam'') or runProject(''webcam'', ''CalibrationPath'', ''my_cam.mat'')\n' ...
    'To test immediately without webcam hardware, run:\n' ...
    '  runProject(''demo'')\n' ...
    '  runProject(''image'', ''InputPath'', ''path/to/photo.jpg'')\n'], reason);
end

function safeClearCam(cam)
try
    clear cam; %#ok<CLSCR>
catch
end
end

function safeCloseFig(fig)
try
    if ~isempty(fig) && ishghandle(fig)
        delete(fig);
    end
catch
end
end
