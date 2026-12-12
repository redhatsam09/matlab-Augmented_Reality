function results = runProject(mode, varargin)
%RUNPROJECT Main single entry point for the 2D-to-3D Floor Plan AR Visualizer.
%   results = runProject()
%       Zero-config default: runs 'demo' mode end-to-end, generating synthetic
%       assets if missing, processing assets/demo_floorplan_video.avi, writing
%       results/ar_demo_output.avi and high-res showcase PNGs in results/.
%
%   results = runProject(mode, Name, Value, ...)
%
%   Supported modes:
%     'demo'            - Generate missing assets, run full AR pipeline on
%                         assets/demo_floorplan_video.avi, export annotated
%                         video + showcase PNGs, and print summary metrics.
%     'video'           - Run AR pipeline on a custom video ('InputPath').
%     'image'           - Run AR pipeline on a single photo ('InputPath')
%                         and save annotated output image to OutputDir.
%                         Automatically falls back to 'custom' if the image
%                         lacks the default AprilTag/reference layout.
%     'custom'          - Convert any external 2D floor plan image ('InputPath')
%                         into an A4 AprilTag sheet, extract structural walls,
%                         and render top-down + oblique 3D AR views & showcase.
%     'webcam'          - Run real-time AR loop on a live USB webcam feed.
%     'calibrate'       - Run checkerboard camera calibration on 'InputPath'
%                         with 'SquareSizeMm' and save calibration .mat.
%     'generate-assets' - Generate/refresh printable sheet, reference .mat,
%                         and synthetic demo video in assets/.
%     'test'            - Run the full automated test suite (tests/runAllTests.m).
%
%   Name-Value Parameters:
%     'PoseMode'           - 'auto' (default) | 'apriltag' | 'markerless' | 'hybrid'
%     'DetectionMode'      - 'image' (default) | 'hybrid'
%     'FeatureType'        - 'SIFT' (default) | 'ORB' | 'KAZE'
%     'ShowUI'             - logical (default false for headless/batch safety)
%     'OutputDir'          - output directory (default 'results')
%     'MaxFrames'          - max frames to process (default inf)
%     'InputPath'          - path to input video, image, or checkerboard folder
%     'OutputVideo'        - custom output AVI path (for 'video'/'demo' modes)
%     'OutputImage'        - custom output PNG path (for 'image' mode)
%     'OutputMat'          - custom output .mat path (for 'calibrate' mode)
%     'CalibrationPath'    - optional camera calibration .mat file
%     'SquareSizeMm'       - checkerboard square size in mm (default 25)
%     'RedetectInterval'   - re-run 2D feature detection every N frames (default 25)
%     'SmoothingAlpha'     - temporal pose smoothing blend in (0,1] (default 0.65)
%     'EnableTransparency' - occlusion-aware front-wall transparency (default true)
%     'ShowLabels'         - draw wall dimension labels (default true)
%     'ShowFurnitureLabels'- draw furniture labels (default true)
%     'ShowHUD'            - draw telemetry HUD (default true)
%     'CameraIndex'        - webcam index or name (default 1)
%     'Verbose'            - print progress and summary (default true)

if nargin < 1 || isempty(mode)
    mode = 'demo';
end
mode = lower(strtrim(char(mode)));

repoRoot = fileparts(mfilename('fullpath'));
ensureRepoPaths(repoRoot);

p = inputParser;
p.FunctionName = 'runProject';
addParameter(p, 'PoseMode', 'auto', @(x) ischar(x) || isstring(x));
addParameter(p, 'DetectionMode', 'image', @(x) ischar(x) || isstring(x));
addParameter(p, 'FeatureType', 'SIFT', @(x) ischar(x) || isstring(x));
addParameter(p, 'ShowUI', false, @(x) islogical(x) || isnumeric(x));
addParameter(p, 'OutputDir', 'results', @(x) ischar(x) || isstring(x));
addParameter(p, 'MaxFrames', inf, @(x) isnumeric(x) && isscalar(x) && x > 0);
addParameter(p, 'InputPath', '', @(x) ischar(x) || isstring(x));
addParameter(p, 'OutputVideo', '', @(x) ischar(x) || isstring(x));
addParameter(p, 'OutputImage', '', @(x) ischar(x) || isstring(x));
addParameter(p, 'OutputMat', '', @(x) ischar(x) || isstring(x));
addParameter(p, 'CalibrationPath', '', @(x) ischar(x) || isstring(x));
addParameter(p, 'SquareSizeMm', 25, @(x) isnumeric(x) && isscalar(x) && x > 0);
addParameter(p, 'ScaleFactor', 50, @(x) isnumeric(x) && isscalar(x) && x > 0);
addParameter(p, 'RedetectInterval', 25, @(x) isnumeric(x) && isscalar(x) && x >= 1);
addParameter(p, 'SmoothingAlpha', 0.65, @(x) isnumeric(x) && isscalar(x) && x > 0 && x <= 1);
addParameter(p, 'EnableTransparency', true, @(x) islogical(x) || isnumeric(x));
addParameter(p, 'ShowLabels', true, @(x) islogical(x) || isnumeric(x));
addParameter(p, 'ShowFurnitureLabels', true, @(x) islogical(x) || isnumeric(x));
addParameter(p, 'ShowHUD', true, @(x) islogical(x) || isnumeric(x));
addParameter(p, 'CameraIndex', 1, @(x) isnumeric(x) || ischar(x) || isstring(x));
addParameter(p, 'Verbose', true, @(x) islogical(x) || isnumeric(x));
parse(p, varargin{:});
args = p.Results;

poseMode = validateEnumArg(char(args.PoseMode), {'auto', 'apriltag', 'markerless', 'hybrid'}, 'PoseMode');
detectionMode = validateEnumArg(char(args.DetectionMode), {'image', 'hybrid'}, 'DetectionMode');
featureType = upper(validateEnumArg(char(args.FeatureType), {'sift', 'orb', 'kaze'}, 'FeatureType'));

if strcmp(mode, 'custom') && ismember('OutputDir', p.UsingDefaults)
    outDir = fullfile(repoRoot, 'results', 'samples');
else
    outDir = resolvePath(char(args.OutputDir), repoRoot);
end
if ~exist(outDir, 'dir')
    mkdir(outDir);
end
assetsDir = fullfile(repoRoot, 'assets');

switch mode
    case 'demo'
        ensureAssetsExist(assetsDir, logical(args.Verbose));
        demoVideoPath = fullfile(assetsDir, 'demo_floorplan_video.avi');
        demoMetaPath = fullfile(assetsDir, 'demo_video_metadata.mat');

        outVideo = char(args.OutputVideo);
        if isempty(outVideo)
            outVideo = fullfile(outDir, 'ar_demo_output.avi');
        else
            outVideo = resolvePath(outVideo, repoRoot);
        end

        pipeOpts = buildPipelineOpts(args, poseMode, detectionMode, featureType, outVideo, '', demoMetaPath, repoRoot);
        results = runARPipeline(demoVideoPath, pipeOpts);
        results.showcasePaths = saveShowcaseImages(results, outDir);
        if logical(args.Verbose)
            fprintf('[Demo] Saved showcase figures to: %s\n', outDir);
        end

    case 'video'
        inPath = resolvePath(char(args.InputPath), repoRoot);
        if isempty(inPath) || ~isfile(inPath)
            error('runProject:MissingInput', ...
                'Mode ''video'' requires a valid ''InputPath'' to a video file.');
        end
        outVideo = char(args.OutputVideo);
        if isempty(outVideo)
            [~, baseName, ~] = fileparts(inPath);
            outVideo = fullfile(outDir, [baseName '_ar_output.avi']);
        else
            outVideo = resolvePath(outVideo, repoRoot);
        end

        ensureReferenceAssetsOnly(assetsDir, logical(args.Verbose));
        pipeOpts = buildPipelineOpts(args, poseMode, detectionMode, featureType, outVideo, '', '', repoRoot);
        results = runARPipeline(inPath, pipeOpts);

    case 'image'
        inPath = resolvePath(char(args.InputPath), repoRoot);
        if isempty(inPath) || ~isfile(inPath)
            error('runProject:MissingInput', ...
                'Mode ''image'' requires a valid ''InputPath'' to an image file.');
        end
        outImg = char(args.OutputImage);
        if isempty(outImg)
            [~, baseName, ~] = fileparts(inPath);
            outImg = fullfile(outDir, [baseName '_ar_output.png']);
        else
            outImg = resolvePath(outImg, repoRoot);
        end

        ensureReferenceAssetsOnly(assetsDir, logical(args.Verbose));
        pipeOpts = buildPipelineOpts(args, poseMode, detectionMode, featureType, '', outImg, '', repoRoot);
        pipeOpts.redetectInterval = 1;
        results = runARPipeline(inPath, pipeOpts);

        if results.summary.validPoseFrames == 0
            if logical(args.Verbose)
                fprintf('[Image Mode] Input lacks default AprilTag/reference layout; falling back to ''custom'' pipeline...\n');
            end
            customOutDir = fullfile(outDir, 'samples');
            customOpts = struct( ...
                'outputDir', customOutDir, ...
                'scaleFactor', double(args.ScaleFactor), ...
                'poseMode', poseMode, ...
                'featureType', featureType, ...
                'enableTransparency', logical(args.EnableTransparency), ...
                'showLabels', logical(args.ShowLabels), ...
                'showHUD', logical(args.ShowHUD), ...
                'verbose', logical(args.Verbose));
            customRes = runCustomFloorPlanAR(inPath, customOpts);
            imwrite(customRes.ar3DView, outImg);
            results.customFallback = true;
            results.custom = customRes;
            results.annotatedFrame = customRes.ar3DView;
            results.features = customRes.features;
            results.outputImagePath = outImg;
            results.summary = customRes.summary;
        end

    case 'custom'
        inPath = resolvePath(char(args.InputPath), repoRoot);
        if isempty(inPath) || ~isfile(inPath)
            error('runProject:MissingInput', ...
                'Mode ''custom'' requires a valid ''InputPath'' to a 2D floor plan image.');
        end
        customOpts = struct( ...
            'outputDir', outDir, ...
            'scaleFactor', double(args.ScaleFactor), ...
            'poseMode', poseMode, ...
            'featureType', featureType, ...
            'enableTransparency', logical(args.EnableTransparency), ...
            'showLabels', logical(args.ShowLabels), ...
            'showHUD', logical(args.ShowHUD), ...
            'verbose', logical(args.Verbose));
        results = runCustomFloorPlanAR(inPath, customOpts);

    case 'webcam'
        ensureReferenceAssetsOnly(assetsDir, logical(args.Verbose));
        camOpts = struct( ...
            'cameraIndex', args.CameraIndex, ...
            'calibrationPath', resolveOptionalPath(char(args.CalibrationPath), repoRoot), ...
            'poseMode', poseMode, ...
            'detectionMode', detectionMode, ...
            'featureType', featureType, ...
            'redetectInterval', args.RedetectInterval, ...
            'smoothingAlpha', args.SmoothingAlpha, ...
            'maxFrames', args.MaxFrames, ...
            'enableTransparency', logical(args.EnableTransparency), ...
            'showLabels', logical(args.ShowLabels), ...
            'showHUD', logical(args.ShowHUD));
        results = runWebcamAR(camOpts);

    case 'calibrate'
        inPath = resolvePath(char(args.InputPath), repoRoot);
        if isempty(inPath) || (~isfolder(inPath) && ~isfile(inPath))
            error('runProject:MissingInput', ...
                'Mode ''calibrate'' requires ''InputPath'' pointing to a checkerboard image folder or file.');
        end
        [intrinsics, camParams, reprojectionErrors] = calibrateFromCheckerboard(inPath, args.SquareSizeMm);
        outMat = char(args.OutputMat);
        if isempty(outMat)
            outMat = fullfile(outDir, 'camera_calibration.mat');
        else
            outMat = resolvePath(outMat, repoRoot);
        end
        outMatDir = fileparts(outMat);
        if ~isempty(outMatDir) && ~exist(outMatDir, 'dir')
            mkdir(outMatDir);
        end
        save(outMat, 'intrinsics', 'camParams', 'reprojectionErrors');

        errMag = hypot(reprojectionErrors(:, 1, :), reprojectionErrors(:, 2, :));
        meanErrPx = mean(errMag(:));
        if logical(args.Verbose)
            fprintf('[Calibrate] Focal=[%.2f, %.2f], Principal=[%.2f, %.2f], MeanReproj=%.3f px\n', ...
                intrinsics.FocalLength(1), intrinsics.FocalLength(2), ...
                intrinsics.PrincipalPoint(1), intrinsics.PrincipalPoint(2), meanErrPx);
            fprintf('[Calibrate] Saved calibration to: %s\n', outMat);
        end
        results = struct( ...
            'intrinsics', intrinsics, ...
            'camParams', camParams, ...
            'reprojectionErrors', reprojectionErrors, ...
            'meanReprojectionErrorPx', meanErrPx, ...
            'outputMatPath', outMat);

    case {'generate-assets', 'generate_assets'}
        results = generateAllAssets(assetsDir, logical(args.Verbose));

    case 'test'
        testsDir = fullfile(repoRoot, 'tests');
        runnerPath = fullfile(testsDir, 'runAllTests.m');
        if ~isfile(runnerPath)
            error('runProject:TestsNotFound', 'Test suite runner not found: %s', runnerPath);
        end
        addpath(testsDir);
        results = runAllTests();

    otherwise
        error('runProject:UnknownMode', ...
            ['Unknown mode "%s". Supported modes: demo, video, image, custom, webcam, ' ...
             'calibrate, generate-assets, test.'], mode);
end
end

% =========================================================================
function ensureRepoPaths(repoRoot)
srcDir = fullfile(repoRoot, 'src');
if isfolder(srcDir)
    addpath(genpath(srcDir));
end
end

function val = validateEnumArg(val, allowed, paramName)
val = lower(strtrim(val));
if ~ismember(val, allowed)
    error('runProject:InvalidParameter', ...
        'Invalid %s "%s". Allowed values: %s.', paramName, val, strjoin(allowed, ', '));
end
end

function pOut = resolvePath(pIn, repoRoot)
if isempty(pIn)
    pOut = '';
    return;
end
if isAbsolutePath(pIn) || isfile(pIn) || isfolder(pIn)
    pOut = pIn;
else
    pOut = fullfile(repoRoot, pIn);
end
end

function pOut = resolveOptionalPath(pIn, repoRoot)
if isempty(pIn)
    pOut = '';
else
    pOut = resolvePath(pIn, repoRoot);
end
end

function tf = isAbsolutePath(p)
tf = startsWith(p, '/') || startsWith(p, '\') || (~isempty(regexp(p, '^[A-Za-z]:[/\\]', 'once')));
end

function pipeOpts = buildPipelineOpts(args, poseMode, detectionMode, featureType, outVideo, outImg, metaPath, repoRoot)
pipeOpts = struct( ...
    'poseMode', poseMode, ...
    'detectionMode', detectionMode, ...
    'featureType', featureType, ...
    'smoothingAlpha', double(args.SmoothingAlpha), ...
    'redetectInterval', double(args.RedetectInterval), ...
    'maxFrames', double(args.MaxFrames), ...
    'outputVideoPath', outVideo, ...
    'outputImagePath', outImg, ...
    'metadataPath', metaPath, ...
    'calibrationPath', resolveOptionalPath(char(args.CalibrationPath), repoRoot), ...
    'showUI', logical(args.ShowUI), ...
    'enableTransparency', logical(args.EnableTransparency), ...
    'showLabels', logical(args.ShowLabels), ...
    'showFurnitureLabels', logical(args.ShowFurnitureLabels), ...
    'showHUD', logical(args.ShowHUD), ...
    'verbose', logical(args.Verbose));
end

function ensureReferenceAssetsOnly(assetsDir, verbose)
pngPath = fullfile(assetsDir, 'floorplan_printable.png');
matPath = fullfile(assetsDir, 'floorplan_reference.mat');
if ~isfile(pngPath) || ~isfile(matPath)
    if verbose
        fprintf('[Assets] Generating reference floor plan sheet in %s...\n', assetsDir);
    end
    spec = createDefaultFloorPlanSpec();
    generateFloorPlanSheet(spec, assetsDir);
end
end

function ensureAssetsExist(assetsDir, verbose)
pngPath = fullfile(assetsDir, 'floorplan_printable.png');
matPath = fullfile(assetsDir, 'floorplan_reference.mat');
vidPath = fullfile(assetsDir, 'demo_floorplan_video.avi');
metaPath = fullfile(assetsDir, 'demo_video_metadata.mat');

if ~isfile(pngPath) || ~isfile(matPath) || ~isfile(vidPath) || ~isfile(metaPath)
    generateAllAssets(assetsDir, verbose);
end
end

function out = generateAllAssets(assetsDir, verbose)
if ~exist(assetsDir, 'dir')
    mkdir(assetsDir);
end
if verbose
    fprintf('[Assets] Generating floor plan sheet and synthetic AR demo video in %s...\n', assetsDir);
end
spec = createDefaultFloorPlanSpec();
[refImageRGB, spec] = generateFloorPlanSheet(spec, assetsDir);
vidPath = fullfile(assetsDir, 'demo_floorplan_video.avi');
metaPath = fullfile(assetsDir, 'demo_video_metadata.mat');
meta = generateSyntheticARVideo(spec, refImageRGB, vidPath, metaPath);

out = struct( ...
    'spec', spec, ...
    'printablePath', fullfile(assetsDir, 'floorplan_printable.png'), ...
    'referenceMatPath', fullfile(assetsDir, 'floorplan_reference.mat'), ...
    'demoVideoPath', vidPath, ...
    'demoMetadataPath', metaPath, ...
    'numFrames', meta.numFrames);
if verbose
    fprintf('[Assets] Done (%d frames at %d fps).\n', meta.numFrames, meta.fps);
end
end
