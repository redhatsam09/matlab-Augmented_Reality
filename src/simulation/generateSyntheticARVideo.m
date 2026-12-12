function meta = generateSyntheticARVideo(spec, refImageRGB, outVideoPath, outMetaPath, opts)
%GENERATESYNTHETICARVIDEO Generate realistic synthetic AR floor plan video and ground-truth metadata.
%   meta = generateSyntheticARVideo()
%   meta = generateSyntheticARVideo(spec, refImageRGB, outVideoPath, outMetaPath, opts)
%
%   Generates a 1280x720, 24 fps, 100-frame AVI video showing the printed A4
%   floor plan resting on a textured oak wooden desk under a smooth multi-angle
%   camera orbit (pan, tilt, zoom, roll), varying lighting (Neutral -> Warm ->
%   Cool -> Dim), and temporary AprilTag occlusion (frames 62..74) to test
%   markerless fallback.
%
%   Saves:
%     - assets/demo_floorplan_video.avi
%     - assets/demo_video_metadata.mat

repoRoot = fileparts(fileparts(fileparts(mfilename('fullpath'))));
assetsDir = fullfile(repoRoot, 'assets');
if ~exist(assetsDir, 'dir')
    mkdir(assetsDir);
end

if nargin < 1 || isempty(spec) || nargin < 2 || isempty(refImageRGB)
    refMat = fullfile(assetsDir, 'floorplan_reference.mat');
    if exist(refMat, 'file')
        loaded = load(refMat, 'spec', 'refImageRGB');
        if nargin < 1 || isempty(spec), spec = loaded.spec; end
        if nargin < 2 || isempty(refImageRGB), refImageRGB = loaded.refImageRGB; end
    else
        if nargin < 1 || isempty(spec)
            spec = createDefaultFloorPlanSpec();
        end
        [refImageRGB, spec] = generateFloorPlanSheet(spec, assetsDir);
    end
end

if nargin < 3 || isempty(outVideoPath)
    outVideoPath = fullfile(assetsDir, 'demo_floorplan_video.avi');
end
if nargin < 4 || isempty(outMetaPath)
    outMetaPath = fullfile(assetsDir, 'demo_video_metadata.mat');
end
if nargin < 5 || isempty(opts)
    opts = struct();
end

numFrames = getOpt(opts, 'numFrames', 100);
fps = getOpt(opts, 'fps', 24);
imgH = getOpt(opts, 'imageHeight', 720);
imgW = getOpt(opts, 'imageWidth', 1280);
fx = getOpt(opts, 'fx', 900);
fy = getOpt(opts, 'fy', 900);
cx = getOpt(opts, 'cx', imgW / 2);
cy = getOpt(opts, 'cy', imgH / 2);
noiseSigma = getOpt(opts, 'noiseSigma', 1.8);

imageSize = [imgH, imgW];
K = [fx, 0, cx; 0, fy, cy; 0, 0, 1];

if license('test', 'Video_and_Image_Blockset')
    intrinsics = cameraIntrinsics([fx, fy], [cx, cy], imageSize);
else
    intrinsics = struct( ...
        'FocalLength', [fx, fy], ...
        'PrincipalPoint', [cx, cy], ...
        'ImageSize', imageSize, ...
        'IntrinsicMatrix', K.', ...
        'K', K);
end

% Pre-filter reference sheet slightly (3x3 mild box/gaussian) to reduce perspective aliasing
refD = double(refImageRGB);
kern = [1 2 1; 2 4 2; 1 2 1] / 16;
refSmooth = zeros(size(refD));
for ch = 1:3
    refSmooth(:, :, ch) = conv2(refD(:, :, ch), kern, 'same');
end
refH = size(refSmooth, 1);
refW = size(refSmooth, 2);

% Precompute procedural oak desk texture covering Z=0 world box [-1.6, 1.9] x [-1.3, 1.6]
deskBounds = [-1.6, 1.9, -1.3, 1.6]; % [xMin, xMax, yMin, yMax]
deskTex = generateWoodDeskTexture(1536, 2048);
deskH = size(deskTex, 1);
deskW = size(deskTex, 2);

% Pixel grid for 1280x720 output frame (homogeneous coords)
[uu, vv] = meshgrid(1:imgW, 1:imgH);
pixHomog = [uu(:).'; vv(:).'; ones(1, imgH * imgW)];

% Paper world corners (bottom-left, bottom-right, top-right, top-left)
paperCornersW = [ ...
    0, 0; ...
    spec.paperWidthM, 0; ...
    spec.paperWidthM, spec.paperHeightM; ...
    0, spec.paperHeightM ...
];
paperCenter = [spec.paperWidthM / 2, spec.paperHeightM / 2, 0];

% Open VideoWriter
vw = VideoWriter(outVideoPath, 'Motion JPEG AVI');
vw.FrameRate = fps;
vw.Quality = 92;
open(vw);

frameTemplate = struct( ...
    'frameIdx', 0, ...
    'timeSec', 0, ...
    'R', eye(3), ...
    't', [0 0 0], ...
    'camPosWorld', [0 0 0], ...
    'H_paperToFrame', eye(3), ...
    'lightingLabel', '', ...
    'lightingGain', [1 1 1], ...
    'ambientGain', 1, ...
    'tagOccluded', false, ...
    'paperCornersPx', zeros(4, 2) ...
);
framesMeta = repmat(frameTemplate, numFrames, 1);

rng(42, 'twister');

for k = 1:numFrames
    tau = (k - 1) / max(1, numFrames - 1); % 0 .. 1

    % Smooth multi-angle camera orbit around paper center
    azDeg = -90 + 44 * sin(2 * pi * tau);
    elDeg = 57 + 15 * cos(2 * pi * tau) - 4 * sin(4 * pi * tau);
    distM = 0.375 - 0.045 * sin(pi * tau) + 0.015 * cos(2 * pi * tau);
    rollDeg = 5.5 * sin(2 * pi * tau + 0.35);

    lookTarget = paperCenter + [0.012 * sin(2 * pi * tau), 0.008 * cos(2 * pi * tau), 0];

    az = deg2rad(azDeg);
    el = deg2rad(elDeg);
    camOffset = distM * [cos(el) * cos(az), cos(el) * sin(az), sin(el)];
    camPos = lookTarget + camOffset;

    % Compute camera rotation matrix R (world -> camera) and translation t
    zCam = (lookTarget - camPos);
    zCam = zCam / norm(zCam);

    % World up reference with gentle roll around optical axis
    upRef = [0, 1, 0];
    xCam0 = cross(zCam, upRef);
    if norm(xCam0) < 1e-6
        upRef = [0, 0, 1];
        xCam0 = cross(zCam, upRef);
    end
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

    % Homography mapping paper (x_m, y_m, 1) -> frame (w*u, w*v, w)
    H_paperToFrame = K * [R(:, 1), R(:, 2), tCol];
    H_frameToPaper = inv(H_paperToFrame);

    % Project paper corners to frame
    cHomog = H_paperToFrame * [paperCornersW.'; ones(1, 4)];
    paperCornersPx = (cHomog(1:2, :) ./ cHomog(3, :)).';

    % Back-project all frame pixels onto Z=0 world plane
    wHomog = H_frameToPaper * pixHomog;
    denom = wHomog(3, :);
    validFront = abs(denom) > 1e-8;
    denom(~validFront) = 1;
    xW = wHomog(1, :) ./ denom;
    yW = wHomog(2, :) ./ denom;

    % Map world meters to paper reference pixels
    uRef = 0.5 + (xW ./ spec.paperWidthM) .* refW;
    vRef = 0.5 + (1.0 - yW ./ spec.paperHeightM) .* refH;

    inPaper = validFront & ...
        (xW >= 0) & (xW <= spec.paperWidthM) & ...
        (yW >= 0) & (yW <= spec.paperHeightM);

    % Map world meters to wooden desk texture pixels
    uDesk = 1 + ((xW - deskBounds(1)) ./ (deskBounds(2) - deskBounds(1))) .* (deskW - 1);
    vDesk = 1 + (1.0 - (yW - deskBounds(3)) ./ (deskBounds(4) - deskBounds(3))) .* (deskH - 1);
    uDesk = min(deskW, max(1, uDesk));
    vDesk = min(deskH, max(1, vDesk));

    % Sample desk background
    frameD = zeros(imgH * imgW, 3);
    for ch = 1:3
        frameD(:, ch) = interp2(deskTex(:, :, ch), uDesk, vDesk, 'linear', 110);
    end

    % Soft drop shadow beneath paper edges on desk
    dxOut = max(0, max(-xW, xW - spec.paperWidthM));
    dyOut = max(0, max(-yW, yW - spec.paperHeightM));
    distOut = hypot(dxOut, dyOut);
    shadowMask = (~inPaper) & (distOut < 0.010);
    if any(shadowMask)
        sFactor = 0.55 + 0.45 * (distOut(shadowMask) / 0.010);
        frameD(shadowMask, :) = frameD(shadowMask, :) .* sFactor(:);
    end

    % Sample floor plan sheet on paper region
    if any(inPaper)
        uP = min(refW, max(1, uRef(inPaper)));
        vP = min(refH, max(1, vRef(inPaper)));
        for ch = 1:3
            frameD(inPaper, ch) = interp2(refSmooth(:, :, ch), uP, vP, 'linear');
        end
    end

    % Temporary AprilTag occlusion (frames 62..74) to test markerless pose fallback
    tagOccluded = (k >= 62 && k <= 74);
    if tagOccluded
        occProgress = sin(pi * (k - 61) / 14);
        occCenter = spec.aprilTag.centerXY + [0.008 * (1 - occProgress), -0.004];
        dxOcc = xW - occCenter(1);
        dyOcc = yW - occCenter(2);
        % Angled wooden/dark-slate stylus/card occluder covering the AprilTag
        angOcc = deg2rad(25);
        lx = cos(angOcc) * dxOcc + sin(angOcc) * dyOcc;
        ly = -sin(angOcc) * dxOcc + cos(angOcc) * dyOcc;
        occMask = inPaper & (abs(lx) < 0.030) & (abs(ly) < 0.026);
        if any(occMask)
            % Realistic dark charcoal card/hand shadow occluder
            frameD(occMask, 1) = 42;
            frameD(occMask, 2) = 44;
            frameD(occMask, 3) = 48;
        end
    end

    % Lighting variation across video timeline
    [lightLabel, rgbGain, ambGain, shadowGrad] = getFrameLighting(k, numFrames, xW, yW, spec, imgH, imgW);

    frameImg = reshape(frameD, [imgH, imgW, 3]);
    for ch = 1:3
        frameImg(:, :, ch) = frameImg(:, :, ch) .* (rgbGain(ch) * ambGain) .* shadowGrad;
    end

    % Subtle lens vignette + camera sensor noise
    vig = 1.0 - 0.10 * (((uu - cx) / imgW).^2 + ((vv - cy) / imgH).^2) * 2.2;
    frameImg = frameImg .* vig + noiseSigma * randn(imgH, imgW, 3);

    frameU8 = uint8(min(255, max(0, round(frameImg))));
    writeVideo(vw, frameU8);

    framesMeta(k).frameIdx = k;
    framesMeta(k).timeSec = (k - 1) / fps;
    framesMeta(k).R = R;
    framesMeta(k).t = t;
    framesMeta(k).camPosWorld = camPos;
    framesMeta(k).H_paperToFrame = H_paperToFrame;
    framesMeta(k).lightingLabel = lightLabel;
    framesMeta(k).lightingGain = rgbGain;
    framesMeta(k).ambientGain = ambGain;
    framesMeta(k).tagOccluded = tagOccluded;
    framesMeta(k).paperCornersPx = paperCornersPx;
end

close(vw);

meta = struct();
meta.videoPath = outVideoPath;
meta.metadataPath = outMetaPath;
meta.intrinsics = intrinsics;
meta.K = K;
meta.imageSize = imageSize;
meta.fps = fps;
meta.numFrames = numFrames;
meta.spec = spec;
meta.frames = framesMeta;

save(outMetaPath, '-struct', 'meta');

end

% =========================================================================
% Helper functions
% =========================================================================

function tex = generateWoodDeskTexture(H, W)
% Procedural oak desk plank texture in RGB [0..255]
[x, y] = meshgrid(linspace(0, 1, W), linspace(0, 1, H));
grain = sin(2 * pi * (48 * y + 1.2 * sin(14 * x) + 0.35 * sin(38 * x + 9 * y))) ...
      + 0.5 * sin(2 * pi * (120 * y + 2.2 * sin(26 * x))) ...
      + 0.3 * sin(2 * pi * (230 * y + 1.1 * x));
grain = grain / 1.8;

% Plank seams
plankIdx = floor(y * 16);
plankShift = mod(plankIdx * 0.37, 1) * 14 - 7;
seamMask = (abs(mod(y * 16, 1)) < 0.025);

baseR = 164 + 18 * grain + plankShift;
baseG = 122 + 14 * grain + 0.8 * plankShift;
baseB = 82  + 10 * grain + 0.6 * plankShift;

baseR(seamMask) = baseR(seamMask) * 0.65;
baseG(seamMask) = baseG(seamMask) * 0.65;
baseB(seamMask) = baseB(seamMask) * 0.65;

tex = zeros(H, W, 3);
tex(:, :, 1) = min(255, max(0, baseR));
tex(:, :, 2) = min(255, max(0, baseG));
tex(:, :, 3) = min(255, max(0, baseB));
end

function [label, rgbGain, ambGain, shadowGrad] = getFrameLighting(k, N, xW, yW, spec, imgH, imgW)
% Smoothly transition across Neutral -> Warm -> Cool -> Dim Shadow
tau = (k - 1) / max(1, N - 1);

if tau < 0.28
    label = 'Neutral';
    rgbGain = [1.00, 1.00, 1.00];
    ambGain = 1.00;
    shadowGrad = 1.0;
elseif tau < 0.56
    w = smoothstep((tau - 0.28) / 0.08);
    label = 'Warm';
    rgbGain = (1 - w) * [1.00, 1.00, 1.00] + w * [1.14, 0.98, 0.78];
    ambGain = (1 - w) * 1.00 + w * 0.96;
    shadowGrad = 1.0;
elseif tau < 0.80
    w = smoothstep((tau - 0.56) / 0.08);
    label = 'Cool';
    rgbGain = (1 - w) * [1.14, 0.98, 0.78] + w * [0.82, 0.95, 1.14];
    ambGain = (1 - w) * 0.96 + w * 0.90;
    shadowGrad = 1.0;
else
    w = smoothstep((tau - 0.80) / 0.08);
    label = 'Dim';
    rgbGain = (1 - w) * [0.82, 0.95, 1.14] + w * [0.78, 0.82, 0.92];
    ambGain = (1 - w) * 0.90 + w * 0.62;
    % Diagonal soft shadow gradient across paper
    diagCoord = (xW / spec.paperWidthM) * 0.6 + (yW / spec.paperHeightM) * 0.4;
    grad = 0.78 + 0.26 * min(1, max(0, diagCoord));
    shadowGrad = reshape((1 - w) + w * grad, [imgH, imgW]);
end
end

function y = smoothstep(x)
x = min(1, max(0, x));
y = 3 * x.^2 - 2 * x.^3;
end

function val = getOpt(s, field, defaultVal)
if isfield(s, field) && ~isempty(s.(field))
    val = s.(field);
else
    val = defaultVal;
end
end
