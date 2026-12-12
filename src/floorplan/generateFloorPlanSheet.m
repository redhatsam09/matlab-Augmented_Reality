function [imgRGB, spec] = generateFloorPlanSheet(spec, outDir)
%GENERATEFLOORPLANSHEET Render printable 2D architectural floor plan sheet and reference data.
%   [imgRGB, spec] = generateFloorPlanSheet()
%   [imgRGB, spec] = generateFloorPlanSheet(spec, outDir)
%
%   Outputs saved to outDir (default: '<repo>/assets'):
%     - floorplan_printable.png
%     - floorplan_reference.mat (spec, refImageRGB, refImageGray, aprilTagGrid8x8)

if nargin < 1 || isempty(spec)
    spec = createDefaultFloorPlanSpec();
end
if nargin < 2 || isempty(outDir)
    repoRoot = fileparts(fileparts(fileparts(mfilename('fullpath'))));
    outDir = fullfile(repoRoot, 'assets');
end
if ~exist(outDir, 'dir')
    mkdir(outDir);
end

% 1-4. Render paper background, blueprint grid, borders, fiducials, AprilTag ID 0, and title block
[imgRGB, aprilTagGrid8x8] = renderSheetChrome(spec, 'AR FLOOR PLAN', '4 ROOMS/67.5M2');

% 5. Render Walls (thick black ink, extended slightly by half-thickness for clean corners)
wallCol = spec.colors.wall;
for i = 1:numel(spec.walls)
    w = spec.walls(i);
    dirVec = w.p2 - w.p1;
    L = norm(dirVec);
    if L < 1e-9
        continue;
    end
    uVec = dirVec / L;
    halfT = w.thicknessM / 2;
    p1Ext = w.p1 - uVec * halfT;
    p2Ext = w.p2 + uVec * halfT;
    cx = (p1Ext(1) + p2Ext(1)) / 2;
    cy = (p1Ext(2) + p2Ext(2)) / 2;
    angDeg = atan2d(uVec(2), uVec(1));
    imgRGB = drawOrientedRectM(imgRGB, spec, [cx, cy], [L + w.thicknessM, w.thicknessM], angDeg, wallCol);
end

% 6. Render Doors (vivid green bars + subtle slate swing arcs for architectural look)
doorCol = spec.colors.door;
for i = 1:numel(spec.doors)
    d = spec.doors(i);
    imgRGB = drawDoorSwingArc(imgRGB, spec, d, [120, 125, 135]);
    imgRGB = drawOrientedRectM(imgRGB, spec, d.center, [d.widthM, 0.007], d.angleDeg, doorCol);
end

% 7. Render Windows (vivid cyan bars along exterior walls)
winCol = spec.colors.window;
for i = 1:numel(spec.windows)
    wn = spec.windows(i);
    imgRGB = drawOrientedRectM(imgRGB, spec, wn.center, [wn.widthM, 0.007], wn.angleDeg, winCol);
end

% 8. Render Furniture Blocks (orange, blue, purple) with thin dark-slate outline
for i = 1:numel(spec.furniture)
    f = spec.furniture(i);
    fCol = uint8(round(f.colorRGB * 255));
    imgRGB = drawOrientedRectM(imgRGB, spec, f.center, f.sizeXY, f.angleDeg, fCol);
    imgRGB = drawOrientedRectOutlineM(imgRGB, spec, f.center, f.sizeXY, f.angleDeg, 2, [50, 52, 58]);
end

% 9. Subtle room labels (medium gray, placed in open floor space away from furniture)
roomCol = [125, 128, 135];
imgRGB = drawBitmapTextM(imgRGB, spec, [0.102, 0.042], 'LIVING', 2, roomCol);
imgRGB = drawBitmapTextM(imgRGB, spec, [0.130, 0.125], 'KITCHEN', 2, roomCol);
imgRGB = drawBitmapTextM(imgRGB, spec, [0.200, 0.162], 'BEDROOM', 2, roomCol);
imgRGB = drawBitmapTextM(imgRGB, spec, [0.200, 0.078], 'STUDY', 2, roomCol);

% Save printable PNG and reference MAT
pngPath = fullfile(outDir, 'floorplan_printable.png');
matPath = fullfile(outDir, 'floorplan_reference.mat');

imwrite(imgRGB, pngPath);
spec.referenceImagePath = pngPath;

refImageRGB = imgRGB; %#ok<NASGU>
refImageGray = rgb2gray(imgRGB);
save(matPath, 'spec', 'refImageRGB', 'refImageGray', 'aprilTagGrid8x8');

if license('test', 'Video_and_Image_Blockset')
    try
        [ids, ~] = readAprilTag(refImageGray, spec.aprilTag.family);
        if ~ismember(spec.aprilTag.id, ids)
            warning('generateFloorPlanSheet:AprilTagCheck', ...
                'readAprilTag did not detect expected tag ID %d.', spec.aprilTag.id);
        end
    catch ME
        warning('generateFloorPlanSheet:AprilTagCheck', ...
            'readAprilTag check failed: %s', ME.message);
    end
end

end

function img = drawDoorSwingArc(img, spec, door, col)
ang = deg2rad(door.angleDeg);
uDir = [cos(ang), sin(ang)];
nDir = [-sin(ang), cos(ang)] * door.swingDir;
hinge = door.center - uDir * (door.widthM / 2);
tipClosed = hinge + uDir * door.widthM;
tipOpen = hinge + nDir * door.widthM;

img = drawLineM(img, spec, hinge, tipOpen, 2, col);
thetas = linspace(0, pi/2, 24);
arcPts = zeros(numel(thetas), 2);
for k = 1:numel(thetas)
    arcPts(k, :) = hinge + door.widthM * (cos(thetas(k)) * uDir + sin(thetas(k)) * nDir);
end
for k = 1:(numel(thetas) - 1)
    if mod(k, 2) == 1
        img = drawLineM(img, spec, arcPts(k, :), arcPts(k+1, :), 2, col);
    end
end
img = drawLineM(img, spec, tipClosed, tipClosed + nDir * 0.002, 1, col);
end

function img = drawOrientedRectOutlineM(img, spec, centerM, sizeXY, angleDeg, lineWidthPx, col)
ang = deg2rad(angleDeg);
R2 = [cos(ang) -sin(ang); sin(ang) cos(ang)];
hx = sizeXY(1) / 2;
hy = sizeXY(2) / 2;
cLocal = [-hx -hy; hx -hy; hx hy; -hx hy];
cM = (R2 * cLocal.').' + centerM;
for k = 1:4
    k2 = mod(k, 4) + 1;
    img = drawLineM(img, spec, cM(k, :), cM(k2, :), lineWidthPx, col);
end
end
