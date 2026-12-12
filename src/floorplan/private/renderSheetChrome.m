function [imgRGB, aprilTagGrid8x8] = renderSheetChrome(spec, titleText, subtitleText)
%RENDERSHEETCHROME Render A4 paper background, blueprint grid, fiducials, AprilTag ID 0, and title block.
if nargin < 2 || isempty(titleText)
    titleText = 'AR FLOOR PLAN';
end
if nargin < 3 || isempty(subtitleText)
    subtitleText = '4 ROOMS/67.5M2';
end

H = spec.imageSize(1);
W = spec.imageSize(2);

bg = spec.colors.background;
imgRGB = zeros(H, W, 3, 'uint8');
imgRGB(:, :, 1) = bg(1);
imgRGB(:, :, 2) = bg(2);
imgRGB(:, :, 3) = bg(3);

% Subtle architectural blueprint grid (10 mm spacing)
gridCol = spec.colors.grid;
for xM = 0.010:0.010:(spec.paperWidthM - 0.010)
    [u, ~] = paperToImagePx([xM, 0], spec);
    uc = max(1, min(W, round(u)));
    imgRGB(:, uc, 1) = gridCol(1);
    imgRGB(:, uc, 2) = gridCol(2);
    imgRGB(:, uc, 3) = gridCol(3);
end
for yM = 0.010:0.010:(spec.paperHeightM - 0.010)
    [~, v] = paperToImagePx([0, yM], spec);
    vr = max(1, min(H, round(v)));
    imgRGB(vr, :, 1) = gridCol(1);
    imgRGB(vr, :, 2) = gridCol(2);
    imgRGB(vr, :, 3) = gridCol(3);
end

% Double outer border + ruler ticks + corner/margin registration fiducials
annCol = spec.colors.annotation;
imgRGB = drawRectOutlineM(imgRGB, spec, 0.007, 0.007, spec.paperWidthM - 0.007, spec.paperHeightM - 0.007, 2, annCol);
imgRGB = drawRectOutlineM(imgRGB, spec, 0.010, 0.010, spec.paperWidthM - 0.010, spec.paperHeightM - 0.010, 1, annCol);

for xM = 0.010:0.010:(spec.paperWidthM - 0.010)
    tickLen = 0.0025;
    if abs(mod(round(xM * 1000), 50)) < 1e-6
        tickLen = 0.0045;
    end
    imgRGB = drawLineM(imgRGB, spec, [xM, 0.010], [xM, 0.010 + tickLen], 2, annCol);
    imgRGB = drawLineM(imgRGB, spec, [xM, spec.paperHeightM - 0.010], [xM, spec.paperHeightM - 0.010 - tickLen], 2, annCol);
end
for yM = 0.010:0.010:(spec.paperHeightM - 0.010)
    tickLen = 0.0025;
    if abs(mod(round(yM * 1000), 50)) < 1e-6
        tickLen = 0.0045;
    end
    imgRGB = drawLineM(imgRGB, spec, [0.010, yM], [0.010 + tickLen, yM], 2, annCol);
    imgRGB = drawLineM(imgRGB, spec, [spec.paperWidthM - 0.010, yM], [spec.paperWidthM - 0.010 - tickLen, yM], 2, annCol);
end

cornerCenters = [ ...
    0.015, 0.195; ... % top-left outer
    0.282, 0.195; ... % top-right
    0.282, 0.015; ... % bottom-right
    0.015, 0.015  ... % bottom-left
];
for k = 1:size(cornerCenters, 1)
    imgRGB = drawCornerFiducial(imgRGB, spec, cornerCenters(k, :), 0.005, annCol, bg);
end

for yM = 0.040:0.025:0.175
    imgRGB = drawCornerFiducial(imgRGB, spec, [0.281, yM], 0.004, annCol, bg);
end

% tag36h11 ID 0 AprilTag in top-left reserved zone
aprilTagGrid8x8 = getTag36h11Id0Grid();
imgRGB = drawAprilTag(imgRGB, spec, aprilTagGrid8x8);
imgRGB = drawBitmapTextM(imgRGB, spec, [0.024, 0.136], 'TAG36H11 ID:0', 2, annCol);

% Architectural Title Block & Scale Bar (bottom-left, monochrome slate)
imgRGB = drawTitleBlock(imgRGB, spec, annCol, bg, titleText, subtitleText);
end

function grid8 = getTag36h11Id0Grid()
inner6 = [ ...
    1 1 0 1 0 1; ...
    1 1 1 0 0 1; ...
    0 0 1 1 0 0; ...
    0 1 1 0 1 0; ...
    0 0 1 1 1 0; ...
    1 1 0 1 0 1  ...
];
grid8 = zeros(8, 8);
grid8(2:7, 2:7) = inner6;
end

function img = drawAprilTag(img, spec, grid8)
c = spec.aprilTag.centerXY;
s = spec.aprilTag.sizeM;
qz = 0.005;

img = drawOrientedRectM(img, spec, c, [s + 2*qz, s + 2*qz], 0, uint8([255, 255, 255]));

tlPx = paperToImagePx([c(1) - s/2, c(2) + s/2], spec);
brPx = paperToImagePx([c(1) + s/2, c(2) - s/2], spec);

uMin = max(1, round(tlPx(1)));
uMax = min(spec.imageSize(2), round(brPx(1)));
vMin = max(1, round(tlPx(2)));
vMax = min(spec.imageSize(1), round(brPx(2)));

tagW = uMax - uMin + 1;
tagH = vMax - vMin + 1;

[uu, vv] = meshgrid(1:tagW, 1:tagH);
colIdx = min(8, max(1, ceil((uu ./ tagW) .* 8)));
rowIdx = min(8, max(1, ceil((vv ./ tagH) .* 8)));
linIdx = sub2ind([8, 8], rowIdx, colIdx);
pat = uint8(grid8(linIdx) * 255);

for ch = 1:3
    img(vMin:vMax, uMin:uMax, ch) = pat;
end
end

function img = drawTitleBlock(img, spec, col, bg, titleText, subtitleText)
img = drawRectOutlineM(img, spec, 0.022, 0.023, 0.079, 0.125, 2, col);
img = drawLineM(img, spec, [0.022, 0.105], [0.079, 0.105], 2, col);
img = drawLineM(img, spec, [0.022, 0.056], [0.079, 0.056], 2, col);

if length(titleText) > 13
    titleText = titleText(1:13);
end
if length(subtitleText) > 14
    subtitleText = subtitleText(1:14);
end
scaleText = sprintf('SCALE 1:%d', round(spec.scaleFactor));

img = drawBitmapTextM(img, spec, [0.024, 0.114], titleText, 2, col);
img = drawBitmapTextM(img, spec, [0.024, 0.094], scaleText, 2, col);
img = drawBitmapTextM(img, spec, [0.024, 0.080], 'A4 297X210 MM', 2, col);
img = drawBitmapTextM(img, spec, [0.024, 0.066], subtitleText, 2, col);

barX0 = 0.025;
barY0 = 0.040;
segLen = 0.010;
barH = 0.004;
for k = 0:3
    cx = barX0 + (k + 0.5) * segLen;
    if mod(k, 2) == 0
        cFill = col;
    else
        cFill = bg;
    end
    img = drawOrientedRectM(img, spec, [cx, barY0], [segLen, barH], 0, cFill);
end
img = drawRectOutlineM(img, spec, barX0, barY0 - barH/2, barX0 + 4*segLen, barY0 + barH/2, 1, col);
img = drawBitmapTextM(img, spec, [0.024, 0.028], '0  0.5  1.0  2.0M', 2, col);

nc = [0.073, 0.090];
img = drawLineM(img, spec, [nc(1), nc(2) - 0.006], [nc(1), nc(2) + 0.006], 2, col);
img = drawLineM(img, spec, [nc(1), nc(2) + 0.006], [nc(1) - 0.0025, nc(2) + 0.001], 2, col);
img = drawLineM(img, spec, [nc(1), nc(2) + 0.006], [nc(1) + 0.0025, nc(2) + 0.001], 2, col);
img = drawBitmapTextM(img, spec, [nc(1) - 0.0015, nc(2) - 0.012], 'N', 2, col);
end

function img = drawCornerFiducial(img, spec, centerM, sizeM, fg, bg)
hs = sizeM / 2;
qs = sizeM / 4;
img = drawOrientedRectM(img, spec, [centerM(1) - qs, centerM(2) + qs], [hs, hs], 0, fg);
img = drawOrientedRectM(img, spec, [centerM(1) + qs, centerM(2) - qs], [hs, hs], 0, fg);
img = drawOrientedRectM(img, spec, [centerM(1) + qs, centerM(2) + qs], [hs, hs], 0, bg);
img = drawOrientedRectM(img, spec, [centerM(1) - qs, centerM(2) - qs], [hs, hs], 0, bg);
img = drawRectOutlineM(img, spec, centerM(1) - hs, centerM(2) - hs, centerM(1) + hs, centerM(2) + hs, 1, fg);
end

function img = drawRectOutlineM(img, spec, xMin, yMin, xMax, yMax, lineWidthPx, col)
p = [xMin yMin; xMax yMin; xMax yMax; xMin yMax];
for k = 1:4
    k2 = mod(k, 4) + 1;
    img = drawLineM(img, spec, p(k, :), p(k2, :), lineWidthPx, col);
end
end
