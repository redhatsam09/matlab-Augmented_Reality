function spec = createDefaultFloorPlanSpec(opts)
%CREATEDEFAULTFLOORPLANSPEC Create architectural floor plan specification on A4 landscape sheet.
%   spec = createDefaultFloorPlanSpec()
%   spec = createDefaultFloorPlanSpec(opts)
%
%   Coordinate convention:
%     - Paper lies on Z = 0 plane
%     - Origin [0, 0, 0] at bottom-left of paper
%     - +X right (0 .. paperWidthM = 0.297 m)
%     - +Y up    (0 .. paperHeightM = 0.210 m)
%     - +Z out of paper toward camera
%     - scaleFactor = 50 (1 paper meter = 50 real-world meters)

if nargin < 1 || isempty(opts)
    opts = struct();
end

dpi = getOpt(opts, 'dpi', 150);
scaleFactor = getOpt(opts, 'scaleFactor', 50);
refPath = getOpt(opts, 'referenceImagePath', 'assets/floorplan_printable.png');

paperWidthM = 0.297;
paperHeightM = 0.210;
pxPerMeter = dpi / 0.0254;
imgW = round(paperWidthM * pxPerMeter);
imgH = round(paperHeightM * pxPerMeter);

spec = struct();
spec.paperWidthM = paperWidthM;
spec.paperHeightM = paperHeightM;
spec.dpi = dpi;
spec.pxPerMeter = pxPerMeter;
spec.imageSize = [imgH, imgW];
spec.scaleFactor = scaleFactor;
spec.origin = [0, 0, 0];
spec.referenceImagePath = refPath;
spec.floorPlanBoundsM = [0.090, 0.030, 0.270, 0.180]; % [xMin, yMin, xMax, yMax]

% Exact rendering colors (uint8 [0..255]) for sheet generation and CV detection
spec.colors = struct();
spec.colors.background = uint8([252, 250, 244]);
spec.colors.grid = uint8([238, 238, 233]);
spec.colors.annotation = uint8([68, 72, 82]);
spec.colors.wall = uint8([15, 15, 18]);
spec.colors.door = uint8([30, 175, 65]);
spec.colors.window = uint8([0, 185, 225]);
spec.colors.furnitureOrange = uint8([235, 120, 25]);
spec.colors.furnitureBlue = uint8([45, 105, 220]);
spec.colors.furniturePurple = uint8([155, 65, 200]);

% AprilTag fiducial specification (top-left of sheet, clear of floor plan)
tagSizeM = 0.042;
tagCenter = [0.045, 0.165];
halfS = tagSizeM / 2;
tagCornersPaperM = [ ...
    tagCenter(1) - halfS, tagCenter(2) + halfS; ... % top-left in image view
    tagCenter(1) + halfS, tagCenter(2) + halfS; ... % top-right
    tagCenter(1) + halfS, tagCenter(2) - halfS; ... % bottom-right
    tagCenter(1) - halfS, tagCenter(2) - halfS  ... % bottom-left
];

spec.aprilTag = struct();
spec.aprilTag.family = 'tag36h11';
spec.aprilTag.id = 0;
spec.aprilTag.sizeM = tagSizeM;
spec.aprilTag.centerXY = tagCenter;
spec.aprilTag.cornersPaperM = tagCornersPaperM;
spec.aprilTag.cornersWorld3D = [tagCornersPaperM, zeros(4, 1)];

% Walls: 4 exterior + 3 interior forming 4 rooms (Living, Kitchen/Dining, Bedroom, Study)
% Footprint: 0.180 m x 0.150 m on paper => 9.0 m x 7.5 m real apartment
wallHeightM = 0.055;     % 2.75 m real height
wallThicknessM = 0.005;  % 0.25 m real thickness

wallDefs = { ...
    'W1', [0.090, 0.030], [0.270, 0.030]; ... % South exterior (9.0 m)
    'W2', [0.090, 0.180], [0.270, 0.180]; ... % North exterior (9.0 m)
    'W3', [0.090, 0.030], [0.090, 0.180]; ... % West exterior  (7.5 m)
    'W4', [0.270, 0.030], [0.270, 0.180]; ... % East exterior  (7.5 m)
    'W5', [0.190, 0.030], [0.190, 0.180]; ... % Central spine  (7.5 m)
    'W6', [0.090, 0.115], [0.190, 0.115]; ... % Living/Kitchen divider (5.0 m)
    'W7', [0.190, 0.095], [0.270, 0.095]  ... % Study/Bedroom divider  (4.0 m)
};

walls = repmat(struct('id', '', 'p1', [0 0], 'p2', [0 0], ...
    'heightM', wallHeightM, 'thicknessM', wallThicknessM, ...
    'paperLengthM', 0, 'realLengthM', 0), size(wallDefs, 1), 1);

for i = 1:size(wallDefs, 1)
    p1 = wallDefs{i, 2};
    p2 = wallDefs{i, 3};
    pLen = norm(p2 - p1);
    walls(i).id = wallDefs{i, 1};
    walls(i).p1 = p1;
    walls(i).p2 = p2;
    walls(i).heightM = wallHeightM;
    walls(i).thicknessM = wallThicknessM;
    walls(i).paperLengthM = pLen;
    walls(i).realLengthM = pLen * scaleFactor;
end
spec.walls = walls;

% Doors (vivid green markers on walls)
doorDefs = { ...
    'D1', [0.135, 0.030], 0.020, 0.044,  0,  1; ... % Main entrance on South wall
    'D2', [0.165, 0.115], 0.018, 0.042,  0,  1; ... % Living -> Kitchen
    'D3', [0.190, 0.062], 0.018, 0.042, 90,  1; ... % Living -> Study
    'D4', [0.190, 0.145], 0.018, 0.042, 90, -1  ... % Kitchen/Hall -> Bedroom
};

doors = repmat(struct('id', '', 'center', [0 0], 'widthM', 0, ...
    'heightM', 0, 'angleDeg', 0, 'swingDir', 1), size(doorDefs, 1), 1);
for i = 1:size(doorDefs, 1)
    doors(i).id = doorDefs{i, 1};
    doors(i).center = doorDefs{i, 2};
    doors(i).widthM = doorDefs{i, 3};
    doors(i).heightM = doorDefs{i, 4};
    doors(i).angleDeg = doorDefs{i, 5};
    doors(i).swingDir = doorDefs{i, 6};
end
spec.doors = doors;

% Windows (vivid cyan markers on exterior walls)
winDefs = { ...
    'Win1', [0.230, 0.030], 0.028, 0.018, 0.044,  0; ... % South Study window
    'Win2', [0.090, 0.072], 0.028, 0.018, 0.044, 90; ... % West Living window
    'Win3', [0.140, 0.180], 0.028, 0.020, 0.044,  0; ... % North Kitchen window
    'Win4', [0.230, 0.180], 0.028, 0.018, 0.044,  0; ... % North Bedroom window
    'Win5', [0.270, 0.138], 0.026, 0.018, 0.044, 90  ... % East Bedroom window
};

windows = repmat(struct('id', '', 'center', [0 0], 'widthM', 0, ...
    'sillHeightM', 0, 'headHeightM', 0, 'angleDeg', 0), size(winDefs, 1), 1);
for i = 1:size(winDefs, 1)
    windows(i).id = winDefs{i, 1};
    windows(i).center = winDefs{i, 2};
    windows(i).widthM = winDefs{i, 3};
    windows(i).sillHeightM = winDefs{i, 4};
    windows(i).headHeightM = winDefs{i, 5};
    windows(i).angleDeg = winDefs{i, 6};
end
spec.windows = windows;

% Furniture blocks (orange, blue, purple; colorRGB stored in normalized [0, 1] double)
cOrange = double(spec.colors.furnitureOrange) / 255;
cBlue = double(spec.colors.furnitureBlue) / 255;
cPurple = double(spec.colors.furniturePurple) / 255;

furnDefs = { ...
    'F1', [0.135, 0.088], [0.042, 0.018], 0.018, 0, 'Sofa',           cOrange; ...
    'F2', [0.135, 0.058], [0.024, 0.012], 0.010, 0, 'CoffeeTable',    cPurple; ...
    'F3', [0.148, 0.150], [0.034, 0.020], 0.016, 0, 'DiningTable',    cOrange; ...
    'F4', [0.104, 0.148], [0.014, 0.042], 0.018, 0, 'KitchenCounter', cPurple; ...
    'F5', [0.236, 0.138], [0.038, 0.032], 0.014, 0, 'Bed',            cBlue;   ...
    'F6', [0.235, 0.056], [0.034, 0.016], 0.016, 0, 'Desk',           cBlue    ...
};

furniture = repmat(struct('id', '', 'center', [0 0], 'sizeXY', [0 0], ...
    'heightM', 0, 'angleDeg', 0, 'label', '', 'colorRGB', [0 0 0]), size(furnDefs, 1), 1);
for i = 1:size(furnDefs, 1)
    furniture(i).id = furnDefs{i, 1};
    furniture(i).center = furnDefs{i, 2};
    furniture(i).sizeXY = furnDefs{i, 3};
    furniture(i).heightM = furnDefs{i, 4};
    furniture(i).angleDeg = furnDefs{i, 5};
    furniture(i).label = furnDefs{i, 6};
    furniture(i).colorRGB = furnDefs{i, 7};
end
spec.furniture = furniture;

end

function val = getOpt(s, field, defaultVal)
if isfield(s, field) && ~isempty(s.(field))
    val = s.(field);
else
    val = defaultVal;
end
end
