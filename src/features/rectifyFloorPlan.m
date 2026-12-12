function [rectifiedImg, valid] = rectifyFloorPlan(frameRGB, poseResult, spec)
%RECTIFYFLOORPLAN Warp a camera frame into a top-down bird's-eye rectified floor plan.
%   [rectifiedImg, valid] = rectifyFloorPlan(frameRGB, poseResult, spec)
%
%   Inputs:
%     frameRGB   - HxWx3 RGB camera frame (uint8 or double)
%     poseResult - Pose struct from estimateFloorPlanPose containing:
%                  .valid (logical) and .H_paperToFrame (3x3 homography
%                  mapping paper meters [x; y; 1] -> frame pixels [u; v; 1])
%                  and/or .H_refToFrame
%     spec       - Floor plan specification struct with .imageSize,
%                  .paperWidthM, .paperHeightM
%
%   Outputs:
%     rectifiedImg - Bird's-eye rectified uint8 RGB image of size spec.imageSize
%     valid        - Logical flag indicating a valid, well-covered rectification

if isfield(spec, 'imageSize') && numel(spec.imageSize) >= 2
    outH = round(double(spec.imageSize(1)));
    outW = round(double(spec.imageSize(2)));
else
    outH = 1240;
    outW = 1754;
end

rectifiedImg = uint8(255) * ones(outH, outW, 3, 'uint8');
valid = false;

if isempty(frameRGB) || isempty(poseResult) || ~isstruct(poseResult)
    return;
end
if isfield(poseResult, 'valid') && ~poseResult.valid
    return;
end

% Normalize input frame to uint8 RGB
if ndims(frameRGB) == 2
    frameRGB = repmat(frameRGB, [1, 1, 3]);
elseif size(frameRGB, 3) > 3
    frameRGB = frameRGB(:, :, 1:3);
end
if isfloat(frameRGB) && max(frameRGB(:)) <= 1.0 + 1e-6
    frameU8 = uint8(min(255, max(0, round(frameRGB * 255))));
else
    frameU8 = uint8(frameRGB);
end
[inH, inW, ~] = size(frameU8);

% Build paper <-> reference pixel transform
[~, M_refToPaper] = paperPxTransform([], 'paper2px', spec);

H_refToFrame = [];
if isfield(poseResult, 'H_paperToFrame') && ~isempty(poseResult.H_paperToFrame)
    H_p2f = extractMatrix3x3(poseResult.H_paperToFrame);
    if ~isempty(H_p2f)
        H_refToFrame = H_p2f * M_refToPaper;
    end
elseif isfield(poseResult, 'H_refToFrame') && ~isempty(poseResult.H_refToFrame)
    H_refToFrame = extractMatrix3x3(poseResult.H_refToFrame);
end

if isempty(H_refToFrame) || any(~isfinite(H_refToFrame(:)))
    return;
end

if abs(H_refToFrame(3, 3)) > 1e-12
    H_refToFrame = H_refToFrame / H_refToFrame(3, 3);
end
if rcond(H_refToFrame) < 1e-10
    return;
end

% Verify paper corners project without behind-camera inversion
cornersRef = [1, outW, outW, 1; ...
              1,    1, outH, outH; ...
              1,    1,    1,    1];
cornersFrameH = H_refToFrame * cornersRef;
wCorners = cornersFrameH(3, :);
if any(~isfinite(wCorners)) || any(wCorners <= 1e-6)
    return;
end

% Perform warp: imwarp when Image Processing Toolbox is licensed, else vectorized bilinear
if license('test', 'Image_Toolbox') == 1
    try
        tformRefToFrame = projtform2d(H_refToFrame);
        tformFrameToRef = invert(tformRefToFrame);
        outputView = imref2d([outH, outW]);
        rectifiedImg = imwarp(frameU8, tformFrameToRef, 'linear', ...
            'OutputView', outputView, 'FillValues', 255);

        % Check coverage via warped corner projection in grid
        [U, V] = meshgrid(linspace(1, outW, 32), linspace(1, outH, 32));
        denom = H_refToFrame(3,1)*U + H_refToFrame(3,2)*V + H_refToFrame(3,3);
        uf = (H_refToFrame(1,1)*U + H_refToFrame(1,2)*V + H_refToFrame(1,3)) ./ denom;
        vf = (H_refToFrame(2,1)*U + H_refToFrame(2,2)*V + H_refToFrame(2,3)) ./ denom;
        inMask = denom > 1e-6 & uf >= 1 & uf <= inW & vf >= 1 & vf <= inH;
        valid = mean(inMask(:)) >= 0.25;
        return;
    catch
        % Fall through to pure-MATLAB bilinear warp
    end
end

% Pure-MATLAB vectorized inverse projective warp with bilinear interpolation
[U, V] = meshgrid(1:outW, 1:outH);
denom = H_refToFrame(3,1) * U + H_refToFrame(3,2) * V + H_refToFrame(3,3);
uf = (H_refToFrame(1,1) * U + H_refToFrame(1,2) * V + H_refToFrame(1,3)) ./ denom;
vf = (H_refToFrame(2,1) * U + H_refToFrame(2,2) * V + H_refToFrame(2,3)) ./ denom;

inBounds = isfinite(uf) & isfinite(vf) & (denom > 1e-6) & ...
           (uf >= 1) & (uf <= inW) & (vf >= 1) & (vf <= inH);

coverage = nnz(inBounds) / numel(inBounds);
if coverage < 0.25
    valid = false;
    return;
end

uValid = uf(inBounds);
vValid = vf(inBounds);

u0 = min(floor(uValid), inW - 1);
v0 = min(floor(vValid), inH - 1);
u1 = u0 + 1;
v1 = v0 + 1;

du = uValid - u0;
dv = vValid - v0;

w00 = (1 - du) .* (1 - dv);
w10 = du .* (1 - dv);
w01 = (1 - du) .* dv;
w11 = du .* dv;

idx00 = v0 + (u0 - 1) * inH;
idx10 = v0 + (u1 - 1) * inH;
idx01 = v1 + (u0 - 1) * inH;
idx11 = v1 + (u1 - 1) * inH;

frameD = double(frameU8);
planeStride = inH * inW;
outLin = find(inBounds);
outStride = outH * outW;
outD = 255 * ones(outH, outW, 3);

for ch = 1:3
    chOff = (ch - 1) * planeStride;
    vals = w00 .* frameD(idx00 + chOff) + ...
           w10 .* frameD(idx10 + chOff) + ...
           w01 .* frameD(idx01 + chOff) + ...
           w11 .* frameD(idx11 + chOff);
    outD(outLin + (ch - 1) * outStride) = vals;
end

rectifiedImg = uint8(min(255, max(0, round(outD))));
valid = true;
end

function M = extractMatrix3x3(H)
M = [];
if isnumeric(H) && all(size(H) == [3 3])
    M = double(H);
elseif isobject(H) || isstruct(H)
    if isprop(H, 'A') || isfield(H, 'A')
        A = double(H.A);
        if all(size(A) == [3 3])
            M = A;
        end
    elseif isprop(H, 'T') || isfield(H, 'T')
        T = double(H.T);
        if all(size(T) == [3 3])
            % Legacy projective2d stored transposed row-vector T
            M = T';
        end
    end
end
end
