function [uPx, vPx] = paperToImagePx(xyPaperM, spec)
%PAPERTOIMAGEPX Convert paper-frame metric coordinates (X right, Y up) to image pixel coordinates.
%   uvPx = paperToImagePx(xyPaperM, spec)         % returns Nx2 [uPx, vPx]
%   [uPx, vPx] = paperToImagePx(xyPaperM, spec)   % returns Nx1 uPx, Nx1 vPx
%
%   Convention:
%     xM = 0              -> uPx = 0.5 (left image edge)
%     xM = paperWidthM    -> uPx = W + 0.5 (right image edge)
%     yM = 0              -> vPx = H + 0.5 (bottom image edge)
%     yM = paperHeightM   -> vPx = 0.5 (top image edge)

if nargin < 2 || isempty(spec)
    spec = createDefaultFloorPlanSpec();
end

pts = double(xyPaperM);
if isvector(pts) && numel(pts) >= 2 && size(pts, 1) ~= 2
    pts = pts(:).';
end
if size(pts, 2) < 2
    error('paperToImagePx:InvalidInput', 'xyPaperM must be Nx2 (or Nx3).');
end

H = spec.imageSize(1);
W = spec.imageSize(2);

u = 0.5 + (pts(:, 1) ./ spec.paperWidthM) .* W;
v = 0.5 + (1.0 - pts(:, 2) ./ spec.paperHeightM) .* H;

if nargout <= 1
    uPx = [u, v];
else
    uPx = u;
    vPx = v;
end
end
