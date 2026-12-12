function [xPaperM, yPaperM] = imagePxToPaper(uvPx, spec)
%IMAGEPXTOPAPER Convert image pixel coordinates [uPx, vPx] to paper-frame meters [xM, yM].
%   xyPaperM = imagePxToPaper(uvPx, spec)         % returns Nx2 [xPaperM, yPaperM]
%   [xPaperM, yPaperM] = imagePxToPaper(uvPx, spec)
%
%   Exact inverse of paperToImagePx.

if nargin < 2 || isempty(spec)
    spec = createDefaultFloorPlanSpec();
end

pts = double(uvPx);
if isvector(pts) && numel(pts) >= 2 && size(pts, 1) ~= 2
    pts = pts(:).';
end
if size(pts, 2) < 2
    error('imagePxToPaper:InvalidInput', 'uvPx must be Nx2.');
end

H = spec.imageSize(1);
W = spec.imageSize(2);

x = ((pts(:, 1) - 0.5) ./ W) .* spec.paperWidthM;
y = (1.0 - (pts(:, 2) - 0.5) ./ H) .* spec.paperHeightM;

if nargout <= 1
    xPaperM = [x, y];
else
    xPaperM = x;
    yPaperM = y;
end
end
