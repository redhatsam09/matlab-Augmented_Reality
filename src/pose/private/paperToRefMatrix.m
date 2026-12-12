function [M_paperToRef, M_refToPaper] = paperToRefMatrix(spec, refSize)
%PAPERTOREFMATRIX 3x3 affine matrix mapping paper meters [x; y; 1] to ref image px [u; v; 1].
%   [M_paperToRef, M_refToPaper] = paperToRefMatrix(spec, refSize)

if nargin >= 2 && ~isempty(refSize)
    H_px = double(refSize(1));
    W_px = double(refSize(2));
elseif isfield(spec, 'imageSize') && numel(spec.imageSize) >= 2
    H_px = double(spec.imageSize(1));
    W_px = double(spec.imageSize(2));
else
    H_px = 1240;
    W_px = 1754;
end

W_m = 0.297;
H_m = 0.210;
if isfield(spec, 'paperWidthM') && ~isempty(spec.paperWidthM)
    W_m = double(spec.paperWidthM);
end
if isfield(spec, 'paperHeightM') && ~isempty(spec.paperHeightM)
    H_m = double(spec.paperHeightM);
end

if exist('paperToImagePx', 'file') == 2 && isfield(spec, 'paperWidthM')
    specLocal = spec;
    specLocal.imageSize = [H_px, W_px];
    p00 = double(paperToImagePx([0, 0], specLocal));
    p10 = double(paperToImagePx([W_m, 0], specLocal));
    p01 = double(paperToImagePx([0, H_m], specLocal));
    sx = (p10(1) - p00(1)) / W_m;
    sy = (p00(2) - p01(2)) / H_m;
    M_paperToRef = [sx, 0, p00(1); 0, -sy, p00(2); 0, 0, 1];
else
    sx = W_px / W_m;
    sy = H_px / H_m;
    M_paperToRef = [sx, 0, 0.5; 0, -sy, H_px + 0.5; 0, 0, 1];
end

M_refToPaper = inv(M_paperToRef);
end
