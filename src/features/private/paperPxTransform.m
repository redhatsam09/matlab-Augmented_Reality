function [M_paperToRef, M_refToPaper, ptsOut] = paperPxTransform(ptsIn, direction, spec)
%PAPERPXTRANSFORM Convert between paper meters [x y] and reference image pixels [u v].
%   [M_paperToRef, M_refToPaper, ptsOut] = paperPxTransform(ptsIn, direction, spec)
%   direction: 'paper2px' or 'px2paper'
%   Uses paperToImagePx / imagePxToPaper from src/floorplan if on path,
%   otherwise derives the exact affine mapping from spec.

if isfield(spec, 'imageSize') && numel(spec.imageSize) >= 2
    outH = double(spec.imageSize(1));
    outW = double(spec.imageSize(2));
else
    outH = 1240;
    outW = 1754;
end

W_m = double(spec.paperWidthM);
H_m = double(spec.paperHeightM);

useFloorplanHelpers = (exist('paperToImagePx', 'file') == 2) && (exist('imagePxToPaper', 'file') == 2);

if useFloorplanHelpers
    % Sample 3 basis points to build exact affine 3x3 matrix (column-vector convention)
    p00 = double(paperToImagePx([0, 0], spec));
    p10 = double(paperToImagePx([W_m, 0], spec));
    p01 = double(paperToImagePx([0, H_m], spec));
    sx = (p10(1) - p00(1)) / W_m;
    sy = (p00(2) - p01(2)) / H_m;
    M_paperToRef = [sx,   0, p00(1); ...
                     0, -sy, p00(2); ...
                     0,   0,      1];
else
    if isfield(spec, 'pxPerMeter') && ~isempty(spec.pxPerMeter)
        ppm = double(spec.pxPerMeter);
        sx = ppm;
        sy = ppm;
    else
        sx = outW / W_m;
        sy = outH / H_m;
    end
    M_paperToRef = [sx,   0, 0.5; ...
                     0, -sy, outH + 0.5; ...
                     0,   0, 1.0];
end

M_refToPaper = inv(M_paperToRef);

if nargout >= 3
    if isempty(ptsIn)
        ptsOut = zeros(0, 2);
        return;
    end
    ptsIn = double(ptsIn);
    if strcmpi(direction, 'paper2px')
        if useFloorplanHelpers
            ptsOut = double(paperToImagePx(ptsIn, spec));
        else
            hom = M_paperToRef * [ptsIn(:, 1)'; ptsIn(:, 2)'; ones(1, size(ptsIn, 1))];
            ptsOut = (hom(1:2, :) ./ hom(3, :))';
        end
    else
        if useFloorplanHelpers
            ptsOut = double(imagePxToPaper(ptsIn, spec));
        else
            hom = M_refToPaper * [ptsIn(:, 1)'; ptsIn(:, 2)'; ones(1, size(ptsIn, 1))];
            ptsOut = (hom(1:2, :) ./ hom(3, :))';
        end
    end
end
end
