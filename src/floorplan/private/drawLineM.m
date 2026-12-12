function img = drawLineM(img, spec, p1M, p2M, lineWidthPx, col)
%DRAWLINEM Draw a line segment in paper-meter coordinates onto an RGB image.
uv1 = paperToImagePx(p1M, spec);
uv2 = paperToImagePx(p2M, spec);
distPx = norm(uv2 - uv1);
nSteps = max(2, ceil(distPx * 2) + 1);
us = round(linspace(uv1(1), uv2(1), nSteps));
vs = round(linspace(uv1(2), uv2(2), nSteps));

H = spec.imageSize(1);
W = spec.imageSize(2);
r = floor((lineWidthPx - 1) / 2);

for du = -r:r
    for dv = -r:r
        if r > 0 && (du*du + dv*dv) > (r + 0.35)^2
            continue;
        end
        uu = min(W, max(1, us + du));
        vv = min(H, max(1, vs + dv));
        idx = sub2ind([H, W], vv, uu);
        for ch = 1:3
            plane = img(:, :, ch);
            plane(idx) = col(ch);
            img(:, :, ch) = plane;
        end
    end
end
end
