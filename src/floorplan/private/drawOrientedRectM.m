function img = drawOrientedRectM(img, spec, centerM, sizeXY, angleDeg, col)
%DRAWORIENTEDRECTM Vectorized rasterization of an oriented rectangle in paper meters.
ang = deg2rad(angleDeg);
ca = cos(ang);
sa = sin(ang);
hx = sizeXY(1) / 2;
hy = sizeXY(2) / 2;
cornersLocal = [-hx -hy; hx -hy; hx hy; -hx hy];
R2 = [ca -sa; sa ca];
cornersM = (R2 * cornersLocal.').' + centerM;
uv = paperToImagePx(cornersM, spec);

H = spec.imageSize(1);
W = spec.imageSize(2);
uMin = max(1, floor(min(uv(:, 1))));
uMax = min(W, ceil(max(uv(:, 1))));
vMin = max(1, floor(min(uv(:, 2))));
vMax = min(H, ceil(max(uv(:, 2))));

if uMin > uMax || vMin > vMax
    return;
end

[uu, vv] = meshgrid(uMin:uMax, vMin:vMax);
xy = imagePxToPaper([uu(:), vv(:)], spec);
dxy = xy - centerM;
lx = ca * dxy(:, 1) + sa * dxy(:, 2);
ly = -sa * dxy(:, 1) + ca * dxy(:, 2);
inside = reshape(abs(lx) <= hx + 1e-9 & abs(ly) <= hy + 1e-9, size(uu));

for ch = 1:3
    patch = img(vMin:vMax, uMin:uMax, ch);
    patch(inside) = col(ch);
    img(vMin:vMax, uMin:uMax, ch) = patch;
end
end
