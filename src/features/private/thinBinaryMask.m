function bwThin = thinBinaryMask(bw)
%THINBINARYMASK Morphological thinning to 1-px skeleton with IPT fallback.
%   bwThin = thinBinaryMask(bw)

bw = logical(bw);
if ~any(bw(:))
    bwThin = bw;
    return;
end

if license('test', 'Image_Toolbox') == 1
    bwThin = bwmorph(bw, 'thin', Inf);
    return;
end

% Vectorized Zhang-Suen thinning on padded image
[H, W] = size(bw);
P = false(H + 2, W + 2);
P(2:H+1, 2:W+1) = bw;

r = 2:H+1;
c = 2:W+1;
maxIter = 80;

for iter = 1:maxIter
    changed = false;
    for sub = 1:2
        p2 = P(r-1, c);
        p3 = P(r-1, c+1);
        p4 = P(r,   c+1);
        p5 = P(r+1, c+1);
        p6 = P(r+1, c);
        p7 = P(r+1, c-1);
        p8 = P(r,   c-1);
        p9 = P(r-1, c-1);

        B = double(p2) + double(p3) + double(p4) + double(p5) + ...
            double(p6) + double(p7) + double(p8) + double(p9);

        A = (~p2 & p3) + (~p3 & p4) + (~p4 & p5) + (~p5 & p6) + ...
            (~p6 & p7) + (~p7 & p8) + (~p8 & p9) + (~p9 & p2);

        if sub == 1
            cond = P(r, c) & (B >= 2) & (B <= 6) & (A == 1) & ...
                ~(p2 & p4 & p6) & ~(p4 & p6 & p8);
        else
            cond = P(r, c) & (B >= 2) & (B <= 6) & (A == 1) & ...
                ~(p2 & p4 & p8) & ~(p2 & p6 & p8);
        end

        if any(cond(:))
            P(r, c) = P(r, c) & ~cond;
            changed = true;
        end
    end
    if ~changed
        break;
    end
end

bwThin = P(r, c);
end
