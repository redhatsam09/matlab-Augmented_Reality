function bwClean = morphCleanMask(bw, op, radiusPx, minAreaPx)
%MORPHCLEANMASK Morphological cleanup with Image Processing Toolbox fallback.
%   bwClean = morphCleanMask(bw, op, radiusPx, minAreaPx)
%   op: 'open', 'close', or 'none'

bw = logical(bw);

if nargin < 2 || isempty(op)
    op = 'none';
end
if nargin < 3 || isempty(radiusPx)
    radiusPx = 1;
end
if nargin < 4 || isempty(minAreaPx)
    minAreaPx = 0;
end

useIPT = license('test', 'Image_Toolbox') == 1;

if ~strcmpi(op, 'none') && radiusPx >= 1
    r = max(1, round(radiusPx));
    if useIPT
        se = strel('disk', r, 0);
        if strcmpi(op, 'open')
            bw = imopen(bw, se);
        elseif strcmpi(op, 'close')
            bw = imclose(bw, se);
        end
    else
        [gx, gy] = meshgrid(-r:r, -r:r);
        kernel = double((gx.^2 + gy.^2) <= (r + 0.25)^2);
        kSum = sum(kernel(:));
        if strcmpi(op, 'open')
            bw = erodeKernel(bw, kernel, kSum);
            bw = dilateKernel(bw, kernel);
        elseif strcmpi(op, 'close')
            bw = dilateKernel(bw, kernel);
            bw = erodeKernel(bw, kernel, kSum);
        end
    end
end

if minAreaPx > 1 && any(bw(:))
    if useIPT
        bw = bwareaopen(bw, round(minAreaPx), 8);
    else
        stats = extractRegionsCV(bw, round(minAreaPx));
        bwOut = false(size(bw));
        for k = 1:numel(stats)
            bwOut(stats(k).PixelIdxList) = true;
        end
        bw = bwOut;
    end
end

bwClean = bw;
end

function out = dilateKernel(bw, kernel)
c = conv2(double(bw), kernel, 'same');
out = c > 0.5;
end

function out = erodeKernel(bw, kernel, kSum)
% Pad with true outside border? Match IPT imerode (zero-padded for foreground)
c = conv2(double(bw), kernel, 'same');
out = c >= (kSum - 0.5);
end
