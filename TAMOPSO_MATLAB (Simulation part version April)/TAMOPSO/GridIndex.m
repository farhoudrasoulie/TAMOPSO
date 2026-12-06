function G = GridIndex(F, ndiv)
%GRIDINDEX  Adaptive grid index of each solution (Eq. 23, 26, 27).
%   For every objective the range [min, max] is extended outward by 5 %
%   (a unit range is used if all values coincide) and divided into ndiv
%   intervals, giving ndiv+1 equally spaced split points.  Each solution is
%   assigned the index of its nearest split point in every dimension.

    [K, M] = size(F);
    G = zeros(K, M);
    for m = 1:M
        fmin = min(F(:, m));  fmax = max(F(:, m));
        rng  = fmax - fmin;
        if rng < eps
            lo = fmin - 0.5;  hi = fmax + 0.5;
        else
            lo = fmin - 0.05 * rng;  hi = fmax + 0.05 * rng;
        end
        pts = linspace(lo, hi, ndiv + 1);
        d = abs(repmat(F(:, m), 1, ndiv + 1) - repmat(pts, K, 1));
        [~, G(:, m)] = min(d, [], 2);
    end
end
