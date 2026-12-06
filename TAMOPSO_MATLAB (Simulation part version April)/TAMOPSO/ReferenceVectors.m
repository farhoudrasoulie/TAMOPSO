function R = ReferenceVectors(M, H)
%REFERENCEVECTORS  Uniformly distributed unit reference vectors (Eq. 6-9).
%   Points are generated on the simplex with resolution H, which gives
%   S = (M+H-1)! / (H! (M-1)!) vectors, then projected onto the unit sphere.
    W = SimplexLattice(M, H) / H;
    R = W ./ repmat(sqrt(sum(W.^2, 2)), 1, M);
end

function W = SimplexLattice(M, H)
    if M == 1
        W = H;
        return;
    end
    W = zeros(0, M);
    for k = 0:H
        sub = SimplexLattice(M - 1, H - k);
        W = [W; repmat(k, size(sub, 1), 1), sub]; %#ok<AGROW>
    end
end
