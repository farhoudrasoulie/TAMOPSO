function [ArcX, ArcF, rk, sk] = UpdateArchive(ArcX, ArcF, X, F, maxArc, gridDiv)
%UPDATEARCHIVE  Archive maintenance with adaptive grid and uniform
%   contribution index.
%
%   New solutions are merged with the archive and dominated ones removed.
%   If the archive exceeds maxArc, particles in the densest grid cells are
%   ranked by their local uniformity contribution (Eq. 25) and those with
%   the smallest contribution are removed one at a time.
%
%   rk : number of archived solutions removed in this call
%   sk : number of new solutions that entered the archive

    nOld = size(ArcX, 1);
    nNew = size(X, 1);
    allX = [ArcX; X];
    allF = [ArcF; F];
    isNew = [false(nOld, 1); true(nNew, 1)];

    % Non-dominated filtering
    K = size(allF, 1);
    keep = true(K, 1);
    for i = 1:K
        le = all(allF <= repmat(allF(i, :), K, 1), 2);
        lt = any(allF <  repmat(allF(i, :), K, 1), 2);
        dominators = le & lt;
        dominators(i) = false;
        if any(dominators), keep(i) = false; end
    end
    allX = allX(keep, :);  allF = allF(keep, :);  isNew = isNew(keep);

    % Remove duplicates in objective space (the earlier occurrence wins)
    [~, ia] = unique(allF, 'rows', 'first');
    ia = sort(ia);
    allX = allX(ia, :);  allF = allF(ia, :);  isNew = isNew(ia);

    % Grid / uniform-contribution trimming
    while size(allF, 1) > maxArc
        G = GridIndex(allF, gridDiv);
        [~, ~, ic] = unique(G, 'rows');
        cnt  = accumarray(ic, 1);
        dens = cnt(ic);
        cand = find(dens == max(dens));

        mu = UniformContribution(allF);
        mu(~ismember(1:size(allF, 1), cand)) = inf;

        % never remove boundary solutions
        for m = 1:size(allF, 2)
            [~, imin] = min(allF(:, m));
            [~, imax] = max(allF(:, m));
            mu([imin imax]) = inf;
        end
        [mval, worst] = min(mu);
        if isinf(mval)
            worst = cand(randi(numel(cand)));
        end
        allX(worst, :) = [];  allF(worst, :) = [];  isNew(worst) = [];
    end

    ArcX = allX;  ArcF = allF;
    sk = sum(isNew);
    rk = nOld - sum(~isNew);
end

function mu = UniformContribution(F)
%UNIFORMCONTRIBUTION  Local uniformity contribution of each solution (Eq. 25).
    K = size(F, 1);
    kNN = min(2, K - 1);
    if kNN < 1, mu = inf(K, 1); return; end
    D = zeros(K);
    for i = 1:K
        d = F - repmat(F(i, :), K, 1);
        D(i, :) = sqrt(sum(d.^2, 2))';
    end
    D(1:K+1:end) = inf;
    Ds = sort(D, 2);
    num = mean(Ds(:, 1:kNN), 2);
    den = mean(std(F, 1, 1));
    if den < eps, den = 1; end
    mu = num / den;
end
