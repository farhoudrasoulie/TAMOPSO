function [archive, history, state] = TAMOPSO(objFun, nVar, lb, ub, options)
%TAMOPSO Multi-objective particle swarm optimizer with task allocation.
%   [ARCHIVE,HISTORY,STATE] = TAMOPSO(OBJFUN,NVAR,LB,UB,OPTIONS)
%   minimizes all components returned by OBJFUN.
%
%   OBJFUN must accept a 1-by-NVAR decision vector and return a row or
%   column vector of objective values. LB and UB are scalar or 1-by-NVAR.
%
%   ARCHIVE.Position contains the non-dominated decision vectors and
%   ARCHIVE.Cost contains their objective vectors.
%
%   The implementation includes reference-vector ranking, three search
%   tasks, archive-guided adaptive mutation, uniformity-based archive
%   pruning, and Pareto/norm-based personal-best updates.

    if nargin < 5 || isempty(options)
        options = struct();
    end

    if ~isa(objFun, 'function_handle')
        error('objFun must be a function handle.');
    end
    if ~isscalar(nVar) || nVar < 1 || nVar ~= floor(nVar)
        error('nVar must be a positive integer.');
    end

    lb = expandBound(lb, nVar, 'lb');
    ub = expandBound(ub, nVar, 'ub');
    if any(~isfinite(lb)) || any(~isfinite(ub)) || any(lb >= ub)
        error('Each lower bound must be finite and smaller than its upper bound.');
    end

    defaults.SwarmSize = 100;
    defaults.MaxIt = 300;
    defaults.ArchiveSize = 200;
    defaults.H = [];
    defaults.InertiaWeight = 0.7;
    defaults.C1 = 1.5;
    defaults.C2 = 1.5;
    defaults.C4 = 1.5;
    defaults.MaxVelocityFraction = 0.20;
    defaults.MutationRate = 0.10;
    defaults.LocalMutationScale = 0.10;
    defaults.LevyScale = 0.05;
    defaults.LevyBetaEarly = 1.50;
    defaults.LevyBetaLate = 2.00;
    defaults.GridDivisions = 10;
    defaults.NeighborCount = 2;
    defaults.RandomSeed = [];
    defaults.Display = false;

    names = fieldnames(defaults);
    for q = 1:numel(names)
        if ~isfield(options, names{q}) || isempty(options.(names{q}))
            options.(names{q}) = defaults.(names{q});
        end
    end

    validateOptions(options);
    if ~isempty(options.RandomSeed)
        rng(options.RandomSeed);
    end

    nPop = options.SwarmSize;
    maxIt = options.MaxIt;
    vMax = options.MaxVelocityFraction .* (ub - lb);
    vMin = -vMax;

    % Initialize particles uniformly in the decision space.
    X = repmat(lb, nPop, 1) + rand(nPop, nVar) .* repmat(ub - lb, nPop, 1);
    V = zeros(nPop, nVar);
    F = evaluatePopulation(objFun, X);
    nObj = size(F, 2);
    if nObj < 2
        error('TAMOPSO requires at least two objective functions.');
    end

    if isempty(options.H)
        H = chooseResolution(nObj, nPop);
    else
        H = options.H;
    end
    referenceVectors = makeReferenceVectors(nObj, H);

    pBestX = X;
    pBestF = F;
    emptyArchive.Position = zeros(0, nVar);
    emptyArchive.Cost = zeros(0, nObj);
    [archive, archiveStats] = updateArchive(emptyArchive, X, F, options);

    history.archiveSize = zeros(maxIt, 1);
    history.gamma = zeros(maxIt, 1);
    history.phi = zeros(maxIt, 1);
    history.groupCount = zeros(maxIt, 3);
    history.archiveMin = zeros(maxIt, nObj);
    history.archiveMean = zeros(maxIt, nObj);

    for it = 1:maxIt
        % Rank particles using convergence and angular/spatial diversity.
        [priority, phi] = particlePriority(F, referenceVectors, it, maxIt, ...
                                           options.NeighborCount);
        [~, order] = sort(priority, 'descend');
        nA = max(1, round(0.20 * nPop));
        nC = max(1, round(0.20 * nPop));
        if nA + nC > nPop
            nA = floor(nPop / 2);
            nC = nPop - nA;
        end
        idxA = order(1:nA);
        idxB = order(nA + 1:nPop - nC);
        idxC = order(nPop - nC + 1:nPop);

        % Archive exchange controls the pause threshold and mutation mode.
        archiveCount = max(1, size(archive.Position, 1));
        exchangeRate = (archiveStats.removed + archiveStats.added) / archiveCount;
        gamma = exp(-exchangeRate * (it / maxIt));
        decay = exp(-0.8 * it / maxIt);

        Xnext = X;
        Vnext = V;

        % P_A: refine high-priority particles with a decaying velocity.
        for q = 1:numel(idxA)
            i = idxA(q);
            leader = selectArchiveLeader(archive);
            r1 = rand(1, nVar);
            r2 = rand(1, nVar);
            vi = decay .* (options.InertiaWeight .* V(i,:) + ...
                 options.C1 .* r1 .* (pBestX(i,:) - X(i,:)) + ...
                 options.C2 .* r2 .* (leader - X(i,:)));
            if rand > gamma
                vi(:) = 0;
            end
            Vnext(i,:) = min(max(vi, vMin), vMax);
            Xnext(i,:) = X(i,:) + Vnext(i,:);
        end

        % P_B: balance global movement and personal exploitation.
        for q = 1:numel(idxB)
            i = idxB(q);
            leader = selectArchiveLeader(archive);
            r1 = rand(1, nVar);
            r2 = rand(1, nVar);
            vi = options.InertiaWeight .* V(i,:) + ...
                 options.C1 .* r1 .* (pBestX(i,:) - X(i,:)) + ...
                 options.C2 .* r2 .* (leader - X(i,:));
            Vnext(i,:) = min(max(vi, vMin), vMax);
            Xnext(i,:) = X(i,:) + Vnext(i,:);
        end

        % P_C: use the stronger archive attraction to accelerate convergence.
        for q = 1:numel(idxC)
            i = idxC(q);
            leader = selectArchiveLeader(archive);
            r1 = rand(1, nVar);
            r2 = rand(1, nVar);
            vi = options.InertiaWeight .* V(i,:) + ...
                 options.C1 .* r1 .* (pBestX(i,:) - X(i,:)) + ...
                 options.C4 .* r2 .* (leader - X(i,:));
            Vnext(i,:) = min(max(vi, vMin), vMax);
            Xnext(i,:) = X(i,:) + Vnext(i,:);
        end

        % Adaptive two-mode mutation: early Lévy moves, later local moves.
        beta = options.LevyBetaEarly + ...
               (options.LevyBetaLate - options.LevyBetaEarly) * (it / maxIt);
        sigma = options.LevyScale * (1 - 0.90 * it / maxIt);
        for i = 1:nPop
            if rand < options.MutationRate
                if rand > gamma
                    a = randi(nPop);
                    b = randi(nPop - 1);
                    if b >= a
                        b = b + 1;
                    end
                    differential = X(a,:) - X(b,:);
                    Xnext(i,:) = Xnext(i,:) + options.LocalMutationScale .* ...
                                 randn(1, nVar) .* differential;
                else
                    step = levyStep(beta, nVar);
                    Xnext(i,:) = Xnext(i,:) + sigma .* step .* (ub - lb);
                end
            end
        end

        % Enforce box constraints and prevent outward velocity accumulation.
        below = Xnext < repmat(lb, nPop, 1);
        above = Xnext > repmat(ub, nPop, 1);
        Xnext = min(max(Xnext, repmat(lb, nPop, 1)), repmat(ub, nPop, 1));
        Vnext(below | above) = 0;

        Fnext = evaluatePopulation(objFun, Xnext);

        % Update personal bests using dominance first, then distance to zero.
        [pBestX, pBestF] = updatePersonalBest(pBestX, pBestF, Xnext, Fnext);

        % Maintain the external non-dominated archive.
        [archive, archiveStats] = updateArchive(archive, Xnext, Fnext, options);

        X = Xnext;
        V = Vnext;
        F = Fnext;

        history.archiveSize(it) = size(archive.Position, 1);
        history.gamma(it) = gamma;
        history.phi(it) = phi;
        history.groupCount(it,:) = [numel(idxA), numel(idxB), numel(idxC)];
        history.archiveMin(it,:) = min(archive.Cost, [], 1);
        history.archiveMean(it,:) = mean(archive.Cost, 1);

        if options.Display && (it == 1 || mod(it, 10) == 0 || it == maxIt)
            fprintf('Iteration %d/%d | archive size: %d | gamma: %.4f\n', ...
                    it, maxIt, size(archive.Position, 1), gamma);
        end
    end

    state.Position = X;
    state.Velocity = V;
    state.Cost = F;
    state.PersonalBestPosition = pBestX;
    state.PersonalBestCost = pBestF;
    state.ReferenceVectors = referenceVectors;
end

function bound = expandBound(bound, nVar, label)
    if isempty(bound) || ~isnumeric(bound) || ~isreal(bound)
        error('%s must be a real numeric scalar or vector.', label);
    end
    if isscalar(bound)
        bound = repmat(bound, 1, nVar);
    else
        bound = reshape(bound, 1, []);
        if numel(bound) ~= nVar
            error('%s must be scalar or contain nVar elements.', label);
        end
    end
end

function validateOptions(options)
    positiveIntegers = {'SwarmSize','MaxIt','ArchiveSize','GridDivisions','NeighborCount'};
    for q = 1:numel(positiveIntegers)
        value = options.(positiveIntegers{q});
        if ~isscalar(value) || value < 1 || value ~= floor(value)
            error('%s must be a positive integer.', positiveIntegers{q});
        end
    end
    if options.SwarmSize < 5
        error('SwarmSize must be at least 5 to form the three search groups.');
    end
    if ~isempty(options.H) && (~isscalar(options.H) || options.H < 1 || options.H ~= floor(options.H))
        error('H must be empty or a positive integer.');
    end
    if options.ArchiveSize < 2
        error('ArchiveSize must be at least 2.');
    end
    if options.MutationRate < 0 || options.MutationRate > 1
        error('MutationRate must be in [0,1].');
    end
    if options.LocalMutationScale < 0 || options.LevyScale < 0
        error('Mutation scales must be nonnegative.');
    end
    if options.LevyBetaEarly <= 1 || options.LevyBetaEarly > 2 || ...
       options.LevyBetaLate <= 1 || options.LevyBetaLate > 2
        error('Both Lévy beta values must be in (1,2].');
    end
end

function F = evaluatePopulation(objFun, X)
    n = size(X, 1);
    F = [];
    for i = 1:n
        fi = objFun(X(i,:));
        if ~isnumeric(fi) || ~isreal(fi) || isempty(fi)
            error('The objective function must return a nonempty real numeric vector.');
        end
        fi = reshape(fi, 1, []);
        if any(~isfinite(fi))
            error('The objective function returned NaN or Inf.');
        end
        if isempty(F)
            F = zeros(n, numel(fi));
        elseif size(F, 2) ~= numel(fi)
            error('The objective function must return the same number of objectives for every particle.');
        end
        F(i,:) = fi;
    end
end

function H = chooseResolution(nObj, nPop)
    target = nPop;
    bestDifference = inf;
    H = 1;
    for candidate = 1:200
        logCount = gammaln(nObj + candidate) - gammaln(candidate + 1) - gammaln(nObj);
        count = exp(logCount);
        difference = abs(count - target);
        if difference < bestDifference
            bestDifference = difference;
            H = candidate;
        end
        if count > 4 * target && candidate > H
            break;
        end
    end
end

function W = makeReferenceVectors(nObj, H)
    W = simplexCompositions(H, nObj) ./ H;
    W = max(W, 0);
    rowNorm = sqrt(sum(W.^2, 2));
    W = W ./ max(rowNorm, eps);
end

function C = simplexCompositions(total, dimensions)
    if dimensions == 1
        C = total;
        return;
    end
    C = zeros(0, dimensions);
    for first = 0:total
        tail = simplexCompositions(total - first, dimensions - 1);
        C = [C; [repmat(first, size(tail,1), 1), tail]]; %#ok<AGROW>
    end
end

function [priority, phi] = particlePriority(F, W, iteration, maxIt, neighborCount)
    n = size(F, 1);
    ideal = min(F, [], 1);
    nadir = max(F, [], 1);
    scale = nadir - ideal;
    scale(scale < eps) = 1;
    Fn = max(0, (F - repmat(ideal, n, 1)) ./ repmat(scale, n, 1));

    % Associate each objective vector with its closest reference direction.
    norms = sqrt(sum(Fn.^2, 2));
    unitF = Fn ./ max(norms, eps);
    cosine = unitF * W';
    [~, association] = max(cosine, [], 2);
    zeroRows = find(norms <= eps);
    if ~isempty(zeroRows)
        occupancy = accumarray(association, 1, [size(W,1), 1]);
        for q = 1:numel(zeroRows)
            least = find(occupancy == min(occupancy));
            association(zeroRows(q)) = least(randi(numel(least)));
            occupancy(association(zeroRows(q))) = occupancy(association(zeroRows(q))) + 1;
        end
    end

    % Sparse neighborhoods and sparsely occupied reference directions
    % receive higher diversity scores. Alignment rewards a clear direction.
    occupancy = accumarray(association, 1, [size(W,1), 1]);
    nicheWeight = 1 ./ sqrt(max(occupancy(association), 1));
    linearIndex = sub2ind(size(cosine), (1:n)', association);
    alignment = max(cosine(linearIndex), 0.1);

    D = pairwiseDistance(Fn);
    D(1:n+1:end) = inf;
    k = min(max(1, neighborCount), max(1, n - 1));
    sortedD = sort(D, 2, 'ascend');
    localSpacing = mean(sortedD(:,1:k), 2);
    As = descendingRankScore(localSpacing .* nicheWeight .* alignment);

    % Better non-dominated ranks receive higher convergence scores.
    ndRank = nonDominatedRanks(F);
    Fs = descendingRankScore(-ndRank);

    if maxIt <= 1
        phi = 0.8;
    else
        phi = 0.8 - 0.6 * ((iteration - 1) / (maxIt - 1));
    end
    phi = min(0.8, max(0.2, phi));
    priority = phi .* As + (1 - phi) .* Fs;
end

function score = descendingRankScore(values)
    n = numel(values);
    [~, order] = sort(values, 'descend');
    score = zeros(n, 1);
    if n == 1
        score(1) = 1;
    else
        score(order) = linspace(1, 0, n)';
    end
end

function ranks = nonDominatedRanks(F)
    n = size(F, 1);
    dominatedSet = cell(n, 1);
    dominationCount = zeros(n, 1);
    for p = 1:n
        for q = p+1:n
            if dominates(F(p,:), F(q,:))
                dominatedSet{p}(end+1) = q; %#ok<AGROW>
                dominationCount(q) = dominationCount(q) + 1;
            elseif dominates(F(q,:), F(p,:))
                dominatedSet{q}(end+1) = p; %#ok<AGROW>
                dominationCount(p) = dominationCount(p) + 1;
            end
        end
    end
    current = find(dominationCount == 0);
    ranks = zeros(n, 1);
    rank = 1;
    while ~isempty(current)
        next = zeros(0, 1);
        for q = 1:numel(current)
            p = current(q);
            ranks(p) = rank;
            affected = dominatedSet{p};
            for k = 1:numel(affected)
                dominationCount(affected(k)) = dominationCount(affected(k)) - 1;
                if dominationCount(affected(k)) == 0
                    next(end+1, 1) = affected(k); %#ok<AGROW>
                end
            end
        end
        current = unique(next);
        rank = rank + 1;
    end
end

function D = pairwiseDistance(A)
    n = size(A, 1);
    D = zeros(n, n);
    for i = 1:n
        delta = A - repmat(A(i,:), n, 1);
        D(i,:) = sqrt(sum(delta.^2, 2))';
    end
end

function leader = selectArchiveLeader(archive)
    n = size(archive.Position, 1);
    if n == 0
        error('The external archive is empty.');
    end
    index = randi(n);
    leader = archive.Position(index,:);
end

function step = levyStep(beta, nVar)
    numerator = gamma(1 + beta) * sin(pi * beta / 2);
    denominator = gamma((1 + beta) / 2) * beta * 2^((beta - 1) / 2);
    sigmaU = (numerator / denominator)^(1 / beta);
    u = sigmaU .* randn(1, nVar);
    v = randn(1, nVar);
    step = u ./ (abs(v).^(1 / beta) + eps);
end

function [pBestX, pBestF] = updatePersonalBest(pBestX, pBestF, X, F)
    n = size(X, 1);
    allF = [F; pBestF];
    ideal = min(allF, [], 1);
    nadir = max(allF, [], 1);
    scale = nadir - ideal;
    scale(scale < eps) = 1;
    currentNorm = (F - repmat(ideal, n, 1)) ./ repmat(scale, n, 1);
    oldNorm = (pBestF - repmat(ideal, n, 1)) ./ repmat(scale, n, 1);

    for i = 1:n
        currentDominates = dominates(F(i,:), pBestF(i,:));
        oldDominates = dominates(pBestF(i,:), F(i,:));
        if currentDominates
            pBestX(i,:) = X(i,:);
            pBestF(i,:) = F(i,:);
        elseif ~oldDominates
            currentDistance = sqrt(sum(currentNorm(i,:).^2));
            oldDistance = sqrt(sum(oldNorm(i,:).^2));
            if currentDistance < oldDistance - 1e-12 || ...
               (abs(currentDistance - oldDistance) <= 1e-12 && rand < 0.5)
                pBestX(i,:) = X(i,:);
                pBestF(i,:) = F(i,:);
            end
        end
    end
end

function tf = dominates(a, b)
    tf = all(a <= b) && any(a < b);
end

function [archive, stats] = updateArchive(oldArchive, Xnew, Fnew, options)
    oldCount = size(oldArchive.Position, 1);
    Xpool = [oldArchive.Position; Xnew];
    Fpool = [oldArchive.Cost; Fnew];
    fromOld = [true(oldCount, 1); false(size(Xnew,1), 1)];

    keep = nonDominatedMask(Fpool);
    Xpool = Xpool(keep,:);
    Fpool = Fpool(keep,:);
    fromOld = fromOld(keep);

    % Remove exact objective duplicates, retaining the earlier archive entry.
    [~, uniqueIndex] = unique(Fpool, 'rows', 'stable');
    uniqueIndex = sort(uniqueIndex);
    Xpool = Xpool(uniqueIndex,:);
    Fpool = Fpool(uniqueIndex,:);
    fromOld = fromOld(uniqueIndex);

    if size(Fpool, 1) > options.ArchiveSize
        keepIndex = pruneUniformArchive(Fpool, options.ArchiveSize, ...
                                        options.GridDivisions, options.NeighborCount);
        Xpool = Xpool(keepIndex,:);
        Fpool = Fpool(keepIndex,:);
        fromOld = fromOld(keepIndex);
    end

    archive.Position = Xpool;
    archive.Cost = Fpool;
    stats.removed = max(0, oldCount - sum(fromOld));
    stats.added = sum(~fromOld);
end

function mask = nonDominatedMask(F)
    n = size(F, 1);
    isDominated = false(n, 1);
    for i = 1:n
        for j = 1:n
            if i ~= j && dominates(F(j,:), F(i,:))
                isDominated(i) = true;
                break;
            end
        end
    end
    mask = ~isDominated;
end

function keepIndex = pruneUniformArchive(F, maxSize, gridDivisions, neighborCount)
    n = size(F, 1);
    keep = true(n, 1);
    while sum(keep) > maxSize
        current = find(keep);
        Fc = F(current,:);
        nCurrent = size(Fc, 1);
        boundary = false(nCurrent, 1);
        for m = 1:size(Fc, 2)
            [~, iMin] = min(Fc(:,m));
            [~, iMax] = max(Fc(:,m));
            boundary(iMin) = true;
            boundary(iMax) = true;
        end

        fMin = min(Fc, [], 1);
        fMax = max(Fc, [], 1);
        margin = 1e-6 .* max(1, abs(fMax - fMin));
        lo = fMin - margin;
        hi = fMax + margin;
        normalized = (Fc - repmat(lo, nCurrent, 1)) ./ ...
                     repmat(max(hi - lo, eps), nCurrent, 1);
        cellIndex = floor(normalized .* gridDivisions) + 1;
        cellIndex = min(max(cellIndex, 1), gridDivisions);
        [~, ~, cellId] = unique(cellIndex, 'rows');
        density = accumarray(cellId, 1);
        particleDensity = density(cellId);
        densest = max(particleDensity);
        candidate = find(particleDensity == densest & ~boundary);
        if isempty(candidate)
            candidate = find(particleDensity == densest);
        end

        contribution = uniformityContribution(Fc, neighborCount);
        [~, localRemove] = min(contribution(candidate));
        removeIndex = current(candidate(localRemove));
        keep(removeIndex) = false;
    end
    keepIndex = find(keep);
end

function contribution = uniformityContribution(F, neighborCount)
    n = size(F, 1);
    if n <= 1
        contribution = ones(n, 1);
        return;
    end
    fMin = min(F, [], 1);
    fMax = max(F, [], 1);
    scale = fMax - fMin;
    scale(scale < eps) = 1;
    Fn = (F - repmat(fMin, n, 1)) ./ repmat(scale, n, 1);
    D = pairwiseDistance(Fn);
    D(1:n+1:end) = inf;
    k = min(max(1, neighborCount), n - 1);
    sortedD = sort(D, 2, 'ascend');
    localDistance = mean(sortedD(:,1:k), 2);
    globalScale = sqrt(mean(var(Fn, 0, 1)));
    if globalScale < eps
        globalScale = 1;
    end
    contribution = localDistance ./ globalScale;
end
