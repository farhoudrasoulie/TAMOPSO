function [idxA, idxB, idxC] = DividePopulation(F, refs)
%DIVIDEPOPULATION  Split the swarm into P_A, P_B, P_C with ratio 1:3:1.
%   Each particle receives an angle score As (closeness to its nearest
%   reference vector, Eq. 10) and a fitness score Fs (Pareto rank).  Both
%   are min-max normalised (Eq. 11) and combined with the population
%   uniformity factor phi (Eq. 12) into the priority score Ps (Eq. 13).

    N = size(F, 1);

    % Angle between each particle (translated by the ideal point) and every
    % reference vector.
    Ft = F - repmat(min(F, [], 1), N, 1);
    nF = sqrt(sum(Ft.^2, 2));
    nR = sqrt(sum(refs.^2, 2));
    cs = (Ft * refs') ./ (nF * nR');
    cs(nF == 0, :) = 1;
    cs = max(min(cs, 1), -1);
    ang = min(acos(cs), [], 2);

    rnk = ParetoRank(F);

    As = 1 - MinMax(ang);
    Fs = 1 - MinMax(rnk);

    % Population uniformity factor (Eq. 12)
    phi = Uniformity(F);

    Ps = phi * As + (1 - phi) * Fs;

    [~, order] = sort(Ps, 'descend');
    nA = max(1, round(N / 5));
    nB = max(1, round(3 * N / 5));
    nB = min(nB, N - nA);
    idxA = order(1:nA);
    idxB = order(nA + 1 : nA + nB);
    idxC = order(nA + nB + 1 : end);
end

function y = MinMax(x)
    r = max(x) - min(x);
    if r < eps
        y = zeros(size(x));
    else
        y = (x - min(x)) / r;
    end
end

function phi = Uniformity(F)
    N = size(F, 1);
    if N < 2, phi = 0.5; return; end
    s = 0;
    for i = 1:N-1
        d = F(i+1:end, :) - repmat(F(i, :), N - i, 1);
        s = s + sum(sqrt(sum(d.^2, 2)));
    end
    meanD = s / (N * (N - 1) / 2);
    span = norm(max(F, [], 1) - min(F, [], 1));
    if span < eps
        phi = 0.5;
    else
        phi = min(max(meanD / span, 0), 1);
    end
end
