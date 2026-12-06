function P = LevyMutation(P, lb, ub, gam, p)
%LEVYMUTATION  Adaptive dual-mode mutation (Eq. 20-22 and 21).
%   For each particle a random number r is drawn.  If r > gam a local,
%   difference-based normal perturbation is used; otherwise a global Levy
%   flight is applied.  gam decays with the iteration count and with the
%   archive turnover, so large jumps dominate early and fine perturbations
%   dominate late.

    [N, n] = size(P);
    beta  = p.levyBeta;
    sigma = ( gamma(1 + beta) * sin(pi * beta / 2) / ...
              (gamma((1 + beta) / 2) * beta * 2^((beta - 1) / 2)) )^(1 / beta);
    range = ub - lb;
    pm = 1 / n;                                  % per-variable mutation rate

    Pold = P;
    for i = 1:N
        mask = rand(1, n) < pm;
        mask(randi(n)) = true;                   % at least one variable

        if rand > gam
            % local perturbation
            j = randi(N);  k = randi(N);
            while k == j && N > 1, k = randi(N); end
            step = p.eps * randn(1, n) .* (Pold(j, :) - Pold(k, :));
        else
            % global Levy flight
            u = sigma * randn(1, n);
            v = randn(1, n);
            L = u ./ (abs(v) .^ (1 / beta));
            step = p.levyScale * L .* range;
        end
        P(i, mask) = P(i, mask) + step(mask);
    end

    LB = repmat(lb, N, 1);  UB = repmat(ub, N, 1);
    P = max(min(P, UB), LB);
end
