function prob = ZDTProblem(id, n)
%ZDTPROBLEM  ZDT1, ZDT2, ZDT3, ZDT4 and ZDT6 benchmark problems.
%   prob = ZDTProblem(id, n) with id in {1,2,3,4,6}.  n defaults to 30
%   (10 for ZDT4 and ZDT6).  The returned struct has fields
%   n, M, lb, ub, f and name; prob.pf(K) returns K sampled Pareto-front points.

    if nargin < 2
        if id == 4 || id == 6, n = 10; else, n = 30; end
    end
    prob.n = n;  prob.M = 2;
    prob.lb = zeros(1, n);  prob.ub = ones(1, n);
    prob.name = sprintf('ZDT%d', id);

    switch id
        case 1
            prob.f = @(X) zdt1(X);
            prob.pf = @(K) pf_convex(K);
        case 2
            prob.f = @(X) zdt2(X);
            prob.pf = @(K) pf_concave(K);
        case 3
            prob.f = @(X) zdt3(X);
            prob.pf = @(K) pf_disc(K);
        case 4
            prob.lb = [0, -5 * ones(1, n - 1)];
            prob.ub = [1,  5 * ones(1, n - 1)];
            prob.f = @(X) zdt4(X);
            prob.pf = @(K) pf_convex(K);
        case 6
            prob.f = @(X) zdt6(X);
            prob.pf = @(K) pf6(K);
        otherwise
            error('Unsupported ZDT problem id.');
    end
end

function F = zdt1(X)
    n = size(X, 2);
    g = 1 + 9 * sum(X(:, 2:end), 2) / (n - 1);
    F = [X(:, 1), g .* (1 - sqrt(X(:, 1) ./ g))];
end

function F = zdt2(X)
    n = size(X, 2);
    g = 1 + 9 * sum(X(:, 2:end), 2) / (n - 1);
    F = [X(:, 1), g .* (1 - (X(:, 1) ./ g).^2)];
end

function F = zdt3(X)
    n = size(X, 2);
    g = 1 + 9 * sum(X(:, 2:end), 2) / (n - 1);
    h = 1 - sqrt(X(:, 1) ./ g) - (X(:, 1) ./ g) .* sin(10 * pi * X(:, 1));
    F = [X(:, 1), g .* h];
end

function F = zdt4(X)
    n = size(X, 2);
    Z = X(:, 2:end);
    g = 1 + 10 * (n - 1) + sum(Z.^2 - 10 * cos(4 * pi * Z), 2);
    F = [X(:, 1), g .* (1 - sqrt(X(:, 1) ./ g))];
end

function F = zdt6(X)
    n = size(X, 2);
    f1 = 1 - exp(-4 * X(:, 1)) .* sin(6 * pi * X(:, 1)).^6;
    g  = 1 + 9 * (sum(X(:, 2:end), 2) / (n - 1)).^0.25;
    F  = [f1, g .* (1 - (f1 ./ g).^2)];
end

function PF = pf_convex(K)
    f1 = linspace(0, 1, K)';
    PF = [f1, 1 - sqrt(f1)];
end

function PF = pf_concave(K)
    f1 = linspace(0, 1, K)';
    PF = [f1, 1 - f1.^2];
end

function PF = pf_disc(K)
    f1 = linspace(0, 0.8518, 5 * K)';
    f2 = 1 - sqrt(f1) - f1 .* sin(10 * pi * f1);
    PF = [f1, f2];
    % keep only the non-dominated points
    keep = true(size(PF, 1), 1);
    for i = 1:size(PF, 1)
        d = all(PF(i, :) >= PF, 2) & any(PF(i, :) > PF, 2);
        if any(d), keep(i) = false; end
    end
    PF = PF(keep, :);
end

function PF = pf6(K)
    f1 = linspace(0.2807753191, 1, K)';
    PF = [f1, 1 - f1.^2];
end
