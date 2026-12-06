function [ArcX, ArcF, info] = TAMOPSO(prob, N, maxFE, maxArc, opts)
%TAMOPSO  Multi-objective PSO with task allocation and archive-guided mutation.
%
%   [ArcX, ArcF, info] = TAMOPSO(prob, N, maxFE, maxArc, opts)
%
%   Reference: J. Chen, Y. Liu, Y. Luo, A. Ouyang, J. Yang, W. Bai,
%   "Multi-objective particle swarm optimization algorithm for task
%   allocation and archived guided mutation strategies",
%   Scientific Reports 15, 15821.
%
%   Inputs
%     prob   : problem struct with fields
%                n   - number of decision variables
%                M   - number of objectives
%                lb  - 1-by-n lower bounds
%                ub  - 1-by-n upper bounds
%                f   - handle, f(X) maps a K-by-n matrix to a K-by-M matrix
%     N      : swarm size                         (default 100)
%     maxFE  : maximum number of evaluations      (default 20000)
%     maxArc : external archive capacity          (default 200)
%     opts   : optional struct overriding defaults (see DefaultOptions below)
%
%   Outputs
%     ArcX, ArcF : decision vectors / objective vectors of the final archive
%     info       : struct with convergence history (FE, archive size)

    if nargin < 2 || isempty(N),      N = 100;      end
    if nargin < 3 || isempty(maxFE),  maxFE = 20000; end
    if nargin < 4 || isempty(maxArc), maxArc = 200;  end
    if nargin < 5, opts = struct(); end
    p = DefaultOptions(opts);

    n  = prob.n;  M = prob.M;
    lb = prob.lb(:)';  ub = prob.ub(:)';
    T  = ceil(maxFE / N);                 % maximum number of iterations
    vmax = p.vmaxRatio * (ub - lb);

    % Reference vectors (Eq. 6-9), used for population division
    H    = p.H;
    if isempty(H), H = DefaultResolution(M); end
    refs = ReferenceVectors(M, H);

    % ---- Initialisation --------------------------------------------------
    P  = repmat(lb, N, 1) + rand(N, n) .* repmat(ub - lb, N, 1);
    V  = zeros(N, n);
    F  = prob.f(P);
    FE = N;

    Pbest  = P;   Fbest = F;
    ArcX = zeros(0, n);  ArcF = zeros(0, M);
    [ArcX, ArcF, rk, sk] = UpdateArchive(ArcX, ArcF, P, F, maxArc, p.gridDiv);

    info.FE = zeros(T, 1);  info.arcSize = zeros(T, 1);
    t = 0;
    while FE < maxFE
        t = t + 1;
        NS = size(ArcX, 1);

        % Velocity-pause probability / mutation probability (Eq. 15)
        gam = exp(-((rk + sk) / max(NS, 1)) * (t / T));
        % Velocity decay factor (Eq. 14)
        rt  = exp(-p.beta * t / T);

        % ---- Population division into P_A, P_B, P_C (Eq. 10-13) --------
        [idxA, idxB, idxC] = DividePopulation(F, refs);

        % ---- Leader (gbest) for each particle ---------------------------
        G = SelectLeaders(ArcX, ArcF, N, p.gridDiv);

        % ---- Task allocation: velocity and position update --------------
        V = AllocateTasks(V, P, Pbest, G, idxA, idxB, idxC, rt, gam, p);
        V = max(min(V, repmat(vmax, N, 1)), -repmat(vmax, N, 1));
        P = P + V;

        % ---- Boundary handling ------------------------------------------
        LB = repmat(lb, N, 1);  UB = repmat(ub, N, 1);
        below = P < LB;  above = P > UB;
        P(below) = LB(below);   P(above) = UB(above);
        V(below | above) = -V(below | above);

        % ---- Adaptive Levy-flight mutation (Eq. 20-22) ------------------
        P = LevyMutation(P, lb, ub, gam, p);

        % ---- Evaluation --------------------------------------------------
        F  = prob.f(P);
        FE = FE + N;

        % ---- Personal best update (Pareto + L2 norm to ideal point) -----
        [Pbest, Fbest] = UpdatePbest(Pbest, Fbest, P, F);

        % ---- Archive maintenance (grid + uniform contribution) ----------
        [ArcX, ArcF, rk, sk] = UpdateArchive(ArcX, ArcF, P, F, maxArc, p.gridDiv);

        if t <= T
            info.FE(t) = FE;  info.arcSize(t) = size(ArcX, 1);
        end
    end
    info.FE = info.FE(1:min(t, T));
    info.arcSize = info.arcSize(1:min(t, T));
end

function p = DefaultOptions(o)
    p.beta     = 0.8;    % decay-rate constant of r_t (Eq. 14)
    p.c1       = 0.5;    % P_A coefficient (Eq. 16)
    p.c2       = 0.8;    % P_B coefficient (Eq. 18)
    p.c3       = 0.1;    % repulsion coefficient (Eq. 18)
    p.c4       = 1.5;    % P_C coefficient (Eq. 19)
    p.eps      = 0.1;    % local perturbation magnitude (Eq. 21)
    p.levyBeta = 1.5;    % Levy exponent, 1 < beta <= 2 (Eq. 20, 22)
    p.levyScale = 0.01;  % step scaling relative to variable range
    p.gridDiv  = 49;     % grid intervals (50 split points) for the archive
    p.H        = [];     % reference-vector resolution (auto if empty)
    p.vmaxRatio = 0.5;   % velocity clamp relative to variable range
    f = fieldnames(o);
    for i = 1:numel(f), p.(f{i}) = o.(f{i}); end
end

function H = DefaultResolution(M)
    switch M
        case 2, H = 99;
        case 3, H = 13;
        otherwise, H = 6;
    end
end
