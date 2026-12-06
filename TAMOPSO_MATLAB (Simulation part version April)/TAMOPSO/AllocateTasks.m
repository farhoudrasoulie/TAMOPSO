function V = AllocateTasks(V, P, Pbest, G, idxA, idxB, idxC, rt, gam, p)
%ALLOCATETASKS  Subpopulation-specific velocity updates.
%   P_A : velocity-pause search for refinement          (Eq. 16)
%   P_B : global search with a repulsion term           (Eq. 18)
%   P_C : accelerated convergence towards the leaders   (Eq. 19)
%   The position update (Eq. 17) is applied by the caller.

    n = size(P, 2);

    % ---- P_A ---------------------------------------------------------------
    for k = 1:numel(idxA)
        i = idxA(k);
        if rand < gam
            % velocity pause: keep the previous velocity
            continue;
        end
        r1 = rand(1, n);
        V(i, :) = rt * V(i, :) ...
                + p.c1 * r1 .* (Pbest(i, :) - P(i, :)) ...
                + p.c1 * (G(i, :) - P(i, :));
    end

    % ---- P_B ---------------------------------------------------------------
    for k = 1:numel(idxB)
        i  = idxB(k);
        r1 = rand(1, n);
        RD = r1 * p.c3 .* (Pbest(i, :) - G(i, :));          % repulsion
        V(i, :) = rt * V(i, :) ...
                + p.c2 * r1 .* (Pbest(i, :) - P(i, :)) ...
                + p.c2 * (G(i, :) - P(i, :)) ...
                + rt * RD;
    end

    % ---- P_C ---------------------------------------------------------------
    for k = 1:numel(idxC)
        i = idxC(k);
        V(i, :) = p.c4 * V(i, :) + p.c4 * (G(i, :) - P(i, :));
    end
end
