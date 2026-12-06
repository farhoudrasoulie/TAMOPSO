function [Pbest, Fbest] = UpdatePbest(Pbest, Fbest, P, F)
%UPDATEPBEST  Personal-best update based on Pareto dominance and the L2 norm.
%   If the new position dominates the stored one it replaces it; if it is
%   dominated it is discarded; if the two are mutually non-dominated, the
%   one with the smaller L2 distance to the super-ideal point (the origin)
%   is kept.

    N = size(P, 1);
    for i = 1:N
        fn = F(i, :);  fo = Fbest(i, :);
        newDom = all(fn <= fo) && any(fn < fo);
        oldDom = all(fo <= fn) && any(fo < fn);
        if newDom
            replace = true;
        elseif oldDom
            replace = false;
        else
            replace = norm(fn) < norm(fo);
        end
        if replace
            Pbest(i, :) = P(i, :);
            Fbest(i, :) = fn;
        end
    end
end
