function G = SelectLeaders(ArcX, ArcF, N, gridDiv)
%SELECTLEADERS  Choose a global-best leader from the archive for each particle.
%   Binary tournament on the archive grid density: of two randomly drawn
%   archive members, the one located in the less crowded cell is selected.

    K = size(ArcX, 1);
    if K == 1
        G = repmat(ArcX, N, 1);
        return;
    end
    Gi = GridIndex(ArcF, gridDiv);
    [~, ~, ic] = unique(Gi, 'rows');
    cnt  = accumarray(ic, 1);
    dens = cnt(ic);

    a = randi(K, N, 1);
    b = randi(K, N, 1);
    pickA = dens(a) < dens(b) | (dens(a) == dens(b) & rand(N, 1) < 0.5);
    sel = b;
    sel(pickA) = a(pickA);
    G = ArcX(sel, :);
end
