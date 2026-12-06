function v = IGD(PF, S)
%IGD  Inverted generational distance (Eq. 28).
%   PF : reference points sampled on the true Pareto front (K-by-M)
%   S  : obtained solution set (L-by-M)
    K = size(PF, 1);
    d = zeros(K, 1);
    for i = 1:K
        diff = S - repmat(PF(i, :), size(S, 1), 1);
        d(i) = min(sqrt(sum(diff.^2, 2)));
    end
    v = mean(d);
end
