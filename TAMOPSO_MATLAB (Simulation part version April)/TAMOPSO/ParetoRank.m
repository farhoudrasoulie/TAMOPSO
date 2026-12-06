function rank = ParetoRank(F)
%PARETORANK  Non-dominated front index (1 = best) for each row of F.
    N = size(F, 1);
    dom = false(N);
    for i = 1:N
        le = all(F(i, :) <= F, 2);
        lt = any(F(i, :) <  F, 2);
        dom(i, :) = (le & lt)';
    end
    rank = zeros(N, 1);
    remaining = true(N, 1);
    r = 0;
    while any(remaining)
        r = r + 1;
        dominated = any(dom(remaining, :), 1)';
        front = remaining & ~dominated;
        rank(front) = r;
        remaining(front) = false;
    end
end
