function demo_TAMOPSO()

    rng(1);
    nVar = 30;
    lb = zeros(1, nVar);
    ub = ones(1, nVar);

    options.SwarmSize = 100;
    options.MaxIt = 300;
    options.ArchiveSize = 200;
    options.Display = true;
    options.RandomSeed = 1;

    [archive, history] = TAMOPSO(@zdt1, nVar, lb, ub, options);

    figure('Name', 'TAMOPSO Pareto Approximation');
    scatter(archive.Cost(:,1), archive.Cost(:,2), 24, 'filled');
    xlabel('f_1');
    ylabel('f_2');
    title('TAMOPSO approximate Pareto front');
    grid on;

    figure('Name', 'TAMOPSO Archive History');
    plot(history.archiveSize, 'LineWidth', 1.5);
    xlabel('Iteration');
    ylabel('Archive size');
    grid on;
end

function f = zdt1(x)
    f1 = x(1);
    g = 1 + 9 * mean(x(2:end));
    f2 = g * (1 - sqrt(f1 / g));
    f = [f1, f2];
end
