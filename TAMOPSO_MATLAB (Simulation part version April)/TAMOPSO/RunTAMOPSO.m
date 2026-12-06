% RunTAMOPSO  Example

clear; clc;

prob   = ZDTProblem(1);      % ZDT1 (30 variables)
N      = 100;                % swarm size
maxFE  = 20000;              % evaluation budget
maxArc = 200;                % archive capacity

[ArcX, ArcF, info] = TAMOPSO(prob, N, maxFE, maxArc);

PF = prob.pf(1000);
fprintf('%s: archive size = %d, IGD = %.4e\n', prob.name, size(ArcF, 1), IGD(PF, ArcF));

figure;
plot(PF(:, 1), PF(:, 2), 'k-', 'LineWidth', 1); hold on;
plot(ArcF(:, 1), ArcF(:, 2), 'ro', 'MarkerSize', 4);
xlabel('f_1'); ylabel('f_2');
legend('True Pareto front', 'TAMOPSO archive');
title(prob.name);
grid on;
