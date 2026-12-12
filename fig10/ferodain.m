%% Statistical Stability and Robustness Analysis for UAV Path Optimization
% Author: [Your Name]
% Date: 2025
% This script performs statistical comparison of UAV optimization algorithms
% including TAMOPSO, GAPSO, GA, PSO, ACA, and DE over multiple independent runs.

clc; clear; close all;

%% Simulation Parameters
numRuns = 30;             % Number of independent experiments
numAlgorithms = 6;        % Number of algorithms compared
algorithms = {'TAMOPSO','GAPSO','GA','PSO','ACA','DE'};

% Example mean costs per algorithm (replace with actual experimental results)
% Each column = algorithm, each row = independent run result
results = [
    5200 + 200*randn(numRuns,1), ... % TAMOPSO
    5600 + 300*randn(numRuns,1), ... % GAPSO
    6000 + 400*randn(numRuns,1), ... % GA
    6400 + 500*randn(numRuns,1), ... % PSO
    6800 + 400*randn(numRuns,1), ... % ACA
    7100 + 600*randn(numRuns,1)  ... % DE
];

%% Boxplot Visualization
figure('Color','w');
boxplot(results, 'Labels', algorithms, 'Whisker', 1.5, 'Colors', lines(numAlgorithms));
ylabel('Best Flight Cost (f_1 + f_2 composite)');
xlabel('Optimization Algorithm');
title('Statistical Distribution of UAV Path Optimization Results');
grid on;
set(gca,'FontName','Times New Roman','FontSize',12);

%% Compute Summary Statistics
meanVals = mean(results);
stdVals = std(results);
medianVals = median(results);
[minVals, idxMin] = min(results);
[maxVals, idxMax] = max(results);

T = table(algorithms', meanVals', stdVals', medianVals', ...
    'VariableNames', {'Algorithm','MeanCost','StdDev','MedianCost'});

disp('--- Statistical Summary of Optimization Results ---');
disp(T);

%% Friedman Test for Significance
[p, tbl, stats] = friedman(results, 1, 'off');
fprintf('\nFriedman test p-value: %.4f\n', p);

if p < 0.05
    disp('=> Significant performance difference detected among algorithms (p < 0.05)');
else
    disp('=> No significant difference detected (p >= 0.05)');
end

%% Post-hoc Multiple Comparison (optional)
figure('Color','w');
c = multcompare(stats, 'CType','dunn-sidak');
title('Post-hoc Multiple Comparisons (Dunn–Sidak)');




