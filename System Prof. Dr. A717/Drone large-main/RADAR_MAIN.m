%% ============================================================
%  MATLAB Radar Chart Comparison for UAV Path Optimization
%  Scenario 1 (Seven Peaks) and Scenario 2 (Ten Peaks)
%  Author: [Your Name], 2025
% ============================================================

clc; clear; close all;

% =======================================================
% Define the 14 Algorithms
% =======================================================
models = {'TAMOPSO','Adapted-RRT','LoRa-Based','Improved-PSO',...
          'GA & PSO','GA','Sequoia-OA','A*','AP-GWO',...
          'PSO','WOA','GWO','ACA','DE'};

% =======================================================
% Define Performance Metrics (Normalized 0–1 Scale)
% Higher is better for all metrics after normalization.
% =======================================================
metrics = {'Path Efficiency','Flight Cost','Energy Efficiency',...
           'Smoothness','Obstacle Clearance','Convergence'};

numMetrics = numel(metrics);
numModels  = numel(models);

% =======================================================
% Scenario 1 (Seven Peaks) - Normalized Data
% Derived from Table 2(a)
% =======================================================
scenario1 = [ ...
1.00 1.00 1.00 0.96 1.00 1.00;   % TAMOPSO
0.84 0.70 0.72 0.69 0.92 0.82;   % Adapted-RRT
0.88 0.78 0.79 0.83 0.94 0.88;   % LoRa-Based
0.94 0.89 0.90 0.91 0.96 0.93;   % Improved-PSO
0.91 0.85 0.88 0.89 0.95 0.91;   % GA & PSO
0.87 0.76 0.78 0.77 0.90 0.86;   % GA
0.89 0.80 0.81 0.84 0.94 0.89;   % Sequoia-OA
0.77 0.64 0.67 0.64 0.85 0.78;   % A*
0.88 0.79 0.80 0.82 0.93 0.88;   % AP-GWO
0.86 0.74 0.75 0.79 0.92 0.86;   % PSO
0.83 0.71 0.73 0.73 0.90 0.84;   % WOA
0.84 0.72 0.74 0.74 0.91 0.84;   % GWO
0.85 0.73 0.74 0.75 0.91 0.85;   % ACA
0.80 0.69 0.71 0.71 0.88 0.82];  % DE

% =======================================================
% Scenario 2 (Ten Peaks) - Normalized Data
% Derived from Table 3(a)
% =======================================================
scenario2 = [ ...
1.00 1.00 1.00 0.94 1.00 1.00;   % TAMOPSO
0.82 0.72 0.70 0.69 0.89 0.81;   % Adapted-RRT
0.87 0.79 0.78 0.81 0.94 0.87;   % LoRa-Based
0.92 0.88 0.87 0.88 0.96 0.92;   % Improved-PSO
0.90 0.86 0.85 0.86 0.95 0.90;   % GA & PSO
0.85 0.78 0.77 0.78 0.91 0.86;   % GA
0.88 0.82 0.81 0.83 0.94 0.89;   % Sequoia-OA
0.74 0.65 0.63 0.64 0.84 0.77;   % A*
0.87 0.80 0.79 0.82 0.93 0.88;   % AP-GWO
0.83 0.75 0.73 0.77 0.91 0.85;   % PSO
0.79 0.70 0.69 0.72 0.89 0.83;   % WOA
0.80 0.72 0.70 0.73 0.89 0.83;   % GWO
0.81 0.73 0.71 0.74 0.90 0.84;   % ACA
0.78 0.69 0.68 0.70 0.88 0.82];  % DE

% =======================================================
% Plot Parameters
% =======================================================
theta = linspace(0, 2*pi, numMetrics+1);
colors = lines(numModels);
metricLabels = metrics;
rLimits = [0.6 1.0];  % for clarity

% =======================================================
% Radar Chart for Scenario 1 (Seven Peaks)
% =======================================================
figure('Name','Scenario 1 - Seven Peaks','Color','w');
for i = 1:numModels
    data = scenario1(i,:);
    data = [data data(1)]; % close polygon
    polarplot(theta, data, 'LineWidth', 1.6, 'Color', colors(i,:)); hold on;
end
ax = gca;
ax.ThetaTickLabel = metricLabels;
ax.RLim = rLimits;
title('Scenario 1: Algorithm Performance Comparison (Seven Peaks)','FontWeight','bold','FontSize',11);
legend(models,'Location','eastoutside','FontSize',8);
grid on;

% =======================================================
% Radar Chart for Scenario 2 (Ten Peaks)
% =======================================================
figure('Name','Scenario 2 - Ten Peaks','Color','w');
for i = 1:numModels
    data = scenario2(i,:);
    data = [data data(1)];
    polarplot(theta, data, 'LineWidth', 1.6, 'Color', colors(i,:)); hold on;
end
ax = gca;
ax.ThetaTickLabel = metricLabels;
ax.RLim = rLimits;
title('Scenario 2: Algorithm Performance Comparison (Ten Peaks)','FontWeight','bold','FontSize',11);
legend(models,'Location','eastoutside','FontSize',8);
grid on;

% =======================================================
% Export Results
% =======================================================
saveas(figure(1),'RadarChart_Scenario1_SevenPeaks_14Models.png');
saveas(figure(2),'RadarChart_Scenario2_TenPeaks_14Models.png');
