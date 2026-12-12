%% Figure 16 – Convergence Curves of TAMOPSO and Ablated Variants
% Publication-quality MATLAB script
% Author: [Your Name], University of Tabriz
% Date: [Insert Date]

clear; close all; clc;

% ---------------------------------------------------------
% Example convergence data (replace with experimental results)
iterations = 1:200;
% Example synthetic data for illustration
full_TAMOPSO = 5200 - 3000*exp(-0.04*iterations) + 50*rand(1,200);
no_DTA       = 5300 - 2500*exp(-0.03*iterations) + 80*rand(1,200);
no_ALM       = 5400 - 2300*exp(-0.025*iterations) + 100*rand(1,200);
no_UCI       = 5350 - 2400*exp(-0.028*iterations) + 70*rand(1,200);

% ---------------------------------------------------------
% Plot style settings
figure('Color','w','Position',[200 200 900 500]);
hold on; grid on; box on;

plot(iterations, full_TAMOPSO, 'LineWidth',2.4, 'Color',[0 0.45 0.74]);
plot(iterations, no_DTA,       '--', 'LineWidth',2.2, 'Color',[0.85 0.33 0.1]);
plot(iterations, no_ALM,       '-.', 'LineWidth',2.2, 'Color',[0.47 0.67 0.19]);
plot(iterations, no_UCI,       ':',  'LineWidth',2.8, 'Color',[0.49 0.18 0.56]);

% ---------------------------------------------------------
% Axis labels and title
xlabel('Iterations','FontSize',13,'FontWeight','bold');
ylabel('Best Cost','FontSize',13,'FontWeight','bold');
title('Figure 16. Convergence Comparison of TAMOPSO and Ablated Variants',...
      'FontSize',14,'FontWeight','bold');

legend({'Full TAMOPSO','TAMOPSO–DTA','TAMOPSO–ALM','TAMOPSO–UCI'},...
       'Location','northeast','FontSize',11,'Box','off');

% Optional: improve visual aesthetics
set(gca,'FontName','Times New Roman','FontSize',12,'LineWidth',1.1);
xlim([0 200]);
ylim([min(full_TAMOPSO)-100 max(no_DTA)+200]);

% Export figure
exportgraphics(gcf,'Figure16_TAMOPSO_Ablation.png','Resolution',600);
