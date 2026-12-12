% merge_and_sort_plots.m
% ------------------------------------------------------------------------
% 1) List your .fig filenames and legend labels
files = { ...
  'ACA.fig',            'GA & PSO.fig',    'ODO.fig', ...
  'Ali Baba & PSO.fig', 'GA.fig',          'ODO & PSO.fig', ...
  'PSO.fig',            'DE.fig',          'Ali Baba and Forty Thieves Optimization.fig', 'Adapted-RRT.fig', 'AP-GWO.fig', 'Sequoia-OA', 'LoRa - Based', 'Improved-PSO' };

legendText = { ...
  'Sequoia-OA',            'WOA',    'AP-GWO', ...
  'GA & PSO','GA',          'GWO', ...
  'PSO',            'DE',          'ACA', 'Improved-PSO', 'TAMOPSO', 'Adapted-RRT', 'LoRa - Based', 'A*' };

N = numel(files);

% 2) Define a base set of marker styles and tile to length N
baseStyles = {'^','v','d','s','o','x','+','*'};
styles     = repmat(baseStyles, 1, ceil(N/numel(baseStyles)));
styles     = styles(1:N);

% 3) Preallocate storage for X–Y data
allX = cell(N,1);
allY = cell(N,1);

% 4) Extract data from each .fig
for k = 1:N
    tmpFig = openfig(files{k}, 'invisible');
    axs    = findobj(tmpFig, 'Type', 'axes', '-not', 'Tag', 'legend');
    srcAx  = axs(1);
    L      = findobj(srcAx, 'Type', 'line');
    allX{k} = get(L(1), 'XData');
    allY{k} = get(L(1), 'YData');
    close(tmpFig);
end

% 5) Compute final costs and sort ascending
finalCosts = cellfun(@(y) y(end), allY);
[~, order] = sort(finalCosts, 'ascend');

% 6) Reorder data, legend text, styles, colors
allX       = allX(order);
allY       = allY(order);
legendText = legendText(order);
styles     = styles(order);

colors = lines(N);
colors = colors(order,:);

% 7) Compute vertical spacing (9% of overall Y-range)
allYsConcat = vertcat(allY{:});
spacing     = 1 * (max(allYsConcat) - min(allYsConcat));

% 8) Create merged figure & axes
mergedFig = figure('Color','w');
ax        = axes(mergedFig);
hold(ax, 'on');

% 9) Bold all four spines by turning the box on
ax.Box       = 'on';
ax.LineWidth = 0.7;   % adjust thickness to taste

% 10) Plot each curve with color, marker, and vertical offset
for k = 1:N
    xk = allX{k};
    yk = allY{k} + (k-1)*spacing;  % vertical offset

    % 10 evenly‐spaced marker positions
    idxMarker = round(linspace(1, numel(xk), 10));

    plot(ax, xk, yk, ...
         'LineWidth',     0.7, ...
         'Color',         colors(k,:), ...
         'Marker',        styles{k}, ...
         'MarkerIndices', idxMarker, ...
         'MarkerSize',    6, ...
         'DisplayName',   legendText{k});
end

% 11) Labels, title, grid
xlabel(ax, 'Iteration', 'FontSize', 12);
ylabel(ax, 'Best Cost', 'FontSize', 12);
title(ax, ...
  '', ...
  'FontSize', 14, 'FontWeight', 'bold');
grid(ax, 'on');

% 12) Legend styled as a boxed “table”
lg = legend(ax, 'show', 'Location', 'northeast', 'Box', 'on');
lg.LineWidth = 0.8;
lg.EdgeColor = [0 0 0];

% 13) Save figure and image
savefig(mergedFig, 'Merged_Sorted_Offset.fig');
exportgraphics(mergedFig, 'Merged_Sorted_Offset.png', 'Resolution', 300);
