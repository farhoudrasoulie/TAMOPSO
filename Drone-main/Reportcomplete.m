% List your .fig filenames
files = {'ACA.fig', 'GA & PSO.fig', 'ODO.fig', 'Ali Baba & PSO.fig', 'GA.fig', 'ODO&PSO.fig', 'PSO.fig', 'DE.fig', 'Ali Baba and Forty Thieves Optimization.fig'};
N     = numel(files);

% Preallocate
scores = zeros(N,1);

% 1) Extract score from each figure
for k = 1:N
    f = openfig(files{k},'invisible');
    ax = findobj(f,'Type','axes');
    % Assume each fig has one main plot; grab its YData
    lineObj = findobj(ax,'Type','line');
    % If there are multiple lines, pick the first (or adapt as needed)
    y = get(lineObj(1),'YData');
    % Choose your scoring rule: final cost
    scores(k) = y(end);
    close(f);
end

% 2) Sort files by ascending score
[~, idx] = sort(scores);
sortedFiles  = files(idx);
sortedScores = scores(idx);

% 3) Generate N distinct colors
colors = lines(N);

% 4) Overlay in sorted order
mergedFig = figure;
ax = axes(mergedFig);
hold(ax,'on');

legendNames = cell(N,1);
for ii = 1:N
    k = idx(ii);            % original file index
    fname = files{k};       % filename
    thisFig = openfig(fname,'invisible');
    srcAx   = findobj(thisFig,'Type','axes');
    h       = copyobj(allchild(srcAx), ax);
    % recolor
    for obj = h'
        if isprop(obj,'Color')
            obj.Color = colors(ii,:);
        end
    end
    % legend entry with score
    [~, baseName, ~] = fileparts(fname);
    legendNames{ii}   = sprintf('%s (%.4g)', baseName, scores(k));
    close(thisFig);
end

% Final touches
axis(ax,'tight');
grid(ax,'on');
xlabel(ax,'Iteration');
ylabel(ax,'Best Cost');
title(ax,'Sorted Overlay by Final Score');
legend(ax,legendNames,'Location','best','Interpreter','none');

% Save
savefig(mergedFig,'Sorted_Overlay.fig');
exportgraphics(mergedFig,'Sorted_Overlay.png','Resolution',300);
