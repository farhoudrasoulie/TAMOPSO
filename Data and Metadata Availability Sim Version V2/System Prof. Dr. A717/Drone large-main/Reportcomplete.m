% List your .fig filenames
files = {'ACA.fig', 'GA & PSO.fig', 'ODO.fig', 'Ali Baba & PSO.fig', ...
         'GA.fig', 'ODO & PSO.fig', 'PSO.fig', 'DE.fig', 'AFT.fig'};
N     = numel(files);

% Preallocate
scores = zeros(N,1);

% 1) Extract final score from each figure
for k = 1:N
    f = openfig(files{k},'invisible');
    ax = findobj(f,'Type','axes');
    lineObj = findobj(ax,'Type','line');
    y = get(lineObj(1),'YData');
    scores(k) = y(end);
    close(f);
end

% 2) Sort files by ascending score
[~, idx] = sort(scores);
sortedFiles  = files(idx);
sortedScores = scores(idx);

% 3) Determine a spacing delta
%    For example, 5% of the overall Y-range:
allMax = max(sortedScores);
allMin = min(sortedScores);
delta  = 0.5 * (allMax - allMin);   % adjust 0.05 to taste

% 4) Overlay in sorted order with vertical offsets
mergedFig = figure;
ax = axes(mergedFig);
hold(ax,'on');

colors      = lines(N);
legendNames = cell(N,1);

for ii = 1:N
    k      = idx(ii);
    fname  = files{k};
    thisFig = openfig(fname,'invisible');
    srcAx   = findobj(thisFig,'Type','axes');
    
    % copy each line, then apply an upward shift
    linesInSrc = findobj(srcAx,'Type','line');
    for hh = 1:numel(linesInSrc)
        obj = copyobj(linesInSrc(hh), ax);
        if isprop(obj,'YData')
            obj.YData = obj.YData + (ii-1)*delta;
            obj.Color = colors(ii,:);
        end
    end
    
    % legend entry shows the raw score (unshifted)
    [~, baseName, ~]  = fileparts(fname);
    legendNames{ii}   = sprintf('%s (%.4g)', baseName, scores(k));
    close(thisFig);
end

% Final touches
axis(ax,'tight');
grid(ax,'on');
xlabel(ax,'Iteration');
ylabel(ax,'Best Cost (offset per curve)');
title(ax,'Sorted Overlay with Vertical Spacing');
legend(ax,legendNames,'Location','best','Interpreter','none');

% Save
savefig(mergedFig,'Sorted_Overlay_Spaced.fig');
exportgraphics(mergedFig,'Sorted_Overlay_Spaced.png','Resolution',300);
