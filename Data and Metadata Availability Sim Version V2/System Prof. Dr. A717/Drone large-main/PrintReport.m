function PrintReport()
% Summarises every results_*.mat file that exists.

% ---- ASSUMED energy-model values: replace with those of your UAV ----
powerW   = 200;    % average flight power (W)
speedMps = 10;     % cruise speed (m/s)

tags  = {'TAMOPSO','NoMutation','PSO'};
names = {'TAMOPSO (this script)','TAMOPSO without mutation','Standard PSO'};
S = {};
for i = 1:numel(tags)
    file = ['results_' tags{i} '.mat'];
    if isfile(file)
        L = load(file,'runs');
        s = summarise(L.runs, powerW, speedMps);
        s.name = names{i};
        S{end+1} = s;
    end
end
m = numel(S);
meanCost = cellfun(@(s) s.cost, S);

% Rank by mean cost; rank-sum test of each algorithm against TAMOPSO
for i = 1:m
    S{i}.rank = num2str(1 + sum(meanCost < meanCost(i)));
    if i == 1
        S{i}.p = 'reference';  S{i}.sig = 'reference';
    else
        p = rankSum(S{1}.allCost, S{i}.allCost);
        S{i}.p = num2str(p, '%.3g');
        if isnan(p),     S{i}.sig = 'needs 2+ runs';
        elseif p < 0.05, S{i}.sig = 'significant (p<0.05)';
        else,            S{i}.sig = 'not significant';
        end
    end
end
if m == 1, S{1}.rank = 'run RunExperiments'; end

labels = {'Runs','Avg. Path Length (m)','Total Flight Cost', ...
    'Energy Consumption (J)','Smoothness Index','Obstacle Clearance (m)', ...
    'Convergence Iterations','Success Rate (%)','Rank', ...
    'Std. Dev. (Path Cost)','p-value (vs. TAMOPSO)','Significance Level', ...
    'Complexity Order','Avg. Runtime (s)','Memory Use (MB)', ...
    'Convergence Stability Index'};
fields = {'n','length','cost','energy','smoothness','clearance','convIter', ...
    'successRate','rank','stdCost','p','sig','complexity','runTime','memoryMB','csi'};

for i = 1:m
    Metric = labels(:);
    Value  = cell(numel(fields),1);
    for k = 1:numel(fields)
        Value{k} = fmt(S{i}.(fields{k}));
    end
    fprintf('\n===== %s: table =====\n', S{i}.name);
    disp(table(Metric, Value));
    fprintf('===== %s: separate output =====\n', S{i}.name);
    for k = 1:numel(fields)
        fprintf('%-30s : %s\n', Metric{k}, Value{k});
    end
end

% ---- Ablation / baseline comparison ----
Configuration = cell(m,1);  FinalBestCost_x1e3 = cell(m,1);
MeanConvIter = cell(m,1);   ArchiveDiversity_m = cell(m,1);
Improvement_pct = cell(m,1);
for i = 1:m
    Configuration{i}      = S{i}.name;
    FinalBestCost_x1e3{i} = fmt(S{i}.cost/1e3);
    MeanConvIter{i}       = fmt(S{i}.convIter);
    ArchiveDiversity_m{i} = fmt(S{i}.diversity);
    if i == 1
        Improvement_pct{i} = 'reference';
    else   % negative = the variant is worse than TAMOPSO
        Improvement_pct{i} = fmt(100*(meanCost(1) - meanCost(i))/meanCost(1));
    end
end
fprintf('\n===== Ablation (table) =====\n');
disp(table(Configuration, FinalBestCost_x1e3, MeanConvIter, ...
    ArchiveDiversity_m, Improvement_pct));
fprintf('===== Ablation (separate output) =====\n');
for i = 1:m
    fprintf('%-26s | cost(x1e3): %s | conv. iter: %s | diversity: %s | diff %%: %s\n', ...
        Configuration{i}, FinalBestCost_x1e3{i}, MeanConvIter{i}, ...
        ArchiveDiversity_m{i}, Improvement_pct{i});
end
end

function s = summarise(runs, powerW, speedMps)
ok = [runs.success];
s.n           = numel(runs);
s.successRate = 100*mean(ok);
avg = @(f) mean([runs(ok).(f)]);      % averages use successful runs
s.length      = avg('length');
s.cost        = avg('cost');
s.energy      = powerW * s.length / speedMps;
s.smoothness  = avg('smoothness');
s.clearance   = avg('clearance');
s.convIter    = avg('convIter');
s.diversity   = avg('diversity');
s.runTime     = avg('runTime');
s.memoryMB    = avg('memoryMB');
s.allCost     = [runs(ok).cost];
s.complexity  = 'O(M*Np*(f(N) + A*log A))';
if numel(s.allCost) > 1
    s.stdCost = std(s.allCost);
    s.csi     = 1 - s.stdCost/s.cost;
else
    s.stdCost = NaN;  s.csi = NaN;
end
end

function txt = fmt(v)
if ischar(v),   txt = v;
elseif isnan(v), txt = 'unavailable (see note)';
else,           txt = num2str(v, '%.6g');
end
end

function p = rankSum(a, b)
% Two-sided Wilcoxon rank-sum test, normal approximation (no toolbox needed)
n1 = numel(a);  n2 = numel(b);
if n1 < 2 || n2 < 2, p = NaN; return, end
x = [a(:); b(:)];  N = n1 + n2;
[xs, idx] = sort(x);
ranks = zeros(N,1);  tie = 0;  i = 1;
while i <= N
    j = i;
    while j < N && xs(j+1) == xs(i), j = j + 1; end
    ranks(idx(i:j)) = (i+j)/2;
    t = j - i + 1;  tie = tie + t^3 - t;
    i = j + 1;
end
U  = sum(ranks(1:n1)) - n1*(n1+1)/2;
sd = sqrt(n1*n2/12 * (N + 1 - tie/(N*(N-1))));
if sd == 0, p = 1; return, end
z = max(abs(U - n1*n2/2) - 0.5, 0)/sd;
p = erfc(z/sqrt(2));
end
