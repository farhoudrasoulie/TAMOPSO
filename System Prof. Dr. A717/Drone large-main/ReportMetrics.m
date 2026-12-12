function ReportMetrics(model, BestPos, BestCost, runTime, particle, GlobalArchive)
% Computes the metrics from the actual run(s). Each run is appended to
% tamopso_runs.mat; delete that file to start a new experiment.

% ---- Energy model: enter YOUR values, otherwise energy shows NaN ----
powerW   = NaN;    % average flight power (W)
speedMps = NaN;    % cruise speed (m/s)

% ---- Full path: start, waypoints, end ----
s = model.start(:)';  e = model.end(:)';
P = [s; BestPos.x(:) BestPos.y(:) BestPos.z(:); e];
if isfield(model,'H')   % z is taken as height above the terrain
    col = min(max(round(P(:,1)),1), size(model.H,2));
    row = min(max(round(P(:,2)),1), size(model.H,1));
    P(:,3) = P(:,3) + model.H(sub2ind(size(model.H), row, col));
end
D = diff(P);
segLen = sqrt(sum(D.^2,2));
pathLength = sum(segLen);

% ---- Smoothness: mean of (1+cos(turn angle))/2, 1 = straight ----
U = D(segLen > 0,:) ./ segLen(segLen > 0);
smoothness = mean((1 + sum(U(1:end-1,:).*U(2:end,:),2))/2);

% ---- Clearance: min horizontal distance from path to threat surface ----
clearance = NaN;
if isfield(model,'threats') && ~isempty(model.threats)
    clearance = inf;
    for k = 1:size(model.threats,1)
        c = model.threats(k,1:2);
        R = model.threats(k,end);      % radius = last column
        for j = 1:size(P,1)-1
            a = P(j,1:2);  ab = P(j+1,1:2) - a;
            t = max(0, min(1, dot(c-a,ab)/max(dot(ab,ab),eps)));
            clearance = min(clearance, norm(a + t*ab - c) - R);
        end
    end
end

% ---- Per-run record ----
r.cost       = GlobalArchive(1).Cost;
r.length     = pathLength;
r.energy     = powerW * pathLength / speedMps;
r.smoothness = smoothness;
r.clearance  = clearance;
r.convIter   = find(BestCost <= 1.01*BestCost(end), 1);  % within 1% of final
r.success    = isfinite(r.cost) && ~(clearance <= 0);
r.runTime    = runTime;
w = whos('particle','GlobalArchive');
r.memoryMB   = sum([w.bytes])/1024^2;   % swarm + archive data only

if isfile('tamopso_runs.mat')
    S = load('tamopso_runs.mat','runs');  runs = [S.runs; r];
else
    runs = r;
end
save('tamopso_runs.mat','runs');

% ---- Summary over all recorded runs ----
n    = numel(runs);
ok   = [runs.success];
avg  = @(f) mean([runs(ok).(f)]);
cost = [runs(ok).cost];
if numel(cost) > 1
    stdCost = std(cost);
    csi = 1 - stdCost/mean(cost);       % Convergence Stability Index
else
    stdCost = NaN;  csi = NaN;          % needs at least 2 successful runs
end

Metric = {'Runs recorded'; 'Avg. Path Length (m)'; 'Total Flight Cost'; ...
    'Energy Consumption (J)'; 'Smoothness Index'; 'Obstacle Clearance (m)'; ...
    'Convergence Iterations'; 'Success Rate (%)'; 'Rank'; ...
    'Std. Dev. (Path Cost)'; 'p-value (vs. TAMOPSO)'; 'Significance Level'; ...
    'Complexity Order'; 'Avg. Runtime (s)'; 'Memory Use (MB)'; ...
    'Convergence Stability Index (CSI)'};
Value = {n; avg('length'); avg('cost'); avg('energy'); avg('smoothness'); ...
    avg('clearance'); avg('convIter'); 100*sum(ok)/n; '- (needs other algorithms)'; ...
    stdCost; '- (reference algorithm)'; '-'; ...
    'O(M*Np*(f(N) + A*log A))'; avg('runTime'); avg('memoryMB'); csi};
for k = 1:numel(Value)
    if isnumeric(Value{k}), Value{k} = num2str(Value{k}, '%.6g'); end
end

fprintf('\n===== Performance metrics (table) =====\n');
disp(table(Metric, Value));

fprintf('\n===== Performance metrics (separate output) =====\n');
for k = 1:numel(Metric)
    fprintf('%-36s : %s\n', Metric{k}, Value{k});
end

% ---- Ablation table ----
Configuration = {'This script'; 'TAMOPSO-DTA'; 'TAMOPSO-ALM'; 'TAMOPSO-UCI'};
FinalBestCost_x1e3 = [avg('cost')/1e3; NaN; NaN; NaN];
MeanConvIter       = [avg('convIter'); NaN; NaN; NaN];
ParetoDiversity    = NaN(4,1);   % single-objective code: no Pareto front
Improvement_pct    = NaN(4,1);   % needs the ablated variants

fprintf('\n===== Ablation (table) =====\n');
disp(table(Configuration, FinalBestCost_x1e3, MeanConvIter, ParetoDiversity, Improvement_pct));

fprintf('===== Ablation (separate output) =====\n');
for k = 1:4
    fprintf('%-12s | cost(x1e3): %g | conv. iter: %g | PDI: %g | improvement: %g\n', ...
        Configuration{k}, FinalBestCost_x1e3(k), MeanConvIter(k), ...
        ParetoDiversity(k), Improvement_pct(k));
end
end
