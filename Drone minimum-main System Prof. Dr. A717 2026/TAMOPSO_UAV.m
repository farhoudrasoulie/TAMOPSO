function TAMOPSO_UAV()
% TAMOPSO for 3-D UAV path planning.
% Method based on: "Multi-objective particle swarm optimization algorithm for
% task allocation and archived guided mutation strategies", Scientific Reports.
%
% Required model files: CreateModel, SphericalToCart, CreateRandomSolution,
% PlotSolution (optional: original_model.mat).
%
% Core components:
%   DTA : dynamic task allocation into three sub-populations
%   ALM : adaptive Levy-flight / local mutation
%   UCI : archive maintenance by local uniformity contribution
%   PBU : personal-best update rule
clc; close all;

%% Parameters
par.MaxIt    = 200;
par.nPop     = 500;
par.nArchive = 200;
par.nRuns    = 30;           % use 2 for a quick check
par.betaDecay = 0.8;         % velocity decay rate
par.c1 = 0.5;                % sub-population A
par.c2 = 0.8;                % sub-population B
par.c3 = 0.1;                % sub-population B repulsion
par.c4 = 1.5;                % sub-population C
par.fracA = 0.2;             % split A : B : C = 1 : 3 : 1
par.fracC = 0.2;
par.epsLocal  = 0.1;         % local perturbation
par.levyScale = 0.01;        % Levy step as a fraction of variable range
par.nGrid     = 50;          % grid points per objective
par.gridExt   = 0.05;        % grid boundary extension
par.kNear     = 2;           % neighbours used for uniformity contribution
par.refDiv    = 6;           % divisions for reference vectors
par.w = 0.7; par.wdamp = 0.98; par.cStd = 1.5;   % used when DTA is off
par.weights   = [5 1 10 1];  % length, threat, altitude, smoothness
par.powerW    = 200;         % assumed average flight power (W)
par.speedMps  = 10;          % assumed cruise speed (m/s)

%% Problem definition
model = CreateModel();
if isfile('original_model.mat')
    S = load('original_model.mat','original_model'); model = S.original_model;
end

%% Configurations                       DTA    ALM    UCI    PBU
names = {'Full TAMOPSO','TAMOPSO-DTA','TAMOPSO-ALM','TAMOPSO-UCI','TAMOPSO-PBU','MOPSO'};
ids   = {'Full','NoDTA','NoALM','NoUCI','NoPBU','MOPSO'};
flags = logical([1 1 1 1; 0 1 1 1; 1 0 1 1; 1 1 0 1; 1 1 1 0; 0 0 0 0]);
nCfg  = numel(names);

%% Experiments
res = cell(nCfg, par.nRuns);
for c = 1:nCfg
    for k = 1:par.nRuns
        rng(k);                              % same seed for every configuration
        res{c,k} = runTAMOPSO(model, par, flags(c,:));
        fprintf('%-13s run %2d/%d : cost = %.2f, feasible = %d\n', ...
            names{c}, k, par.nRuns, res{c,k}.cost, res{c,k}.success);
    end
end
save('TAMOPSO_results.mat','res','par','names','model');

%% Statistics
for c = 1:nCfg
    R  = [res{c,:}];
    ok = [R.success];
    avg = @(f) mean([R(ok).(f)]);
    s(c).runs        = par.nRuns;
    s(c).length      = avg('length');
    s(c).cost        = avg('cost');
    s(c).energy      = par.powerW * s(c).length / par.speedMps;
    s(c).smoothness  = avg('smoothness');
    s(c).clearance   = avg('clearance');
    s(c).convIter    = avg('convIter');
    s(c).successRate = 100*mean(ok);
    s(c).diversity   = avg('diversity');
    s(c).runTime     = mean([R.runTime]);
    s(c).memoryMB    = mean([R.memoryMB]);
    s(c).allCost     = [R(ok).cost];
    if numel(s(c).allCost) > 1
        s(c).stdCost = std(s(c).allCost);
        s(c).csi     = 1 - s(c).stdCost/s(c).cost;
    else
        s(c).stdCost = NaN;  s(c).csi = NaN;
    end
end
meanCost = [s.cost];
for c = 1:nCfg
    s(c).rank = 1 + sum(meanCost < meanCost(c));
    if isnan(meanCost(c)), s(c).rank = NaN; end
    s(c).complexity = 'O(T*N*(f(n) + M*A))';
    if c == 1
        s(c).pValue = 'reference';  s(c).signif = 'reference';
    else
        p = rankSum(s(1).allCost, s(c).allCost);
        s(c).pValue = fmt(p);
        if isnan(p),     s(c).signif = 'not testable';
        elseif p < 0.05, s(c).signif = 'significant';
        else,            s(c).signif = 'not significant';
        end
    end
end

%% Parameter table
pn = fieldnames(par);
Parameter = pn;
Setting = cellfun(@(f) mat2str(par.(f)), pn, 'UniformOutput', false);
fprintf('\n===== Algorithm parameters =====\n');
disp(table(Parameter, Setting));

%% Performance table
labels = {'Runs','Avg. Path Length (m)','Total Flight Cost','Energy Consumption (J)', ...
    'Smoothness Index','Obstacle Clearance (m)','Convergence Iterations', ...
    'Success Rate (%)','Rank','Std. Dev. (Path Cost)','p-value (vs. Full)', ...
    'Significance Level','Complexity Order','Avg. Runtime (s)','Memory Use (MB)', ...
    'Convergence Stability Index','Pareto Diversity Index'};
fields = {'runs','length','cost','energy','smoothness','clearance','convIter', ...
    'successRate','rank','stdCost','pValue','signif','complexity','runTime', ...
    'memoryMB','csi','diversity'};
V = cell(numel(fields), nCfg);
for c = 1:nCfg
    for i = 1:numel(fields)
        V{i,c} = fmt(s(c).(fields{i}));
    end
end
T = cell2table([labels(:) V], 'VariableNames', [{'Metric'} ids]);
fprintf('\n===== Performance metrics (table) =====\n');
disp(T);
fprintf('===== Performance metrics (separate output) =====\n');
for c = 1:nCfg
    fprintf('\n--- %s ---\n', names{c});
    for i = 1:numel(fields)
        fprintf('%-30s : %s\n', labels{i}, V{i,c});
    end
end

%% Ablation table
Configuration = names(:);
FinalBestCost_x1e3 = meanCost(:)/1e3;
MeanConvIter       = [s.convIter]';
ParetoDiversity    = [s.diversity]';
Improvement_pct    = 100*(meanCost(1) - meanCost(:))/meanCost(1);
fprintf('\n===== Ablation study (table) =====\n');
disp(table(Configuration, FinalBestCost_x1e3, MeanConvIter, ParetoDiversity, Improvement_pct));
fprintf('===== Ablation study (separate output) =====\n');
for c = 1:nCfg
    fprintf('%-13s | cost(x1e3) %.4f | conv. iter %.1f | diversity %.3f | difference %+.2f %%\n', ...
        names{c}, FinalBestCost_x1e3(c), MeanConvIter(c), ParetoDiversity(c), Improvement_pct(c));
end

%% Best solution of the full algorithm
R = [res{1,:}];
score = [R.cost];  score(~[R.success]) = inf;
[~, b] = min(score);
best = R(b);
Waypoint = (1:model.n)';
r = best.pos.r(:); psi = best.pos.psi(:); phi = best.pos.phi(:);
x = best.path.x(:); y = best.path.y(:); z = best.path.z(:);
fprintf('\n===== Best path (run %d) =====\n', b);
disp(table(Waypoint, r, psi, phi, x, y, z));
Objective = {'Path length';'Threat';'Altitude';'Smoothness'};
Value = best.objectives(:);
disp(table(Objective, Value));

PlotSolution(best.path, model, 0.95);
figure; hold on; grid on;
for c = 1:nCfg
    H = reshape([res{c,:}], 1, []);
    plot(mean([H.history], 2), 'LineWidth', 1.5);
end
xlabel('Iteration'); ylabel('Mean best cost'); legend(names);
figure; scatter3(best.front(:,1), best.front(:,2), best.front(:,3), 25, best.front(:,4), 'filled');
xlabel('Path length'); ylabel('Threat'); zlabel('Altitude'); colorbar; title('Pareto front (colour: smoothness)');
end

%% ===================== Main algorithm =====================
function out = runTAMOPSO(model, par, flag)
useDTA = flag(1); useALM = flag(2); useUCI = flag(3); usePBU = flag(4);
t0 = tic;
n = model.n;  VarSize = [1 n];

% Variable bounds
rMax = 2*norm(model.start - model.end)/n;
d = model.end - model.start;
phi0 = atan2(d(2), d(1));
VarMin.x = model.xmin; VarMax.x = model.xmax;
VarMin.y = model.ymin; VarMax.y = model.ymax;
VarMin.z = model.zmin; VarMax.z = model.zmax;
VarMin.r = 0;          VarMax.r = rMax;
VarMin.psi = -pi/4;    VarMax.psi = pi/4;
VarMin.phi = phi0-pi/4; VarMax.phi = phi0+pi/4;
lb = [zeros(1,n), -pi/4*ones(1,n), (phi0-pi/4)*ones(1,n)];
ub = [rMax*ones(1,n), pi/4*ones(1,n), (phi0+pi/4)*ones(1,n)];
vmax = 0.5*(ub - lb);

N = par.nPop;  D = 3*n;
refs = referenceVectors(4, par.refDiv);

% Initial swarm
X = zeros(N,D);  Vel = zeros(N,D);  F = zeros(N,4);  CV = zeros(N,1);
for i = 1:N
    p = CreateRandomSolution(VarSize, VarMin, VarMax);
    X(i,:) = [p.r p.psi p.phi];
    [F(i,:), CV(i)] = evaluate(X(i,:), model);
end
Pb = X;  PbF = F;  PbCV = CV;
[A, ins, rem] = updateArchive(emptyArchive(D), X, F, CV, par, useUCI);

history = zeros(par.MaxIt,1);  best = inf;  w = par.w;

for t = 1:par.MaxIt
    rt    = exp(-par.betaDecay * t/par.MaxIt);
    gam = exp(-((rem + ins)/par.nArchive) * t/par.MaxIt);

    if useDTA
        group = allocateTasks(F, CV, refs, par);
    else
        group = zeros(N,1);
    end

    Xold = X;
    for i = 1:N
        g = A.X(randi(size(A.X,1)), :);          % leader from archive
        x = Xold(i,:);  v = Vel(i,:);
        switch group(i)
            case 1      % A: exploitation with velocity pause
                if rand >= gam
                    v = rt*v + par.c1*rand(1,D).*(Pb(i,:) - x) ...
                             + par.c1*rand(1,D).*(g - x);
                end
            case 2      % B: guided search with repulsion
                RD = rand(1,D)*par.c3 .* (Pb(i,:) - g);
                v = rt*v + par.c2*rand(1,D).*(g - x) + RD;
            case 3      % C: fast approach to the leader
                v = rt*v + par.c4*rand(1,D).*(g - x);
            otherwise   % single-population update
                v = w*v + par.cStd*rand(1,D).*(Pb(i,:) - x) ...
                        + par.cStd*rand(1,D).*(g - x);
        end
        v = max(min(v, vmax), -vmax);
        x = x + v;
        outside = x < lb | x > ub;
        v(outside) = -v(outside);
        x = min(max(x, lb), ub);

        if useALM
            if rand > gam                        % local perturbation
                j = randi(N);  k = randi(N);
                x = x + par.epsLocal*randn(1,D).*(Xold(j,:) - Xold(k,:));
            else                                 % Levy flight
                betaL = 1.05 + 0.95*t/par.MaxIt;
                x = x + par.levyScale*levyStep(D, betaL).*(ub - lb);
            end
            x = min(max(x, lb), ub);
        end

        X(i,:) = x;  Vel(i,:) = v;
        [F(i,:), CV(i)] = evaluate(x, model);
    end
    w = w*par.wdamp;

    % Personal best update
    lo = min(A.F, [], 1);  span = max(A.F, [], 1) - lo;  span(span == 0) = 1;
    for i = 1:N
        if dominates(F(i,:), CV(i), PbF(i,:), PbCV(i))
            replace = true;
        elseif dominates(PbF(i,:), PbCV(i), F(i,:), CV(i))
            replace = false;
        elseif usePBU          % closer to the ideal point
            replace = norm((F(i,:)-lo)./span) < norm((PbF(i,:)-lo)./span);
        else
            replace = rand < 0.5;
        end
        if replace
            Pb(i,:) = X(i,:);  PbF(i,:) = F(i,:);  PbCV(i) = CV(i);
        end
    end

    [A, ins, rem] = updateArchive(A, X, F, CV, par, useUCI);

    score = A.F*par.weights(:);  score(A.CV > 0) = inf;
    best = min(best, min(score));
    history(t) = best;
end

% Compromise solution: lowest weighted cost among feasible archive members
score = A.F*par.weights(:);
feasible = A.CV == 0;
if any(feasible), score(~feasible) = inf; end
[cost, b] = min(score);

pos = toPosition(A.X(b,:));
path = SphericalToCart(pos, model);
P = fullPath(path, model);
seg = diff(P);  len = sqrt(sum(seg.^2,2));
U = seg(len > 0,:) ./ len(len > 0);

out.pos        = pos;
out.path       = path;
out.objectives = A.F(b,:);
out.front      = A.F;
out.cost       = cost;
out.success    = A.CV(b) == 0;
out.length     = sum(len);
out.smoothness = mean((1 + sum(U(1:end-1,:).*U(2:end,:),2))/2);
out.clearance  = minClearance(P, model);
out.history    = history;
h = history;  h(~isfinite(h)) = max([h(isfinite(h)); 0]);
k = find(h <= 1.01*h(end), 1);
out.convIter   = k;
out.diversity  = diversityIndex(A.F);
out.runTime    = toc(t0);
w1 = whos('X','Vel','F','CV','Pb','PbF','PbCV','A');
out.memoryMB   = sum([w1.bytes])/1024^2;
end

%% ===================== Task allocation =====================
function group = allocateTasks(F, CV, refs, par)
N = size(F,1);
lo = min(F,[],1);  span = max(F,[],1) - lo;  span(span == 0) = 1;
Fn = (F - lo)./span;

% Angle score: closeness to the nearest reference vector
len = sqrt(sum(Fn.^2,2));  len(len == 0) = eps;
cosA = min(max((Fn./len) * refs', -1), 1);
As = 1 - rescale01(acos(max(cosA, [], 2)));

% Fitness score: constrained Pareto rank
Fs = 1 - rescale01(paretoRank(F, CV));

% Homogeneity factor: mean pairwise distance in normalised objective space
total = 0;
for i = 1:N
    total = total + sum(sqrt(sum((Fn - Fn(i,:)).^2, 2)));
end
homog = total/(N*(N-1)*sqrt(size(F,2)));

score = homog*As + (1 - homog)*Fs;
[~, order] = sort(score, 'descend');
nA = round(par.fracA*N);  nC = round(par.fracC*N);
group = 2*ones(N,1);
group(order(1:nA)) = 1;
group(order(end-nC+1:end)) = 3;
end

function refs = referenceVectors(M, H)
bars = nchoosek(1:H+M-1, M-1);
nV = size(bars,1);
W = diff([zeros(nV,1) bars (H+M)*ones(nV,1)], 1, 2) - 1;
refs = W ./ sqrt(sum(W.^2,2));
end

function rank = paretoRank(F, CV)
Dm = dominationMatrix(F, CV);
N = size(F,1);  rank = zeros(N,1);  left = true(N,1);  level = 0;
while any(left)
    level = level + 1;
    front = left & ~any(Dm(left,:), 1)';
    rank(front) = level;
    left(front) = false;
end
end

function Dm = dominationMatrix(F, CV)
% Dm(i,j) is true when i constraint-dominates j
N = size(F,1);
le = true(N);  lt = false(N);
for m = 1:size(F,2)
    le = le & (F(:,m) <= F(:,m)');
    lt = lt | (F(:,m) <  F(:,m)');
end
Dm = (CV < CV') | ((CV == CV') & le & lt);
end

function yes = dominates(f1, v1, f2, v2)
yes = v1 < v2 || (v1 == v2 && all(f1 <= f2) && any(f1 < f2));
end

%% ===================== Mutation =====================
function L = levyStep(D, beta)
sigma = (gamma(1+beta)*sin(pi*beta/2) / ...
        (gamma((1+beta)/2)*beta*2^((beta-1)/2)))^(1/beta);
u = sigma*randn(1,D);  v = randn(1,D);
L = u ./ abs(v).^(1/beta);
end

%% ===================== Archive =====================
function A = emptyArchive(D)
A.X = zeros(0,D);  A.F = zeros(0,4);  A.CV = zeros(0,1);
end

function [A, inserted, removed] = updateArchive(A, X, F, CV, par, useUCI)
nOld = size(A.X,1);
X = [A.X; X];  F = [A.F; F];  CV = [A.CV; CV];
[~, u] = unique([F CV], 'rows', 'stable');
X = X(u,:);  F = F(u,:);  CV = CV(u);  isOld = u <= nOld;

keep = find(~any(dominationMatrix(F, CV), 1))';
if numel(keep) > par.nArchive
    if useUCI
        keep = keep(uniformTruncate(F(keep,:), par));
    else
        cd = crowdingDistance(F(keep,:));
        [~, order] = sort(cd, 'descend');
        keep = keep(order(1:par.nArchive));
    end
end
A.X = X(keep,:);  A.F = F(keep,:);  A.CV = CV(keep);
inserted = sum(~isOld(keep));
removed  = nOld - sum(isOld(keep));
end

function alive = uniformTruncate(F, par)
% Remove, from the densest grid cell, the member with the lowest
% local uniformity contribution until the capacity is met
n = size(F,1);
lo = min(F,[],1);  hi = max(F,[],1);  ext = par.gridExt*(hi - lo);
lo = lo - ext;     hi = hi + ext;     span = hi - lo;  span(span == 0) = 1;
Fn = (F - lo)./span;
cellIdx = floor(Fn*(par.nGrid - 1));
[~, ~, cid] = unique(cellIdx, 'rows');

Dist = zeros(n);
for m = 1:size(F,2)
    Dist = Dist + (Fn(:,m) - Fn(:,m)').^2;
end
Dist = sqrt(Dist);
Dist(1:n+1:end) = inf;

alive = true(n,1);
protected = false(n,1);
[~, iMin] = min(F,[],1);  protected(iMin) = true;    % boundary solutions

k = par.kNear;
[sd, sIdx] = sort(Dist, 2);
nnIdx = sIdx(:,1:k);
mu = sum(sd(:,1:k), 2);

for step = 1:(n - par.nArchive)
    density = accumarray(cid(alive), 1, [max(cid) 1]);
    d = density(cid);  d(~alive | protected) = -inf;
    cand = find(d == max(d));
    [~, j] = min(mu(cand));
    r = cand(j);
    alive(r) = false;
    for i = find(alive & any(nnIdx == r, 2))'
        row = Dist(i,:);  row(~alive) = inf;
        [v, idx] = sort(row);
        nnIdx(i,:) = idx(1:k);  mu(i) = sum(v(1:k));
    end
end
alive = find(alive);
end

function cd = crowdingDistance(F)
[n, M] = size(F);  cd = zeros(n,1);
for m = 1:M
    [v, i] = sort(F(:,m));
    span = v(end) - v(1);  if span == 0, span = 1; end
    cd(i([1 end])) = inf;
    cd(i(2:end-1)) = cd(i(2:end-1)) + (v(3:end) - v(1:end-2))/span;
end
end

function DI = diversityIndex(F)
% 1 - coefficient of variation of nearest-neighbour distances, in [0,1]
n = size(F,1);
if n < 3, DI = 0; return, end
lo = min(F,[],1);  span = max(F,[],1) - lo;  span(span == 0) = 1;
Fn = (F - lo)./span;
d = zeros(n,1);
for i = 1:n
    q = sqrt(sum((Fn - Fn(i,:)).^2, 2));  q(i) = inf;  d(i) = min(q);
end
DI = max(0, 1 - std(d)/mean(d));
end

%% ===================== UAV objectives =====================
function pos = toPosition(x)
n = numel(x)/3;
pos.r = x(1:n);  pos.psi = x(n+1:2*n);  pos.phi = x(2*n+1:end);
end

function [f, violation] = evaluate(x, model)
path = SphericalToCart(toPosition(x), model);
P = fullPath(path, model);
seg = diff(P);
len = sqrt(sum(seg.^2,2));
violation = 0;

% f1: path length
f1 = sum(len);

% f2: threat exposure
drone = 1;
if isfield(model,'drone_size'), drone = model.drone_size; end
danger = 10*drone;
f2 = 0;
if isfield(model,'threats')
    a = P(1:end-1,1:2);  ab = seg(:,1:2);
    ab2 = max(sum(ab.^2,2), eps);
    for k = 1:size(model.threats,1)
        c = model.threats(k,1:2);  R = model.threats(k,end);
        s = max(0, min(1, sum((c - a).*ab, 2)./ab2));
        dist = sqrt(sum((a + s.*ab - c).^2, 2));
        f2 = f2 + sum(max(0, R + drone + danger - dist));
        violation = violation + sum(max(0, R + drone - dist));
    end
end

% f3: deviation from the middle of the allowed flight band
zRel = path.z(:);
f3 = sum(abs(zRel - (model.zmax + model.zmin)/2));
violation = violation + sum(max(0, -zRel));

% f4: turning and climb-angle changes (rad)
h = seg(:,1:2);
cr = h(1:end-1,1).*h(2:end,2) - h(1:end-1,2).*h(2:end,1);
dt = sum(h(1:end-1,:).*h(2:end,:), 2);
climb = atan2(seg(:,3), sqrt(sum(h.^2,2)));
f4 = sum(abs(atan2(cr, dt))) + sum(abs(diff(climb)));

f = [f1 f2 f3 f4];
end

function P = fullPath(path, model)
P = [model.start(:)'; path.x(:) path.y(:) path.z(:); model.end(:)'];
if isfield(model,'H')        % heights are relative to the terrain
    col = min(max(round(P(:,1)),1), size(model.H,2));
    row = min(max(round(P(:,2)),1), size(model.H,1));
    P(:,3) = P(:,3) + model.H(sub2ind(size(model.H), row, col));
end
end

function c = minClearance(P, model)
if ~isfield(model,'threats') || isempty(model.threats), c = NaN; return, end
c = inf;
for k = 1:size(model.threats,1)
    centre = model.threats(k,1:2);  R = model.threats(k,end);
    for j = 1:size(P,1)-1
        a = P(j,1:2);  ab = P(j+1,1:2) - a;
        t = max(0, min(1, dot(centre-a,ab)/max(dot(ab,ab),eps)));
        c = min(c, norm(a + t*ab - centre) - R);
    end
end
end

%% ===================== Utilities =====================
function y = rescale01(x)
r = max(x) - min(x);
if r == 0, y = zeros(size(x)); else, y = (x - min(x))/r; end
end

function txt = fmt(v)
if ischar(v),    txt = v;
elseif isnan(v), txt = 'no feasible data';
else,            txt = num2str(v, '%.6g');
end
end

function p = rankSum(a, b)
% Two-sided Wilcoxon rank-sum test (normal approximation)
n1 = numel(a);  n2 = numel(b);
if n1 < 2 || n2 < 2, p = NaN; return, end
x = [a(:); b(:)];  N = n1 + n2;
[xs, idx] = sort(x);
ranks = zeros(N,1);  tie = 0;  i = 1;
while i <= N
    j = i;
    while j < N && xs(j+1) == xs(i), j = j + 1; end
    ranks(idx(i:j)) = (i+j)/2;
    m = j - i + 1;  tie = tie + m^3 - m;
    i = j + 1;
end
U  = sum(ranks(1:n1)) - n1*(n1+1)/2;
sd = sqrt(n1*n2/12 * (N + 1 - tie/(N*(N-1))));
if sd == 0, p = 1; return, end
p = erfc(max(abs(U - n1*n2/2) - 0.5, 0)/sd/sqrt(2));
end
