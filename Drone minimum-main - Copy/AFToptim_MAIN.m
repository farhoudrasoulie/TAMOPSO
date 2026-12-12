clc; clear; close all;

%% Problem Definition
model        = CreateModel();                 % Create search map and parameters
CostFunction = @(x) MyCost(x,model);         % Cost function handle
nVar         = model.n;                      % number of decision variables
VarSize      = [1 nVar];                     % decision variables matrix size

% Bounds on spherical increments (r, psi, phi)
VarMax.r   = 2*norm(model.start-model.end)/nVar;   VarMin.r   = 0;
AngleRange = pi/4;
VarMin.psi = -AngleRange;                        VarMax.psi = AngleRange;
dirVector  = model.end - model.start;
phi0       = atan2(dirVector(2),dirVector(1));
VarMin.phi = phi0 - AngleRange;                  VarMax.phi = phi0 + AngleRange;

%% Hybrid AFT–PSO Parameters
MaxIt    = 20;           % maximum number of iterations
nPop     = 500;           % population size
pAli     = 0.9;           % fraction of Ali-babas (AFT exploiters)
nAli     = ceil(pAli*nPop);
nThieves = nPop - nAli;

% PSO parameters (for thieves)
w        = 0.7;           % inertia weight
c1       = 1.5;           % personal learning coefficient
c2       = 1.5;           % social learning coefficient

% AFT local‐search step‐fractions
alpha_r   = 0.1;  % 10% of r‐range
alpha_psi = 0.1;  % 10% of psi‐range
alpha_phi = 0.1;  % 10% of phi‐range

%% Initialization
template.Position = struct('r',[],'psi',[],'phi',[]);
template.Cost     = [];
template.Vel      = struct('r',[],'psi',[],'phi',[]);   % for PSO
template.pBest    = template;                             % personal best

% precompute ranges
range_r   = VarMax.r   - VarMin.r;
range_psi = VarMax.psi - VarMin.psi;
range_phi = VarMax.phi - VarMin.phi;

% create initial population
pop = repmat(template, nPop, 1);
for i = 1:nPop
    pop(i).Position = CreateRandomSolution(VarSize, VarMin, VarMax);
    pop(i).Cost     = CostFunction(SphericalToCart(pop(i).Position,model));
    % initialize PSO velocity to zero
    pop(i).Vel.r   = zeros(VarSize);
    pop(i).Vel.psi = zeros(VarSize);
    pop(i).Vel.phi = zeros(VarSize);
    % initialize personal best
    pop(i).pBest   = pop(i);
end

% sort ascending cost and set global best
[~, idx] = sort([pop.Cost]);
pop      = pop(idx);
gBest    = pop(1);
BestCost = zeros(MaxIt,1);

%% Main Loop
for it = 1:MaxIt
    % sort and split
    [~, idx] = sort([pop.Cost]);
    pop      = pop(idx);
    gBest    = pop(1);           % update global best
    Ali      = pop(1:nAli);      % AFT exploiters
    Thieves  = pop(nAli+1:end);  % PSO movers

    %—— AFT update on Ali-babas ——
    for i = 1:nAli
        % local random walk around gBest
        % r
        dR = randn(VarSize).*(range_r*alpha_r);
        new.r = gBest.Position.r + dR;
        new.r = min(max(new.r,VarMin.r),VarMax.r);
        % psi
        dPsi = randn(VarSize).*(range_psi*alpha_psi);
        new.psi = gBest.Position.psi + dPsi;
        new.psi = min(max(new.psi,VarMin.psi),VarMax.psi);
        % phi
        dPhi = randn(VarSize).*(range_phi*alpha_phi);
        new.phi = gBest.Position.phi + dPhi;
        new.phi = min(max(new.phi,VarMin.phi),VarMax.phi);
        % evaluate
        cost = CostFunction(SphericalToCart(new,model));
        if cost < Ali(i).Cost
            Ali(i).Position = new;
            Ali(i).Cost     = cost;
        end
        % also allow AFT‐improved solution to update pBest
        if cost < Ali(i).pBest.Cost
            Ali(i).pBest.Position = new;
            Ali(i).pBest.Cost     = cost;
        end
    end

    %—— PSO update on thieves ——
    for j = 1:nThieves
        k = nAli + j;  % index in original pop
        % velocity update
        Thieves(j).Vel.r   = w*Thieves(j).Vel.r   ...
                           + c1*rand(VarSize).*(Thieves(j).pBest.Position.r   - Thieves(j).Position.r) ...
                           + c2*rand(VarSize).*(gBest.Position.r   - Thieves(j).Position.r);
        Thieves(j).Vel.psi = w*Thieves(j).Vel.psi ...
                           + c1*rand(VarSize).*(Thieves(j).pBest.Position.psi - Thieves(j).Position.psi) ...
                           + c2*rand(VarSize).*(gBest.Position.psi - Thieves(j).Position.psi);
        Thieves(j).Vel.phi = w*Thieves(j).Vel.phi ...
                           + c1*rand(VarSize).*(Thieves(j).pBest.Position.phi - Thieves(j).Position.phi) ...
                           + c2*rand(VarSize).*(gBest.Position.phi - Thieves(j).Position.phi);
        % position update
        new = Thieves(j).Position;
        new.r   = new.r   + Thieves(j).Vel.r;
        new.psi = new.psi + Thieves(j).Vel.psi;
        new.phi = new.phi + Thieves(j).Vel.phi;
        % apply bounds
        new.r   = min(max(new.r,VarMin.r),VarMax.r);
        new.psi = min(max(new.psi,VarMin.psi),VarMax.psi);
        new.phi = min(max(new.phi,VarMin.phi),VarMax.phi);
        % evaluate
        cost = CostFunction(SphericalToCart(new,model));
        Thieves(j).Position = new;
        Thieves(j).Cost     = cost;
        % update pBest
        if cost < Thieves(j).pBest.Cost
            Thieves(j).pBest.Position = new;
            Thieves(j).pBest.Cost     = cost;
        end
    end

    % recombine population
    pop = [Ali; Thieves];

    % update global best if improved
    [~, idx] = sort([pop.Cost]);
    pop      = pop(idx);
    if pop(1).Cost < gBest.Cost
        gBest = pop(1);
    end

    BestCost(it) = gBest.Cost;
    disp(['Iteration ' num2str(it) ': Best Cost = ' num2str(BestCost(it))]);
end

%% Results and Plotting
BestSol = SphericalToCart(gBest.Position,model);
disp('Best solution (Cartesian waypoints):');
disp(BestSol);

% 3D Flight Path
smooth = 0.95;
PlotSolution(BestSol,model,smooth);

% Convergence Curve
figure;
plot(BestCost,'LineWidth',2);
xlabel('Iteration'); ylabel('Best Cost');
grid on;



%% Convergence Curve (styled like your example)
% assume BestCosts is an [MaxIt × nAlgos] matrix of curves you want to plot.
% If you only have one curve (BestCost), just wrap it in a matrix:
BestCosts = BestCost;        % for one curve
% BestCosts = [BestCost1, BestCost2, … BestCost5];  % for multiple curves

styles = {   '^', 'v', 'd', 's', 'o'   };      % your 5 marker shapes
lines  = {  '-', '--', ':', '-.', '-' };      % line styles
cols   = [   0    0.4470 0.7410;              % blue
            0.8500 0.3250 0.0980;              % red‑orange
            0.4940 0.1840 0.5560;              % purple
            0.4660 0.6740 0.1880;              % green
            0.9290 0.6940 0.1250 ];            % gold

figure('Color','w');
hold on;
nCurves = size(BestCosts,2);
for k = 1:nCurves
    plot(1:MaxIt, BestCosts(:,k), ...
         'LineStyle'     , lines{k}, ...
         'Marker'        , styles{k}, ...
         'Color'         , cols(k,:), ...
         'LineWidth'     , 2, ...
         'MarkerSize'    , 8, ...
         'MarkerFaceColor', cols(k,:) );
end
hold off;

grid on
xlabel('Iteration','FontSize',10)
ylabel('Best Cost','FontSize',10)
set(gca, ...
    'FontSize' ,10, ...
    'LineWidth',0.7, ...
    'Box'      ,'on' );

legendNames = arrayfun(@(k) sprintf('Model %d',k), 1:nCurves, 'UniformOutput',false);
legend(legendNames,'Location','best','FontSize',10)
