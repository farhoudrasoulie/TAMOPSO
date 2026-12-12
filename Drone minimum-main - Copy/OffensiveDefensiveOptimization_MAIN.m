clc;
clear;
close all;

%% Problem Definition
model = CreateModel();                % Create search map and parameters
CostFunction = @(x) MyCost(x,model);  % Cost Function
nVar = model.n;                       % Number of Decision Variables
VarSize = [1 nVar];                   % Size of Decision Variables Matrix

% Variable Bounds (r, psi, phi)
VarMax.r = 2*norm(model.start-model.end)/nVar;   VarMin.r = 0;
AngleRange = pi/4;
VarMin.psi = -AngleRange;                        VarMax.psi = AngleRange;
dirVector = model.end - model.start;
phi0 = atan2(dirVector(2),dirVector(1));
VarMin.phi = phi0 - AngleRange;                  VarMax.phi = phi0 + AngleRange;

%% ODO Parameters (Offensive-Defensive Optimization)
MaxIt    = 20;    % Maximum Number of Iterations
nPop     = 500;    % Population Size
pOffense = 0.3;    % Fraction of offensive individuals
nOffense = ceil(pOffense*nPop);
nDefense = nPop - nOffense;

%% Initialization
% Solution template
template.Position = struct('r',[],'psi',[],'phi',[]);
template.Cost     = [];

% Initialize population
pop = repmat(template, nPop, 1);
for i = 1:nPop
    pop(i).Position = CreateRandomSolution(VarSize, VarMin, VarMax);
    pop(i).Cost     = CostFunction(SphericalToCart(pop(i).Position,model));
end

% Sort and record global best
[~, idx] = sort([pop.Cost]); pop = pop(idx);
GlobalBest = pop(1);
BestCost   = zeros(MaxIt,1);

% Precompute component ranges
range.r   = VarMax.r   - VarMin.r;
range.psi = VarMax.psi - VarMin.psi;
range.phi = VarMax.phi - VarMin.phi;

%% ODO Main Loop
for it = 1:MaxIt
    BestCost(it) = GlobalBest.Cost;

    % Split into offensive and defensive groups
    OffGroup = pop(1:nOffense);
    DefGroup = pop(nOffense+1:end);

    % Offensive Phase: Exploration (random jumps)
    for i = 1:nOffense
        % r-component
        delta_r = randn(VarSize) * range.r;
        newPos.r = OffGroup(i).Position.r + delta_r;
        newPos.r = max(min(newPos.r,VarMax.r),VarMin.r);
        % psi-component
        delta_psi = randn(VarSize) * range.psi;
        newPos.psi = OffGroup(i).Position.psi + delta_psi;
        newPos.psi = max(min(newPos.psi,VarMax.psi),VarMin.psi);
        % phi-component
        delta_phi = randn(VarSize) * range.phi;
        newPos.phi = OffGroup(i).Position.phi + delta_phi;
        newPos.phi = max(min(newPos.phi,VarMax.phi),VarMin.phi);
        % evaluate
        newCost = CostFunction(SphericalToCart(newPos,model));
        if newCost < OffGroup(i).Cost
            OffGroup(i).Position = newPos;
            OffGroup(i).Cost     = newCost;
        end
    end

    % Defensive Phase: Exploitation (move toward global best)
    for j = 1:nDefense
        def = DefGroup(j);
        % r-component
        step_r = rand(VarSize) .* (GlobalBest.Position.r - def.Position.r);
        newPos.r = def.Position.r + step_r;
        newPos.r = max(min(newPos.r,VarMax.r),VarMin.r);
        % psi-component
        step_psi = rand(VarSize) .* (GlobalBest.Position.psi - def.Position.psi);
        newPos.psi = def.Position.psi + step_psi;
        newPos.psi = max(min(newPos.psi,VarMax.psi),VarMin.psi);
        % phi-component
        step_phi = rand(VarSize) .* (GlobalBest.Position.phi - def.Position.phi);
        newPos.phi = def.Position.phi + step_phi;
        newPos.phi = max(min(newPos.phi,VarMax.phi),VarMin.phi);
        % evaluate
        newCost = CostFunction(SphericalToCart(newPos,model));
        if newCost < def.Cost
            DefGroup(j).Position = newPos;
            DefGroup(j).Cost     = newCost;
        end
    end

    % Recombine and sort population
    pop = [OffGroup; DefGroup];
    [~, idx] = sort([pop.Cost]); pop = pop(idx);

    % Update global best
    if pop(1).Cost < GlobalBest.Cost
        GlobalBest = pop(1);
    end

    disp(['Iteration ' num2str(it) ': Best Cost = ' num2str(BestCost(it))]);
end

%% Results and Plotting
BestSol = SphericalToCart(GlobalBest.Position,model);
disp('Best solution:'); BestSol;

% 3D Flight Path
smooth = 0.95;
PlotSolution(BestSol,model,smooth);

% Convergence Curve
figure;
plot(BestCost,'LineWidth',2);
xlabel('Iteration'); ylabel('Best Cost'); grid on;
