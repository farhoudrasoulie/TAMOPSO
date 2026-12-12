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

%% AFT Parameters (AliBaba & Forty Thieves)
MaxIt       = 20;    % Maximum Number of Iterations
nPop        = 500;    % Population Size
pAli        = 0.5;    % Proportion of Ali-babas (exploiters)
nAli        = ceil(pAli*nPop);
nThieves    = nPop - nAli;

%% Initialization
% Solution Structure
template.Position = struct('r',[],'psi',[],'phi',[]);
template.Cost     = [];

% Initialize Population
pop = repmat(template, nPop, 1);
for i = 1:nPop
    pop(i).Position = CreateRandomSolution(VarSize, VarMin, VarMax);
    pop(i).Cost     = CostFunction(SphericalToCart(pop(i).Position,model));
end

% Sort Population by Cost (ascending)
[~, idx] = sort([pop.Cost]);
pop = pop(idx);

% Record Best
GlobalBest = pop(1);
BestCost   = zeros(MaxIt,1);

% Precompute ranges for each component
range_r   = VarMax.r   - VarMin.r;
range_psi = VarMax.psi - VarMin.psi;
range_phi = VarMax.phi - VarMin.phi;

%% AFT Main Loop
for it = 1:MaxIt
    % Divide into Ali-babas and Thieves
    Ali    = pop(1:nAli);
    Thieves = pop(nAli+1:end);

    % Ali-babas update (local random walk around GlobalBest)
    for i = 1:nAli
        % r-component
        delta_r = randn(VarSize) .* (range_r * 0.1);
        newPos.r = GlobalBest.Position.r + delta_r;
        newPos.r = max(min(newPos.r, VarMax.r), VarMin.r);

        % psi-component
        delta_psi = randn(VarSize) .* (range_psi * 0.1);
        newPos.psi = GlobalBest.Position.psi + delta_psi;
        newPos.psi = max(min(newPos.psi, VarMax.psi), VarMin.psi);

        % phi-component
        delta_phi = randn(VarSize) .* (range_phi * 0.1);
        newPos.phi = GlobalBest.Position.phi + delta_phi;
        newPos.phi = max(min(newPos.phi, VarMax.phi), VarMin.phi);

        % Evaluate and update
        newCost = CostFunction(SphericalToCart(newPos,model));
        if newCost < Ali(i).Cost
            Ali(i).Position = newPos;
            Ali(i).Cost     = newCost;
        end
    end

    % Thieves update (move toward random Ali-baba)
    for j = 1:nThieves
        k = randi(nAli);  % choose an Ali-baba
        thief = Thieves(j);
        target = Ali(k);

        % r-component
        step_r = rand(VarSize) .* (target.Position.r - thief.Position.r);
        newPos.r = thief.Position.r + step_r;
        newPos.r = max(min(newPos.r, VarMax.r), VarMin.r);

        % psi-component
        step_psi = rand(VarSize) .* (target.Position.psi - thief.Position.psi);
        newPos.psi = thief.Position.psi + step_psi;
        newPos.psi = max(min(newPos.psi, VarMax.psi), VarMin.psi);

        % phi-component
        step_phi = rand(VarSize) .* (target.Position.phi - thief.Position.phi);
        newPos.phi = thief.Position.phi + step_phi;
        newPos.phi = max(min(newPos.phi, VarMax.phi), VarMin.phi);

        % Evaluate and update
        newCost = CostFunction(SphericalToCart(newPos,model));
        if newCost < thief.Cost
            Thieves(j).Position = newPos;
            Thieves(j).Cost     = newCost;
        end
    end

    % Recombine and sort
    pop = [Ali; Thieves];
    [~, idx] = sort([pop.Cost]);
    pop = pop(idx);

    % Update Global Best
    if pop(1).Cost < GlobalBest.Cost
        GlobalBest = pop(1);
    end
    BestCost(it) = GlobalBest.Cost;
    disp(['Iteration ' num2str(it) ': Best Cost = ' num2str(BestCost(it))]);
end

%% Results and Plotting
BestSol = SphericalToCart(GlobalBest.Position,model);
disp('Best solution:');
BestSol

% 3D Flight Path
smooth = 0.95;
PlotSolution(BestSol,model,smooth);

% Convergence Curve
figure;
plot(BestCost,'LineWidth',2);
xlabel('Iteration'); ylabel('Best Cost');
grid on;
