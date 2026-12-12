clc;
clear;
close all;

%% Problem Definition
model = CreateModel();             % Create search map and parameters
CostFunction = @(x) MyCost(x, model);  % Cost Function

nVar = model.n;                    % Number of Decision Variables (search dimension)
VarSize = [1 nVar];                % Size of Decision Variables Matrix

% Lower and Upper Bounds for each parameter field
VarMin.x = model.xmin;
VarMax.x = model.xmax;
VarMin.y = model.ymin;
VarMax.y = model.ymax;
VarMin.z = model.zmin;
VarMax.z = model.zmax;
VarMax.r = 2*norm(model.start-model.end)/nVar;
VarMin.r = 0;
AngleRange = pi/4;
VarMin.psi = -AngleRange;
VarMax.psi = AngleRange;
dirVector = model.end - model.start;
phi0 = atan2(dirVector(2),dirVector(1));
VarMin.phi = phi0 - AngleRange;
VarMax.phi = phi0 + AngleRange;

%% DE Parameters
MaxIt = 200;       % Maximum Number of Iterations
nPop  = 500;       % Population Size
F     = 0.1;       % Mutation Scaling Factor
CR    = 0.9;       % Crossover Probability

% Prepare storage for convergence curve
BestCost_DE = zeros(MaxIt,1);

% Initialize DE Population
tournamentSize = [];
empty_particle.Position = [];
empty_particle.Cost = [];
empty_particle.Best.Position = [];
empty_particle.Best.Cost = [];
pop_DE = repmat(empty_particle, nPop, 1);
GlobalBest_DE.Cost = inf;
isInit = false;
while ~isInit
    disp('DE: Initialising population...');
    for i = 1:nPop
        pop_DE(i).Position = CreateRandomSolution(VarSize, VarMin, VarMax);
        pop_DE(i).Cost = CostFunction(SphericalToCart(pop_DE(i).Position, model));
        pop_DE(i).Best.Position = pop_DE(i).Position;
        pop_DE(i).Best.Cost = pop_DE(i).Cost;
        if pop_DE(i).Best.Cost < GlobalBest_DE.Cost
            GlobalBest_DE = pop_DE(i).Best;
            isInit = true;
        end
    end
end

% DE Main Loop
for it = 1:MaxIt
    for i = 1:nPop
        % Select three distinct indices
        idxs = randperm(nPop,3);
        while any(idxs == i)
            idxs = randperm(nPop,3);
        end
        x1 = pop_DE(idxs(1)).Position;
        x2 = pop_DE(idxs(2)).Position;
        x3 = pop_DE(idxs(3)).Position;
        % Mutation: create mutant vector
        mutant = x1;
        fields = fieldnames(mutant);
        for f = 1:length(fields)
            field = fields{f};
            mutant.(field) = x1.(field) + F*(x2.(field) - x3.(field));
            mutant.(field) = max(mutant.(field), VarMin.(field));
            mutant.(field) = min(mutant.(field), VarMax.(field));
        end
        % Crossover: produce trial vector
        trial = pop_DE(i).Position;
        for f = 1:length(fields)
            field = fields{f};
            if rand < CR
                trial.(field) = mutant.(field);
            end
        end
        % Evaluation and Selection
        trialCost = CostFunction(SphericalToCart(trial, model));
        if trialCost < pop_DE(i).Cost
            pop_DE(i).Position = trial;
            pop_DE(i).Cost = trialCost;
            pop_DE(i).Best.Position = trial;
            pop_DE(i).Best.Cost = trialCost;
            if trialCost < GlobalBest_DE.Cost
                GlobalBest_DE = pop_DE(i).Best;
            end
        end
    end
    BestCost_DE(it) = GlobalBest_DE.Cost;
    disp(['DE Iteration ' num2str(it) ': Best Cost = ' num2str(BestCost_DE(it))]);
end

%% Plot Convergence Curve
figure;
plot(BestCost_DE, 'LineWidth', 2);
xlabel('Iteration');
ylabel('Best Cost');
legend('DE','Location','best');
title('Differential Evolution Convergence');
grid on;

%% Display Best Solution and Plot
BestPosition_DE = SphericalToCart(GlobalBest_DE.Position, model);
disp('Best solution from DE:');
disp(BestPosition_DE);
smooth = 0.95;
PlotSolution(BestPosition_DE, model, smooth);
