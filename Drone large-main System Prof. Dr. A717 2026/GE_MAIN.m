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
AngleRange = pi/4;                 % For elevation and azimuth bounds
VarMin.psi = -AngleRange;
VarMax.psi = AngleRange;
dirVector = model.end - model.start;
phi0 = atan2(dirVector(2),dirVector(1));
VarMin.phi = phi0 - AngleRange;
VarMax.phi = phi0 + AngleRange;

%% GA Parameters
MaxIt = 200;           % Maximum Number of Iterations
nPop  = 500;           % Population Size
pCrossover = 0.3;      % Crossover Probability
pMutation  = 0.5;      % Mutation Probability
 tournamentSize = 3;   % Tournament size for selection

% Prepare storage for convergence curve
BestCost_GA = zeros(MaxIt,1);

% Initialize GA Population
tournamentSize = 3;
empty_particle.Position = [];
empty_particle.Cost = [];
empty_particle.Best.Position = [];
empty_particle.Best.Cost = [];
pop_GA = repmat(empty_particle, nPop, 1);
GlobalBest_GA.Cost = inf;
isInit = false;
while ~isInit
    disp('GA: Initialising population...');
    for i = 1:nPop
        pop_GA(i).Position = CreateRandomSolution(VarSize, VarMin, VarMax);
        pop_GA(i).Cost = CostFunction(SphericalToCart(pop_GA(i).Position, model));
        pop_GA(i).Best.Position = pop_GA(i).Position;
        pop_GA(i).Best.Cost = pop_GA(i).Cost;
        if pop_GA(i).Best.Cost < GlobalBest_GA.Cost
            GlobalBest_GA = pop_GA(i).Best;
            isInit = true;
        end
    end
end

% GA Main Loop
for it = 1:MaxIt
    % Create offspring population
    offspring = repmat(empty_particle, nPop, 1);
    for i = 1:nPop
        % Tournament selection
        parent1 = TournamentSelection(pop_GA, tournamentSize);
        parent2 = TournamentSelection(pop_GA, tournamentSize);
        child = parent1;
        fields = fieldnames(child.Position);
        % Crossover
        for f = 1:length(fields)
            field = fields{f};
            if rand < pCrossover
                alpha = rand;
                child.Position.(field) = alpha*parent1.Position.(field) + (1-alpha)*parent2.Position.(field);
            end
        end
        % Mutation
        for f = 1:length(fields)
            field = fields{f};
            if rand < pMutation
                range = VarMax.(field) - VarMin.(field);
                child.Position.(field) = child.Position.(field) + 0.1*range*(rand-0.5);
                child.Position.(field) = max(child.Position.(field), VarMin.(field));
                child.Position.(field) = min(child.Position.(field), VarMax.(field));
            end
        end
        % Evaluate child
        child.Cost = CostFunction(SphericalToCart(child.Position, model));
        offspring(i) = child;
    end
    % Replace
    for i = 1:nPop
        if offspring(i).Cost < pop_GA(i).Cost
            pop_GA(i) = offspring(i);
            if pop_GA(i).Cost < pop_GA(i).Best.Cost
                pop_GA(i).Best.Position = pop_GA(i).Position;
                pop_GA(i).Best.Cost = pop_GA(i).Cost;
            end
            if pop_GA(i).Best.Cost < GlobalBest_GA.Cost
                GlobalBest_GA = pop_GA(i).Best;
            end
        end
    end
    BestCost_GA(it) = GlobalBest_GA.Cost;
    disp(['GA Iteration ' num2str(it) ': Best Cost = ' num2str(BestCost_GA(it))]);
end

%% Plot Convergence Curve
figure;
plot(BestCost_GA, 'LineWidth', 2);
xlabel('Iteration');
ylabel('Best Cost');
legend('GA','Location','best');
title('Genetic Algorithm Convergence');
grid on;

%% Display Best Solution and Plot
BestPosition_GA = SphericalToCart(GlobalBest_GA.Position, model);
disp('Best solution from GA:');
disp(BestPosition_GA);
smooth = 0.95;
PlotSolution(BestPosition_GA, model, smooth);

%% Tournament Selection Function
function selected = TournamentSelection(pop, tournamentSize)
    n = numel(pop);
    indices = randi(n, [1 tournamentSize]);
    selected = pop(indices(1));
    for k = 2:tournamentSize
        if pop(indices(k)).Cost < selected.Cost
            selected = pop(indices(k));
        end
    end
end
