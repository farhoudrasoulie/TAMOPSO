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

%% ACA Parameters
MaxIt = 200;       % Maximum Number of Iterations
nPop  = 500;       % Population Size
pFollow = 0.9;     % Probability to follow global best (exploitation)
aACA    = 1.5;     % Step size toward best
delta0  = 1.5;     % Initial exploration amplitude

% Prepare storage for convergence curve
BestCost_ACA = zeros(MaxIt,1);

% Initialize ACA Population
empty_particle.Position = [];
empty_particle.Cost = [];
empty_particle.Best.Position = [];
empty_particle.Best.Cost = [];
pop_ACA = repmat(empty_particle, nPop, 1);
GlobalBest_ACA.Cost = inf;
isInit = false;
while ~isInit
    disp('ACA: Initialising population...');
    for i = 1:nPop
        pop_ACA(i).Position = CreateRandomSolution(VarSize, VarMin, VarMax);
        pop_ACA(i).Cost = CostFunction(SphericalToCart(pop_ACA(i).Position, model));
        pop_ACA(i).Best.Position = pop_ACA(i).Position;
        pop_ACA(i).Best.Cost = pop_ACA(i).Cost;
        if pop_ACA(i).Best.Cost < GlobalBest_ACA.Cost
            GlobalBest_ACA = pop_ACA(i).Best;
            isInit = true;
        end
    end
end

% ACA Main Loop
for it = 1:MaxIt
    % Decrease exploration amplitude over iterations
    delta = delta0 * (1 - it/MaxIt);
    for i = 1:nPop
        newPos = pop_ACA(i).Position;
        fields = fieldnames(newPos);
        for f = 1:length(fields)
            field = fields{f};
            if rand < pFollow
                % Follow the global best
                newPos.(field) = newPos.(field) + aACA * rand * (GlobalBest_ACA.Position.(field) - newPos.(field));
            else
                % Exploration: random perturbation
                range = VarMax.(field) - VarMin.(field);
                newPos.(field) = newPos.(field) + delta*(rand-0.5)*range;
            end
            % Enforce bounds
            newPos.(field) = max(newPos.(field), VarMin.(field));
            newPos.(field) = min(newPos.(field), VarMax.(field));
        end
        newCost = CostFunction(SphericalToCart(newPos, model));
        if newCost < pop_ACA(i).Cost
            pop_ACA(i).Position = newPos;
            pop_ACA(i).Cost = newCost;
            if newCost < pop_ACA(i).Best.Cost
                pop_ACA(i).Best.Position = newPos;
                pop_ACA(i).Best.Cost = newCost;
            end
            if newCost < GlobalBest_ACA.Cost
                GlobalBest_ACA = pop_ACA(i).Best;
            end
        end
    end
    BestCost_ACA(it) = GlobalBest_ACA.Cost;
    disp(['ACA Iteration ' num2str(it) ': Best Cost = ' num2str(BestCost_ACA(it))]);
end

%% Plot Convergence Curve
figure;
plot(BestCost_ACA, 'LineWidth', 2);
xlabel('Iteration');
ylabel('Best Cost');
legend('ACA','Location','best');
title('Ant Colony Algorithm Convergence');
grid on;

%% Display Best Solution and Plot
BestPosition_ACA = SphericalToCart(GlobalBest_ACA.Position, model);
disp('Best solution from ACA:');
disp(BestPosition_ACA);
smooth = 0.95;
PlotSolution(BestPosition_ACA, model, smooth);
