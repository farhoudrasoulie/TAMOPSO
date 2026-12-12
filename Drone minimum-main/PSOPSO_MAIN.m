clc;
clear;
close all;

%% Problem Definition
model = CreateModel();             % Create search map and parameters
CostFunction = @(x) MyCost(x, model);  % Cost Function

nVar = model.n;                    % Number of Decision Variables (search dimension)
VarSize = [1 nVar];                % Size of Decision Variables Matrix

% Bounds for spherical decision variables (r, psi, phi)
VarMin.r   = 0;
VarMax.r   = 2*norm(model.start-model.end)/nVar;
AngleRange = pi/4;
VarMin.psi = -AngleRange;
VarMax.psi = AngleRange;
dirVector = model.end - model.start;
phi0 = atan2(dirVector(2),dirVector(1));
VarMin.phi = phi0 - AngleRange;
VarMax.phi = phi0 + AngleRange;

decFields = fieldnames(VarMin);    % decision variable fields

%% PSO Parameters
MaxIt = 200;       % Maximum Number of Iterations
nPop  = 500;       % Population Size
w     = 0.7;         % Inertia Weight
wdamp = 0.98;      % Inertia Weight Damping Ratio
c1    = 1.5;       % Personal Learning Coefficient
c2    = 1.5;       % Global Learning Coefficient
alpha = 0.9;       % Velocity scaling factor

% Velocity bounds for each decision field
for f = 1:numel(decFields)
    fld = decFields{f};
    VelMax.(fld) = alpha*(VarMax.(fld) - VarMin.(fld));
    VelMin.(fld) = -VelMax.(fld);
end

% Preallocate
BestCost_PSO = zeros(MaxIt,1);
empty_particle.Position = [];
empty_particle.Velocity = [];
empty_particle.Cost = [];
empty_particle.Best = [];
particle = repmat(empty_particle, nPop, 1);
GlobalBest.Cost = inf;

%% Initialization
disp('PSO: Initialising population...');
for i = 1:nPop
    sol = CreateRandomSolution(VarSize, VarMin, VarMax);  % struct with r,psi,phi
    particle(i).Position = sol;
    % Initialize velocities
    for f = 1:numel(decFields)
        fld = decFields{f};
        particle(i).Velocity.(fld) = zeros(VarSize);
    end
    % Evaluate
    particle(i).Cost = CostFunction(SphericalToCart(sol, model));
    particle(i).Best = particle(i);
    if particle(i).Cost < GlobalBest.Cost
        GlobalBest = particle(i);
    end
end

%% PSO Main Loop
for it = 1:MaxIt
    for i = 1:nPop
        for f = 1:numel(decFields)
            fld = decFields{f};
            v = particle(i).Velocity.(fld);
            p = particle(i).Position.(fld);
            pb = particle(i).Best.Position.(fld);
            gb = GlobalBest.Position.(fld);
            v = w*v + c1*rand(VarSize).*(pb - p) + c2*rand(VarSize).*(gb - p);
            v = max(min(v, VelMax.(fld)), VelMin.(fld));
            p = p + v;
            p = max(min(p, VarMax.(fld)), VarMin.(fld));
            particle(i).Velocity.(fld) = v;
            particle(i).Position.(fld) = p;
        end
        particle(i).Cost = CostFunction(SphericalToCart(particle(i).Position, model));
        if particle(i).Cost < particle(i).Best.Cost
            particle(i).Best = particle(i);
            if particle(i).Best.Cost < GlobalBest.Cost
                GlobalBest = particle(i).Best;
            end
        end
    end
    BestCost_PSO(it) = GlobalBest.Cost;
    w = w * wdamp;
    disp(['PSO Iteration ' num2str(it) ': Best Cost = ' num2str(BestCost_PSO(it))]);
end

%% Plot Convergence
figure;
plot(BestCost_PSO, 'LineWidth', 2);
xlabel('Iteration'); ylabel('Best Cost');
legend('PSO','Location','best'); title('PSO Convergence'); grid on;

%% Display and Plot Best Solution
BestPosition = SphericalToCart(GlobalBest.Position, model);
disp('Best solution from PSO:'); disp(BestPosition);
PlotSolution(BestPosition, model, 0.95);
