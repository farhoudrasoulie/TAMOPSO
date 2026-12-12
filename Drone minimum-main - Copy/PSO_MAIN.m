clc;
clear;
close all;

%% Problem Definition

model = CreateModel(); % Create search map and parameters

CostFunction = @(x) MyCost(x, model);    % Cost Function

nVar = model.n;       % Number of Decision Variables = searching dimension of PSO = number of path nodes
VarSize = [1 nVar];   % Size of Decision Variables Matrix

% Lower and Upper Bounds of particles (Variables)
VarMin.x = model.xmin;
VarMax.x = model.xmax;
VarMin.y = model.ymin;
VarMax.y = model.ymax;
VarMin.z = model.zmin;
VarMax.z = model.zmax;

VarMax.r = 2 * norm(model.start - model.end) / nVar;
VarMin.r = 0;

% Inclination (elevation)
AngleRange = pi/4; % Limit the angle range for better solutions
VarMin.psi = -AngleRange;
VarMax.psi = AngleRange;

% Azimuth 
% Determine the angle of vector connecting the start and end points
dirVector = model.end - model.start;
phi0 = atan2(dirVector(2), dirVector(1));
VarMin.phi = phi0 - AngleRange;
VarMax.phi = phi0 + AngleRange;

% Lower and Upper Bounds of velocity
alpha = 0.5;
VelMax.r   = alpha * (VarMax.r - VarMin.r);
VelMin.r   = -VelMax.r;
VelMax.psi = alpha * (VarMax.psi - VarMin.psi);
VelMin.psi = -VelMax.psi;
VelMax.phi = alpha * (VarMax.phi - VarMin.phi);
VelMin.phi = -VelMax.phi;

%% PSO Parameters
MaxIt = 20;          % Maximum Number of Iterations
nPop  = 500;          % Population Size (Swarm Size)

w     = 0.9;            % Inertia Weight
wdamp = 1;         % Inertia Weight Damping Ratio
c1    = 1.5;          % Personal Learning Coefficient
c2    = 1.5;          % Global Learning Coefficient

%% Initialization

% Create Empty Particle Structure
empty_particle.Position = [];
empty_particle.Velocity = [];
empty_particle.Cost = [];
empty_particle.Best.Position = [];
empty_particle.Best.Cost = [];

% Initialize Global Best
GlobalBest.Cost = inf; % Minimization problem

% Create an empty Particles Matrix, each particle is a solution (searching path)
particle = repmat(empty_particle, nPop, 1);

% Initialization Loop
isInit = false;
while (~isInit)
    disp("Initialising...");
    for i = 1:nPop

        % Initialize Position
        particle(i).Position = CreateRandomSolution(VarSize, VarMin, VarMax);

        % Initialize Velocity
        particle(i).Velocity.r   = zeros(VarSize);
        particle(i).Velocity.psi = zeros(VarSize);
        particle(i).Velocity.phi = zeros(VarSize);

        % Evaluation (convert from spherical to Cartesian coordinates)
        particle(i).Cost = CostFunction(SphericalToCart(particle(i).Position, model));

        % Update Personal Best
        particle(i).Best.Position = particle(i).Position;
        particle(i).Best.Cost = particle(i).Cost;

        % Update Global Best
        if particle(i).Best.Cost < GlobalBest.Cost
            GlobalBest = particle(i).Best;
            isInit = true;
        end
    end
end

% Array to Hold Best Cost Values at Each Iteration
BestCost = zeros(MaxIt, 1);

%% PSO Main Loop

for it = 1:MaxIt

    % Update Best Cost Ever Found
    BestCost(it) = GlobalBest.Cost;

    for i = 1:nPop          
        %% --- r Component ---
        % Update Velocity
        particle(i).Velocity.r = w * particle(i).Velocity.r ...
            + c1 * rand(VarSize) .* (particle(i).Best.Position.r - particle(i).Position.r) ...
            + c2 * rand(VarSize) .* (GlobalBest.Position.r - particle(i).Position.r);
        % Apply Velocity Bounds
        particle(i).Velocity.r = max(particle(i).Velocity.r, VelMin.r);
        particle(i).Velocity.r = min(particle(i).Velocity.r, VelMax.r);
        % Update Position
        particle(i).Position.r = particle(i).Position.r + particle(i).Velocity.r;
        % Velocity Mirroring (if position out of bounds, reverse velocity)
        OutOfTheRange = (particle(i).Position.r < VarMin.r | particle(i).Position.r > VarMax.r);
        particle(i).Velocity.r(OutOfTheRange) = -particle(i).Velocity.r(OutOfTheRange);
        % Enforce Position Bounds
        particle(i).Position.r = max(particle(i).Position.r, VarMin.r);
        particle(i).Position.r = min(particle(i).Position.r, VarMax.r);

        %% --- psi Component ---
        % Update Velocity
        particle(i).Velocity.psi = w * particle(i).Velocity.psi ...
            + c1 * rand(VarSize) .* (particle(i).Best.Position.psi - particle(i).Position.psi) ...
            + c2 * rand(VarSize) .* (GlobalBest.Position.psi - particle(i).Position.psi);
        % Apply Velocity Bounds
        particle(i).Velocity.psi = max(particle(i).Velocity.psi, VelMin.psi);
        particle(i).Velocity.psi = min(particle(i).Velocity.psi, VelMax.psi);
        % Update Position
        particle(i).Position.psi = particle(i).Position.psi + particle(i).Velocity.psi;
        % Velocity Mirroring
        OutOfTheRange = (particle(i).Position.psi < VarMin.psi | particle(i).Position.psi > VarMax.psi);
        particle(i).Velocity.psi(OutOfTheRange) = -particle(i).Velocity.psi(OutOfTheRange);
        % Enforce Position Bounds
        particle(i).Position.psi = max(particle(i).Position.psi, VarMin.psi);
        particle(i).Position.psi = min(particle(i).Position.psi, VarMax.psi);

        %% --- phi Component ---
        % Update Velocity
        particle(i).Velocity.phi = w * particle(i).Velocity.phi ...
            + c1 * rand(VarSize) .* (particle(i).Best.Position.phi - particle(i).Position.phi) ...
            + c2 * rand(VarSize) .* (GlobalBest.Position.phi - particle(i).Position.phi);
        % Apply Velocity Bounds
        particle(i).Velocity.phi = max(particle(i).Velocity.phi, VelMin.phi);
        particle(i).Velocity.phi = min(particle(i).Velocity.phi, VelMax.phi);
        % Update Position
        particle(i).Position.phi = particle(i).Position.phi + particle(i).Velocity.phi;
        % Velocity Mirroring
        OutOfTheRange = (particle(i).Position.phi < VarMin.phi | particle(i).Position.phi > VarMax.phi);
        particle(i).Velocity.phi(OutOfTheRange) = -particle(i).Velocity.phi(OutOfTheRange);
        % Enforce Position Bounds
        particle(i).Position.phi = max(particle(i).Position.phi, VarMin.phi);
        particle(i).Position.phi = min(particle(i).Position.phi, VarMax.phi);

        %% --- Evaluation and Update ---
        particle(i).Cost = CostFunction(SphericalToCart(particle(i).Position, model));

        % Update Personal Best if improvement is found
        if particle(i).Cost < particle(i).Best.Cost
            particle(i).Best.Position = particle(i).Position;
            particle(i).Best.Cost = particle(i).Cost;

            % Update Global Best if improved further
            if particle(i).Best.Cost < GlobalBest.Cost
                GlobalBest = particle(i).Best;
            end
        end
    end

    % Inertia Weight Damping
    w = w * wdamp;

    % Display Iteration Information
    disp(['Iteration ' num2str(it) ': Best Cost = ' num2str(BestCost(it))]);
end

%% Plot Results
% Best solution
BestPosition = SphericalToCart(GlobalBest.Position, model);
disp("Best solution...");
disp(BestPosition);
smooth = 0.95;
PlotSolution(BestPosition, model, smooth);

% Convergence Curve (Best Cost vs. Iteration)
figure;
plot(BestCost, 'LineWidth', 2);
xlabel('Iteration');
ylabel('Best Cost');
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
