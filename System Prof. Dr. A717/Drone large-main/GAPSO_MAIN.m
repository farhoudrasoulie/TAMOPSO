clc;
clear;
close all;

%% Problem Definition
model = CreateModel(); % Create search map and parameters
CostFunction = @(x) MyCost(x, model);    % Cost Function

nVar = model.n;       % Number of Decision Variables = search dimension of PSO = number of path nodes
VarSize = [1 nVar];   % Size of Decision Variables Matrix

% Lower and upper bounds for positions (Variables)
VarMin.x = model.xmin;
VarMax.x = model.xmax;
VarMin.y = model.ymin;
VarMax.y = model.ymax;
VarMin.z = model.zmin;
VarMax.z = model.zmax;

VarMax.r = 2*norm(model.start - model.end)/nVar;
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

% Lower and upper bounds of velocity
alpha = 0.5;
VelMax.r   = alpha * (VarMax.r - VarMin.r);
VelMin.r   = -VelMax.r;
VelMax.psi = alpha * (VarMax.psi - VarMin.psi);
VelMin.psi = -VelMax.psi;
VelMax.phi = alpha * (VarMax.phi - VarMin.phi);
VelMin.phi = -VelMax.phi;

%% PSO Parameters
MaxIt = 200;          % Maximum Number of Iterations
nPop = 500;           % Population Size (Swarm Size)
w = 0.5;                % Inertia Weight
wdamp = 0.9;         % Inertia Weight Damping Ratio
c1 = 1.5;             % Personal Learning Coefficient
c2 = 1.5;             % Global Learning Coefficient

%% GA Parameters (Hybridization)
GA_frequency = 10;    % Apply GA operators every 10 iterations
pCrossover = 0.8;     % Crossover probability
pMutation  = 0.1;     % Mutation probability (per gene)
tournamentSize = 3;   % Tournament size for selection
nOffspring = round(0.1 * nPop);   % Number of offspring to produce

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

% Initialization Loop (ensure at least one particle is feasible)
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
        
        % Evaluation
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

%% PSO Main Loop (with hybrid GA phase)
for it = 1:MaxIt
    
    % Update Best Cost Ever Found
    BestCost(it) = GlobalBest.Cost;
    
    for i = 1:nPop
        %% --- PSO Update for r ---
        % Update Velocity
        particle(i).Velocity.r = w * particle(i).Velocity.r ...
            + c1 * rand(VarSize) .* (particle(i).Best.Position.r - particle(i).Position.r) ...
            + c2 * rand(VarSize) .* (GlobalBest.Position.r - particle(i).Position.r);
        % Apply bounds to Velocity
        particle(i).Velocity.r = max(particle(i).Velocity.r, VelMin.r);
        particle(i).Velocity.r = min(particle(i).Velocity.r, VelMax.r);
        % Update Position
        particle(i).Position.r = particle(i).Position.r + particle(i).Velocity.r;
        % Velocity Mirroring and Position Bounds
        OutOfRange = (particle(i).Position.r < VarMin.r | particle(i).Position.r > VarMax.r);
        particle(i).Velocity.r(OutOfRange) = -particle(i).Velocity.r(OutOfRange);
        particle(i).Position.r = max(particle(i).Position.r, VarMin.r);
        particle(i).Position.r = min(particle(i).Position.r, VarMax.r);
        
        %% --- PSO Update for psi ---
        % Update Velocity
        particle(i).Velocity.psi = w * particle(i).Velocity.psi ...
            + c1 * rand(VarSize) .* (particle(i).Best.Position.psi - particle(i).Position.psi) ...
            + c2 * rand(VarSize) .* (GlobalBest.Position.psi - particle(i).Position.psi);
        % Apply bounds to Velocity
        particle(i).Velocity.psi = max(particle(i).Velocity.psi, VelMin.psi);
        particle(i).Velocity.psi = min(particle(i).Velocity.psi, VelMax.psi);
        % Update Position
        particle(i).Position.psi = particle(i).Position.psi + particle(i).Velocity.psi;
        % Velocity Mirroring and Position Bounds
        OutOfRange = (particle(i).Position.psi < VarMin.psi | particle(i).Position.psi > VarMax.psi);
        particle(i).Velocity.psi(OutOfRange) = -particle(i).Velocity.psi(OutOfRange);
        particle(i).Position.psi = max(particle(i).Position.psi, VarMin.psi);
        particle(i).Position.psi = min(particle(i).Position.psi, VarMax.psi);
        
        %% --- PSO Update for phi ---
        % Update Velocity
        particle(i).Velocity.phi = w * particle(i).Velocity.phi ...
            + c1 * rand(VarSize) .* (particle(i).Best.Position.phi - particle(i).Position.phi) ...
            + c2 * rand(VarSize) .* (GlobalBest.Position.phi - particle(i).Position.phi);
        % Apply bounds to Velocity
        particle(i).Velocity.phi = max(particle(i).Velocity.phi, VelMin.phi);
        particle(i).Velocity.phi = min(particle(i).Velocity.phi, VelMax.phi);
        % Update Position
        particle(i).Position.phi = particle(i).Position.phi + particle(i).Velocity.phi;
        % Velocity Mirroring and Position Bounds
        OutOfRange = (particle(i).Position.phi < VarMin.phi | particle(i).Position.phi > VarMax.phi);
        particle(i).Velocity.phi(OutOfRange) = -particle(i).Velocity.phi(OutOfRange);
        particle(i).Position.phi = max(particle(i).Position.phi, VarMin.phi);
        particle(i).Position.phi = min(particle(i).Position.phi, VarMax.phi);
        
        %% --- Evaluation and Update Personal/Global Best ---
        particle(i).Cost = CostFunction(SphericalToCart(particle(i).Position, model));
        
        if particle(i).Cost < particle(i).Best.Cost
            particle(i).Best.Position = particle(i).Position;
            particle(i).Best.Cost = particle(i).Cost;
            
            % Update Global Best
            if particle(i).Best.Cost < GlobalBest.Cost
                GlobalBest = particle(i).Best;
            end
        end
    end
    
    %% Hybrid GA Phase: every GA_frequency iterations
    if mod(it, GA_frequency) == 0
        offspring = repmat(empty_particle, nOffspring, 1);
        for j = 1:nOffspring
            % Selection using tournament selection
            parent1 = TournamentSelection(particle, tournamentSize);
            parent2 = TournamentSelection(particle, tournamentSize);
            
            % Crossover: arithmetic crossover on the position structure fields
            if rand < pCrossover
                child.Position = Crossover(parent1.Position, parent2.Position);
            else
                child.Position = parent1.Position;
            end
            
            % Optionally, inherit parent's velocity (or reset to zero)
            child.Velocity = parent1.Velocity;
            
            % Mutation: mutate the child's position
            child.Position = Mutation(child.Position, VarMin, VarMax, pMutation);
            
            % Evaluate offspring
            child.Cost = CostFunction(SphericalToCart(child.Position, model));
            child.Best.Position = child.Position;
            child.Best.Cost = child.Cost;
            
            offspring(j) = child;
        end
        
        % Replace worst-performing particles with the new offspring if they improve cost.
        % First, extract all current costs.
        costs = zeros(nPop, 1);
        for i = 1:nPop
            costs(i) = particle(i).Cost;
        end
        [~, sortedIndices] = sort(costs, 'ascend');  % best first
        
        % Also sort the offspring by cost (best offspring first)
        offspringCosts = [offspring.Cost]';
        [~, sortedOffspringIndices] = sort(offspringCosts, 'ascend');
        
        % Replace the worst individuals (from end of sortedIndices) with best offspring if they are better.
        for j = 1:nOffspring
            worstIndex = sortedIndices(end - j + 1);
            bestOff = offspring(sortedOffspringIndices(j));
            if bestOff.Cost < particle(worstIndex).Cost
                particle(worstIndex) = bestOff;
                % Update Global Best if needed
                if particle(worstIndex).Best.Cost < GlobalBest.Cost
                    GlobalBest = particle(worstIndex).Best;
                end
            end
        end
    end
    
    % Inertia Weight Damping
    w = w * wdamp;
    
    % Display Iteration Info
    disp(['Iteration ' num2str(it) ': Best Cost = ' num2str(BestCost(it))]);
end

%% Plot results
% Best solution
BestPosition = SphericalToCart(GlobalBest.Position, model);
disp("Best solution...");
disp(BestPosition);
smooth = 0.95;
PlotSolution(BestPosition, model, smooth);

% Plot Best Cost
figure;
plot(BestCost, 'LineWidth', 2);
xlabel('Iteration');
ylabel('Best Cost');
grid on;

%% --- Local Helper Functions for GA ---

function selected = TournamentSelection(particles, tournamentSize)
    % Select one particle from the population using tournament selection.
    n = numel(particles);
    indices = randi(n, [1, tournamentSize]);
    selected = particles(indices(1));
    for k = 2:tournamentSize
        if particles(indices(k)).Cost < selected.Cost
            selected = particles(indices(k));
        end
    end
end

function childPos = Crossover(pos1, pos2)
    % Perform arithmetic crossover for each field in the position structure.
    childPos = pos1;  % preinitialize
    fields = fieldnames(pos1);
    for f = 1:length(fields)
        field = fields{f};
        alpha = rand;
        childPos.(field) = alpha * pos1.(field) + (1 - alpha) * pos2.(field);
    end
end

function mutatedPos = Mutation(pos, VarMin, VarMax, pMutation)
    % Mutate each gene (each element in the fields) with probability pMutation.
    mutatedPos = pos;
    fields = fieldnames(pos);
    for f = 1:length(fields)
        field = fields{f};
        gene = pos.(field);
        for j = 1:numel(gene)
            if rand < pMutation
                range = VarMax.(field) - VarMin.(field);
                mutationAmount = 0.1 * range * (rand - 0.5);  % 10% of the range
                gene(j) = gene(j) + mutationAmount;
            end
        end
        % Ensure the gene remains within bounds
        gene = max(gene, VarMin.(field));
        gene = min(gene, VarMax.(field));
        mutatedPos.(field) = gene;
    end
end
