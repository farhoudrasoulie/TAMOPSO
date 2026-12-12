clc; clear; close all;

%% Problem Definition (unchanged)
model = CreateModel();
CostFunction = @(x) MyCost(x,model);
nVar = model.n; VarSize = [1 nVar];
VarMax.r = 2*norm(model.start-model.end)/nVar; VarMin.r = 0;
AngleRange = pi/4;
VarMin.psi = -AngleRange; VarMax.psi = AngleRange;
dirVector = model.end - model.start;
phi0 = atan2(dirVector(2),dirVector(1));
VarMin.phi = phi0 - AngleRange; VarMax.phi = phi0 + AngleRange;

%% ODO Parameters (unchanged)
MaxIt    = 20; nPop     = 500;
pOffense = 0.9; nOffense = ceil(pOffense*nPop);
nDefense = nPop - nOffense;

%% PSO Parameters (new)
w  = 0.6;          % inertia weight :contentReference[oaicite:6]{index=6}
c1 = 2.5;          % cognitive (personal) weight
c2 = 2.5;          % social (global) weight

%% Initialization
template.Position = struct('r',[],'psi',[],'phi',[]);
template.Cost     = [];
template.Velocity = struct('r',zeros(VarSize),'psi',zeros(VarSize),'phi',zeros(VarSize));  % PSO velocity
template.Best     = template;  % PSO personal best

% Initialize population with velocities and personal bests
pop = repmat(template, nPop, 1);
for i = 1:nPop
    pop(i).Position = CreateRandomSolution(VarSize, VarMin, VarMax);
    pop(i).Cost     = CostFunction(SphericalToCart(pop(i).Position,model));
    pop(i).Velocity = struct('r',zeros(VarSize),'psi',zeros(VarSize),'phi',zeros(VarSize));
    pop(i).Best.Position = pop(i).Position;
    pop(i).Best.Cost     = pop(i).Cost;
end

% Sort and record global best
[~, idx] = sort([pop.Cost]); pop = pop(idx);
GlobalBest = pop(1);
BestCost   = zeros(MaxIt,1);

% Precompute ranges (unchanged)
range.r   = VarMax.r   - VarMin.r;
range.psi = VarMax.psi - VarMin.psi;
range.phi = VarMax.phi - VarMin.phi;

%% Main Loop
for it = 1:MaxIt
    BestCost(it) = GlobalBest.Cost;

    % --- ODO Phases (unchanged) ---
    OffGroup = pop(1:nOffense);
    DefGroup = pop(nOffense+1:end);
    % (offensive and defensive updates here…)

    % Recombine after ODO
    pop = [OffGroup; DefGroup];

    % --- PSO Phase (new) ---
    for i = 1:nPop
        % velocity updates component‑wise
        % r-component
        pop(i).Velocity.r = w*pop(i).Velocity.r ...
            + c1*rand(VarSize).*(pop(i).Best.Position.r - pop(i).Position.r) ...
            + c2*rand(VarSize).*(GlobalBest.Position.r   - pop(i).Position.r);
        pop(i).Position.r = pop(i).Position.r + pop(i).Velocity.r;
        pop(i).Position.r = max(min(pop(i).Position.r,VarMax.r),VarMin.r);

        % psi-component
        pop(i).Velocity.psi = w*pop(i).Velocity.psi ...
            + c1*rand(VarSize).*(pop(i).Best.Position.psi - pop(i).Position.psi) ...
            + c2*rand(VarSize).*(GlobalBest.Position.psi   - pop(i).Position.psi);
        pop(i).Position.psi = pop(i).Position.psi + pop(i).Velocity.psi;
        pop(i).Position.psi = max(min(pop(i).Position.psi,VarMax.psi),VarMin.psi);

        % phi-component
        pop(i).Velocity.phi = w*pop(i).Velocity.phi ...
            + c1*rand(VarSize).*(pop(i).Best.Position.phi - pop(i).Position.phi) ...
            + c2*rand(VarSize).*(GlobalBest.Position.phi   - pop(i).Position.phi);
        pop(i).Position.phi = pop(i).Position.phi + pop(i).Velocity.phi;
        pop(i).Position.phi = max(min(pop(i).Position.phi,VarMax.phi),VarMin.phi);

        % evaluate new cost
        pop(i).Cost = CostFunction(SphericalToCart(pop(i).Position,model));

        % update personal best
        if pop(i).Cost < pop(i).Best.Cost
            pop(i).Best.Position = pop(i).Position;
            pop(i).Best.Cost     = pop(i).Cost;
        end
    end

    % Sort and update global best
    [~, idx] = sort([pop.Cost]); pop = pop(idx);
    if pop(1).Cost < GlobalBest.Cost
        GlobalBest = pop(1);
    end

    disp(['Iteration ' num2str(it) ': Best Cost = ' num2str(BestCost(it))]);
end

%% Results (unchanged)
BestSol = SphericalToCart(GlobalBest.Position,model);
PlotSolution(BestSol,model,0.95);
figure; plot(BestCost,'LineWidth',2); xlabel('Iteration'); ylabel('Best Cost'); grid on;
