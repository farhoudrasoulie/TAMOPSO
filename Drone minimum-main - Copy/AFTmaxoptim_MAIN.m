clc; clear; close all;

%% Problem Definition
model        = CreateModel();
CostFunction = @(x) MyCost(x,model);
nVar         = model.n;
VarSize      = [1 nVar];

% Spherical‐to‐Cartesian variable bounds
VarMax.r   = 2*norm(model.start-model.end)/nVar;   VarMin.r   = 0;
AngleRange = pi/4;
VarMin.psi = -AngleRange;    VarMax.psi = AngleRange;
dirVect    = model.end - model.start;
phi0       = atan2(dirVect(2),dirVect(1));
VarMin.phi = phi0 - AngleRange;  VarMax.phi = phi0 + AngleRange;

%% Hybrid AFT–PSO Parameters
MaxIt    = 200;   % iterations
nPop     = 200;   % population
pAli0    = 0.4;   % initial Ali‑baba fraction
pAliF    = 0.1;   % final Ali‑baba fraction

wMax     = 0.9;   wMin = 0.4;    % inertia weight bounds
c1Max    = 2.5;   c1Min = 0.5;    % cognitive coeff bounds
c2Max    = 2.5;   c2Min = 0.5;    % social coeff bounds

alphaR0   = 0.2;   alphaRF = 0.02;   % AFT step‐size for r
alphaPsi0 = 0.2;   alphaPsiF = 0.02; % AFT step‐size for psi
alphaPhi0 = 0.2;   alphaPhiF = 0.02; % AFT step‐size for phi

%% Initialization
template.Position = struct('r',[],'psi',[],'phi',[]);
template.Cost     = [];
template.Vel      = struct('r',[],'psi',[],'phi',[]);
template.pBest    = template;

range.r   = VarMax.r - VarMin.r;
range.psi = VarMax.psi - VarMin.psi;
range.phi = VarMax.phi - VarMin.phi;

pop = repmat(template,nPop,1);
for i=1:nPop
    pop(i).Position = CreateRandomSolution(VarSize,VarMin,VarMax);
    pop(i).Cost     = CostFunction(SphericalToCart(pop(i).Position,model));
    pop(i).Vel.r    = zeros(VarSize); 
    pop(i).Vel.psi  = zeros(VarSize);
    pop(i).Vel.phi  = zeros(VarSize);
    pop(i).pBest    = pop(i);
end

[~,idx] = sort([pop.Cost]); pop = pop(idx);
gBest   = pop(1);
BestCost= zeros(MaxIt,1);

%% Main Loop
for it=1:MaxIt
    % adapt parameters linearly
    w    = wMax    - (wMax-wMin)*(it/MaxIt);
    c1   = c1Max   - (c1Max-c1Min)*(it/MaxIt);
    c2   = c2Min   + (c2Max-c2Min)*(it/MaxIt);
    pAli = pAli0   - (pAli0-pAliF)*(it/MaxIt);
    alpha.r   = alphaR0   - (alphaR0-alphaRF)*(it/MaxIt);
    alpha.psi = alphaPsi0 - (alphaPsi0-alphaPsiF)*(it/MaxIt);
    alpha.phi = alphaPhi0 - (alphaPhi0-alphaPhiF)*(it/MaxIt);
    
    % split into Ali and Thieves
    nAli      = ceil(pAli*nPop);
    [~,idx]   = sort([pop.Cost]); pop=pop(idx);
    gBest     = pop(1);
    Ali       = pop(1:nAli);
    Thieves   = pop(nAli+1:end);
    
    % AFT update on Ali
    for i=1:numel(Ali)
        % local Gaussian‐perturbation around gBest
        new.r   = gBest.Position.r   + randn(VarSize).* (range.r*alpha.r);
        new.psi = gBest.Position.psi + randn(VarSize).* (range.psi*alpha.psi);
        new.phi = gBest.Position.phi + randn(VarSize).* (range.phi*alpha.phi);
        % bound check
        new.r   = min(max(new.r,VarMin.r),VarMax.r);
        new.psi = min(max(new.psi,VarMin.psi),VarMax.psi);
        new.phi = min(max(new.phi,VarMin.phi),VarMax.phi);
        cost    = CostFunction(SphericalToCart(new,model));
        if cost<Ali(i).Cost
            Ali(i).Position= new; Ali(i).Cost=cost;
        end
        % update personal best
        if cost<Ali(i).pBest.Cost
            Ali(i).pBest.Position=new; Ali(i).pBest.Cost=cost;
        end
    end
    
    % PSO update on Thieves
    for j=1:numel(Thieves)
        % velocity
        Thieves(j).Vel.r   = w*Thieves(j).Vel.r   ...
                            + c1*rand(VarSize).*(Thieves(j).pBest.Position.r   - Thieves(j).Position.r) ...
                            + c2*rand(VarSize).*(gBest.Position.r   - Thieves(j).Position.r);
        Thieves(j).Vel.psi = w*Thieves(j).Vel.psi ...
                            + c1*rand(VarSize).*(Thieves(j).pBest.Position.psi - Thieves(j).Position.psi) ...
                            + c2*rand(VarSize).*(gBest.Position.psi - Thieves(j).Position.psi);
        Thieves(j).Vel.phi = w*Thieves(j).Vel.phi ...
                            + c1*rand(VarSize).*(Thieves(j).pBest.Position.phi - Thieves(j).Position.phi) ...
                            + c2*rand(VarSize).*(gBest.Position.phi - Thieves(j).Position.phi);
        % position
        new = Thieves(j).Position;
        new.r   = new.r   + Thieves(j).Vel.r;
        new.psi = new.psi + Thieves(j).Vel.psi;
        new.phi = new.phi + Thieves(j).Vel.phi;
        % bound check
        new.r   = min(max(new.r,VarMin.r),VarMax.r);
        new.psi = min(max(new.psi,VarMin.psi),VarMax.psi);
        new.phi = min(max(new.phi,VarMin.phi),VarMax.phi);
        cost    = CostFunction(SphericalToCart(new,model));
        Thieves(j).Position=new; Thieves(j).Cost=cost;
        % update personal best
        if cost<Thieves(j).pBest.Cost
            Thieves(j).pBest.Position=new; Thieves(j).pBest.Cost=cost;
        end
    end
    
    % recombine & update global best
    pop = [Ali; Thieves];
    [~,idx] = sort([pop.Cost]); pop=pop(idx);
    if pop(1).Cost<gBest.Cost
        gBest=pop(1);
    end
    BestCost(it)=gBest.Cost;
    disp(['Iter ' num2str(it) ': BestCost=' num2str(BestCost(it))]);
end

%% Results
BestSol = SphericalToCart(gBest.Position,model);
disp('Best solution:'); disp(BestSol);

PlotSolution(BestSol,model,0.95);
figure; plot(BestCost,'LineWidth',2); xlabel('Iter'); ylabel('Cost'); grid on;
