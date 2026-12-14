clc;
clear;
close all;

%% Problem Definition
model = CreateModel();
if exist('original_model.mat','file')==2
    loadedOriginal = load('original_model.mat','original_model');
    if isfield(loadedOriginal,'original_model') && isstruct(loadedOriginal.original_model)
        requiredFields = {'n','xmin','xmax','ymin','ymax','zmin','zmax','start','end'};
        if all(isfield(loadedOriginal.original_model,requiredFields))
            model = loadedOriginal.original_model;
        end
    end
end
CostFunction = @(x) MyCost(x,model);

nVar = model.n;
VarSize = [1 nVar];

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

dirVector = model.end-model.start;
phi0 = atan2(dirVector(2),dirVector(1));
VarMin.phi = phi0-AngleRange;
VarMax.phi = phi0+AngleRange;

alpha = 0.5;
VelMax.r = alpha*(VarMax.r-VarMin.r);
VelMin.r = -VelMax.r;
VelMax.psi = alpha*(VarMax.psi-VarMin.psi);
VelMin.psi = -VelMax.psi;
VelMax.phi = alpha*(VarMax.phi-VarMin.phi);
VelMin.phi = -VelMax.phi;

%% TAMOPSO Parameters
MaxIt = 200;
nPop = 200;
nArchive = 200;
NumRuns = 30;

nObjectives = 3;
ReferenceResolution = 10;
ReferenceVectors = GenerateReferenceVectors(nObjectives,ReferenceResolution);

DecayBeta = 0.8;
PauseCoefficientA = 0.5;
RepulsionCoefficientB = 0.8;
RepulsionCoefficientC = 0.1;
ConvergenceCoefficient = 1.5;
LocalMutationScale = 0.1;
LevyBeta = 1.5;
GridDivisions = 49;
GridExtension = 0.05;
NearestNeighbors = 2;

% Decision-space vectors
[LowerBound,UpperBound,VelocityLowerBound,VelocityUpperBound] = ...
    BuildDecisionBounds(VarMin,VarMax,VelMin,VelMax);
DecisionRange = UpperBound-LowerBound;
DecisionRange(DecisionRange<=eps) = 1;

%% Independent Experimental Runs
RunResults = repmat(struct( ...
    'BestPosition',[], ...
    'BestObjectives',[], ...
    'BestPath',[], ...
    'Archive',[], ...
    'BestScoreHistory',[], ...
    'ConvergenceIteration',MaxIt, ...
    'Runtime',0, ...
    'MemoryMB',0, ...
    'PathLength',0, ...
    'Smoothness',0, ...
    'MinimumObstacleClearance',Inf, ...
    'Success',true, ...
    'ArchiveDiversity',0),NumRuns,1);

for runIndex = 1:NumRuns
    fprintf('\n================ Run %d of %d ================\n',runIndex,NumRuns);
    runTimer = tic;

    [particle,GlobalArchive] = InitializeSwarm(nPop,nVar,VarSize, ...
        VarMin,VarMax,LowerBound,UpperBound,CostFunction,model,nArchive);

    BestScoreHistory = zeros(MaxIt,1);
    archiveGrowth = 0;
    archiveRemoval = 0;

    for it = 1:MaxIt
        % Rank and allocate particles into P_A, P_B and P_C.
        PopulationObjectives = ReshapeCosts(particle,nObjectives);
        [priorityScore,~,~,~] = ParticlePriority(PopulationObjectives,ReferenceVectors);
        [~,priorityOrder] = sort(priorityScore,'descend');

        nA = max(1,round(nPop/5));
        nC = max(1,round(nPop/5));
        nB = nPop-nA-nC;
        groupA = priorityOrder(1:nA);
        groupB = priorityOrder(nA+1:nA+nB);
        groupC = priorityOrder(nA+nB+1:end);

        rt = exp(-DecayBeta*it/MaxIt);
        NS = max(1,numel(GlobalArchive));
        gamma = exp(-((archiveRemoval+archiveGrowth)/NS)*(it/MaxIt));
        gamma = min(max(gamma,0),1);

        % P_A: local refinement with adaptive velocity pause.
        for q = 1:numel(groupA)
            i = groupA(q);
            guide = SelectGuide(GlobalArchive);
            x = PositionToVector(particle(i).Position);
            pbest = PositionToVector(particle(i).Best.Position);
            gbest = PositionToVector(guide.Position);

            if rand < gamma
                v = particle(i).Velocity;
            else
                r1 = rand(1,numel(x));
                v = rt*particle(i).Velocity + ...
                    PauseCoefficientA*r1.*(pbest-x) + ...
                    PauseCoefficientA*(gbest-x);
            end
            [particle(i).Position,particle(i).Velocity] = ...
                MoveParticle(x,v,LowerBound,UpperBound, ...
                VelocityLowerBound,VelocityUpperBound,nVar);
        end

        % P_B: global search with repulsion and adaptive deceleration.
        for q = 1:numel(groupB)
            i = groupB(q);
            guide = SelectGuide(GlobalArchive);
            x = PositionToVector(particle(i).Position);
            pbest = PositionToVector(particle(i).Best.Position);
            gbest = PositionToVector(guide.Position);
            r1 = rand(1,numel(x));
            RD = r1.*RepulsionCoefficientC.*(pbest-gbest);
            v = rt*particle(i).Velocity + ...
                RepulsionCoefficientB*r1.*(pbest-x) + ...
                RepulsionCoefficientB*(gbest-x) + rt*RD;
            [particle(i).Position,particle(i).Velocity] = ...
                MoveParticle(x,v,LowerBound,UpperBound, ...
                VelocityLowerBound,VelocityUpperBound,nVar);
        end

        % P_C: convergence-oriented search.
        for q = 1:numel(groupC)
            i = groupC(q);
            guide = SelectGuide(GlobalArchive);
            x = PositionToVector(particle(i).Position);
            gbest = PositionToVector(guide.Position);
            v = ConvergenceCoefficient*particle(i).Velocity + ...
                ConvergenceCoefficient*(gbest-x);
            [particle(i).Position,particle(i).Velocity] = ...
                MoveParticle(x,v,LowerBound,UpperBound, ...
                VelocityLowerBound,VelocityUpperBound,nVar);
        end

        % Adaptive dual-mode mutation: global Levy flight or local perturbation.
        X = zeros(nPop,numel(LowerBound));
        for i = 1:nPop
            X(i,:) = PositionToVector(particle(i).Position);
        end
        Xn = (X-LowerBound)./DecisionRange;
        for i = 1:nPop
            if rand > gamma
                candidates = randperm(nPop,2);
                Xn(i,:) = Xn(i,:) + LocalMutationScale*randn*(Xn(candidates(1),:)-Xn(candidates(2),:));
            else
                Xn(i,:) = Xn(i,:) + LevyFlightStep(numel(LowerBound),LevyBeta);
            end
            Xn(i,:) = min(max(Xn(i,:),0),1);
            xNew = LowerBound + Xn(i,:).*DecisionRange;
            particle(i).Position = VectorToPosition(xNew,nVar);
        end

        % Evaluate new positions and update individual bests by Pareto comparison.
        for i = 1:nPop
            [newCost,~,~] = EvaluateObjectives(particle(i).Position,CostFunction,model);
            particle(i).Cost = newCost;
            particle(i).Best = UpdatePersonalBest(particle(i).Best, ...
                particle(i).Position,newCost);
        end

        oldArchiveSize = numel(GlobalArchive);
        [GlobalArchive,archiveRemoval,archiveGrowth] = ...
            UpdateArchive(GlobalArchive,particle,nArchive, ...
            GridDivisions,GridExtension,NearestNeighbors);

        if isempty(GlobalArchive) || oldArchiveSize==0
            error('The external archive became empty. Check the objective function and bounds.');
        end
        BestScoreHistory(it) = BestCompromiseScore(ReshapeCosts(GlobalArchive,nObjectives));
        fprintf('Run %d | Iteration %d/%d | Archive size %d | Compromise score %.6g\n', ...
            runIndex,it,MaxIt,numel(GlobalArchive),BestScoreHistory(it));
    end

    runTime = toc(runTimer);
    ArchiveObjectives = ReshapeCosts(GlobalArchive,nObjectives);
    [bestIndex,~] = SelectCompromise(ArchiveObjectives);
    bestPosition = GlobalArchive(bestIndex).Position;
    [bestObjectives,bestCart,bestPath] = EvaluateObjectives(bestPosition,CostFunction,model);
    [minClearance,hasObstacleData] = MinimumObstacleClearance(bestPath,model);

    if ~hasObstacleData
        minClearance = Inf;
    end

    RunResults(runIndex).BestPosition = bestPosition;
    RunResults(runIndex).BestObjectives = bestObjectives;
    RunResults(runIndex).BestPath = bestCart;
    RunResults(runIndex).Archive = GlobalArchive;
    RunResults(runIndex).BestScoreHistory = BestScoreHistory;
    RunResults(runIndex).ConvergenceIteration = DetermineConvergenceIteration(BestScoreHistory);
    RunResults(runIndex).Runtime = runTime;
    RunResults(runIndex).MemoryMB = EstimateAlgorithmMemory(particle,GlobalArchive);
    RunResults(runIndex).PathLength = bestObjectives(2);
    RunResults(runIndex).Smoothness = bestObjectives(3);
    RunResults(runIndex).MinimumObstacleClearance = minClearance;
    RunResults(runIndex).Success = all(isfinite(bestObjectives));
    RunResults(runIndex).ArchiveDiversity = PairwiseDiversity(ArchiveObjectives);
end

%% Build an Empirical Reference Pareto Set from All Independent Runs
AllArchive = RunResults(1).Archive(:);
for runIndex = 2:NumRuns
    AllArchive = [AllArchive; RunResults(runIndex).Archive(:)]; %#ok<AGROW>
end
AllF = ReshapeCosts(AllArchive,nObjectives);
keep = NonDominatedMask(AllF);
EmpiricalReferenceArchive = AllArchive(keep);
ReferenceF = ReshapeCosts(EmpiricalReferenceArchive,nObjectives);

ObjectiveMinimum = min(ReferenceF,[],1);
ObjectiveMaximum = max(ReferenceF,[],1);
ObjectiveScale = ObjectiveMaximum-ObjectiveMinimum;
ObjectiveScale(ObjectiveScale<=eps) = 1;
ReferenceFn = (ReferenceF-ObjectiveMinimum)./ObjectiveScale;
HVReferencePoint = 1.1*ones(1,nObjectives);

RunNumber = (1:NumRuns)';
BestCost = zeros(NumRuns,1);
BestPathLength = zeros(NumRuns,1);
BestSmoothness = zeros(NumRuns,1);
MeanConvergenceIterations = zeros(NumRuns,1);
Hypervolume = zeros(NumRuns,1);
EmpiricalIGD = zeros(NumRuns,1);
ArchiveDiversity = zeros(NumRuns,1);
RuntimeSeconds = zeros(NumRuns,1);
MemoryMB = zeros(NumRuns,1);
MinimumObstacleClearance = zeros(NumRuns,1);
Success = false(NumRuns,1);

for runIndex = 1:NumRuns
    F = ReshapeCosts(RunResults(runIndex).Archive,nObjectives);
    Fn = (F-ObjectiveMinimum)./ObjectiveScale;
    Hypervolume(runIndex) = Hypervolume3D(Fn,HVReferencePoint);
    EmpiricalIGD(runIndex) = CalculateIGD(ReferenceFn,Fn);
    BestCost(runIndex) = RunResults(runIndex).BestObjectives(1);
    BestPathLength(runIndex) = RunResults(runIndex).BestObjectives(2);
    BestSmoothness(runIndex) = RunResults(runIndex).BestObjectives(3);
    MeanConvergenceIterations(runIndex) = RunResults(runIndex).ConvergenceIteration;
    ArchiveDiversity(runIndex) = PairwiseDiversity(Fn);
    RuntimeSeconds(runIndex) = RunResults(runIndex).Runtime;
    MemoryMB(runIndex) = RunResults(runIndex).MemoryMB;
    MinimumObstacleClearance(runIndex) = RunResults(runIndex).MinimumObstacleClearance;
    Success(runIndex) = RunResults(runIndex).Success;
end

%% Automatically Calculated Tables
RunResultsTable = table(RunNumber,BestCost,BestPathLength,BestSmoothness, ...
    MeanConvergenceIterations,Hypervolume,EmpiricalIGD,ArchiveDiversity, ...
    RuntimeSeconds,MemoryMB,MinimumObstacleClearance,Success);

Configuration = "Full TAMOPSO";
FinalBestCost = mean(BestCost);
MeanConvergenceIter = mean(MeanConvergenceIterations);
ArchiveDiversityIndex = mean(ArchiveDiversity);
MeanHV = mean(Hypervolume);
MeanEmpiricalIGD = mean(EmpiricalIGD);
Rank = 1;
ImprovementOverBaseline = "Not applicable: no comparator run";
ConvergenceStabilityIndex = 1/(1+std(BestCost)/max(abs(mean(BestCost)),eps));
ConfigurationComparisonTable = table(Configuration,Rank,FinalBestCost, ...
    MeanConvergenceIter,ArchiveDiversityIndex,MeanHV,MeanEmpiricalIGD, ...
    ConvergenceStabilityIndex,ImprovementOverBaseline);

Metric = ["Objective 1: MyCost";"Mean path length";"Mean path smoothness"; ...
    "Mean hypervolume";"Mean empirical IGD";"Mean archive diversity"; ...
    "Mean runtime (s)";"Mean algorithm memory estimate (MB)"; ...
    "Valid objective evaluation rate (%)";"Mean minimum obstacle clearance"];
Value = [mean(BestCost);mean(BestPathLength);mean(BestSmoothness); ...
    MeanHV;MeanEmpiricalIGD;ArchiveDiversityIndex;mean(RuntimeSeconds); ...
    mean(MemoryMB);100*mean(double(Success)); ...
    MeanFiniteOrInf(MinimumObstacleClearance)];
PerformanceTable = table(Metric,Value);

Parameter = ["MaxIt";"nPop";"nArchive";"NumRuns";"nObjectives"; ...
    "ReferenceResolution";"NumberOfReferenceVectors";"DecayBeta"; ...
    "PauseCoefficientA";"RepulsionCoefficientB";"RepulsionCoefficientC"; ...
    "ConvergenceCoefficient";"LocalMutationScale";"LevyBeta"; ...
    "GridDivisions";"GridExtension";"NearestNeighbors";"SubpopulationRatio"; ...
    "SignificanceLevel";"ModelDecisionVariables";"VelocityLimitFactor"; ...
    "AngleRangeRadians";"ObjectiveDefinitions";"AsymptoticComplexity"];
ParameterValue = [string(MaxIt);string(nPop);string(nArchive);string(NumRuns); ...
    string(nObjectives);string(ReferenceResolution);string(size(ReferenceVectors,1)); ...
    string(DecayBeta);string(PauseCoefficientA);string(RepulsionCoefficientB); ...
    string(RepulsionCoefficientC);string(ConvergenceCoefficient); ...
    string(LocalMutationScale);string(LevyBeta);string(GridDivisions); ...
    string(GridExtension);string(NearestNeighbors);"1:3:1";"0.05"; ...
    string(nVar);string(alpha);string(AngleRange); ...
    "[MyCost, Cartesian path length, mean squared turning angle]"; ...
    "O(MaxIt*(nPop^2*M + nPop*S*M + nArchive^2*M + nPop*D))"];
ParameterTable = table(Parameter,ParameterValue);

FinalParetoArchiveTable = array2table(ReferenceF, ...
    'VariableNames',{'MyCost','PathLength','PathSmoothness'});

StatisticalComparison = "Not applicable: a single algorithm configuration was evaluated";
SignificanceLevel = 0.05;
StatisticalSummaryTable = table(StatisticalComparison,SignificanceLevel);

RobustnessMetric = ["Standard deviation: MyCost";"Standard deviation: path length"; ...
    "Standard deviation: path smoothness";"Standard deviation: hypervolume"; ...
    "Standard deviation: empirical IGD";"Standard deviation: convergence iteration"; ...
    "Standard deviation: runtime (s)";"Mean archive diversity"];
RobustnessValue = [std(BestCost);std(BestPathLength);std(BestSmoothness); ...
    std(Hypervolume);std(EmpiricalIGD);std(MeanConvergenceIterations); ...
    std(RuntimeSeconds);mean(ArchiveDiversity)];
RobustnessTable = table(RobustnessMetric,RobustnessValue);

ModelDependentMetric = ["Physical energy consumption";"True-front IGD"; ...
    "Pairwise p-value";"Improvement over baseline";"Obstacle clearance geometry"; ...
    "Collision-free path success rate"];
ModelDependentStatus = [ ...
    "Requires vehicle mass, propulsion/power and speed or time model"; ...
    "Reported as empirical IGD against the pooled non-dominated set from these runs"; ...
    "Not applicable until a second algorithm/configuration is run"; ...
    "Not applicable until a baseline algorithm/configuration is run"; ...
    "Calculated only when model.obstacles is center/radius or N-by-4 [x y z radius]"; ...
    "Requires a recognized obstacle geometry and the model's feasibility threshold"];
ModelDependentMetricsTable = table(ModelDependentMetric,ModelDependentStatus);

%% Display All Tables
fprintf('\n================ PARAMETER TABLE ================\n');
disp(ParameterTable);
fprintf('\n================ RUN RESULTS ================\n');
disp(RunResultsTable);
fprintf('\n================ CONFIGURATION COMPARISON ================\n');
disp(ConfigurationComparisonTable);
fprintf('\n================ PERFORMANCE METRICS ================\n');
disp(PerformanceTable);
fprintf('\n================ ROBUSTNESS METRICS ================\n');
disp(RobustnessTable);
fprintf('\n================ STATISTICAL SUMMARY ================\n');
disp(StatisticalSummaryTable);
fprintf('\n================ MODEL-DEPENDENT METRICS ================\n');
disp(ModelDependentMetricsTable);
fprintf('\n================ EMPIRICAL PARETO ARCHIVE ================\n');
disp(FinalParetoArchiveTable);

fprintf('\nMean final MyCost: %.8g\n',mean(BestCost));
fprintf('Mean path length: %.8g\n',mean(BestPathLength));
fprintf('Mean path smoothness: %.8g\n',mean(BestSmoothness));
fprintf('Mean convergence iteration: %.4f\n',mean(MeanConvergenceIterations));
fprintf('Mean hypervolume: %.8g\n',MeanHV);
fprintf('Mean empirical IGD: %.8g\n',MeanEmpiricalIGD);
fprintf('Success rate: %.2f %%\n',100*mean(double(Success)));
fprintf('Mean runtime: %.4f seconds\n',mean(RuntimeSeconds));

%% Save Tables
writetable(ParameterTable,'TAMOPSO_Parameters.csv');
writetable(RunResultsTable,'TAMOPSO_RunResults.csv');
writetable(ConfigurationComparisonTable,'TAMOPSO_ConfigurationComparison.csv');
writetable(PerformanceTable,'TAMOPSO_Performance.csv');
writetable(StatisticalSummaryTable,'TAMOPSO_StatisticalSummary.csv');
writetable(RobustnessTable,'TAMOPSO_Robustness.csv');
writetable(ModelDependentMetricsTable,'TAMOPSO_ModelDependentMetrics.csv');
writetable(FinalParetoArchiveTable,'TAMOPSO_EmpiricalParetoArchive.csv');

%% Plots
figure;
HistoryMatrix = cat(2,RunResults.BestScoreHistory);
plot(mean(HistoryMatrix,2),'LineWidth',2);
xlabel('Iteration');
ylabel('Mean normalized compromise score');
title('TAMOPSO convergence');
grid on;

figure;
scatter3(ReferenceF(:,1),ReferenceF(:,2),ReferenceF(:,3),24,'filled');
xlabel('MyCost');
ylabel('Path length');
zlabel('Path smoothness');
title('Empirical non-dominated archive');
grid on;

% Plot the compromise path from the run with the lowest first objective.
[~,bestRunIndex] = min(BestCost);
BestPosition = RunResults(bestRunIndex).BestPosition;
BestPos = SphericalToCart(BestPosition,model);
if exist('PlotSolution','file')==2
    PlotSolution(BestPos,model,0.95);
end

%% Local Functions
function [particle,archive] = InitializeSwarm(nPop,nVar,VarSize,VarMin,VarMax, ...
    LowerBound,UpperBound,CostFunction,model,nArchive)
    template.Position = [];
    template.Velocity = zeros(1,numel(LowerBound));
    template.Cost = zeros(1,3);
    template.Best.Position = [];
    template.Best.Cost = zeros(1,3);
    particle = repmat(template,nPop,1);
    archive = struct([]);

    for i = 1:nPop
        particle(i).Position = CreateRandomSolution(VarSize,VarMin,VarMax);
        x = PositionToVector(particle(i).Position);
        x = min(max(x,LowerBound),UpperBound);
        particle(i).Position = VectorToPosition(x,nVar);
        particle(i).Velocity = zeros(size(x));
        [particle(i).Cost,~,~] = EvaluateObjectives(particle(i).Position,CostFunction,model);
        particle(i).Best.Position = particle(i).Position;
        particle(i).Best.Cost = particle(i).Cost;
    end
    [archive,~,~] = UpdateArchive(archive,particle,nArchive,49,0.05,2);
end

function [cost,cart,path] = EvaluateObjectives(position,CostFunction,model)
    cart = SphericalToCart(position,model);
    baseCost = CostFunction(cart);
    if ~isnumeric(baseCost) || ~isscalar(baseCost) || ~isfinite(baseCost)
        error('MyCost must return one finite numeric scalar for every candidate path.');
    end
    path = CartToPathMatrix(cart,model);
    pathLength = CalculatePathLength(path);
    pathSmoothness = CalculatePathSmoothness(path);
    cost = [double(baseCost),pathLength,pathSmoothness];
    if any(~isfinite(cost))
        error('A non-finite objective was produced. Check MyCost and the path conversion.');
    end
end

function path = CartToPathMatrix(cart,model)
    if isstruct(cart) && all(isfield(cart,{'x','y','z'}))
        path = [cart.x(:),cart.y(:),cart.z(:)];
    elseif isnumeric(cart) && ismatrix(cart) && size(cart,2)==3
        path = cart;
    elseif isnumeric(cart) && ismatrix(cart) && size(cart,1)==3
        path = cart.';
    else
        error(['SphericalToCart must return an N-by-3 or 3-by-N numeric path, ', ...
            'or a structure containing x, y and z fields.']);
    end
    startPoint = reshape(model.start,1,3);
    endPoint = reshape(model.end,1,3);
    if isempty(path) || norm(path(1,:)-startPoint)>1e-9
        path = [startPoint;path];
    end
    if norm(path(end,:)-endPoint)>1e-9
        path = [path;endPoint];
    end
end

function L = CalculatePathLength(path)
    if size(path,1)<2
        L = 0;
        return;
    end
    segment = diff(path,1,1);
    L = sum(sqrt(sum(segment.^2,2)));
end

function S = CalculatePathSmoothness(path)
    if size(path,1)<3
        S = 0;
        return;
    end
    segment = diff(path,1,1);
    segmentNorm = sqrt(sum(segment.^2,2));
    valid = segmentNorm(1:end-1)>eps & segmentNorm(2:end)>eps;
    if ~any(valid)
        S = 0;
        return;
    end
    a = segment(1:end-1,:);
    b = segment(2:end,:);
    cosine = sum(a.*b,2)./max(segmentNorm(1:end-1).*segmentNorm(2:end),eps);
    angle = acos(min(max(cosine,-1),1));
    S = mean(angle(valid).^2);
end

function [clearance,available] = MinimumObstacleClearance(path,model)
    clearance = Inf;
    available = false;
    centers = [];
    radii = [];

    if isfield(model,'obstacles')
        obs = model.obstacles;
        if isstruct(obs) && isfield(obs,'center') && isfield(obs,'radius')
            centers = obs.center;
            radii = obs.radius;
        elseif isnumeric(obs) && size(obs,2)>=4
            centers = obs(:,1:3);
            radii = obs(:,4);
        end
    end
    if ~isempty(centers) && size(centers,2)==3
        radii = radii(:);
        if isscalar(radii)
            radii = repmat(radii,size(centers,1),1);
        end
        if numel(radii)==size(centers,1)
            allDistances = zeros(size(path,1),size(centers,1));
            for j = 1:size(centers,1)
                allDistances(:,j) = sqrt(sum((path-centers(j,:)).^2,2))-radii(j);
            end
            clearance = min(allDistances(:));
            available = true;
        end
    end
end

function [lb,ub,vlb,vub] = BuildDecisionBounds(VarMin,VarMax,VelMin,VelMax)
    lb = [VarMin.r(:);VarMin.psi(:);VarMin.phi(:)]';
    ub = [VarMax.r(:);VarMax.psi(:);VarMax.phi(:)]';
    vlb = [VelMin.r(:);VelMin.psi(:);VelMin.phi(:)]';
    vub = [VelMax.r(:);VelMax.psi(:);VelMax.phi(:)]';
end

function x = PositionToVector(position)
    x = [position.r(:);position.psi(:);position.phi(:)]';
end

function position = VectorToPosition(x,nVar)
    position.r = reshape(x(1:nVar),1,[]);
    position.psi = reshape(x(nVar+1:2*nVar),1,[]);
    position.phi = reshape(x(2*nVar+1:3*nVar),1,[]);
end

function [position,velocity] = MoveParticle(x,velocity,lb,ub,vlb,vub,nVar)
    velocity = min(max(velocity,vlb),vub);
    x = x+velocity;
    x = min(max(x,lb),ub);
    position = VectorToPosition(x,nVar);
end

function guide = SelectGuide(archive)
    if isempty(archive)
        error('The external archive is empty.');
    end
    guide = archive(randi(numel(archive)));
end

function [score,angleScore,fitnessScore,uniformity] = ParticlePriority(F,referenceVectors)
    N = size(F,1);
    Fn = NormalizeObjectives(F);
    normF = sqrt(sum(Fn.^2,2));
    cosine = (Fn*referenceVectors')./max(normF,eps);
    cosine = min(max(cosine,-1),1);
    angles = min(acos(cosine),[],2);
    [~,orderAngle] = sort(angles,'ascend');
    angleRank = zeros(N,1);
    angleRank(orderAngle) = (1:N)';
    angleScore = 1-(angleRank-1)/max(1,N-1);

    paretoRank = ParetoRanks(F);
    maxRank = max(paretoRank);
    fitnessScore = 1-(paretoRank-1)/max(1,maxRank-1);

    uniformity = PairwiseDiversity(Fn);
    score = uniformity*angleScore+(1-uniformity)*fitnessScore;
end

function Fn = NormalizeObjectives(F)
    fmin = min(F,[],1);
    span = max(F,[],1)-fmin;
    span(span<=eps) = 1;
    Fn = (F-fmin)./span;
end

function d = PairwiseDiversity(F)
    N = size(F,1);
    if N<2
        d = 0;
        return;
    end
    total = 0;
    count = 0;
    for i = 1:N-1
        delta = F(i+1:end,:)-F(i,:);
        total = total+sum(sqrt(sum(delta.^2,2)));
        count = count+N-i;
    end
    denominator = norm(max(F,[],1)-min(F,[],1));
    if denominator<=eps
        d = 0;
    else
        d = (total/count)/denominator;
    end
end

function ranks = ParetoRanks(F)
    N = size(F,1);
    lessEqual = true(N,N,size(F,2));
    strictlyLess = false(N,N,size(F,2));
    for m = 1:size(F,2)
        lessEqual(:,:,m) = F(:,m)<=F(:,m)';
        strictlyLess(:,:,m) = F(:,m)<F(:,m)';
    end
    dominates = all(lessEqual,3) & any(strictlyLess,3);
    dominationCount = sum(dominates,1)';
    ranks = zeros(N,1);
    level = 1;
    while any(ranks==0)
        front = find(ranks==0 & dominationCount==0);
        if isempty(front)
            front = find(ranks==0,1,'first');
        end
        ranks(front) = level;
        for q = 1:numel(front)
            dominationCount = dominationCount-dominates(front(q),:)';
        end
        level = level+1;
    end
end

function keep = NonDominatedMask(F)
    ranks = ParetoRanks(F);
    keep = ranks==1;
end

function [archive,removedCount,addedCount] = UpdateArchive(archive,candidates,maxSize,nGrid,extension,kNN)
    oldCount = numel(archive);
    if oldCount==0
        combined = candidates(:);
        isOld = false(numel(candidates),1);
    else
        combined = [archive(:);candidates(:)];
        isOld = [true(oldCount,1);false(numel(candidates),1)];
    end
    F = ReshapeCosts(combined,size(combined(1).Cost,2));
    nd = NonDominatedMask(F);
    combined = combined(nd);
    isOld = isOld(nd);

    if numel(combined)>maxSize
        [keep,~] = ReduceArchiveByUniformity(combined,maxSize,nGrid,extension,kNN);
        combined = combined(keep);
        isOld = isOld(keep);
    end
    archive = combined;
    removedCount = oldCount-sum(isOld);
    addedCount = sum(~isOld);
end

function [keep,uniformityIndex] = ReduceArchiveByUniformity(archive,maxSize,nGrid,extension,kNN)
    F = ReshapeCosts(archive,size(archive(1).Cost,2));
    N = size(F,1);
    lower = min(F,[],1);
    upper = max(F,[],1);
    span = upper-lower;
    pad = extension*span;
    pad(span<=eps) = extension;
    lowerExt = lower-pad;
    upperExt = upper+pad;
    gridWidth = (upperExt-lowerExt)/nGrid;
    gridWidth(gridWidth<=eps) = 1;
    gridIndex = floor((F-lowerExt)./gridWidth)+1;
    gridIndex = min(max(gridIndex,1),nGrid);
    [~,~,cellID] = unique(gridIndex,'rows');
    density = accumarray(cellID,1);

    uniformityIndex = LocalUniformityIndex(F,kNN);
    boundary = false(N,1);
    for m = 1:size(F,2)
        boundary = boundary | F(:,m)==min(F(:,m)) | F(:,m)==max(F(:,m));
    end

    keep = true(N,1);
    while sum(keep)>maxSize
        active = find(keep);
        [~,~,activeCell] = unique(gridIndex(active,:),'rows');
        activeDensity = accumarray(activeCell,1);
        maxDensity = max(activeDensity);
        denseActive = active(activeCell==find(activeDensity==maxDensity,1,'first'));
        if isempty(denseActive)
            denseActive = active;
        end
        eligible = denseActive(~boundary(denseActive));
        if isempty(eligible)
            eligible = denseActive;
        end
        [~,worst] = min(uniformityIndex(eligible));
        keep(eligible(worst)) = false;
    end
end

function mu = LocalUniformityIndex(F,kNN)
    N = size(F,1);
    if N<=1
        mu = ones(N,1);
        return;
    end
    Fn = NormalizeObjectives(F);
    D = zeros(N,N);
    for i = 1:N
        delta = Fn-Fn(i,:);
        D(i,:) = sqrt(sum(delta.^2,2));
    end
    globalScale = mean(std(Fn,0,1));
    if globalScale<=eps
        globalScale = 1;
    end
    mu = zeros(N,1);
    for i = 1:N
        distances = sort(D(i,D(i,:)>0),'ascend');
        if isempty(distances)
            localMean = 0;
        else
            kk = min(kNN,numel(distances));
            localMean = mean(distances(1:kk));
        end
        mu(i) = localMean/globalScale;
    end
end

function best = UpdatePersonalBest(best,currentPosition,currentCost)
    oldCost = best.Cost;
    currentDominates = all(currentCost<=oldCost) && any(currentCost<oldCost);
    oldDominates = all(oldCost<=currentCost) && any(oldCost<currentCost);
    if currentDominates
        best.Position = currentPosition;
        best.Cost = currentCost;
    elseif ~oldDominates
        currentNorm = norm(currentCost,2);
        oldNorm = norm(oldCost,2);
        if currentNorm<oldNorm || (abs(currentNorm-oldNorm)<=eps && rand<0.5)
            best.Position = currentPosition;
            best.Cost = currentCost;
        end
    end
end

function L = LevyFlightStep(n,beta)
    sigma = (gamma(1+beta)*sin(pi*beta/2)/(gamma((1+beta)/2)*beta*2^((beta-1)/2)))^(1/beta);
    u = sigma*randn(1,n);
    v = randn(1,n);
    L = u./max(abs(v),eps).^(1/beta);
    L(~isfinite(L)) = 0;
end

function refs = GenerateReferenceVectors(M,H)
    compositions = IntegerCompositions(H,M);
    refs = compositions/H;
    refs = refs./max(sqrt(sum(refs.^2,2)),eps);
end

function C = IntegerCompositions(total,k)
    if k==1
        C = total;
        return;
    end
    C = zeros(0,k);
    for first = 0:total
        tail = IntegerCompositions(total-first,k-1);
        C = [C;[repmat(first,size(tail,1),1),tail]]; %#ok<AGROW>
    end
end

function F = ReshapeCosts(population,nObjectives)
    if isempty(population)
        F = zeros(0,nObjectives);
        return;
    end
    F = reshape([population.Cost],nObjectives,[])';
end

function [idx,score] = SelectCompromise(F)
    Fn = NormalizeObjectives(F);
    [score,idx] = min(sqrt(sum(Fn.^2,2)));
end

function s = BestCompromiseScore(F)
    [~,s] = SelectCompromise(F);
end

function iteration = DetermineConvergenceIteration(history)
    finalValue = history(end);
    initialValue = history(1);
    tolerance = 0.01*max(abs(initialValue-finalValue),eps);
    threshold = finalValue+tolerance;
    iteration = find(history<=threshold,1,'first');
    if isempty(iteration)
        iteration = numel(history);
    end
end

function hv = Hypervolume3D(F,referencePoint)
    if isempty(F)
        hv = 0;
        return;
    end
    F = F(all(isfinite(F),2),:);
    F = F(all(F<referencePoint,2),:);
    if isempty(F)
        hv = 0;
        return;
    end
    F = F(NonDominatedMask(F),:);
    xs = unique(sort(F(:,1)));
    xs = [xs;referencePoint(1)];
    hv = 0;
    for i = 1:numel(xs)-1
        xLeft = xs(i);
        xRight = xs(i+1);
        if xRight<=xLeft
            continue;
        end
        active = F(F(:,1)<=xLeft,2:3);
        area = Hypervolume2D(active,referencePoint(2:3));
        hv = hv+(xRight-xLeft)*area;
    end
end

function area = Hypervolume2D(F,referencePoint)
    if isempty(F)
        area = 0;
        return;
    end
    F = F(all(F<referencePoint,2),:);
    if isempty(F)
        area = 0;
        return;
    end
    F = F(NonDominatedMask(F),:);
    ys = unique(sort(F(:,1)));
    ys = [ys;referencePoint(1)];
    area = 0;
    for i = 1:numel(ys)-1
        yLeft = ys(i);
        yRight = ys(i+1);
        if yRight<=yLeft
            continue;
        end
        active = F(F(:,1)<=yLeft,2);
        if ~isempty(active)
            area = area+(yRight-yLeft)*(referencePoint(2)-min(active));
        end
    end
end

function igd = CalculateIGD(referenceSet,approximationSet)
    if isempty(referenceSet) || isempty(approximationSet)
        igd = 0;
        return;
    end
    total = 0;
    for i = 1:size(referenceSet,1)
        delta = approximationSet-referenceSet(i,:);
        distances = sqrt(sum(delta.^2,2));
        total = total+min(distances);
    end
    igd = total/size(referenceSet,1);
end

% This is the memory footprint of the MATLAB particle/archive variables, not total process RAM.
function mb = EstimateAlgorithmMemory(particle,archive)
    p = whos('particle');
    a = whos('archive');
    mb = (p.bytes+a.bytes)/(1024^2);
end

function v = MeanFiniteOrInf(x)
    if any(isinf(x))
        v = Inf;
    else
        v = mean(x);
    end
end
