% TAMOPSO: 30-run experimental evaluation and automatic reporting
% Original Full TAMOPSO equations are retained for the baseline.
%
% IMPORTANT EXPERIMENTAL DEFINITIONS
%   Full TAMOPSO : the supplied TAMOPSO implementation, unchanged in its
%                  velocity, position, archive-update and mutation rules.
%   TAMOPSO-DTA  : adaptive mutation trigger. Mutation probability rises
%                  during stagnation and returns to its base value after
%                  an improvement.
%   TAMOPSO-ALM  : adaptive learning coefficients; c1 decreases and c2
%                  increases linearly during an optimization run.
%   TAMOPSO-UCI  : diversity-informed archive guide selection. A guide is
%                  selected from a random candidate subset using its
%                  nearest-neighbour distance in normalized decision space.
%
% The labels DTA, ALM and UCI were supplied without mathematical definitions.
% The three variant implementations above are therefore explicit,
% reproducible operational definitions, not claims about any unpublished
% or externally defined versions of those methods.
%
% Metrics:
%   - Path length, smoothness, spherical-obstacle clearance and objective
%     cost are computed from the current model and returned path.
%   - Success means finite objective/path and nonnegative obstacle clearance.
%   - Convergence iteration is the first iteration within 1% of that run's
%     final best objective value.
%   - ArchiveDiversityIndex is normalized mean pairwise distance in the
%     final single-objective archive; it is NOT a Pareto-front metric.
%   - Energy is an ESTIMATE from a simplified drag + positive-climb model.
%     Default vehicle assumptions are listed below and can be overridden
%     by fields in model. This is not a validated electrical UAV energy model.
%   - Complexity order is an analytical expression; runtime and algorithm
%     state memory are measured during execution.
%
% Required external functions (must be on the MATLAB path):
%   CreateModel, MyCost, CreateRandomSolution, SphericalToCart, PlotSolution

clc;
clear;
close all;

%% Problem Definition
model = CreateModel();
try
    S_original = load('original_model.mat', 'original_model');
    if isfield(S_original, 'original_model')
        original_model = S_original.original_model; %#ok<NASGU>
    else
        original_model = model; %#ok<NASGU>
    end
catch
    original_model = model; %#ok<NASGU>
end
CostFunction = @(x) MyCost(x, model);

nVar    = model.n;
VarSize = [1 nVar];

% Spatial bounds (Cartesian)
VarMin.x = model.xmin; VarMax.x = model.xmax;
VarMin.y = model.ymin; VarMax.y = model.ymax;
VarMin.z = model.zmin; VarMax.z = model.zmax;

% Spherical radius bounds
VarMax.r = 2*norm(model.start-model.end)/nVar;
VarMin.r = 0;

% Elevation (psi) bounds
AngleRange = pi/4;
VarMin.psi = -AngleRange; VarMax.psi = AngleRange;

% Azimuth (phi) bounds
dirVector = model.end - model.start;
phi0 = atan2(dirVector(2), dirVector(1));
VarMin.phi = phi0 - AngleRange; VarMax.phi = phi0 + AngleRange;

% Velocity limits
alpha = 0.5;
VelMax.r   = alpha*(VarMax.r-VarMin.r);     VelMin.r   = -VelMax.r;
VelMax.psi = alpha*(VarMax.psi-VarMin.psi); VelMin.psi = -VelMax.psi;
VelMax.phi = alpha*(VarMax.phi-VarMin.phi); VelMin.phi = -VelMax.phi;

%% TAMOPSO Parameters (same baseline values as supplied code)
MaxIt    = 200;
nPop     = 500;
nArchive = 200;
w        = 0.7;
wdamp    = 0.98;
c1       = 1.5;
c2       = 1.5;
mutProb  = 0.90;

%% Experiment settings
nRuns = 30;
configNames = ["Full TAMOPSO"; "TAMOPSO-DTA"; "TAMOPSO-ALM"; "TAMOPSO-UCI"];
nConfig = numel(configNames);
baseSeed = 20261212;
convergenceTolerance = 0.01;  % first iteration within 1% of final best cost
significanceAlpha = 0.05;

% Simplified energy-model assumptions. Matching fields in model override
% these defaults. Values are intentionally exposed for reproducibility.
EnergyModel.mass_kg             = getModelScalar(model, {'mass_kg','mass'}, 1.5);
EnergyModel.cruiseSpeed_mps     = getModelScalar(model, {'cruiseSpeed_mps','cruiseSpeed','speed'}, 5.0);
EnergyModel.dragCoefficient     = getModelScalar(model, {'dragCoefficient','Cd'}, 0.5);
EnergyModel.frontalArea_m2      = getModelScalar(model, {'frontalArea_m2','frontalArea','area'}, 0.10);
EnergyModel.airDensity_kgpm3    = getModelScalar(model, {'airDensity_kgpm3','airDensity'}, 1.225);
EnergyModel.propulsiveEfficiency= getModelScalar(model, {'propulsiveEfficiency','efficiency'}, 0.70);
EnergyModel.gravity_mps2        = 9.80665;
validateEnergyModel(EnergyModel);

%% Allocate experiment results (all entries are populated by completed runs)
FinalCost       = zeros(nRuns,nConfig);
PathLength      = zeros(nRuns,nConfig);
EnergyEstimate  = zeros(nRuns,nConfig);
Smoothness      = zeros(nRuns,nConfig);
ObstacleClearance = zeros(nRuns,nConfig);
ConvergenceIter = zeros(nRuns,nConfig);
ArchiveDiversity = zeros(nRuns,nConfig);
RuntimeSeconds  = zeros(nRuns,nConfig);
MemoryMB        = zeros(nRuns,nConfig);
RunSuccess      = false(nRuns,nConfig);
BestCostHistory = zeros(MaxIt,nRuns,nConfig);

bestFullCost = inf;
bestFullPosition = [];
bestFullPath = [];
bestFullHistory = [];

%% Run 30 independent experiments for each configuration
fprintf('\nRunning %d independent trials for each of %d configurations (%d total runs).\n', ...
    nRuns, nConfig, nRuns*nConfig);

for cfg = 1:nConfig
    fprintf('\n========== %s ==========' , char(configNames(cfg)));
    for runIdx = 1:nRuns
        % Common random-number seed across configurations enables paired
        % statistical comparisons while retaining 30 independent seeds.
        rng(baseSeed + runIdx, 'twister');
        runTimer = tic;
        runOut = runTAMOPSO(model, CostFunction, VarSize, VarMin, VarMax, ...
            VelMin, VelMax, MaxIt, nPop, nArchive, w, wdamp, c1, c2, ...
            mutProb, cfg, convergenceTolerance);
        RuntimeSeconds(runIdx,cfg) = toc(runTimer);

        cartPath = SphericalToCart(runOut.Position, model);
        pathPoints = extractPathPoints(cartPath, model);
        pathMetrics = calculatePathMetrics(pathPoints, model, EnergyModel);

        FinalCost(runIdx,cfg) = runOut.BestCost;
        PathLength(runIdx,cfg) = pathMetrics.PathLength_m;
        EnergyEstimate(runIdx,cfg) = pathMetrics.EstimatedEnergy_J;
        Smoothness(runIdx,cfg) = pathMetrics.SmoothnessIndex;
        ObstacleClearance(runIdx,cfg) = pathMetrics.MinimumObstacleClearance_m;
        ConvergenceIter(runIdx,cfg) = runOut.ConvergenceIteration;
        ArchiveDiversity(runIdx,cfg) = calculateArchiveDiversity(runOut.Archive, VarMin, VarMax);
        MemoryMB(runIdx,cfg) = runOut.StateMemoryBytes / (1024^2);
        RunSuccess(runIdx,cfg) = isfinite(runOut.BestCost) && ...
            all(isfinite(pathPoints(:))) && pathMetrics.MinimumObstacleClearance_m >= 0;
        BestCostHistory(:,runIdx,cfg) = runOut.BestCostHistory;

        if cfg == 1 && runOut.BestCost < bestFullCost
            bestFullCost = runOut.BestCost;
            bestFullPosition = runOut.Position;
            bestFullPath = cartPath;
            bestFullHistory = runOut.BestCostHistory;
        end

        fprintf('\n%s | Run %02d/%02d | Cost: %.8g | Convergence: %d | Success: %d', ...
            char(configNames(cfg)), runIdx, nRuns, runOut.BestCost, ...
            runOut.ConvergenceIteration, RunSuccess(runIdx,cfg));
    end
    fprintf('\n');
end

%% Aggregate results from measured runs
MeanCost = mean(FinalCost,1)';
StdCost = std(FinalCost,0,1)';
MeanPathLength = mean(PathLength,1)';
MeanEnergy = mean(EnergyEstimate,1)';
MeanSmoothness = mean(Smoothness,1)';
MeanClearance = mean(ObstacleClearance,1)';
MeanConvergence = mean(ConvergenceIter,1)';
MeanArchiveDiversity = mean(ArchiveDiversity,1)';
MeanRuntime = mean(RuntimeSeconds,1)';
MeanMemory = mean(MemoryMB,1)';
SuccessRate = 100*mean(RunSuccess,1)';

[~,rankOrder] = sort(MeanCost, 'ascend');
ConfigurationRank = zeros(nConfig,1);
ConfigurationRank(rankOrder) = (1:nConfig)';

% Paired p-values: same seed is used for corresponding runs in each method.
PValueVsBaseline = ones(nConfig,1);
for cfg = 2:nConfig
    PValueVsBaseline(cfg) = pairedTTestP(FinalCost(:,1), FinalCost(:,cfg));
end
SignificantVsBaseline = PValueVsBaseline < significanceAlpha;
SignificantVsBaseline(1) = false; % baseline is the reference, not its own test

% CSI uses the coefficient of variation of final objective values.
CSI = zeros(nConfig,1);
for cfg = 1:nConfig
    coefficientOfVariation = StdCost(cfg) / max(abs(MeanCost(cfg)), eps);
    CSI(cfg) = 1/(1 + coefficientOfVariation);
end

%% Tables: all fields are populated from measured experiment results
PerformanceTable = table(configNames, MeanPathLength, MeanCost, MeanEnergy, ...
    MeanSmoothness, MeanClearance, MeanConvergence, SuccessRate, ConfigurationRank, ...
    'VariableNames', {'Algorithm','AvgPathLength_m','MeanTotalFlightCost', ...
    'EstimatedEnergy_J','SmoothnessIndex','MeanObstacleClearance_m', ...
    'MeanConvergenceIterations','SuccessRate_pct','Rank'});

ComplexityOrder = repmat("O(MaxIt*nPop*(nVar + nArchive*log2(nArchive) + C_cost))", nConfig, 1);
SignificanceText = repmat("alpha = 0.05", nConfig, 1);
RobustnessTable = table(configNames, StdCost, PValueVsBaseline, SignificantVsBaseline, ...
    SignificanceText, ComplexityOrder, MeanRuntime, MeanMemory, CSI, ...
    'VariableNames', {'Algorithm','StdDev_PathCost','PValue_vs_FullTAMOPSO', ...
    'Significant_at_0_05','SignificanceLevel','ComplexityOrder', ...
    'AvgRuntime_s','AlgorithmStateMemory_MB','ConvergenceStabilityIndex'});

BaselineMeanCost = MeanCost(1);
ImprovementPct = 100*(BaselineMeanCost - MeanCost) ./ max(abs(BaselineMeanCost), eps);
ImprovementPct(1) = 0;
ConfigurationComparisonTable = table(configNames, MeanCost, MeanConvergence, ...
    MeanArchiveDiversity, ImprovementPct, ...
    'VariableNames', {'Configuration','MeanFinalBestCost', ...
    'MeanConvergenceIterations','ArchiveDiversityIndex', ...
    'ImprovementOverBaseline_pct'});

% One row per completed independent run; useful for reproducibility and plots.
RunNumber = repmat((1:nRuns)', nConfig, 1);
Algorithm = repelem(configNames, nRuns);
RunLevelResultsTable = table(Algorithm, RunNumber, reshape(FinalCost,[],1), ...
    reshape(PathLength,[],1), reshape(EnergyEstimate,[],1), ...
    reshape(Smoothness,[],1), reshape(ObstacleClearance,[],1), ...
    reshape(ConvergenceIter,[],1), reshape(ArchiveDiversity,[],1), ...
    reshape(RuntimeSeconds,[],1), reshape(MemoryMB,[],1), ...
    reshape(RunSuccess,[],1), ...
    'VariableNames', {'Algorithm','Run','FinalBestCost','PathLength_m', ...
    'EstimatedEnergy_J','SmoothnessIndex','MinimumObstacleClearance_m', ...
    'ConvergenceIteration','ArchiveDiversityIndex','Runtime_s', ...
    'AlgorithmStateMemory_MB','Success'});

EnergyAssumptionsTable = table( ...
    ["Mass (kg)"; "Cruise speed (m/s)"; "Drag coefficient"; ...
     "Frontal area (m^2)"; "Air density (kg/m^3)"; "Propulsive efficiency"], ...
    [EnergyModel.mass_kg; EnergyModel.cruiseSpeed_mps; ...
     EnergyModel.dragCoefficient; EnergyModel.frontalArea_m2; ...
     EnergyModel.airDensity_kgpm3; EnergyModel.propulsiveEfficiency], ...
    'VariableNames', {'EnergyModelParameter','Value'});

%% Display all calculated tables
fprintf('\n\n================ PERFORMANCE TABLE (30-RUN MEANS) ================\n');
disp(PerformanceTable);
fprintf('\n================ ROBUSTNESS / STATISTICAL TABLE ================\n');
disp(RobustnessTable);
fprintf('\n================ CONFIGURATION COMPARISON TABLE ================\n');
disp(ConfigurationComparisonTable);
fprintf('\n================ ALL 120 RUNS ================\n');
disp(RunLevelResultsTable);
fprintf('\n================ ENERGY MODEL ASSUMPTIONS ================\n');
disp(EnergyAssumptionsTable);

%% Separate parameter output in MATLAB Command Window
fprintf('\n================ INDIVIDUAL CALCULATED PARAMETERS ================\n');
for cfg = 1:nConfig
    fprintf('\n%s\n', char(configNames(cfg)));
    fprintf('  Mean path length                 : %.6f m\n', MeanPathLength(cfg));
    fprintf('  Mean final objective / flight cost: %.10g\n', MeanCost(cfg));
    fprintf('  Estimated mechanical energy      : %.6f J\n', MeanEnergy(cfg));
    fprintf('  Mean smoothness index             : %.6f\n', MeanSmoothness(cfg));
    fprintf('  Mean minimum obstacle clearance   : %.6f m\n', MeanClearance(cfg));
    fprintf('  Mean convergence iteration        : %.4f\n', MeanConvergence(cfg));
    fprintf('  Success rate                      : %.2f %%\n', SuccessRate(cfg));
    fprintf('  Final archive diversity index     : %.6f\n', MeanArchiveDiversity(cfg));
    fprintf('  Std. dev. of final cost           : %.10g\n', StdCost(cfg));
    fprintf('  p-value vs. Full TAMOPSO           : %.8g\n', PValueVsBaseline(cfg));
    fprintf('  Significant at alpha=0.05         : %d\n', SignificantVsBaseline(cfg));
    fprintf('  Average runtime                   : %.6f s\n', MeanRuntime(cfg));
    fprintf('  Algorithm state memory estimate   : %.6f MB\n', MeanMemory(cfg));
    fprintf('  Convergence Stability Index       : %.6f\n', CSI(cfg));
    fprintf('  Rank                              : %d\n', ConfigurationRank(cfg));
end

fprintf('\nNote: EstimatedEnergy_J is based on the simplified drag + positive-climb model.\n');
fprintf('It excludes hover/induced power, avionics, battery losses and acceleration transients.\n');
fprintf('ArchiveDiversityIndex is a single-objective archive spread metric, not Pareto diversity.\n');
fprintf('AlgorithmStateMemory_MB is an estimate of key algorithm arrays, not peak process RAM.\n');

%% Visualize best Full TAMOPSO run and its convergence history
if ~isempty(bestFullPosition)
    fprintf('\nBest Full TAMOPSO run objective value: %.10g\n', bestFullCost);
    PlotSolution(bestFullPath, model, 0.95);
    figure;
    plot(bestFullHistory, 'LineWidth', 2);
    xlabel('Iteration'); ylabel('Best Cost');
    title('Best Full TAMOPSO Run'); grid on;
end

% Optional exports for paper preparation and reproducibility.
writetable(PerformanceTable, 'TAMOPSO_PerformanceTable.csv');
writetable(RobustnessTable, 'TAMOPSO_RobustnessTable.csv');
writetable(ConfigurationComparisonTable, 'TAMOPSO_ConfigurationComparison.csv');
writetable(RunLevelResultsTable, 'TAMOPSO_30Run_Results.csv');
writetable(EnergyAssumptionsTable, 'TAMOPSO_EnergyModelAssumptions.csv');

%% ============================ LOCAL FUNCTIONS ============================
function out = runTAMOPSO(model, CostFunction, VarSize, VarMin, VarMax, ...
    VelMin, VelMax, MaxIt, nPop, nArchive, w0, wdamp, c1Base, c2Base, ...
    mutProbBase, configID, convergenceTolerance)

    nVar = VarSize(2);
    w = w0;
    template.Position = [];
    template.Velocity = [];
    template.Cost = [];
    template.Best.Position = [];
    template.Best.Cost = [];

    particle = repmat(template, nPop, 1);
    GlobalArchive = [];

    for i = 1:nPop
        particle(i).Position = CreateRandomSolution(VarSize, VarMin, VarMax);
        particle(i).Velocity.r = zeros(VarSize);
        particle(i).Velocity.psi = zeros(VarSize);
        particle(i).Velocity.phi = zeros(VarSize);
        particle(i).Cost = CostFunction(SphericalToCart(particle(i).Position, model));
        particle(i).Best.Position = particle(i).Position;
        particle(i).Best.Cost = particle(i).Cost;
        GlobalArchive = UpdateArchive(GlobalArchive, particle(i), nArchive);
    end

    BestCost = zeros(MaxIt,1);
    lastImprovementIteration = 1;
    previousBest = GlobalArchive(1).Cost;

    for it = 1:MaxIt
        progress = (it-1)/max(MaxIt-1,1);
        c1Now = c1Base;
        c2Now = c2Base;
        mutationProbability = mutProbBase;

        % ALM variant: adaptive cognitive/social learning coefficients.
        if configID == 3
            c1Now = c1Base*(1 - 0.50*progress);
            c2Now = c2Base*(1 + 0.50*progress);
        end

        % DTA variant: increase mutation probability with stagnation.
        if configID == 2
            stagnationFraction = min(1, (it-lastImprovementIteration)/max(10,round(0.20*MaxIt)));
            mutationProbability = min(0.99, mutProbBase + 0.25*stagnationFraction);
        end

        for i = 1:nPop
            % Original baseline guide selection is uniform random archive selection.
            if configID == 4
                guide = SelectDiversityGuide(GlobalArchive);
            else
                guide = SelectGuide(GlobalArchive);
            end

            % r update: original TAMOPSO equation
            v = w*particle(i).Velocity.r + ...
                c1Now*rand(VarSize).*(particle(i).Best.Position.r-particle(i).Position.r) + ...
                c2Now*rand(VarSize).*(guide.Position.r-particle(i).Position.r);
            particle(i).Velocity.r = max(min(v,VelMax.r),VelMin.r);
            particle(i).Position.r = particle(i).Position.r + particle(i).Velocity.r;
            [particle(i).Position.r,particle(i).Velocity.r] = enforceBounds( ...
                particle(i).Position.r,particle(i).Velocity.r,VarMin.r,VarMax.r);

            % psi update: original TAMOPSO equation
            v = w*particle(i).Velocity.psi + ...
                c1Now*rand(VarSize).*(particle(i).Best.Position.psi-particle(i).Position.psi) + ...
                c2Now*rand(VarSize).*(guide.Position.psi-particle(i).Position.psi);
            particle(i).Velocity.psi = max(min(v,VelMax.psi),VelMin.psi);
            particle(i).Position.psi = particle(i).Position.psi + particle(i).Velocity.psi;
            [particle(i).Position.psi,particle(i).Velocity.psi] = enforceBounds( ...
                particle(i).Position.psi,particle(i).Velocity.psi,VarMin.psi,VarMax.psi);

            % phi update: original TAMOPSO equation
            v = w*particle(i).Velocity.phi + ...
                c1Now*rand(VarSize).*(particle(i).Best.Position.phi-particle(i).Position.phi) + ...
                c2Now*rand(VarSize).*(guide.Position.phi-particle(i).Position.phi);
            particle(i).Velocity.phi = max(min(v,VelMax.phi),VelMin.phi);
            particle(i).Position.phi = particle(i).Position.phi + particle(i).Velocity.phi;
            [particle(i).Position.phi,particle(i).Velocity.phi] = enforceBounds( ...
                particle(i).Position.phi,particle(i).Velocity.phi,VarMin.phi,VarMax.phi);

            % Archive-guided mutation: unchanged in the baseline.
            if rand < mutationProbability
                particle(i).Position = MutatePosition(particle(i).Position, ...
                    GlobalArchive, VarMin, VarMax);
            end

            particle(i).Cost = CostFunction(SphericalToCart(particle(i).Position,model));
            if particle(i).Cost < particle(i).Best.Cost
                particle(i).Best.Position = particle(i).Position;
                particle(i).Best.Cost = particle(i).Cost;
            end
            GlobalArchive = UpdateArchive(GlobalArchive, particle(i), nArchive);
        end

        w = w*wdamp;
        BestCost(it) = GlobalArchive(1).Cost;
        if BestCost(it) < previousBest
            previousBest = BestCost(it);
            lastImprovementIteration = it;
        end
    end

    finalBest = BestCost(end);
    tolerance = convergenceTolerance*max(abs(finalBest),1);
    convergenceIteration = find(abs(BestCost-finalBest) <= tolerance,1,'first');
    if isempty(convergenceIteration)
        convergenceIteration = MaxIt;
    end

    stateInfo = whos('particle','GlobalArchive','BestCost');
    stateMemoryBytes = sum([stateInfo.bytes]);

    out.Position = GlobalArchive(1).Position;
    out.BestCost = GlobalArchive(1).Cost;
    out.BestCostHistory = BestCost;
    out.ConvergenceIteration = convergenceIteration;
    out.Archive = GlobalArchive;
    out.StateMemoryBytes = stateMemoryBytes;
end

function [pos, vel] = enforceBounds(pos, vel, lb, ub)
    outOfBounds = pos<lb | pos>ub;
    vel(outOfBounds) = -vel(outOfBounds);
    pos = min(max(pos,lb),ub);
end

function archive = UpdateArchive(archive, p, maxSize)
    archive = [archive; p];
    [~,I] = sort([archive.Cost]);
    archive = archive(I(1:min(numel(I),maxSize)));
end

function guide = SelectGuide(archive)
    guide = archive(randi(numel(archive)));
end

function guide = SelectDiversityGuide(archive)
    % Candidate with the largest nearest-neighbour distance in archive space.
    n = numel(archive);
    if n <= 2
        guide = SelectGuide(archive);
        return;
    end
    X = archivePositionMatrix(archive);
    nCandidates = min(10,n);
    candidates = randperm(n,nCandidates);
    nearestDistance = zeros(n,1);
    for i = 1:n
        delta = X - X(i,:);
        distances = sqrt(sum(delta.^2,2));
        distances(i) = inf;
        nearestDistance(i) = min(distances);
    end
    [~,bestCandidate] = max(nearestDistance(candidates));
    guide = archive(candidates(bestCandidate));
end

function newPos = MutatePosition(pos, archive, VarMin, VarMax)
    g = SelectGuide(archive);
    phi = rand(size(pos.r));
    newPos.r = pos.r + phi.*(g.Position.r-pos.r);
    newPos.psi = pos.psi + phi.*(g.Position.psi-pos.psi);
    newPos.phi = pos.phi + phi.*(g.Position.phi-pos.phi);
    newPos.r = max(min(newPos.r,VarMax.r),VarMin.r);
    newPos.psi = max(min(newPos.psi,VarMax.psi),VarMin.psi);
    newPos.phi = max(min(newPos.phi,VarMax.phi),VarMin.phi);
end

function X = archivePositionMatrix(archive)
    X = zeros(numel(archive),3*numel(archive(1).Position.r));
    for i = 1:numel(archive)
        X(i,:) = [archive(i).Position.r(:); archive(i).Position.psi(:); ...
            archive(i).Position.phi(:)]';
    end
end

function diversity = calculateArchiveDiversity(archive, VarMin, VarMax)
    X = archivePositionMatrix(archive);
    n = size(X,1);
    if n <= 1
        diversity = 0;
        return;
    end
    nVar = numel(archive(1).Position.r);
    ranges = [repmat(VarMax.r-VarMin.r,1,nVar), ...
        repmat(VarMax.psi-VarMin.psi,1,nVar), ...
        repmat(VarMax.phi-VarMin.phi,1,nVar)];
    ranges(ranges <= eps) = 1;
    X = X ./ ranges;
    totalDistance = 0;
    pairCount = 0;
    for i = 1:n-1
        for j = i+1:n
            totalDistance = totalDistance + norm(X(i,:)-X(j,:))/sqrt(size(X,2));
            pairCount = pairCount + 1;
        end
    end
    diversity = totalDistance/max(pairCount,1);
    diversity = min(max(diversity,0),1);
end

function points = extractPathPoints(pathObject, model)
    if isnumeric(pathObject)
        points = pathObject;
    elseif isstruct(pathObject)
        if all(isfield(pathObject,{'x','y','z'}))
            if numel(pathObject) > 1
                points = [[pathObject.x]', [pathObject.y]', [pathObject.z]'];
            else
                points = [pathObject.x(:), pathObject.y(:), pathObject.z(:)];
            end
        elseif isfield(pathObject,'points')
            points = pathObject.points;
        elseif isfield(pathObject,'Points')
            points = pathObject.Points;
        elseif isfield(pathObject,'path')
            points = pathObject.path;
        elseif isfield(pathObject,'Path')
            points = pathObject.Path;
        elseif isfield(pathObject,'xyz')
            points = pathObject.xyz;
        else
            error('Cannot identify Cartesian waypoint fields returned by SphericalToCart.');
        end
    else
        error('SphericalToCart must return a numeric matrix or a recognized structure.');
    end

    if ~isnumeric(points) || isempty(points)
        error('The converted trajectory is empty or nonnumeric.');
    end
    if size(points,2) ~= 3 && size(points,1) == 3
        points = points';
    end
    if size(points,2) ~= 3
        error('The converted path must contain three Cartesian coordinates per waypoint.');
    end
    points = double(points);
    if any(~isfinite(points(:)))
        error('The converted path contains non-finite waypoint coordinates.');
    end

    startPoint = reshape(double(model.start),1,3);
    endPoint = reshape(double(model.end),1,3);
    scale = max([1; abs(points(:)); abs(startPoint(:)); abs(endPoint(:))]);
    endpointTolerance = 1e-8*scale;
    if norm(points(1,:)-startPoint) > endpointTolerance
        points = [startPoint; points];
    end
    if norm(points(end,:)-endPoint) > endpointTolerance
        points = [points; endPoint];
    end
end

function metrics = calculatePathMetrics(P, model, energyModel)
    segmentVectors = diff(P,1,1);
    segmentLengths = sqrt(sum(segmentVectors.^2,2));
    pathLength = sum(segmentLengths);

    % Smoothness index: 1 for a straight/no-turn path, approaching 0 as
    % average absolute heading-change angle approaches pi radians.
    if size(P,1) < 3
        smoothness = 1;
    else
        angles = zeros(size(P,1)-2,1);
        for k = 1:size(P,1)-2
            a = P(k+1,:)-P(k,:);
            b = P(k+2,:)-P(k+1,:);
            na = norm(a); nb = norm(b);
            if na <= eps || nb <= eps
                angles(k) = 0;
            else
                cosine = max(-1,min(1,dot(a,b)/(na*nb)));
                angles(k) = acos(cosine);
            end
        end
        smoothness = min(max(1-mean(angles)/pi,0),1);
    end

    [centers,radii] = extractSphericalObstacles(model);
    if isempty(radii)
        minClearance = inf; % a model with no obstacles has unbounded clearance
    else
        minClearance = inf;
        if size(P,1) == 1
            for obs = 1:numel(radii)
                minClearance = min(minClearance,norm(P(1,:)-centers(obs,:))-radii(obs));
            end
        else
            for seg = 1:size(P,1)-1
                a = P(seg,:);
                v = P(seg+1,:)-a;
                vv = dot(v,v);
                for obs = 1:numel(radii)
                    if vv <= eps
                        t = 0;
                    else
                        t = max(0,min(1,dot(centers(obs,:)-a,v)/vv));
                    end
                    closestPoint = a+t*v;
                    clearance = norm(closestPoint-centers(obs,:))-radii(obs);
                    minClearance = min(minClearance,clearance);
                end
            end
        end
    end

    % Simplified mechanical energy estimate: aerodynamic drag work plus
    % positive gravitational climb work, divided by propulsive efficiency.
    % It excludes hover/induced power and other electrical-system losses.
    dragForce = 0.5*energyModel.airDensity_kgpm3 * ...
        energyModel.dragCoefficient * energyModel.frontalArea_m2 * ...
        energyModel.cruiseSpeed_mps^2;
    dragWork = dragForce*pathLength;
    positiveClimb = sum(max(diff(P(:,3)),0));
    climbWork = energyModel.mass_kg*energyModel.gravity_mps2*positiveClimb;
    estimatedEnergy = (dragWork+climbWork)/energyModel.propulsiveEfficiency;

    metrics.PathLength_m = pathLength;
    metrics.SmoothnessIndex = smoothness;
    metrics.MinimumObstacleClearance_m = minClearance;
    metrics.EstimatedEnergy_J = estimatedEnergy;
end

function [centers,radii] = extractSphericalObstacles(model)
    centers = zeros(0,3);
    radii = zeros(0,1);
    obstacleField = '';
    if isfield(model,'obstacles')
        obstacleField = 'obstacles';
    elseif isfield(model,'Obstacles')
        obstacleField = 'Obstacles';
    end
    if isempty(obstacleField)
        return;
    end
    O = model.(obstacleField);
    if isempty(O)
        return;
    end

    if isnumeric(O)
        if size(O,2) == 4
            centers = double(O(:,1:3));
            radii = double(O(:,4));
        elseif size(O,1) == 4
            O = O';
            centers = double(O(:,1:3));
            radii = double(O(:,4));
        else
            error('Obstacle matrix must be N-by-4 [x y z radius] (or 4-by-N).');
        end
    elseif isstruct(O)
        centers = zeros(numel(O),3);
        radii = zeros(numel(O),1);
        for k = 1:numel(O)
            if isfield(O,'center')
                centers(k,:) = reshape(double(O(k).center),1,3);
            elseif all(isfield(O,{'x','y','z'}))
                centers(k,:) = [double(O(k).x),double(O(k).y),double(O(k).z)];
            else
                error('Obstacle structure needs center or x/y/z fields.');
            end
            if isfield(O,'radius')
                radii(k) = double(O(k).radius);
            elseif isfield(O,'r')
                radii(k) = double(O(k).r);
            else
                error('Obstacle structure needs a radius or r field.');
            end
        end
    else
        error('Unsupported obstacle representation. Expected numeric N-by-4 or a structure array.');
    end
    if any(~isfinite(centers(:))) || any(~isfinite(radii(:))) || any(radii < 0)
        error('Obstacle centers/radii must be finite and radii must be nonnegative.');
    end
end

function p = pairedTTestP(a,b)
    % Two-sided paired Student t-test p-value using base-MATLAB betainc.
    differences = double(a(:)-b(:));
    n = numel(differences);
    meanDifference = mean(differences);
    sdDifference = std(differences,0);
    if sdDifference <= eps(max(1,abs(meanDifference)))
        if abs(meanDifference) <= eps
            p = 1;
        else
            p = 0;
        end
        return;
    end
    tStatistic = abs(meanDifference)/(sdDifference/sqrt(n));
    degreesFreedom = n-1;
    p = betainc(degreesFreedom/(degreesFreedom+tStatistic^2), ...
        degreesFreedom/2, 0.5);
    p = min(max(p,0),1);
end

function value = getModelScalar(model, fieldNames, defaultValue)
    value = defaultValue;
    for k = 1:numel(fieldNames)
        if isfield(model,fieldNames{k})
            candidate = model.(fieldNames{k});
            if isnumeric(candidate) && isscalar(candidate) && isfinite(candidate)
                value = double(candidate);
                return;
            end
        end
    end
end

function validateEnergyModel(E)
    values = [E.mass_kg,E.cruiseSpeed_mps,E.dragCoefficient,E.frontalArea_m2, ...
        E.airDensity_kgpm3,E.propulsiveEfficiency,E.gravity_mps2];
    if any(~isfinite(values)) || any(values(1:5) < 0) || ...
            E.propulsiveEfficiency <= 0 || E.propulsiveEfficiency > 1 || E.gravity_mps2 <= 0
        error('Energy model assumptions are invalid. Check mass, speed, drag, area, density and efficiency.');
    end
end
