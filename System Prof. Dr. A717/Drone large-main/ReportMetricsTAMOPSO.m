function ReportMetrics(model, BestPos, BestCost, runTime, particle, GlobalArchive, tag)
% Records one run in results_<tag>.mat, then prints the report.
if nargin < 7, tag = 'TAMOPSO'; end

P = fullPath(BestPos, model);
D = diff(P);
segLen = sqrt(sum(D.^2,2));
U = D(segLen > 0,:) ./ segLen(segLen > 0);

r.cost       = GlobalArchive(1).Cost;
r.length     = sum(segLen);
r.smoothness = mean((1 + sum(U(1:end-1,:).*U(2:end,:),2))/2);   % 1 = straight
r.clearance  = minClearance(P, model);                          % m
r.convIter   = find(BestCost <= 1.01*BestCost(end), 1);         % within 1% of final
r.success    = isfinite(r.cost) && ~(r.clearance <= 0);
r.runTime    = runTime;
w = whos('particle','GlobalArchive');
r.memoryMB   = sum([w.bytes])/1024^2;          % swarm + archive data only

% Archive diversity: mean waypoint distance from the average archived path (m)
n = numel(GlobalArchive);
X = [];
for k = 1:n
    q = SphericalToCart(GlobalArchive(k).Position, model);
    X(k,:,:) = [q.x(:) q.y(:) q.z(:)];
end
dev = X - mean(X,1);
r.diversity = mean(reshape(sqrt(sum(dev.^2,3)), [], 1));

file = ['results_' tag '.mat'];
if isfile(file)
    S = load(file,'runs');  runs = [S.runs; r];
else
    runs = r;
end
save(file,'runs');
PrintReport();
end

function P = fullPath(pos, model)
P = [model.start(:)'; pos.x(:) pos.y(:) pos.z(:); model.end(:)'];
if isfield(model,'H')     % z is taken as height above the terrain
    col = min(max(round(P(:,1)),1), size(model.H,2));
    row = min(max(round(P(:,2)),1), size(model.H,1));
    P(:,3) = P(:,3) + model.H(sub2ind(size(model.H), row, col));
end
end

function c = minClearance(P, model)
% Minimum horizontal distance from the path to any threat surface
if ~isfield(model,'threats') || isempty(model.threats)
    c = NaN;  return
end
c = inf;
for k = 1:size(model.threats,1)
    centre = model.threats(k,1:2);
    R = model.threats(k,end);              % radius = last column
    for j = 1:size(P,1)-1
        a = P(j,1:2);  ab = P(j+1,1:2) - a;
        t = max(0, min(1, dot(centre-a,ab)/max(dot(ab,ab),eps)));
        c = min(c, norm(a + t*ab - centre) - R);
    end
end
end
