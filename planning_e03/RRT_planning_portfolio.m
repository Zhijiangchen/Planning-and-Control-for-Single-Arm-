function [status,path,info] = RRT_planning_portfolio( ...
    qStart,qGoal,obstacle,maxIterations,options)
%RRT_PLANNING_PORTFOLIO Run independent in-house RRT-Connect instances.
%
% Every worker calls RRT_planning_budgeted over the full bounded joint
% space.  Only random/low-discrepancy shifts differ.  No joint order,
% waypoint or motion primitive is prescribed.

workerCount = max(1,floor(options.portfolioWorkerCount));
portfolioTimer = tic;
pool = gcp("nocreate");
parallelReady = options.useParallelPortfolio && ...
    ~isempty(pool) && pool.NumWorkers >= workerCount;

if ~parallelReady || workerCount == 1
    [status,path,baseInfo] = RRT_planning_budgeted( ...
        qStart,qGoal,obstacle,maxIterations,options);
    info = attachPortfolioInfo(baseInfo,false,1, ...
        options.randomSeed,status);
    return;
end

futures = parallel.FevalFuture.empty(0,workerCount);
seeds = options.randomSeed + ...
    options.portfolioSeedStride*(0:workerCount-1);

for workerIndex = 1:workerCount
    workerOptions = options;
    workerOptions.randomSeed = seeds(workerIndex);
    workerOptions.storeTrees = true;
    workerOptions.maxPlanningTime = max(0.05, ...
        options.maxPlanningTime-options.portfolioFusionTime);
    [workerObstacle,workerOptions] = specializeWorker( ...
        obstacle,workerOptions,workerIndex);
    futures(workerIndex) = parfeval( ...
        pool,@RRT_planning_budgeted,3, ...
        qStart,qGoal,workerObstacle,maxIterations,workerOptions);
end


function [workerObstacle,workerOptions] = ...
    specializeWorker(obstacle,options,index)
% A portfolio of sampling distributions, never motion primitives.
workerObstacle = obstacle;
workerOptions = options;
mode = 1 + mod(index-1,4);
switch mode
    case 1
        % Balanced automatic mixture from au_i5_config.
    case 2
        % Broad exploration: preserve most probability for full-space
        % low-discrepancy samples.
        workerObstacle.stepSize = min(workerObstacle.stepSize,0.085);
        workerObstacle.dynamicDomain.enabled = false;
        workerObstacle.bridgeTest.enabled = false;
        workerOptions.maximumGoalBias = 0.08;
        workerOptions.oppositeTreeSampleRate = 0.05;
        workerOptions.repairSampleRate = 0.05;
        workerOptions.informedSampleRate = 0.03;
        workerOptions.localTreeSampleRate = 0.05;
    case 3
        % Collision-boundary exploration using Dynamic-Domain.
        workerObstacle.stepSize = min(workerObstacle.stepSize,0.055);
        workerOptions.minimumAdaptiveStep = min( ...
            workerOptions.minimumAdaptiveStep,0.018);
        workerObstacle.dynamicDomain.enabled = true;
        workerObstacle.bridgeTest.enabled = false;
        workerOptions.repairSampleRate = 0.16;
        workerOptions.localTreeSampleRate = 0.18;
    case 4
        % Narrow-passage exploration using the configuration-space bridge
        % test plus a large global-sampling reserve.
        workerObstacle.stepSize = min(workerObstacle.stepSize,0.075);
        workerObstacle.dynamicDomain.enabled = false;
        workerObstacle.bridgeTest.enabled = true;
        workerOptions.maximumGoalBias = 0.08;
        workerOptions.oppositeTreeSampleRate = 0.06;
        workerOptions.repairSampleRate = 0.08;
        workerOptions.informedSampleRate = 0.04;
        workerOptions.localTreeSampleRate = 0.06;
end
end

cleanup = onCleanup(@()cancelUnfinished(futures));
status = false;
path = [];
workerInfos = cell(workerCount,1);
completed = false(workerCount,1);
winner = NaN;

for completionIndex = 1:workerCount
    [workerIndex,workerStatus,workerPath,workerInfo] = ...
        fetchNext(futures);
    completed(workerIndex) = true;
    workerInfos{workerIndex} = workerInfo;
    if workerStatus
        status = true;
        path = workerPath;
        winner = workerIndex;
        break;
    end
end

if status
    baseInfo = workerInfos{winner};
else
    completedIndices = find(completed);
    if isempty(completedIndices)
        baseInfo = struct("failureReason", ...
            "parallel_portfolio_no_completed_worker");
    else
        [~,bestLocal] = min(cellfun( ...
            @(x)readScalar(x,"minimumTreeDistance",Inf), ...
            workerInfos(completedIndices)));
        baseInfo = workerInfos{completedIndices(bestLocal)};
    end

    fusionBudget = max(0, ...
        options.maxPlanningTime-toc(portfolioTimer));
    [fusionStatus,fusionPath,fusionInfo] = ...
        stitchPortfolioForests( ...
            workerInfos,obstacle, ...
            min(options.portfolioFusionTime,fusionBudget), ...
            options.portfolioFusionCandidateCount);
    if fusionStatus
        status = true;
        path = fusionPath;
        baseInfo = fusionInfo;
        winner = 0;
    else
        baseInfo.portfolioFusion = fusionInfo;
    end
end

info = attachPortfolioInfo(baseInfo,true,workerCount,seeds,status);
info.portfolioWinner = winner;
info.portfolioCompleted = completed;
info.portfolioWorkerInfo = workerInfos;
clear cleanup;
cancelUnfinished(futures);
end


function [status,path,info] = stitchPortfolioForests( ...
    workerInfos,obstacle,timeBudget,maximumCandidates)
% Join independently discovered RRT frontiers without fixed waypoints.
if isfield(obstacle,"weight")
    weight = obstacle.weight;
else
    weight = obstacle.Weight;
end
status = false;
path = zeros(0,numel(obstacle.qMin));
info = struct("success",false,"failureReason", ...
    "portfolio_forest_stitch_failed","connectedGoalIndex",NaN, ...
    "checkedCandidates",0,"candidateCount",0, ...
    "searchTime",0,"portfolioFusion",struct());
timer = tic;

startTrees = {};
goalTrees = {};
for workerIndex = 1:numel(workerInfos)
    workerInfo = workerInfos{workerIndex};
    if isempty(workerInfo) || ...
            ~isfield(workerInfo,"GStart") || ...
            isempty(workerInfo.GStart) || ...
            ~isfield(workerInfo,"GGoal") || ...
            isempty(workerInfo.GGoal)
        continue;
    end
    startTrees{end+1} = workerInfo.GStart; %#ok<AGROW>
    goalTrees{end+1} = workerInfo.GGoal; %#ok<AGROW>
end
if isempty(startTrees) || isempty(goalTrees) || timeBudget <= 0
    info.searchTime = toc(timer);
    return;
end

candidates = zeros(0,5);
for startIndex = 1:numel(startTrees)
    startTree = startTrees{startIndex};
    for goalIndex = 1:numel(goalTrees)
        goalTree = goalTrees{goalIndex};
        for startNode = 1:size(startTree.V,1)
            delta = goalTree.V-startTree.V(startNode,:);
            distance = sqrt(sum( ...
                delta.^2.*weight,2));
            [bestDistance,bestGoalNode] = min(distance);
            candidates(end+1,:) = [ ...
                bestDistance,startIndex,startNode, ...
                goalIndex,bestGoalNode]; %#ok<AGROW>
        end
    end
end
[~,order] = sort(candidates(:,1),"ascend");
order = order(1:min(maximumCandidates,numel(order)));
candidates = candidates(order,:);
info.candidateCount = size(candidates,1);

for candidateIndex = 1:size(candidates,1)
    remaining = timeBudget-toc(timer);
    if remaining <= 0
        break;
    end
    startTree = startTrees{candidates(candidateIndex,2)};
    goalTree = goalTrees{candidates(candidateIndex,4)};
    startNode = candidates(candidateIndex,3);
    goalNode = candidates(candidateIndex,5);
    info.checkedCandidates = candidateIndex;
    [connectorFree,~] = RRT_ValidatePath( ...
        [startTree.V(startNode,:);goalTree.V(goalNode,:)], ...
        obstacle,min(remaining,0.20));
    if ~connectorFree
        continue;
    end
    startPath = tracePortfolioTree(startTree,startNode);
    goalPath = tracePortfolioTree(goalTree,goalNode);
    path = [startPath;flipud(goalPath)];
    status = true;
    info.success = true;
    info.failureReason = "";
    info.connectedGoalIndex = goalTree.goalIndex(goalNode);
    info.startTreeNodes = size(startTree.V,1);
    info.goalTreeNodes = size(goalTree.V,1);
    info.totalTreeNodes = ...
        info.startTreeNodes+info.goalTreeNodes;
    info.minimumTreeDistance = candidates(candidateIndex,1);
    info.portfolioFusion = struct( ...
        "used",true, ...
        "connectorDistance",candidates(candidateIndex,1), ...
        "checkedCandidates",candidateIndex);
    break;
end
info.searchTime = toc(timer);
end


function path = tracePortfolioTree(tree,index)
indices = index;
while tree.parent(indices(1)) ~= 0
    indices = [tree.parent(indices(1));indices]; %#ok<AGROW>
end
path = tree.V(indices,:);
end


function info = attachPortfolioInfo( ...
    baseInfo,parallelUsed,workerCount,seeds,status)
info = baseInfo;
info.portfolioEnabled = workerCount > 1;
info.portfolioParallelUsed = parallelUsed;
info.portfolioWorkerCount = workerCount;
info.portfolioSeeds = seeds;
info.portfolioSuccess = status;
if ~isfield(info,"portfolioWinner")
    info.portfolioWinner = double(status);
end
end


function cancelUnfinished(futures)
for index = 1:numel(futures)
    if ~strcmp(futures(index).State,"finished")
        cancel(futures(index));
    end
end
end


function value = readScalar(input,name,fallback)
value = fallback;
if isstruct(input) && isfield(input,name) && ...
        isscalar(input.(name)) && isfinite(input.(name))
    value = input.(name);
end
end
