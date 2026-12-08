function [status,P,info] = RRT_planning_budgeted( ...
    qStart,qGoal,obstacle,maxIterations,options)
%RRT_PLANNING_BUDGETED 带细粒度时间预算的双向RRT-Connect
%
% 与原RRT_planning的主要差异：
%   1. 在每个碰撞采样状态之间检查时间预算；
%   2. 已知有效的边起点不再重复检查；
%   3. 最近邻计算向量化；
%   4. 默认不保存完整双树，减少生产输出体积；
%   5. 大步扩展碰撞时保留已经验证的无碰撞前缀；
%   6. 支持另一棵树节点和已知安全构型的混合引导采样；
%   7. 对连续失败的边界节点自适应缩步并降低最近邻优先级；
%   8. 从碰撞边最后安全点生成切向绕行候选；
%   9. 使用低差异序列提高有限时间内的关节空间覆盖率；
%  10. Dynamic-domain收缩碰撞边界节点的采样域；
%  11. 使用经典bridge test增加窄通道中心样本；
%  12. 输出stateChecks与edgeChecks，便于分析实际瓶颈。
%
% 注意：
%   搜索分辨率由obstacle.maxJointStep和validationStep决定。
%   生产函数会对所得候选路径使用严格配置再次完整复检。

if nargin < 5 || isempty(options)
    options = struct();
end

qStart = qStart(:).';
if isvector(qGoal)
    qGoal = qGoal(:).';
end
n = numel(qStart);

if ~isnumeric(qGoal) || isempty(qGoal) || ...
        size(qGoal,2) ~= n
    error("qGoal必须是非空M×%d矩阵。",n);
end

if ~isscalar(maxIterations) || ...
        maxIterations < 1 || ...
        maxIterations ~= floor(maxIterations)
    error("maxIterations必须为正整数。");
end

options = localDefaults(options,obstacle);
obstacle = normalizeObstacle(obstacle,n,options);

status = false;
P = zeros(0,n);

info = struct();
info.iterations = 0;
info.searchTime = 0;
info.stateChecks = 0;
info.edgeChecks = 0;
info.directEdgeTimeouts = 0;
info.pathNodeCount = 0;
info.pathLength = inf;
info.failureReason = "";
info.timedOut = false;
info.startTreeNodes = 0;
info.goalTreeNodes = 0;
info.totalTreeNodes = 0;
info.GStart = [];
info.GGoal = [];
info.startDetail = [];
info.goalDetail = [];
info.goalDetails = struct([]);
info.connectedGoalIndex = NaN;
info.numberOfGoalRoots = size(qGoal,1);
info.lastEdgeDetail = [];
info.fullExtensionsAccepted = 0;
info.partialExtensionsAccepted = 0;
info.connectNodesAccepted = 0;
info.connectSliceYields = 0;
info.maximumConnectExtensionsObserved = 0;
info.rootBiasSamples = 0;
info.guideSamples = 0;
info.oppositeTreeSamples = 0;
info.uniformSamples = 0;
info.validGuideCount = 0;
info.ignoredGuideCount = 0;
info.boundaryRepairSamples = 0;
info.boundaryBridgeSamples = 0;
info.trueBridgeAttempts = 0;
info.trueBridgeSamples = 0;
info.bridgeCooldownActivations = 0;
info.bridgeEffectivePeriod = obstacle.bridgeTest.period;
info.dynamicDomainRejectedSamples = 0;
info.dynamicDomainRestrictedNodes = 0;
info.informedSamples = 0;
info.localTreeSamples = 0;
info.startRetractionNodes = 0;
info.lowDiscrepancySamples = 0;
info.adaptiveStepReductions = 0;
info.duplicateNodesRejected = 0;
info.minimumTreeDistance = inf;
info.minimumTreeDistanceIsExact = false;
info.startTreeExtent = 0;
info.goalTreeExtent = 0;
info.repairQueueRemaining = 0;
info.edgeFailureCounts = initializeFailureCounts();

searchTimer = tic;
rng(options.randomSeed);
consecutiveBridgeFailures = 0;
bridgePeriodMultiplier = 1;

%% 1. 严格检查端点状态

[startValid,startDetail] = RRT_StateValid(qStart,obstacle);
info.stateChecks = info.stateChecks + 1;
info.startDetail = startDetail;

if ~startValid
    info.failureReason = formatEndpointFailure( ...
        "起点",startDetail);
    info.searchTime = toc(searchTimer);
    return;
end

goalOriginalIndices = (1:size(qGoal,1)).';
goalValidMask = false(size(qGoal,1),1);
goalDetails = cell(size(qGoal,1),1);

% Validate every IK root.  maximumDirectGoalChecks is an edge-probe
% budget; using it here silently removed later valid IK branches.
for goalIndex = 1:size(qGoal,1)
    [goalValid,goalDetail] = ...
        RRT_StateValid(qGoal(goalIndex,:),obstacle);
    info.stateChecks = info.stateChecks + 1;
    goalValidMask(goalIndex) = goalValid;
    goalDetails{goalIndex} = goalDetail;
end

info.goalDetails = vertcat(goalDetails{:});
info.goalDetail = goalDetails{1};

if ~any(goalValidMask)
    info.failureReason = formatEndpointFailure( ...
        "全部终点",goalDetails{1});
    info.searchTime = toc(searchTimer);
    return;
end

qGoal = qGoal(goalValidMask,:);
goalOriginalIndices = ...
    goalOriginalIndices(goalValidMask);
info.numberOfGoalRoots = size(qGoal,1);

%% 2. 初始化双树

G1 = makeTree(qStart,"start",0);
G2 = makeTree( ...
    qGoal,"goal",goalOriginalIndices);
repairStartQueue = zeros(0,n);
repairGoalQueue = zeros(0,n);
initialGoalDifference = qGoal-qStart;
info.minimumTreeDistance = min(sqrt(sum( ...
    initialGoalDifference.^2.*obstacle.weight,2)));
info.minimumTreeDistanceIsExact = true;

% 起点位于机械臂自身与环境形成的窄通道内。这里只加入逐边在线认证
% 成功的脱困节点；任一边失败就停止，不使用后续经验构型。
[G1,retractionReport,timedOut] = seedStartRetractionChain( ...
    G1,qStart,options.startRetractionOffsets, ...
    obstacle,searchTimer,options.maxPlanningTime);
info.edgeChecks = info.edgeChecks + retractionReport.edgeChecks;
info.stateChecks = info.stateChecks + retractionReport.stateChecks;
info.startRetractionNodes = retractionReport.acceptedNodes;
if timedOut
    info.failureReason = "验证起点脱困链时超过RRT时间预算。";
    info.timedOut = true;
    info = finalizeInfo( ...
        info,G1,G2,P,status, ...
        obstacle,options,searchTimer);
    return;
end

%% 3. 验证可选引导构型

[guideConfigurations,guideReport,timedOut] = ...
    validateGuideConfigurations( ...
        options.guideConfigurations, ...
        qStart,qGoal,obstacle, ...
        searchTimer,options.maxPlanningTime);

info.stateChecks = ...
    info.stateChecks + guideReport.stateChecks;
info.validGuideCount = ...
    size(guideConfigurations,1);
info.ignoredGuideCount = ...
    guideReport.ignoredCount;

if timedOut
    info.failureReason = "验证RRT引导构型时超过时间预算";
    info.timedOut = true;
    info = finalizeInfo( ...
        info,G1,G2,P,status, ...
        obstacle,options,searchTimer);
    return;
end

%% 4. 直接边只检查一次

directDifference = qGoal-qStart;
directDistance = sqrt(sum( ...
    directDifference.^2.*obstacle.weight,2));
[~,directOrder] = sort(directDistance,"ascend");
directOrder = directOrder(1:min( ...
    numel(directOrder),options.maximumDirectGoalChecks));

for directIndex = 1:numel(directOrder)
    goalIndex = directOrder(directIndex);
    directEdgeDeadline = min( ...
        options.maxPlanningTime, ...
        toc(searchTimer)+options.directEdgeTimePerGoal);

    [directFree,directDetail,timedOut] = ...
        edgeFreeBudgeted( ...
            qStart,qGoal(goalIndex,:),obstacle, ...
            searchTimer,directEdgeDeadline);

    info.edgeChecks = info.edgeChecks + 1;
    info.stateChecks = ...
        info.stateChecks + directDetail.numberOfCheckedStates;
    info.lastEdgeDetail = directDetail;

    if timedOut
        if toc(searchTimer) >= ...
                options.maxPlanningTime
            info.failureReason = ...
                "多目标直接边检查期间超过RRT时间预算";
            info.timedOut = true;
            info = finalizeInfo( ...
                info,G1,G2,P,status, ...
                obstacle,options,searchTimer);
            return;
        end

        % 这里只表示局部直连探测达到短时上限，并不代表终点不可达。
        % 保留全部目标根进入RRT森林，不让一次长直边吃掉搜索预算。
        info.directEdgeTimeouts = ...
            info.directEdgeTimeouts + 1;
        continue;
    end

    if directFree
        status = true;
        P = [qStart;qGoal(goalIndex,:)];
        info.connectedGoalIndex = ...
            goalOriginalIndices(goalIndex);
        info = finalizeInfo( ...
            info,G1,G2,P,status, ...
            obstacle,options,searchTimer);
        return;
    end

    info.edgeFailureCounts = recordEdgeFailure( ...
        info.edgeFailureCounts,directDetail);

    % 失败的完整起终点弦只用于诊断。它的首次碰撞通常不位于有效
    % 绕行路径的窄通道入口，因此不能在双树尚未生长时灌入修复队列。
end

%% 5. RRT-Connect主循环

for iteration = 1:maxIterations
    info.iterations = iteration;

    if toc(searchTimer) >= options.maxPlanningTime
        info.failureReason = "超过RRT时间预算";
        info.timedOut = true;
        break;
    end

    if G1.rootType == "start"
        activeRepairQueue = repairStartQueue;
        oppositeRepairQueue = repairGoalQueue;
    else
        activeRepairQueue = repairGoalQueue;
        oppositeRepairQueue = repairStartQueue;
    end

    progressRatio = min(1,max(0, ...
        toc(searchTimer)/max(options.maxPlanningTime,eps)));
    dynamicGoalBias = obstacle.goalBias + ...
        (options.maximumGoalBias-obstacle.goalBias) * ...
        sqrt(progressRatio);

    informedGoalIndex = ...
        1 + mod(iteration-1,size(qGoal,1));
    informedGoal = qGoal(informedGoalIndex,:);

    bridgeAccepted = false;
    bridgeTimedOut = false;

    effectiveBridgePeriod = ...
        obstacle.bridgeTest.period*bridgePeriodMultiplier;
    info.bridgeEffectivePeriod = effectiveBridgePeriod;

    if obstacle.bridgeTest.enabled && ...
            mod(iteration,effectiveBridgePeriod) == 0
        [bridgeAccepted,qRandom,bridgeReport, ...
            bridgeTimedOut] = ...
            sampleBridgeTestConfiguration( ...
                obstacle,searchTimer, ...
                options.maxPlanningTime, ...
                iteration,options.lowDiscrepancyShift);
        info.trueBridgeAttempts = ...
            info.trueBridgeAttempts + ...
            bridgeReport.attempts;
        info.stateChecks = ...
            info.stateChecks + ...
            bridgeReport.stateChecks;

        if bridgeAccepted
            sampleType = "true_bridge";
            info.trueBridgeSamples = ...
                info.trueBridgeSamples+1;
            consecutiveBridgeFailures = 0;
            bridgePeriodMultiplier = 1;
        else
            consecutiveBridgeFailures = ...
                consecutiveBridgeFailures + ...
                bridgeReport.attempts;

            if consecutiveBridgeFailures >= ...
                    obstacle.bridgeTest.failureCooldownThreshold && ...
                    bridgePeriodMultiplier == 1
                bridgePeriodMultiplier = ...
                    obstacle.bridgeTest.cooldownMultiplier;
                info.bridgeCooldownActivations = ...
                    info.bridgeCooldownActivations+1;
            end
        end
    end

    if bridgeTimedOut
        info.failureReason = ...
            "Bridge-test期间超过RRT时间预算";
        info.timedOut = true;
        break;
    end

    if ~bridgeAccepted && ...
            rand < options.localTreeSampleRate
        qRandom = sampleLocalTreeConfiguration( ...
            G1,obstacle.qMin,obstacle.qMax, ...
            options.localTreeSampleRadius);
        sampleType = "local_tree";
    elseif ~bridgeAccepted
        [qRandom,sampleType,activeRepairQueue] = ...
            sampleConfiguration( ...
            obstacle.qMin,obstacle.qMax, ...
            qStart,informedGoal,G2,guideConfigurations, ...
            activeRepairQueue,oppositeRepairQueue, ...
            dynamicGoalBias, ...
            options.guideSampleRate, ...
            options.oppositeTreeSampleRate, ...
            options.repairSampleRate, ...
            options.informedSampleRate, ...
            options.informedCorridorRadius, ...
            options.useLowDiscrepancySampling, ...
            options.lowDiscrepancyShift, ...
            iteration);
    end

    if G1.rootType == "start"
        repairStartQueue = activeRepairQueue;
    else
        repairGoalQueue = activeRepairQueue;
    end

    switch sampleType
        case "root_bias"
            info.rootBiasSamples = ...
                info.rootBiasSamples + 1;
        case "guide"
            info.guideSamples = ...
                info.guideSamples + 1;
        case "opposite_tree"
            info.oppositeTreeSamples = ...
                info.oppositeTreeSamples + 1;
        case "boundary_repair"
            info.boundaryRepairSamples = ...
                info.boundaryRepairSamples + 1;
        case "boundary_bridge"
            info.boundaryBridgeSamples = ...
                info.boundaryBridgeSamples + 1;
        case "true_bridge"
            % 已在bridge-test生成阶段计数。
        case "informed_corridor"
            info.informedSamples = ...
                info.informedSamples + 1;
        case "local_tree"
            info.localTreeSamples = ...
                info.localTreeSamples + 1;
        case "low_discrepancy"
            info.uniformSamples = ...
                info.uniformSamples + 1;
            info.lowDiscrepancySamples = ...
                info.lowDiscrepancySamples + 1;
        otherwise
            info.uniformSamples = ...
                info.uniformSamples + 1;
    end

    nearestIndex1 = nearestIndex( ...
        G1,qRandom,obstacle.weight, ...
        options.failurePenaltyDistance, ...
        options.maximumFailurePenaltyCount);

    if nearestIndex1 == 0
        info.dynamicDomainRejectedSamples = ...
            info.dynamicDomainRejectedSamples+1;
        [G1,G2] = putSmallerTreeFirst(G1,G2);
        continue;
    end

    qNearest1 = G1.V(nearestIndex1,:);
    localStepSize = adaptiveStepSize( ...
        obstacle.stepSize, ...
        G1.failureCount(nearestIndex1), ...
        options);

    if localStepSize < obstacle.stepSize
        info.adaptiveStepReductions = ...
            info.adaptiveStepReductions + 1;
    end

    qNew = steerConfiguration( ...
        qNearest1,qRandom, ...
        localStepSize,obstacle.weight);

    if weightedDistance( ...
            qNearest1,qNew,obstacle.weight) <= ...
            obstacle.zeroDistanceTolerance
        [G1,G2] = putSmallerTreeFirst(G1,G2);
        continue;
    end

    [edgeFree,edgeDetail,timedOut] = ...
        edgeFreeBudgeted( ...
            qNearest1,qNew,obstacle, ...
            searchTimer,options.maxPlanningTime);

    info.edgeChecks = info.edgeChecks + 1;
    info.stateChecks = ...
        info.stateChecks + edgeDetail.numberOfCheckedStates;
    info.lastEdgeDetail = edgeDetail;

    if timedOut
        info.failureReason = "扩展第一棵树时超过RRT时间预算";
        info.timedOut = true;
        break;
    end

    partialExtension = false;

    if ~edgeFree
        G1.failureCount(nearestIndex1) = ...
            G1.failureCount(nearestIndex1) + 1;
        G1 = restrictDynamicDomain( ...
            G1,nearestIndex1,obstacle);
        info.edgeFailureCounts = recordEdgeFailure( ...
            info.edgeFailureCounts,edgeDetail);

        if G1.rootType == "start"
            repairStartQueue = appendBoundaryRepairs( ...
                repairStartQueue,qNearest1, ...
                edgeDetail,obstacle,options);
        else
            repairGoalQueue = appendBoundaryRepairs( ...
                repairGoalQueue,qNearest1, ...
                edgeDetail,obstacle,options);
        end
    else
        G1.failureCount(nearestIndex1) = max( ...
            0,G1.failureCount(nearestIndex1)-1);
        G1 = relaxDynamicDomain( ...
            G1,nearestIndex1,obstacle);
    end

    if ~edgeFree && options.adaptivePartialExtension
        [partialExtension,qNew] = ...
            acceptedPartialEndpoint( ...
                qNearest1,edgeDetail, ...
                obstacle.weight, ...
                options.minimumPartialProgress);
    end

    if ~edgeFree && ~partialExtension
        [G1,G2] = putSmallerTreeFirst(G1,G2);
        continue;
    end

    if isDuplicateConfiguration( ...
            G1,qNew,obstacle.weight, ...
            options.duplicateNodeTolerance)
        info.duplicateNodesRejected = ...
            info.duplicateNodesRejected + 1;
        [G1,G2] = putSmallerTreeFirst(G1,G2);
        continue;
    end

    [G1,newIndex1] = addTreeNode( ...
        G1,qNew,nearestIndex1);

    if partialExtension
        info.partialExtensionsAccepted = ...
            info.partialExtensionsAccepted + 1;
    else
        info.fullExtensionsAccepted = ...
            info.fullExtensionsAccepted + 1;
    end

    %% 第二棵树贪婪连接到qNew

    nearestIndex2 = nearestIndex( ...
        G2,qNew,obstacle.weight, ...
        options.failurePenaltyDistance, ...
        options.maximumFailurePenaltyCount,false);
    qCurrent = G2.V(nearestIndex2,:);
    connectionIndex2 = nearestIndex2;
    info.minimumTreeDistance = min( ...
        info.minimumTreeDistance, ...
        weightedDistance(qCurrent,qNew,obstacle.weight));
    % 只有到达同一数值构型才算连接成功。若仅按较大的
    % connectTolerance停止，会在两棵树之间留下未经碰撞验证的间隙。
    reached = weightedDistance( ...
        qCurrent,qNew,obstacle.weight) <= ...
        obstacle.zeroDistanceTolerance;
    connectSliceTimer = tic;
    connectExtensions = 0;

    while ~reached
        if toc(searchTimer) >= options.maxPlanningTime
            info.failureReason = ...
                "贪婪Connect阶段超过RRT时间预算";
            info.timedOut = true;
            break;
        end

        % MATLAB rigid-body collision checking is comparatively expensive.
        % Keep CONNECT greedy, but schedule it in bounded slices so one
        % unlucky target cannot monopolize the entire online budget.  Every
        % accepted node remains in the tree and all six joints remain free.
        if connectExtensions >= ...
                options.maximumConnectExtensionsPerSlice || ...
                toc(connectSliceTimer) >= ...
                options.maximumConnectTimePerSlice
            info.connectSliceYields = ...
                info.connectSliceYields + 1;
            break;
        end

        qNext = steerConfiguration( ...
            qCurrent,qNew, ...
            adaptiveStepSize( ...
                obstacle.stepSize, ...
                G2.failureCount(connectionIndex2), ...
                options), ...
            obstacle.weight);

        if weightedDistance( ...
                qCurrent,qNext,obstacle.weight) <= ...
                obstacle.zeroDistanceTolerance
            break;
        end

        [connectFree,connectDetail,timedOut] = ...
            edgeFreeBudgeted( ...
                qCurrent,qNext,obstacle, ...
                searchTimer,options.maxPlanningTime);

        info.edgeChecks = info.edgeChecks + 1;
        info.stateChecks = ...
            info.stateChecks + ...
            connectDetail.numberOfCheckedStates;
        info.lastEdgeDetail = connectDetail;

        if timedOut
            info.failureReason = ...
                "贪婪Connect边检查期间超过RRT时间预算";
            info.timedOut = true;
            break;
        end

        if ~connectFree
            G2.failureCount(connectionIndex2) = ...
                G2.failureCount(connectionIndex2) + 1;
            G2 = restrictDynamicDomain( ...
                G2,connectionIndex2,obstacle);
            info.edgeFailureCounts = recordEdgeFailure( ...
                info.edgeFailureCounts,connectDetail);

            if G2.rootType == "start"
                repairStartQueue = appendBoundaryRepairs( ...
                    repairStartQueue,qCurrent, ...
                    connectDetail,obstacle,options);
            else
                repairGoalQueue = appendBoundaryRepairs( ...
                    repairGoalQueue,qCurrent, ...
                    connectDetail,obstacle,options);
            end

            if options.adaptivePartialExtension
                [partialConnect,qPartial] = ...
                    acceptedPartialEndpoint( ...
                        qCurrent,connectDetail, ...
                        obstacle.weight, ...
                        options.minimumPartialProgress);

                if partialConnect
                    if isDuplicateConfiguration( ...
                            G2,qPartial,obstacle.weight, ...
                            options.duplicateNodeTolerance)
                        info.duplicateNodesRejected = ...
                            info.duplicateNodesRejected + 1;
                    else
                        [G2,connectionIndex2] = ...
                            addTreeNode( ...
                                G2,qPartial,connectionIndex2);
                        info.partialExtensionsAccepted = ...
                            info.partialExtensionsAccepted + 1;
                        info.connectNodesAccepted = ...
                            info.connectNodesAccepted + 1;
                        qCurrent = qPartial;
                    end
                end
            end
            break;
        end

        G2.failureCount(connectionIndex2) = max( ...
            0,G2.failureCount(connectionIndex2)-1);
        G2 = relaxDynamicDomain( ...
            G2,connectionIndex2,obstacle);

        if isDuplicateConfiguration( ...
                G2,qNext,obstacle.weight, ...
                options.duplicateNodeTolerance)
            info.duplicateNodesRejected = ...
                info.duplicateNodesRejected + 1;
            break;
        end

        [G2,connectionIndex2] = ...
            addTreeNode(G2,qNext,connectionIndex2);

        info.fullExtensionsAccepted = ...
            info.fullExtensionsAccepted + 1;
        info.connectNodesAccepted = ...
            info.connectNodesAccepted + 1;
        connectExtensions = connectExtensions + 1;
        info.maximumConnectExtensionsObserved = max( ...
            info.maximumConnectExtensionsObserved, ...
            connectExtensions);

        qCurrent = qNext;
        info.minimumTreeDistance = min( ...
            info.minimumTreeDistance, ...
            weightedDistance(qCurrent,qNew,obstacle.weight));
        reached = weightedDistance( ...
            qCurrent,qNew,obstacle.weight) <= ...
            obstacle.zeroDistanceTolerance;
    end

    if info.timedOut
        break;
    end

    if reached
        path1 = traceTreePath(G1,newIndex1);
        path2 = traceTreePath(G2,connectionIndex2);

        if G1.rootType == "start"
            P = [path1;flipud(path2(1:end-1,:))];
            info.connectedGoalIndex = ...
                G2.goalIndex(connectionIndex2);
        else
            P = [path2;flipud(path1(1:end-1,:))];
            info.connectedGoalIndex = ...
                G1.goalIndex(newIndex1);
        end

        status = true;
        info.failureReason = "";
        break;
    end

    [G1,G2] = putSmallerTreeFirst(G1,G2);
end

if ~status && strlength(info.failureReason) == 0
    info.failureReason = ...
        "达到最大迭代次数，仍未找到候选路径";
end

info = finalizeInfo( ...
    info,G1,G2,P,status, ...
    obstacle,options,searchTimer, ...
    repairStartQueue,repairGoalQueue);

if options.printSummary
    fprintf( ...
        "RRT-Connect：成功=%d，迭代=%d，" + ...
        "状态检查=%d，耗时=%.3f s\n", ...
        status,info.iterations, ...
        info.stateChecks,info.searchTime);
end

end


function message = formatEndpointFailure(label,detail)

message = string(label) + ...
    "无效：" + string(detail.reason);

if isfield(detail,"exceptionIdentifier") && ...
        strlength(string(detail.exceptionIdentifier)) > 0
    message = message + ...
        "；异常标识：" + ...
        string(detail.exceptionIdentifier);
end

if isfield(detail,"exceptionMessage") && ...
        strlength(string(detail.exceptionMessage)) > 0
    message = message + ...
        "；底层信息：" + ...
        string(detail.exceptionMessage);
end

end


function options = localDefaults(options,obstacle)
%LOCALDEFAULTS 默认运行选项。

if ~isfield(options,"maxPlanningTime") || ...
        isempty(options.maxPlanningTime)
    if isfield(obstacle,"maxPlanningTime")
        options.maxPlanningTime = obstacle.maxPlanningTime;
    else
        options.maxPlanningTime = inf;
    end
end

if ~isfield(options,"randomSeed") || ...
        isempty(options.randomSeed)
    if isfield(obstacle,"randomSeed")
        options.randomSeed = obstacle.randomSeed;
    else
        options.randomSeed = 1;
    end
end

if ~isfield(options,"storeTrees") || isempty(options.storeTrees)
    options.storeTrees = false;
end

if ~isfield(options,"printSummary") || isempty(options.printSummary)
    options.printSummary = false;
end

if ~isfield(options,"adaptivePartialExtension") || ...
        isempty(options.adaptivePartialExtension)
    options.adaptivePartialExtension = true;
end

if ~isfield(options,"minimumPartialProgress") || ...
        isempty(options.minimumPartialProgress)
    options.minimumPartialProgress = 0;
end

if options.minimumPartialProgress <= 0
    if isfield(obstacle,"validationStep") && ...
            isfinite(obstacle.validationStep) && ...
            obstacle.validationStep > 0
        options.minimumPartialProgress = ...
            0.5*obstacle.validationStep;
    else
        options.minimumPartialProgress = 0.015;
    end
end

if ~isfield(options,"guideConfigurations") || ...
        isempty(options.guideConfigurations)
    options.guideConfigurations = ...
        zeros(0,numel(obstacle.qMin));
end

if ~isfield(options,"startRetractionOffsets") || ...
        isempty(options.startRetractionOffsets)
    options.startRetractionOffsets = ...
        zeros(0,numel(obstacle.qMin));
end

if ~isfield(options,"guideSampleRate") || ...
        isempty(options.guideSampleRate)
    options.guideSampleRate = 0.20;
end

if ~isfield(options,"oppositeTreeSampleRate") || ...
        isempty(options.oppositeTreeSampleRate)
    options.oppositeTreeSampleRate = 0.08;
end

if ~isfield(options,"repairSampleRate") || ...
        isempty(options.repairSampleRate)
    options.repairSampleRate = 0.25;
end

if ~isfield(options,"informedSampleRate") || ...
        isempty(options.informedSampleRate)
    options.informedSampleRate = 0.25;
end

if ~isfield(options,"informedCorridorRadius") || ...
        isempty(options.informedCorridorRadius)
    options.informedCorridorRadius = 0.25;
end

if ~isfield(options,"localTreeSampleRate") || ...
        isempty(options.localTreeSampleRate)
    options.localTreeSampleRate = 0.30;
end

if ~isfield(options,"localTreeSampleRadius") || ...
        isempty(options.localTreeSampleRadius)
    options.localTreeSampleRadius = 0.08;
end

if ~isfield(options,"maximumGoalBias") || ...
        isempty(options.maximumGoalBias)
    options.maximumGoalBias = min(0.25, ...
        max(obstacle.goalBias,2*obstacle.goalBias));
end

if ~isfield(options,"repairRadius") || ...
        isempty(options.repairRadius)
    options.repairRadius = 0.08;
end

if ~isfield(options,"repairQueueLimit") || ...
        isempty(options.repairQueueLimit)
    options.repairQueueLimit = 32;
end

if ~isfield(options,"repairsPerFailure") || ...
        isempty(options.repairsPerFailure)
    options.repairsPerFailure = 2;
end

if ~isfield(options,"useLowDiscrepancySampling") || ...
        isempty(options.useLowDiscrepancySampling)
    options.useLowDiscrepancySampling = true;
end

if ~isfield(options,"lowDiscrepancyShift") || ...
        isempty(options.lowDiscrepancyShift)
    n = numel(obstacle.qMin);
    options.lowDiscrepancyShift = mod( ...
        (1:n).*0.618033988749895 + ...
        options.randomSeed.*0.414213562373095,1);
end

if ~isfield(options,"adaptiveStepReduction") || ...
        isempty(options.adaptiveStepReduction)
    options.adaptiveStepReduction = 0.65;
end

if ~isfield(options,"minimumAdaptiveStep") || ...
        isempty(options.minimumAdaptiveStep)
    options.minimumAdaptiveStep = max( ...
        2*options.minimumPartialProgress, ...
        0.30*obstacle.stepSize);
end

if ~isfield(options,"failurePenaltyDistance") || ...
        isempty(options.failurePenaltyDistance)
    options.failurePenaltyDistance = 0.035;
end

if ~isfield(options,"maximumFailurePenaltyCount") || ...
        isempty(options.maximumFailurePenaltyCount)
    options.maximumFailurePenaltyCount = 12;
end

if ~isfield(options,"duplicateNodeTolerance") || ...
        isempty(options.duplicateNodeTolerance)
    options.duplicateNodeTolerance = max( ...
        1e-8,0.25*options.minimumPartialProgress);
end

if ~isfield(options,"directEdgeTimePerGoal") || ...
        isempty(options.directEdgeTimePerGoal)
    if isfield(obstacle,"directEdgeTimePerGoal")
        options.directEdgeTimePerGoal = ...
            obstacle.directEdgeTimePerGoal;
    else
        options.directEdgeTimePerGoal = 0.08;
    end
end

if ~isfield(options,"maximumDirectGoalChecks") || ...
        isempty(options.maximumDirectGoalChecks)
    options.maximumDirectGoalChecks = 4;
end

if ~isfield(options,"maximumConnectExtensionsPerSlice") || ...
        isempty(options.maximumConnectExtensionsPerSlice)
    options.maximumConnectExtensionsPerSlice = 5;
end

if ~isfield(options,"maximumConnectTimePerSlice") || ...
        isempty(options.maximumConnectTimePerSlice)
    options.maximumConnectTimePerSlice = 0.12;
end

end


function obstacle = normalizeObstacle(obstacle,n,options)
%NORMALIZEOBSTACLE 补齐搜索需要的字段。

required = ["qMin","qMax"];
for k = 1:numel(required)
    if ~isfield(obstacle,char(required(k)))
        error("obstacle缺少字段%s。",required(k));
    end
end

obstacle.qMin = obstacle.qMin(:).';
obstacle.qMax = obstacle.qMax(:).';

if numel(obstacle.qMin) ~= n || ...
        numel(obstacle.qMax) ~= n
    error("qMin、qMax与关节向量维数不一致。");
end

if ~isfield(obstacle,"weight")
    if isfield(obstacle,"Weight")
        obstacle.weight = obstacle.Weight;
    else
        obstacle.weight = ...
            1./(obstacle.qMax-obstacle.qMin).^2;
    end
end

obstacle.weight = obstacle.weight(:).';

if ~isfield(obstacle,"stepSize")
    obstacle.stepSize = 0.08;
end

if ~isfield(obstacle,"goalBias")
    obstacle.goalBias = 0.10;
end

if ~isfield(obstacle,"zeroDistanceTolerance")
    obstacle.zeroDistanceTolerance = 1e-14;
end

if ~isfield(obstacle,"maxJointStep")
    obstacle.maxJointStep = deg2rad(2);
end

if isscalar(obstacle.maxJointStep)
    obstacle.maxJointStep = ...
        repmat(obstacle.maxJointStep,1,n);
else
    obstacle.maxJointStep = ...
        obstacle.maxJointStep(:).';
end

if ~isfield(obstacle,"validationStep")
    obstacle.validationStep = 0.03;
end

if ~isfield(obstacle,"maxEdgeSamples")
    obstacle.maxEdgeSamples = 1000;
end

% 对子结构逐字段规范化。v15只在整个子结构缺失时补默认值，而且把
% “enabled不是logical”也误报为“字段不完整”。MATLAB结构经过旧脚本、
% MAT文件或数值Name-Value传递后，逻辑量可能表现为数值0/1；这不应
% 阻止RRT进入搜索。
if isfield(obstacle,"dynamicDomain")
    dynamicInput = obstacle.dynamicDomain;
else
    dynamicInput = [];
end
obstacle.dynamicDomain = normalizeDynamicDomain(dynamicInput);

if isfield(obstacle,"bridgeTest")
    bridgeInput = obstacle.bridgeTest;
else
    bridgeInput = [];
end
obstacle.bridgeTest = normalizeBridgeTest(bridgeInput);

obstacle.maxPlanningTime = options.maxPlanningTime;

if numel(obstacle.weight) ~= n || ...
        any(~isfinite(obstacle.weight)) || ...
        any(obstacle.weight <= 0)
    error("obstacle.weight必须是1×%d有限正数向量。",n);
end

if ~isscalar(obstacle.stepSize) || ...
        ~isfinite(obstacle.stepSize) || ...
        obstacle.stepSize <= 0 || ...
        numel(obstacle.maxJointStep) ~= n || ...
        any(~isfinite(obstacle.maxJointStep)) || ...
        any(obstacle.maxJointStep <= 0) || ...
        ~isscalar(obstacle.validationStep) || ...
        ~isfinite(obstacle.validationStep) || ...
        obstacle.validationStep <= 0
    error("stepSize、maxJointStep和validationStep必须大于0。");
end

if ~isscalar(obstacle.maxEdgeSamples) || ...
        ~isfinite(obstacle.maxEdgeSamples) || ...
        obstacle.maxEdgeSamples < 1 || ...
        obstacle.maxEdgeSamples ~= floor(obstacle.maxEdgeSamples)
    error("maxEdgeSamples必须是正整数。");
end

if obstacle.goalBias < 0 || obstacle.goalBias > 1
    error("goalBias必须位于[0,1]。");
end

if ~isscalar(options.directEdgeTimePerGoal) || ...
        ~isfinite(options.directEdgeTimePerGoal) || ...
        options.directEdgeTimePerGoal <= 0
    error("directEdgeTimePerGoal必须为有限正标量。");
end

if ~isscalar(options.maximumConnectTimePerSlice) || ...
        ~isfinite(options.maximumConnectTimePerSlice) || ...
        options.maximumConnectTimePerSlice <= 0
    error("maximumConnectTimePerSlice必须为有限正标量。");
end

if ~isscalar(options.localTreeSampleRate) || ...
        ~isfinite(options.localTreeSampleRate) || ...
        options.localTreeSampleRate < 0 || ...
        options.localTreeSampleRate >= 1 || ...
        ~isscalar(options.localTreeSampleRadius) || ...
        ~isfinite(options.localTreeSampleRadius) || ...
        options.localTreeSampleRadius <= 0
    error("localTreeSampleRate或localTreeSampleRadius无效。");
end

if ~isnumeric(options.startRetractionOffsets) || ...
        size(options.startRetractionOffsets,2) ~= n || ...
        any(~isfinite(options.startRetractionOffsets),"all")
    error( ...
        "startRetractionOffsets必须是有限的M×%d数值矩阵。",n);
end

validateDynamicDomainAndBridge(obstacle);

guidedRate = options.maximumGoalBias + ...
    options.guideSampleRate + ...
    options.oppositeTreeSampleRate + ...
    options.repairSampleRate + ...
    options.informedSampleRate;

if any(~isfinite([ ...
        options.guideSampleRate, ...
        options.oppositeTreeSampleRate, ...
        options.repairSampleRate, ...
        options.informedSampleRate])) || ...
        options.guideSampleRate < 0 || ...
        options.oppositeTreeSampleRate < 0 || ...
        options.repairSampleRate < 0 || ...
        options.informedSampleRate < 0 || ...
        guidedRate > 1
    error( ...
        "maximumGoalBias及各引导采样概率" + ...
        "必须非负且总和不超过1。");
end

if ~isscalar(options.maximumGoalBias) || ...
        ~isfinite(options.maximumGoalBias) || ...
        options.maximumGoalBias < obstacle.goalBias || ...
        options.maximumGoalBias > 1
    error("maximumGoalBias必须位于[goalBias,1]。");
end

if ~isscalar(options.informedCorridorRadius) || ...
        ~isfinite(options.informedCorridorRadius) || ...
        options.informedCorridorRadius <= 0 || ...
        options.informedCorridorRadius > 1
    error("informedCorridorRadius必须位于(0,1]。");
end

if ~isscalar(options.minimumPartialProgress) || ...
        ~isfinite(options.minimumPartialProgress) || ...
        options.minimumPartialProgress <= 0
    error("minimumPartialProgress必须是有限正标量。");
end

if ~(islogical(options.adaptivePartialExtension) && ...
        isscalar(options.adaptivePartialExtension))
    error("adaptivePartialExtension必须是逻辑标量。");
end

if ~(islogical(options.useLowDiscrepancySampling) && ...
        isscalar(options.useLowDiscrepancySampling))
    error("useLowDiscrepancySampling必须是逻辑标量。");
end

n = numel(obstacle.qMin);
if ~isnumeric(options.lowDiscrepancyShift) || ...
        numel(options.lowDiscrepancyShift) ~= n || ...
        any(~isfinite(options.lowDiscrepancyShift))
    error("lowDiscrepancyShift必须是有限1×%d向量。",n);
end
options.lowDiscrepancyShift = ...
    options.lowDiscrepancyShift(:).';

positiveScalars = [ ...
    options.repairRadius, ...
    options.minimumAdaptiveStep, ...
    options.failurePenaltyDistance, ...
    options.duplicateNodeTolerance];
if any(~isfinite(positiveScalars)) || ...
        any(positiveScalars <= 0)
    error( ...
        "repairRadius、minimumAdaptiveStep、" + ...
        "failurePenaltyDistance和duplicateNodeTolerance" + ...
        "必须为有限正标量。");
end

if options.minimumAdaptiveStep > obstacle.stepSize
    error("minimumAdaptiveStep不能大于RRT搜索步长。");
end

if ~isscalar(options.adaptiveStepReduction) || ...
        ~isfinite(options.adaptiveStepReduction) || ...
        options.adaptiveStepReduction <= 0 || ...
        options.adaptiveStepReduction >= 1
    error("adaptiveStepReduction必须位于(0,1)。");
end

positiveIntegers = [ ...
    options.repairQueueLimit, ...
    options.repairsPerFailure, ...
    options.maximumFailurePenaltyCount, ...
    options.maximumDirectGoalChecks, ...
    options.maximumConnectExtensionsPerSlice];
if any(~isfinite(positiveIntegers)) || ...
        any(positiveIntegers < 1) || ...
        any(positiveIntegers ~= floor(positiveIntegers))
    error( ...
        "repairQueueLimit、repairsPerFailure和" + ...
        "maximumFailurePenaltyCount必须是正整数。");
end

end


function validateDynamicDomainAndBridge(obstacle)

dynamic = obstacle.dynamicDomain;
if ~isstruct(dynamic) || ~isscalar(dynamic) || ...
        ~isfield(dynamic,"enabled") || ...
        ~isfield(dynamic,"radius") || ...
        ~isfield(dynamic,"shrinkFactor") || ...
        ~isfield(dynamic,"minimumRadius")
    error( ...
        "RRT_planning_budgeted:IncompleteDynamicDomain", ...
        "obstacle.dynamicDomain字段不完整。");
end

if ~(islogical(dynamic.enabled) && isscalar(dynamic.enabled)) || ...
        ~allFiniteScalars([ ...
            dynamic.radius, ...
            dynamic.shrinkFactor, ...
            dynamic.minimumRadius]) || ...
        dynamic.radius <= 0 || ...
        dynamic.minimumRadius <= 0 || ...
        dynamic.minimumRadius > dynamic.radius || ...
        dynamic.shrinkFactor <= 0 || ...
        dynamic.shrinkFactor >= 1
    error( ...
        "RRT_planning_budgeted:InvalidDynamicDomain", ...
        "obstacle.dynamicDomain数值无效。");
end

bridge = obstacle.bridgeTest;
if ~isstruct(bridge) || ~isscalar(bridge) || ...
        ~isfield(bridge,"enabled") || ...
        ~isfield(bridge,"period") || ...
        ~isfield(bridge,"radius") || ...
        ~isfield(bridge,"attempts") || ...
        ~isfield(bridge,"failureCooldownThreshold") || ...
        ~isfield(bridge,"cooldownMultiplier")
    error( ...
        "RRT_planning_budgeted:IncompleteBridgeTest", ...
        "obstacle.bridgeTest字段不完整。");
end

if ~(islogical(bridge.enabled) && isscalar(bridge.enabled)) || ...
        ~allFiniteScalars([ ...
            bridge.period,bridge.radius,bridge.attempts, ...
            bridge.failureCooldownThreshold, ...
            bridge.cooldownMultiplier]) || ...
        bridge.period < 1 || ...
        bridge.period ~= floor(bridge.period) || ...
        bridge.radius <= 0 || ...
        bridge.attempts < 1 || ...
        bridge.attempts ~= floor(bridge.attempts) || ...
        bridge.failureCooldownThreshold < 1 || ...
        bridge.failureCooldownThreshold ~= ...
            floor(bridge.failureCooldownThreshold) || ...
        bridge.cooldownMultiplier < 1 || ...
        bridge.cooldownMultiplier ~= ...
            floor(bridge.cooldownMultiplier)
    error( ...
        "RRT_planning_budgeted:InvalidBridgeTest", ...
        "obstacle.bridgeTest数值无效。");
end

end


function dynamic = normalizeDynamicDomain(input)
%NORMALIZEDYNAMICDOMAIN 兼容缺字段及逻辑0/1表示。

defaults = struct( ...
    "enabled",false, ...
    "radius",0.28, ...
    "shrinkFactor",0.82, ...
    "minimumRadius",0.08);

dynamic = mergeScalarStructWithDefaults( ...
    input,defaults,"dynamicDomain");
dynamic.enabled = normalizeBinaryLogical( ...
    dynamic.enabled,"dynamicDomain.enabled");

end


function bridge = normalizeBridgeTest(input)
%NORMALIZEBRIDGETEST 兼容缺字段及逻辑0/1表示。

defaults = struct( ...
    "enabled",false, ...
    "period",20, ...
    "radius",0.10, ...
    "attempts",1, ...
    "failureCooldownThreshold",24, ...
    "cooldownMultiplier",4);

bridge = mergeScalarStructWithDefaults( ...
    input,defaults,"bridgeTest");
bridge.enabled = normalizeBinaryLogical( ...
    bridge.enabled,"bridgeTest.enabled");

end


function output = mergeScalarStructWithDefaults( ...
    input,defaults,structureName)

if isempty(input)
    output = defaults;
    return;
end

if ~isstruct(input) || ~isscalar(input)
    error( ...
        "RRT_planning_budgeted:InvalidOptionStructure", ...
        "obstacle.%s必须是标量结构体。", ...
        structureName);
end

output = input;
names = fieldnames(defaults);

for fieldIndex = 1:numel(names)
    name = names{fieldIndex};
    if ~isfield(output,name) || isempty(output.(name))
        output.(name) = defaults.(name);
    end
end

end


function value = normalizeBinaryLogical(value,name)

isLogicalScalar = islogical(value) && isscalar(value);
isBinaryNumeric = isnumeric(value) && isscalar(value) && ...
    isfinite(value) && any(value == [0,1]);

if ~(isLogicalScalar || isBinaryNumeric)
    error( ...
        "RRT_planning_budgeted:InvalidLogicalOption", ...
        "%s必须是逻辑标量或数值0/1。",name);
end

value = logical(value);

end


function valid = allFiniteScalars(values)

valid = isnumeric(values) && isvector(values) && ...
    all(isfinite(values));

end


function tree = makeTree(roots,rootType,goalIndices)
%MAKETREE 创建单根起点树或多根目标森林。

tree.V = roots;
tree.parent = zeros(size(roots,1),1);
tree.E = zeros(0,2);
tree.rootType = rootType;
tree.failureCount = zeros(size(roots,1),1);
tree.domainRadius = inf(size(roots,1),1);

if rootType == "goal"
    tree.goalIndex = goalIndices(:);
else
    tree.goalIndex = zeros(size(roots,1),1);
end

end


function [tree,newIndex] = addTreeNode(tree,q,parentIndex)
%ADDTREENODE 向树中加入一个节点。

newIndex = size(tree.V,1) + 1;
tree.V(newIndex,:) = q;
tree.parent(newIndex,1) = parentIndex;
tree.E(end+1,:) = [parentIndex,newIndex];
tree.failureCount(newIndex,1) = 0;
tree.domainRadius(newIndex,1) = inf;
tree.goalIndex(newIndex,1) = ...
    tree.goalIndex(parentIndex);

end


function [tree,report,timedOut] = seedStartRetractionChain( ...
    tree,qStart,offsets,obstacle,timer,maxTime)
%SEEDSTARTRETRACTIONCHAIN 逐边认证并加入起点窄通道脱困节点。
report = struct( ...
    "edgeChecks",0, ...
    "stateChecks",0, ...
    "acceptedNodes",0);
timedOut = false;

if isempty(offsets)
    return;
end

for k = 1:size(offsets,1)
    if toc(timer) >= maxTime
        timedOut = true;
        return;
    end

    qCandidate = min(max( ...
        qStart+offsets(k,:),obstacle.qMin),obstacle.qMax);
    qFrom = tree.V(end,:);
    parentIndex = size(tree.V,1);
    if weightedDistance( ...
            qFrom,qCandidate,obstacle.weight) <= ...
            obstacle.zeroDistanceTolerance
        continue;
    end

    [edgeIsFree,edgeDetail,timedOut] = edgeFreeBudgeted( ...
        qFrom,qCandidate,obstacle,timer,maxTime);
    report.edgeChecks = report.edgeChecks + 1;
    report.stateChecks = report.stateChecks + ...
        edgeDetail.numberOfCheckedStates;
    if timedOut || ~edgeIsFree
        return;
    end

    [tree,~] = addTreeNode(tree,qCandidate,parentIndex);
    report.acceptedNodes = report.acceptedNodes + 1;
end

end


function index = nearestIndex( ...
    tree,q,weight,failurePenaltyDistance, ...
    maximumFailurePenaltyCount,applyDynamicDomain)
%NEARESTINDEX 向量化加权最近邻，并温和抑制反复失败节点。

if nargin < 6
    applyDynamicDomain = true;
end

difference = tree.V - q;
distanceSquared = ...
    sum((difference.^2).*weight,2);

failurePenalty = ...
    min(tree.failureCount,maximumFailurePenaltyCount) .* ...
    failurePenaltyDistance.^2;

score = distanceSquared+failurePenalty;

if applyDynamicDomain && isfield(tree,"domainRadius")
    distance = sqrt(distanceSquared);
    eligible = ...
        ~isfinite(tree.domainRadius) | ...
        distance <= tree.domainRadius;

    % 在所有采样域覆盖q的节点中选最近者。v16仅检查全树最近节点，
    % 该节点受限时会遮挡仍可扩展的第二近节点，真实回归因此丢弃了
    % 75%左右的样本。
    if ~any(eligible)
        index = 0;
        return;
    end
    score(~eligible) = inf;
end

[~,index] = min(score);

end


function [q,sampleType,repairQueue] = sampleConfiguration( ...
    qMin,qMax,qStart,qGoal,oppositeTree,guideConfigurations, ...
    repairQueue,oppositeRepairQueue,goalBias,guideSampleRate, ...
    oppositeTreeSampleRate,repairSampleRate, ...
    informedSampleRate,informedCorridorRadius, ...
    useLowDiscrepancySampling,lowDiscrepancyShift, ...
    lowDiscrepancyIndex)
%SAMPLECONFIGURATION 动态目标偏置、椭球走廊与全局低差异混合采样。

draw = rand;

if isempty(guideConfigurations)
    guideSampleRate = 0;
end

if isempty(repairQueue)
    repairSampleRate = 0;
end

if draw < goalBias
    rootIndices = find(oppositeTree.parent == 0);
    q = oppositeTree.V( ...
        rootIndices(randi(numel(rootIndices))),:);
    sampleType = "root_bias";
elseif ~isempty(guideConfigurations) && ...
        draw < goalBias + guideSampleRate
    index = randi(size(guideConfigurations,1));
    q = guideConfigurations(index,:);
    sampleType = "guide";
elseif draw < ...
        goalBias + guideSampleRate + ...
        oppositeTreeSampleRate
    index = randi(size(oppositeTree.V,1));
    q = oppositeTree.V(index,:);
    sampleType = "opposite_tree";
elseif ~isempty(repairQueue) && ...
        draw < goalBias + guideSampleRate + ...
        oppositeTreeSampleRate + repairSampleRate
    % 只复用当前树实际失败边上的最后安全前缀。两个独立安全构型的
    % 算术中点在关节空间中并不保证安全，不能冒充bridge-test样本。
    q = repairQueue(end,:);
    repairQueue(end,:) = [];
    sampleType = "boundary_repair";
elseif draw < goalBias + guideSampleRate + ...
        oppositeTreeSampleRate + repairSampleRate + ...
        informedSampleRate
    q = sampleInformedCorridor( ...
        qMin,qMax,qStart,qGoal, ...
        informedCorridorRadius, ...
        lowDiscrepancyShift,lowDiscrepancyIndex);
    sampleType = "informed_corridor";
else
    if useLowDiscrepancySampling
        unitPoint = lowDiscrepancyPoint( ...
            lowDiscrepancyIndex,numel(qMin), ...
            lowDiscrepancyShift);
        q = qMin + unitPoint.*(qMax-qMin);
        sampleType = "low_discrepancy";
    else
        q = qMin + rand(size(qMin)).*(qMax-qMin);
        sampleType = "uniform";
    end
end

end


function q = sampleLocalTreeConfiguration( ...
    tree,qMin,qMax,radius)

nodeIndex = randi(size(tree.V,1));
jointRange = qMax-qMin;
direction = 2*rand(1,numel(qMin))-1;
directionNorm = norm(direction);
if directionNorm <= 1e-12
    direction(1) = 1;
    directionNorm = 1;
end
direction = direction/directionNorm;
radialScale = rand^(1/numel(qMin));
q = tree.V(nodeIndex,:) + ...
    radius*radialScale*direction.*jointRange;
q = min(qMax,max(qMin,q));

end


function q = sampleInformedCorridor( ...
    qMin,qMax,qStart,qGoal,radius,shift,index)
%SAMPLEINFORMEDCORRIDOR
% 在归一化关节空间的起终点线段周围生成椭球形走廊样本。
% 横截面在两端收缩到零、中点最大；全局低差异分支仍负责完备覆盖。

n = numel(qMin);
jointRange = qMax-qMin;
uStart = (qStart-qMin)./jointRange;
uGoal = (qGoal-qMin)./jointRange;

unitPoint = lowDiscrepancyPoint(index,n+1, ...
    [shift(:).',mod(sum(shift)+0.381966011250105,1)]);
alpha = unitPoint(1);

direction = 2*unitPoint(2:end)-1;
axisVector = uGoal-uStart;
axisNormSquared = sum(axisVector.^2);

if axisNormSquared > 1e-14
    direction = direction - ...
        dot(direction,axisVector)/axisNormSquared * ...
        axisVector;
end

directionNorm = norm(direction);
if directionNorm <= 1e-12
    direction = zeros(1,n);
    [~,axisIndex] = min(abs(axisVector));
    direction(axisIndex) = 1;
    directionNorm = 1;
end
direction = direction/directionNorm;

radialPower = unitPoint(end)^(1/max(1,n-1));
crossSection = sqrt(max(0,1-(2*alpha-1)^2));
u = (1-alpha)*uStart + alpha*uGoal + ...
    radius*radialPower*crossSection*direction;
u = min(1,max(0,u));
q = qMin + u.*jointRange;

end


function [accepted,qPartial] = acceptedPartialEndpoint( ...
    qFrom,edgeDetail,weight,minimumProgress)
%ACCEPTEDPARTIALENDPOINT 接收碰撞边中已经完整验证的安全前缀。

accepted = false;
qPartial = [];

if ~isfield(edgeDetail,"lastValidConfiguration") || ...
        isempty(edgeDetail.lastValidConfiguration)
    return;
end

qCandidate = edgeDetail.lastValidConfiguration(:).';
progress = weightedDistance(qFrom,qCandidate,weight);

if progress < minimumProgress
    return;
end

accepted = true;
qPartial = qCandidate;

end


function stepSize = adaptiveStepSize( ...
    nominalStep,failureCount,options)
%ADAPTIVESTEPSIZE 边界节点连续失败时逐级缩短Extend步长。

level = min( ...
    max(0,failureCount), ...
    options.maximumFailurePenaltyCount);

stepSize = nominalStep .* ...
    options.adaptiveStepReduction.^level;
stepSize = max( ...
    options.minimumAdaptiveStep,stepSize);

end


function duplicate = isDuplicateConfiguration( ...
    tree,q,weight,tolerance)
%ISDUPLICATECONFIGURATION 防止安全前缀在同一位置反复堆点。

difference = tree.V-q;
distanceSquared = ...
    sum((difference.^2).*weight,2);
duplicate = any( ...
    distanceSquared <= tolerance.^2);

end


function queue = appendBoundaryRepairs( ...
    queue,qFrom,edgeDetail,obstacle,options)
%APPENDBOUNDARYREPAIRS
% 从碰撞边最后安全点构造与碰撞方向正交的局部绕行候选。
%
% 候选本身不会绕过碰撞检查；被采样后仍由edgeFreeBudgeted逐状态验证。

if ~isfield(edgeDetail,"failedConfiguration") || ...
        isempty(edgeDetail.failedConfiguration)
    return;
end

if isfield(edgeDetail,"lastValidConfiguration") && ...
        ~isempty(edgeDetail.lastValidConfiguration)
    center = edgeDetail.lastValidConfiguration(:).';
else
    center = qFrom(:).';
end

failed = edgeDetail.failedConfiguration(:).';
jointRange = obstacle.qMax-obstacle.qMin;

direction = (failed-center)./jointRange;
directionNorm = norm(direction);

if directionNorm <= obstacle.zeroDistanceTolerance
    direction = (failed-qFrom)./jointRange;
    directionNorm = norm(direction);
end

if directionNorm <= obstacle.zeroDistanceTolerance
    return;
end

direction = direction./directionNorm;
centerUnit = (center-obstacle.qMin)./jointRange;

% 优先改变与碰撞方向最不一致的单个关节，并成对检查正负两侧。
% 相比v10每次随机同时改变六个关节，这种坐标轴逃逸更容易沿盒状
% 障碍物边界形成可复用的通道，也不会把队列塞满彼此相近的随机点。
[~,axisOrder] = sort(abs(direction),"ascend");

for repairIndex = 1:options.repairsPerFailure
    pairIndex = ceil(repairIndex/2);
    axisIndex = axisOrder( ...
        1+mod(pairIndex-1,numel(axisOrder)));
    tangent = zeros(size(direction));
    tangent(axisIndex) = 1;

    if mod(repairIndex,2) == 0
        tangent(axisIndex) = -1;
    end

    candidateUnit = centerUnit + ...
        options.repairRadius.*tangent;
    candidateUnit = min(1,max(0,candidateUnit));
    candidate = obstacle.qMin + ...
        candidateUnit.*jointRange;

    if weightedDistance( ...
            center,candidate,obstacle.weight) < ...
            options.minimumPartialProgress
        continue;
    end

    if ~isempty(queue)
        difference = queue-candidate;
        distanceSquared = ...
            sum((difference.^2).*obstacle.weight,2);
        if any(distanceSquared <= ...
                options.duplicateNodeTolerance.^2)
            continue;
        end
    end

    queue(end+1,:) = candidate; %#ok<AGROW>
end

if size(queue,1) > options.repairQueueLimit
    queue = queue( ...
        end-options.repairQueueLimit+1:end,:);
end

end


function tree = restrictDynamicDomain( ...
    tree,nodeIndex,obstacle)
%RESTRICTDYNAMICDOMAIN 碰撞边界节点的Voronoi域收缩。

if ~obstacle.dynamicDomain.enabled
    return;
end

currentRadius = tree.domainRadius(nodeIndex);
if isfinite(currentRadius)
    newRadius = max( ...
        obstacle.dynamicDomain.minimumRadius, ...
        currentRadius* ...
            obstacle.dynamicDomain.shrinkFactor);
else
    newRadius = obstacle.dynamicDomain.radius;
end

tree.domainRadius(nodeIndex) = newRadius;

end


function tree = relaxDynamicDomain( ...
    tree,nodeIndex,obstacle)
%RELAXDYNAMICDOMAIN 成功扩展后逐步恢复节点采样域。

if ~obstacle.dynamicDomain.enabled || ...
        ~isfinite(tree.domainRadius(nodeIndex))
    return;
end

newRadius = tree.domainRadius(nodeIndex) / ...
    obstacle.dynamicDomain.shrinkFactor;

if newRadius >= obstacle.dynamicDomain.radius
    tree.domainRadius(nodeIndex) = inf;
else
    tree.domainRadius(nodeIndex) = newRadius;
end

end


function [accepted,qBridge,report,timedOut] = ...
    sampleBridgeTestConfiguration( ...
        obstacle,timer,maxTime,sequenceIndex,shift)
%SAMPLEBRIDGETESTCONFIGURATION 经典bridge test窄通道采样。
%
% 两个邻近端点都位于碰撞区而中点位于自由空间时，中点更可能落在
% 窄通道中心。所有判断仍使用当前搜索碰撞后端。

accepted = false;
qBridge = [];
timedOut = false;
report = struct("attempts",0,"stateChecks",0);
n = obstacle.nq;
jointRange = obstacle.qMax-obstacle.qMin;

for attemptIndex = 1:obstacle.bridgeTest.attempts
    if toc(timer) >= maxTime
        timedOut = true;
        return;
    end

    report.attempts = report.attempts+1;
    baseUnit = lowDiscrepancyPoint( ...
        sequenceIndex+attemptIndex,n,shift);
    directionUnit = 2*lowDiscrepancyPoint( ...
        sequenceIndex+101*attemptIndex,n, ...
        mod(shift+0.381966011250105,1))-1;
    directionNorm = norm(directionUnit);

    if directionNorm <= 1e-12
        continue;
    end

    directionUnit = directionUnit/directionNorm;
    qFirst = obstacle.qMin + ...
        baseUnit.*jointRange;
    qSecondUnit = min(1,max(0, ...
        baseUnit + ...
        obstacle.bridgeTest.radius.*directionUnit));
    qSecond = obstacle.qMin + ...
        qSecondUnit.*jointRange;

    [firstValid,~] = ...
        RRT_StateValid(qFirst,obstacle);
    report.stateChecks = report.stateChecks+1;

    if firstValid
        continue;
    end

    if toc(timer) >= maxTime
        timedOut = true;
        return;
    end

    [secondValid,~] = ...
        RRT_StateValid(qSecond,obstacle);
    report.stateChecks = report.stateChecks+1;

    if secondValid
        continue;
    end

    qMiddle = 0.5*(qFirst+qSecond);

    if toc(timer) >= maxTime
        timedOut = true;
        return;
    end

    [middleValid,~] = ...
        RRT_StateValid(qMiddle,obstacle);
    report.stateChecks = report.stateChecks+1;

    if middleValid
        accepted = true;
        qBridge = qMiddle;
        return;
    end
end

end


function unitPoint = lowDiscrepancyPoint(index,n,shift)
%LOWDISCREPANCYPOINT 生成不依赖额外工具箱的Halton低差异点。

primeBases = [ ...
    2,3,5,7,11,13,17,19,23,29,31,37, ...
    41,43,47,53,59,61,67,71];

if n > numel(primeBases)
    error( ...
        "lowDiscrepancyPoint最多支持%d维。", ...
        numel(primeBases));
end

unitPoint = zeros(1,n);

for dimension = 1:n
    unitPoint(dimension) = ...
        radicalInverse(index,primeBases(dimension));
end

unitPoint = mod( ...
    unitPoint+shift(:).',1);

end


function value = radicalInverse(index,base)
%RADICALINVERSE Halton序列的一维基数反演。

value = 0;
factor = 1/base;
integer = index;

while integer > 0
    digit = mod(integer,base);
    value = value + digit*factor;
    integer = floor(integer/base);
    factor = factor/base;
end

end


function qNew = steerConfiguration(qFrom,qTo,stepSize,weight)
%STEERCONFIGURATION 按加权距离向目标前进一步。

distance = weightedDistance(qFrom,qTo,weight);

if distance <= stepSize
    qNew = qTo;
else
    qNew = qFrom + ...
        (stepSize/distance).*(qTo-qFrom);
end

end


function distance = weightedDistance(qA,qB,weight)
%WEIGHTEDDISTANCE 加权欧氏关节距离。

difference = qB-qA;
distance = sqrt(sum(weight.*difference.^2));

end


function path = traceTreePath(tree,index)
%TRACETREEPATH 从节点回溯到根，并按根到节点排序。

indices = index;

while tree.parent(indices(1)) ~= 0
    indices = [tree.parent(indices(1));indices]; %#ok<AGROW>
end

path = tree.V(indices,:);

end


function [tree1,tree2] = putSmallerTreeFirst(tree1,tree2)
%PUTSMALLERTREEFIRST 下一轮优先扩展节点较少的树。

if size(tree2.V,1) < size(tree1.V,1)
    temporary = tree1;
    tree1 = tree2;
    tree2 = temporary;
end

end


function [isFree,detail,timedOut] = ...
    edgeFreeBudgeted(qFrom,qTo,obstacle,timer,maxTime)
%EDGEFREEBUDGETED 可在边内部响应时间预算的碰撞检测。
%
% qFrom是树中已验证节点，所以只检查alpha>0的状态，避免每条边
% 重复检查起点。

qFrom = qFrom(:).';
qTo = qTo(:).';
delta = qTo-qFrom;

detail = struct();
detail.numberOfCheckedStates = 0;
detail.failedAlpha = NaN;
detail.failedConfiguration = [];
detail.stateDetail = [];
detail.reason = "";
detail.lastValidAlpha = 0;
detail.lastValidConfiguration = [];

timedOut = false;
isFree = false;

if max(abs(delta)) <= obstacle.zeroDistanceTolerance
    isFree = true;
    detail.reason = "zero_length_edge";
    return;
end

jointSegments = max(ceil( ...
    abs(delta)./obstacle.maxJointStep));
weightedSegments = ceil( ...
    weightedDistance(qFrom,qTo,obstacle.weight) / ...
    obstacle.validationStep);

numberOfSegments = max([1,jointSegments,weightedSegments]);
detail.numberOfSegments = numberOfSegments;

% 不能截断段数来满足上限，否则会静默降低碰撞检测分辨率。
if numberOfSegments > obstacle.maxEdgeSamples
    detail.reason = "too_many_edge_samples";
    return;
end

% Search-only endpoint prefilter.  An invalid qTo can never form a valid
% edge, so reject it with one collision call instead of walking through
% every interior sample first.  If qTo is valid, every interior sample is
% still checked below; this changes check order, not accepted motions.
if toc(timer) >= maxTime
    timedOut = true;
    detail.reason = "time_budget_exceeded";
    return;
end

[endpointValid,endpointDetail] = ...
    RRT_StateValid(qTo,obstacle);
detail.numberOfCheckedStates = ...
    detail.numberOfCheckedStates + 1;

if ~endpointValid
    detail.failedAlpha = 1;
    detail.failedConfiguration = qTo;
    detail.stateDetail = endpointDetail;
    detail.reason = string(endpointDetail.reason);
    return;
end

for sampleIndex = 1:numberOfSegments-1
    if toc(timer) >= maxTime
        timedOut = true;
        detail.reason = "time_budget_exceeded";
        return;
    end

    alpha = sampleIndex/numberOfSegments;
    q = qFrom + alpha.*delta;

    [stateValid,stateDetail] = ...
        RRT_StateValid(q,obstacle);

    detail.numberOfCheckedStates = ...
        detail.numberOfCheckedStates + 1;

    if ~stateValid
        detail.failedAlpha = alpha;
        detail.failedConfiguration = q;
        detail.stateDetail = stateDetail;
        detail.reason = string(stateDetail.reason);
        return;
    end

    detail.lastValidAlpha = alpha;
    detail.lastValidConfiguration = q;
end

isFree = true;
detail.reason = "free";
detail.lastValidAlpha = 1;
detail.lastValidConfiguration = qTo;

end


function [validGuides,report,timedOut] = ...
    validateGuideConfigurations( ...
        guides,qStart,qGoal,obstacle,timer,maxTime)
%VALIDATEGUIDECONFIGURATIONS 仅保留当前环境中有效的引导构型。

n = numel(qStart);
validGuides = zeros(0,n);
report = struct( ...
    "stateChecks",0, ...
    "ignoredCount",0);
timedOut = false;

if isempty(guides)
    return;
end

if ~isnumeric(guides) || size(guides,2) ~= n || ...
        any(~isfinite(guides),"all")
    error( ...
        "guideConfigurations必须是有限的M×%d数值矩阵。",n);
end

guides = unique(guides,"rows","stable");

for k = 1:size(guides,1)
    if toc(timer) >= maxTime
        timedOut = true;
        return;
    end

    q = guides(k,:);

    distanceToGoals = sqrt(sum( ...
        (qGoal-q).^2.*obstacle.weight,2));

    if weightedDistance(q,qStart,obstacle.weight) <= ...
            obstacle.zeroDistanceTolerance || ...
            any(distanceToGoals <= ...
                obstacle.zeroDistanceTolerance)
        report.ignoredCount = report.ignoredCount + 1;
        continue;
    end

    [stateValid,~] = RRT_StateValid(q,obstacle);
    report.stateChecks = report.stateChecks + 1;

    if stateValid
        validGuides(end+1,:) = q; %#ok<AGROW>
    else
        report.ignoredCount = report.ignoredCount + 1;
    end
end

end


function counts = initializeFailureCounts()
%INITIALIZEFAILURECOUNTS 固定字段便于跨版本统计和MAT文件保存。

counts = struct();
counts.selfCollision = 0;
counts.environmentCollision = 0;
counts.safetyDistanceViolation = 0;
counts.jointLimitViolation = 0;
counts.backendFailure = 0;
counts.other = 0;

end


function counts = recordEdgeFailure(counts,edgeDetail)
%RECORDEDGEFAILURE 汇总候选边失败原因。

reason = "";

if isfield(edgeDetail,"reason")
    reason = string(edgeDetail.reason);
end

switch reason
    case "self_collision"
        counts.selfCollision = ...
            counts.selfCollision + 1;
    case "environment_collision"
        counts.environmentCollision = ...
            counts.environmentCollision + 1;
    case "safety_distance_violation"
        counts.safetyDistanceViolation = ...
            counts.safetyDistanceViolation + 1;
    case "joint_limit_violation"
        counts.jointLimitViolation = ...
            counts.jointLimitViolation + 1;
    case {"collision_backend_failed", ...
            "collision_backend_exception"}
        counts.backendFailure = ...
            counts.backendFailure + 1;
    otherwise
        counts.other = counts.other + 1;
end

end


function info = finalizeInfo( ...
    info,G1,G2,P,status,obstacle,options,timer, ...
    repairStartQueue,repairGoalQueue)
%FINALIZEINFO 整理统计量。

if nargin < 9
    repairStartQueue = zeros(0,size(G1.V,2));
end

if nargin < 10
    repairGoalQueue = zeros(0,size(G2.V,2));
end

info.searchTime = toc(timer);

if G1.rootType == "start"
    startTree = G1;
    goalTree = G2;
else
    startTree = G2;
    goalTree = G1;
end

info.startTreeNodes = size(startTree.V,1);
info.goalTreeNodes = size(goalTree.V,1);
info.totalTreeNodes = ...
    info.startTreeNodes + info.goalTreeNodes;
% 结束阶段不能在19 s硬截止后再执行无界O(N_start*N_goal)诊断。
% 小树计算精确值；大树保留搜索过程中不断更新的安全上界。
if info.startTreeNodes*info.goalTreeNodes <= 40000
    info.minimumTreeDistance = minimumTreeDistance( ...
        startTree,goalTree,obstacle.weight);
    info.minimumTreeDistanceIsExact = true;
else
    info.minimumTreeDistanceIsExact = false;
end
info.startTreeExtent = treeExtent( ...
    startTree,obstacle.weight);
info.goalTreeExtent = treeExtent( ...
    goalTree,obstacle.weight);
info.repairQueueRemaining = ...
    size(repairStartQueue,1) + ...
    size(repairGoalQueue,1);
info.dynamicDomainRestrictedNodes = ...
    nnz(isfinite(startTree.domainRadius)) + ...
    nnz(isfinite(goalTree.domainRadius));

if status
    info.pathNodeCount = size(P,1);
    info.pathLength = localPathLength(P,obstacle.weight);
else
    info.pathNodeCount = 0;
    info.pathLength = inf;
end

if options.storeTrees
    info.GStart = startTree;
    info.GGoal = goalTree;
end

end


function value = minimumTreeDistance(treeA,treeB,weight)
%MINIMUMTREEDISTANCE 双树当前最近距离。

valueSquared = inf;

for index = 1:size(treeA.V,1)
    difference = treeB.V-treeA.V(index,:);
    distancesSquared = ...
        sum((difference.^2).*weight,2);
    valueSquared = min( ...
        valueSquared,min(distancesSquared));
end

value = sqrt(valueSquared);

end


function value = treeExtent(tree,weight)
%TREEEXTENT 树节点相对根节点的最大加权距离。

difference = tree.V-tree.V(1,:);
distances = sqrt( ...
    sum((difference.^2).*weight,2));
value = max(distances);

end


function lengthValue = localPathLength(path,weight)
%LOCALPATHLENGTH 计算归一化加权关节路径长度。

if size(path,1) < 2
    lengthValue = 0;
    return;
end

difference = diff(path,1,1);
lengthValue = sum( ...
    sqrt(sum((difference.^2).*weight,2)));

end
