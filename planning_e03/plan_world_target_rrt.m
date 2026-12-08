function result = plan_world_target_rrt( ...
    cfg,obstacle,qStart,TWorldTCPGoal,options)
%PLAN_WORLD_TARGET_RRT 世界TCP目标到均匀关节控制轨迹的在线接口。
%
% 完整链路：
%   世界TCP目标 -> 多初值IK -> RRT-Connect -> Shortcut
%   -> 严格认证的C2三次B样条 -> TOPP-RA -> 固定周期重采样
%
% 输出result中最重要的字段：
%   success, reason
%   qStart, qGoal
%   rawPath, shortPath, finalPath
%   time                 N×1，s
%   q                    N×nq，rad
%   dq                   N×nq，rad/s
%   ddq                  N×nq，rad/s^2
%   trajectory           含上述轨迹及sampleTime、jointNames
%   computationTime      本函数实际计算用时，s
%   withinComputationTimeTarget
%   stageTime            IK与关节轨迹规划分阶段用时
%
% maxComputationTime是“算法计算时间预算”，desiredTrajectoryTime是
% “机器人执行轨迹的期望时长”，二者不能混为一谈。

if nargin < 5 || isempty(options)
    options = struct();
end

options = applyDefaults(options,cfg);
qStart = qStart(:).';

result = initializeResult( ...
    cfg,qStart,TWorldTCPGoal,options);

totalTimer = tic;

%% 1. 起点有效性

[startValid,startDetail] = ...
    RRT_StateValid(qStart,obstacle);

result.startDetail = startDetail;

if ~startValid
    result.reason = ...
        "invalid_start:" + string(startDetail.reason);
    result.computationTime = toc(totalTimer);
    return;
end

%% 2. 准备固定基座快速碰撞后端

workspaceReport = check_goal_workspace( ...
    cfg,obstacle,TWorldTCPGoal);
result.workspace = workspaceReport;

if ~workspaceReport.accepted
    result.reason = ...
        "goal_workspace_rejected:" + ...
        string(workspaceReport.reason);
    if strlength(workspaceReport.toolObstacleName) > 0
        result.reason = result.reason + ":" + ...
            workspaceReport.toolObstacleName;
    end
    result.computationTime = toc(totalTimer);
    result.withinComputationTimeTarget = true;
    return;
end

ikObstacle = obstacle;

if options.enableFixedBaseCollisionFastPath
    [ikObstacle,fastCollisionReport] = ...
        prepare_collision_fast_mode( ...
            ikObstacle,qStart);
else
    fastCollisionReport = struct( ...
        "requested",false, ...
        "enabled",false, ...
        "reason","disabled_by_option");
end

result.fastCollisionReport = fastCollisionReport;

%% 3. 世界目标IK

stageTimer = tic;

ikOptions = options.ik;
ikOptions.initialGuess = qStart;
ikOptions.obstacle = ikObstacle;
ikOptions.randomSeed = options.randomSeed;
ikOptions.maxSolveTime = min( ...
    ikOptions.maxSolveTime, ...
    options.ikTimeBudget);

[qGoal,ikResult] = ...
    au_i5_ik(cfg,TWorldTCPGoal,ikOptions);

result.stageTime.ik = toc(stageTimer);
result.ik = ikResult;

if ~ikResult.success
    result.reason = ...
        "ik_failed:" + string(ikResult.reason);
    result.computationTime = toc(totalTimer);
    result.withinComputationTimeTarget = ...
        result.computationTime <= ...
        options.maxComputationTime;
    return;
end

if isfield(ikResult,"goalCandidates") && ...
        ~isempty(ikResult.goalCandidates)
    goalCandidates = ikResult.goalCandidates;
else
    goalCandidates = qGoal;
end

[goalCandidates,goalCandidateSourceIndices] = ...
    selectDiverseGoalPortfolio( ...
    goalCandidates,qStart,cfg.rrt.distanceWeight, ...
    options.maxGoalCandidates);

[goalCandidates,branchOrder] = ...
    prioritizeBaseBranches( ...
        goalCandidates,qStart,cfg);
goalCandidateSourceIndices = ...
    goalCandidateSourceIndices(branchOrder);

if isfield(result.ik,"goalCandidateAttemptIndices")
    result.ik.goalCandidateAttemptIndices = ...
        result.ik.goalCandidateAttemptIndices( ...
            goalCandidateSourceIndices);
end
if isfield(result.ik,"goalCandidateScores")
    result.ik.goalCandidateScores = ...
        result.ik.goalCandidateScores( ...
            goalCandidateSourceIndices);
end
if isfield(result.ik,"goalCandidateTransforms") && ...
        ~isempty(result.ik.goalCandidateTransforms)
    result.ik.goalCandidateTransforms = ...
        result.ik.goalCandidateTransforms( ...
            :,:,goalCandidateSourceIndices);
end
result.ik.goalCandidates = goalCandidates;

result.goalCandidates = goalCandidates;
result.qGoal = goalCandidates(1,:);
qGoal = result.qGoal;
%% 判断目标IK是否与当前构型位于相近基座分支

baseJointDelta = ...
    abs(qGoal(1)-qStart(1));
jointDelta = atan2( ...
    sin(qGoal-qStart),cos(qGoal-qStart));
jointRange = cfg.qPlanMax-cfg.qPlanMin;
normalizedJointDistance = norm( ...
    jointDelta./jointRange,2);

% v13使用“第一关节规划范围的一半”作为阈值。AUBO i5第一关节
% 规划范围约340°，因此150°到-16.9°的166.9°大翻转被错误标成
% 相近分支。v14使用明确的任务阈值，并只用于优先级与诊断；
% 若没有近分支，远分支仍保留为合法目标根。
sameBaseBranch = ...
    baseJointDelta <= ...
    cfg.ik.preferredBaseBranchChange;

result.ik.baseJointDelta = baseJointDelta;
result.ik.baseJointDeltaDeg = rad2deg(baseJointDelta);
result.ik.sameBaseBranch = sameBaseBranch;
result.ik.jointDelta = jointDelta;
result.ik.jointDeltaDeg = rad2deg(jointDelta);
result.ik.normalizedJointDistance = ...
    normalizedJointDistance;

fprintf("\n========== IK分支检查 ==========\n");
fprintf("qStart(1)：%.3f deg\n", ...
    rad2deg(qStart(1)));
fprintf("qGoal(1)：%.3f deg\n", ...
    rad2deg(qGoal(1)));
fprintf("第一关节变化：%.3f deg\n", ...
    rad2deg(baseJointDelta));
fprintf("全部关节最短变化：%s deg\n", ...
    mat2str(rad2deg(jointDelta),4));
fprintf("归一化关节距离：%.5f\n", ...
    normalizedJointDistance);
fprintf("是否为相近基座分支：%d\n", ...
    sameBaseBranch);
fprintf("IK位置误差：%.6e m\n", ...
    ikResult.positionError);
fprintf("IK姿态误差：%.6f deg\n", ...
    rad2deg(ikResult.orientationError));
fprintf("IK限位/碰撞验证：1 / %d\n", ...
    ikResult.stateValid);
fprintf("IK尝试/无碰撞独立解/目标森林根：%d / %d / %d\n", ...
    ikResult.attemptedPairs, ...
    ikResult.uniqueCollisionFreeCount, ...
    size(goalCandidates,1));
fprintf("解析IK可用/使用/姿态覆盖完成：%d / %d / %d\n", ...
    logical(getReportField( ...
        ikResult,"analyticalIKAvailable",false)), ...
    logical(getReportField( ...
        ikResult,"analyticalIKUsed",false)), ...
    logical(getReportField( ...
        ikResult,"analyticalEnumerationComplete",false)));
fprintf("解析姿态/解析候选/解析无碰撞解：%d / %d / %d\n", ...
    getReportField( ...
        ikResult,"analyticalVariantsTried",0), ...
    getReportField( ...
        ikResult,"analyticalCandidatesTried",0), ...
    getReportField( ...
        ikResult,"analyticalCollisionFreeCount",0));
fprintf("数值IK尝试/精确碰撞缓存命中：%d / %d\n", ...
    getReportField( ...
        ikResult,"numericAttemptedPairs",0), ...
    getReportField( ...
        ikResult,"exactCollisionCacheHits",0));
fprintf("IK耗时：%.3f s\n",ikResult.elapsedTime);
remainingTime = ...
    options.maxComputationTime-toc(totalTimer);

if remainingTime <= options.minimumTrajectoryPlanningBudget
    result.reason = "time_budget_exhausted_after_ik";
    result.computationTime = toc(totalTimer);
    return;
end


%% 4. RRT到均匀控制轨迹

stageTimer = tic;

[trajectory,trajectoryReport,portfolioReport] = ...
    planGoalCandidatePortfolio( ...
        qStart,goalCandidates,cfg, ...
        ikObstacle,options,remainingTime);

result.stageTime.trajectoryPlanning = ...
    toc(stageTimer);
result.directConnectionReports = ...
    portfolioReport.directConnectionReports;
result.trajectoryAttempts = ...
    portfolioReport.trajectoryAttempts;
result.selectedGoalCandidateIndex = ...
    portfolioReport.selectedGoalCandidateIndex;

if isfinite(result.selectedGoalCandidateIndex)
    result.qGoal = goalCandidates( ...
        result.selectedGoalCandidateIndex,:);
    qGoal = result.qGoal;

    result.ik.selectedGoalCandidateIndex = ...
        result.selectedGoalCandidateIndex;

    if isfield(result.ik, ...
            "goalCandidateAttemptIndices") && ...
            numel(result.ik.goalCandidateAttemptIndices) >= ...
            result.selectedGoalCandidateIndex

        selectedAttemptIndex = ...
            result.ik.goalCandidateAttemptIndices( ...
            result.selectedGoalCandidateIndex);
        selectedAttempt = ...
            result.ik.attempts(selectedAttemptIndex);

        result.ik.selectedAttemptIndex = ...
            selectedAttemptIndex;
        result.ik.q = selectedAttempt.q;
        result.ik.selectedTWorldTCPGoal = ...
            selectedAttempt.TWorldTCPGoal;
        selectedEulerZYX = rotm2eul( ...
            selectedAttempt.TWorldTCPGoal(1:3,1:3), ...
            "ZYX");
        result.ik.selectedTargetRPYWorld = ...
            [selectedEulerZYX(3), ...
             selectedEulerZYX(2), ...
             selectedEulerZYX(1)];
        result.ik.selectedApproachTilt = ...
            selectedAttempt.approachTilt;
        result.ik.selectedToolRoll = ...
            selectedAttempt.toolRoll;
        result.ik.selectedOrientationDeviation = ...
            selectedAttempt.orientationDeviation;
        result.ik.positionError = ...
            selectedAttempt.positionError;
        result.ik.orientationError = ...
            selectedAttempt.orientationError;
        result.ik.stateValid = ...
            selectedAttempt.stateValid;
        result.ik.stateDetail = ...
            selectedAttempt.stateDetail;
    end
end

result.trajectoryReport = trajectoryReport;
result.rrtInfo = getReportField( ...
    trajectoryReport,"rrtInfo",[]);
result.shortcutReport = getReportField( ...
    trajectoryReport,"shortcutReport",[]);
result.smoothingReport = getReportField( ...
    trajectoryReport,"smoothingReport",[]);
result.timeReport = getReportField( ...
    trajectoryReport,"timeReport",[]);
result.resampleReport = getReportField( ...
    trajectoryReport,"resampleReport",[]);
result.rawPath = getReportField( ...
    trajectoryReport,"rawPath",zeros(0,cfg.nq));
result.shortPath = getReportField( ...
    trajectoryReport,"shortcutPath",zeros(0,cfg.nq));
result.finalPath = getReportField( ...
    trajectoryReport,"finalGeometricPath",zeros(0,cfg.nq));

if ~trajectoryReport.success
    result.reason = ...
        "trajectory_planning_failed:" + ...
        string(portfolioReport.failureReason);
    result.computationTime = toc(totalTimer);
    result.withinComputationTimeTarget = ...
        result.computationTime <= ...
        options.maxComputationTime;
    return;
end

%% 5. 统一成功输出

result.rawPath = trajectoryReport.rawPath;
result.shortPath = trajectoryReport.shortcutPath;
result.finalPath = ...
    trajectoryReport.finalGeometricPath;
result.trajectory = trajectory;
result.time = trajectory.time;
result.q = trajectory.q;
result.dq = trajectory.dq;
result.ddq = trajectory.ddq;

if isfield(trajectoryReport,"simulinkInput")
    result.simulinkInput = ...
        trajectoryReport.simulinkInput;
end

result.goalFK = au_i5_fk( ...
    cfg,trajectory.q(end,:));

result.computationTime = toc(totalTimer);
result.withinComputationTimeTarget = ...
    result.computationTime <= ...
    options.maxComputationTime;

if ~result.withinComputationTimeTarget
    result.reason = "computation_time_target_exceeded";
    return;
end

result.success = true;
result.reason = "success";

end


function [selected,selectedIndices] = selectDiverseGoalPortfolio( ...
    candidates,qStart,weight,maxCount)
%SELECTDIVERSEGOALPORTFOLIO
% IK已经按代价排序。保留第一名，然后用最远点策略补充不同关节
% 分支，避免有限RRT预算浪费在几乎相同的腕部等效解上。

numberOfCandidates = size(candidates,1);
if numberOfCandidates <= maxCount
    selected = candidates;
    selectedIndices = 1:numberOfCandidates;
    return;
end

weight = weight(:).';
selectedIndices = 1;
remaining = 2:numberOfCandidates;

while numel(selectedIndices) < maxCount && ~isempty(remaining)
    diversity = zeros(numel(remaining),1);
    startCost = zeros(numel(remaining),1);

    for k = 1:numel(remaining)
        candidateIndex = remaining(k);
        difference = ...
            candidates(selectedIndices,:) - ...
            candidates(candidateIndex,:);
        diversity(k) = min(sqrt( ...
            sum(difference.^2.*weight,2)));
        startDifference = ...
            candidates(candidateIndex,:)-qStart;
        startCost(k) = sqrt(sum( ...
            startDifference.^2.*weight));
    end

    % 多样性为主，同时轻微惩罚离起点过远的分支。
    score = diversity-0.15*startCost;
    [~,bestLocal] = max(score);
    selectedIndices(end+1) = ...
        remaining(bestLocal); %#ok<AGROW>
    remaining(bestLocal) = [];
end

selected = candidates(selectedIndices,:);

end


function [ordered,order] = ...
    prioritizeBaseBranches(candidates,qStart,cfg)
%PRIORITIZEBASEBRANCHES 近基座分支优先，但不删除唯一可行的远分支。

if isempty(candidates)
    ordered = candidates;
    order = zeros(0,1);
    return;
end

baseDelta = abs(candidates(:,1)-qStart(1));
isFar = baseDelta > cfg.ik.preferredBaseBranchChange;
jointRange = cfg.qPlanMax-cfg.qPlanMin;
normalizedDistance = vecnorm( ...
    (candidates-qStart)./jointRange,2,2);
minimumExecutionTime = zeros(size(candidates,1),1);
for candidateIndex = 1:size(candidates,1)
    minimumExecutionTime(candidateIndex) = ...
        jointMotionTimeLowerBound( ...
            qStart,candidates(candidateIndex,:),cfg);
end
[~,order] = sortrows( ...
    [double(isFar),minimumExecutionTime, ...
     normalizedDistance,baseDelta], ...
    [1,2,3,4]);
ordered = candidates(order,:);

end


function lowerBound = jointMotionTimeLowerBound(qStart,qGoal,cfg)
%JOINTMOTIONTIMELOWERBOUND
% Optimistic synchronized rest-to-rest bound.  It only orders valid IK
% roots; it never deletes a branch from the multi-goal RRT forest.
distance = abs(qGoal-qStart);
velocity = cfg.qdPlanMax;
acceleration = cfg.qddSoftMax;
switchDistance = velocity.^2./acceleration;
jointTime = zeros(size(distance));
triangular = distance <= switchDistance;
jointTime(triangular) = ...
    2*sqrt(distance(triangular)./acceleration(triangular));
jointTime(~triangular) = ...
    distance(~triangular)./velocity(~triangular) + ...
    velocity(~triangular)./acceleration(~triangular);
lowerBound = max(jointTime);
end


function [trajectory,trajectoryReport,portfolio] = ...
    planGoalCandidatePortfolio( ...
        qStart,goalCandidates,cfg,obstacle, ...
        options,remainingTotalTime)
% v13：所有IK目标作为同一目标森林的根，一次搜索共享起点树、边界
% 逃逸队列和完整RRT预算。不再对每个IK候选执行1.25 s探测并丢弃树。

portfolioTimer = tic;
numberOfGoals = size(goalCandidates,1);

portfolio = struct();
portfolio.selectedGoalCandidateIndex = NaN;
portfolio.failureReason = "no_goal_candidate_attempted";
portfolio.directConnectionReports = struct([]);
portfolio.trajectoryAttempts = repmat( ...
    struct( ...
        "attemptIndex",NaN, ...
        "goalIndex",NaN, ...
        "rrtBudget",NaN, ...
        "report",[]), ...
    0,1);

trajectory = emptyTrajectory(cfg);
trajectoryReport = struct( ...
    "success",false, ...
    "message","没有执行RRT终点候选。");

baseFastOptions = makeFastOptions(options);
baseFastOptions.guideConfigurations = unique( ...
    [options.guideConfigurations
     buildAutomaticGuideConfigurations( ...
        qStart,goalCandidates,cfg)], ...
    "rows","stable");
remainingSearchTime = min( ...
    options.rrtTimeBudget, ...
    remainingTotalTime-toc(portfolioTimer)- ...
    options.postprocessReserve);

if remainingSearchTime <= 0.05
    portfolio.failureReason = ...
        "shared_rrt_time_budget_exhausted";
    return;
end

callRemainingTotal = ...
    remainingTotalTime-toc(portfolioTimer);

fastOptions = baseFastOptions;
fastOptions.rrtTimeBudget = remainingSearchTime;
fastOptions.postprocessReserve = min( ...
    options.postprocessReserve, ...
    max(0.05,callRemainingTotal-0.05));
fastOptions.maxTotalTime = min( ...
    callRemainingTotal, ...
    remainingSearchTime+fastOptions.postprocessReserve);
fastOptions.randomSeed = options.randomSeed;
fastOptions.useMultiGoalForest = true;

[candidateTrajectory,candidateReport] = ...
    plan_rrt_trajectory_fast( ...
        qStart,goalCandidates, ...
        cfg,obstacle,fastOptions);

selectedGoalIndex = getReportField( ...
    candidateReport,"selectedGoalCandidateIndex",NaN);

attempt = struct();
attempt.attemptIndex = 1;
attempt.goalIndex = selectedGoalIndex;
attempt.rrtBudget = remainingSearchTime;
attempt.report = candidateReport;
portfolio.trajectoryAttempts(end+1,1) = attempt;

trajectoryReport = candidateReport;
portfolio.failureReason = ...
    string(candidateReport.message);

if candidateReport.success
    trajectory = candidateTrajectory;
    portfolio.selectedGoalCandidateIndex = ...
        selectedGoalIndex;
    portfolio.failureReason = "";
end

end


function guides = buildAutomaticGuideConfigurations( ...
    qStart,goalCandidates,cfg)
%BUILDAUTOMATICGUIDECONFIGURATIONS
% 为大基座旋转和高位目标提供确定性的“缩臂/抬肘”绕行样本。
% 这些点仅作为RRT采样偏置，仍会在RRT内部逐个做完整状态碰撞检查，
% 因此不会绕过任何约束。

nq = numel(qStart);
jointRange = cfg.qPlanMax-cfg.qPlanMin;
guides = zeros(0,nq);
numberOfGoals = min(size(goalCandidates,1),6);
alphaValues = [0.25,0.50,0.75];

for goalIndex = 1:numberOfGoals
    qGoal = goalCandidates(goalIndex,:);
    for alpha = alphaValues
        guides(end+1,:) = ...
            (1-alpha)*qStart+alpha*qGoal; %#ok<AGROW>
    end

    midpoint = 0.5*(qStart+qGoal);
    normalizedDetours = zeros(8,nq);
    normalizedDetours(1,2) =  0.14;
    normalizedDetours(2,2) = -0.14;
    normalizedDetours(3,3) =  0.14;
    normalizedDetours(4,3) = -0.14;
    normalizedDetours(5,[2,3]) = [ 0.12,-0.12];
    normalizedDetours(6,[2,3]) = [-0.12, 0.12];
    normalizedDetours(7,[1,3]) = [ 0.10, 0.10];
    normalizedDetours(8,[1,3]) = [-0.10,-0.10];

    for detourIndex = 1:size(normalizedDetours,1)
        guides(end+1,:) = midpoint + ...
            normalizedDetours(detourIndex,:).* ...
            jointRange; %#ok<AGROW>
    end
end

guides = min(cfg.qPlanMax,max(cfg.qPlanMin,guides));
guides = unique(round(guides,12),"rows","stable");

% 验证每个引导点需要一次碰撞调用。限制数量，防止引导验证反过来
% 消耗RRT主体预算。
maximumGuideCount = 24;
if size(guides,1) > maximumGuideCount
    keep = unique(round(linspace( ...
        1,size(guides,1),maximumGuideCount)));
    guides = guides(keep,:);
end

end


function fastOptions = makeFastOptions(options)

fastOptions = struct();
fastOptions.maxIterations = options.maxIterations;
fastOptions.randomSeed = options.randomSeed;
fastOptions.searchResolutionScale = ...
    options.searchResolutionScale;
fastOptions.maximumSearchJointStep = ...
    options.maximumSearchJointStep;
fastOptions.searchStepSize = options.searchStepSize;
fastOptions.adaptivePartialExtension = ...
    options.adaptivePartialExtension;
fastOptions.minimumPartialProgress = ...
    options.minimumPartialProgress;
fastOptions.guideConfigurations = ...
    options.guideConfigurations;
fastOptions.startRetractionOffsets = ...
    options.startRetractionOffsets;
fastOptions.guideSampleRate = ...
    options.guideSampleRate;
fastOptions.oppositeTreeSampleRate = ...
    options.oppositeTreeSampleRate;
fastOptions.repairSampleRate = ...
    options.repairSampleRate;
fastOptions.informedSampleRate = ...
    options.informedSampleRate;
fastOptions.informedCorridorRadius = ...
    options.informedCorridorRadius;
fastOptions.localTreeSampleRate = ...
    options.localTreeSampleRate;
fastOptions.localTreeSampleRadius = ...
    options.localTreeSampleRadius;
fastOptions.maximumGoalBias = ...
    options.maximumGoalBias;
fastOptions.repairRadius = options.repairRadius;
fastOptions.repairQueueLimit = ...
    options.repairQueueLimit;
fastOptions.repairsPerFailure = ...
    options.repairsPerFailure;
fastOptions.useLowDiscrepancySampling = ...
    options.useLowDiscrepancySampling;
fastOptions.adaptiveStepReduction = ...
    options.adaptiveStepReduction;
fastOptions.minimumAdaptiveStep = ...
    options.minimumAdaptiveStep;
fastOptions.failurePenaltyDistance = ...
    options.failurePenaltyDistance;
fastOptions.maximumFailurePenaltyCount = ...
    options.maximumFailurePenaltyCount;
fastOptions.duplicateNodeTolerance = ...
    options.duplicateNodeTolerance;
fastOptions.shortcutAttempts = ...
    options.shortcutAttempts;
fastOptions.shortcutTimeBudget = ...
    options.shortcutTimeBudget;
fastOptions.rawValidationTimeBudget = ...
    options.rawValidationTimeBudget;
fastOptions.minimumTailTime = ...
    options.minimumTailTime;
fastOptions.minimumShortcutTime = ...
    options.minimumShortcutTime;
fastOptions.minimumSmoothingTime = ...
    options.minimumSmoothingTime;
fastOptions.smoothingMethod = ...
    degreeToMethod(options.smoothDegree);
fastOptions.smoothingSampleCount = ...
    options.smoothSampleCount;
fastOptions.controlPointStep = ...
    options.controlPointStep;
fastOptions.smoothingRefinementFactors = ...
    options.smoothingRefinementFactors;
fastOptions.smoothingValidationTimeBudget = ...
    options.smoothingValidationTimeBudget;
fastOptions.fallbackToShortcut = ...
    options.fallbackToShortcut;
fastOptions.requireC2Cubic = ...
    options.requireC2Cubic;
fastOptions.maximumSmoothedLengthRatio = ...
    options.maximumSmoothedLengthRatio;
fastOptions.nonlocalRepeatTolerance = ...
    options.nonlocalRepeatTolerance;
fastOptions.desiredTime = ...
    options.desiredTrajectoryTime;
fastOptions.maximumExecutionTime = ...
    options.maximumExecutionTime;
fastOptions.enforceMaximumExecutionTime = ...
    options.enforceMaximumExecutionTime;
fastOptions.preferTOPPRA = ...
    options.preferTOPPRA;
fastOptions.sampleTime = options.sampleTime;
fastOptions.autoScaleIfInfeasible = ...
    options.autoScaleIfInfeasible;
fastOptions.timeScaleSafetyFactor = ...
    options.timeScaleSafetyFactor;
fastOptions.limitSafetyFactor = ...
    options.limitSafetyFactor;
fastOptions.solverSamples = options.solverSamples;
fastOptions.checkToppCollision = ...
    options.checkToppCollision;
fastOptions.checkFinalControlCollision = ...
    options.checkFinalControlCollision;
fastOptions.finalCollisionTimeBudget = ...
    options.finalCollisionTimeBudget;
fastOptions.useMultiGoalForest = ...
    options.useMultiGoalForest;
fastOptions.useCombinedFastSearchCollision = ...
    options.useCombinedFastSearchCollision;

% IK阶段已准备快速固定基座碰撞后端，下游直接复用。
fastOptions.enableFixedBaseCollisionFastPath = false;
fastOptions.storeTrees = options.storeTrees;
fastOptions.returnSimulinkInput = ...
    options.returnSimulinkInput;
fastOptions.printSummary = options.printSummary;
fastOptions.failOnError = false;

end


function result = initializeResult( ...
    cfg,qStart,TWorldTCPGoal,options)

result = struct();
result.success = false;
result.reason = "";
result.qStart = qStart;
result.qGoal = [];
result.goalCandidates = zeros(0,cfg.nq);
result.selectedGoalCandidateIndex = NaN;
result.directConnectionReports = struct([]);
result.trajectoryAttempts = struct([]);
result.TWorldTCPGoal = TWorldTCPGoal;
result.ik = [];
result.workspace = [];
result.startDetail = [];
result.fastCollisionReport = [];
result.rrtInfo = [];
result.rawPath = zeros(0,cfg.nq);
result.shortPath = zeros(0,cfg.nq);
result.finalPath = zeros(0,cfg.nq);
result.shortcutReport = [];
result.smoothingReport = [];
result.timeReport = [];
result.resampleReport = [];
result.trajectoryReport = [];
result.trajectory = emptyTrajectory(cfg);
result.time = zeros(0,1);
result.q = zeros(0,cfg.nq);
result.dq = zeros(0,cfg.nq);
result.ddq = zeros(0,cfg.nq);
result.simulinkInput = [];
result.goalFK = [];
result.computationTime = NaN;
result.withinComputationTimeTarget = false;
result.options = options;
result.stageTime = struct( ...
    "ik",NaN, ...
    "trajectoryPlanning",NaN);

end


function trajectory = emptyTrajectory(cfg)

trajectory = struct();
trajectory.time = zeros(0,1);
trajectory.position = zeros(0,cfg.nq);
trajectory.velocity = zeros(0,cfg.nq);
trajectory.acceleration = zeros(0,cfg.nq);
trajectory.q = zeros(0,cfg.nq);
trajectory.dq = zeros(0,cfg.nq);
trajectory.ddq = zeros(0,cfg.nq);
trajectory.sampleTime = NaN;

if isfield(cfg,"jointNames")
    trajectory.jointNames = string(cfg.jointNames(:));
else
    trajectory.jointNames = ...
        "joint_" + string((1:cfg.nq).');
end

end


function options = applyDefaults(options,cfg)
if isempty(options)
    options = struct();
end

if ~isstruct(options)
    error( ...
        "plan_world_target_rrt:InvalidOptions", ...
        "options必须是struct。");
end
% 所有算法默认值只来自au_i5_config。options仅允许一次调用显式覆盖。
defaults.maxComputationTime = cfg.planning.totalTime;
defaults.ikTimeBudget = cfg.planning.ikTime;
defaults.minimumTrajectoryPlanningBudget = ...
    cfg.planning.minimumTrajectoryPlanningBudget;
defaults.rrtTimeBudget = cfg.planning.rrtTime;
defaults.postprocessReserve = ...
    cfg.planning.postProcessTime;
defaults.quickProbeTimePerGoal = ...
    cfg.planning.quickProbeTimePerGoal;
defaults.retryBestGoalWithRemainingTime = ...
    cfg.planning.retryBestGoalWithRemainingTime;
defaults.useMultiGoalForest = ...
    cfg.rrt.useMultiGoalForest;
defaults.useCombinedFastSearchCollision = ...
    cfg.rrt.useCombinedFastSearchCollision;

defaults.maxIterations = cfg.rrt.maxIterations;
defaults.randomSeed = cfg.rrt.randomSeed;
defaults.maxGoalCandidates = cfg.rrt.maxGoalCandidates;
defaults.searchResolutionScale = ...
    cfg.rrt.searchResolutionScale;
defaults.maximumSearchJointStep = ...
    cfg.rrt.maximumSearchJointStep;
defaults.searchStepSize = cfg.rrt.extendStep;
defaults.adaptivePartialExtension = ...
    cfg.rrt.adaptivePartialExtension;
defaults.minimumPartialProgress = ...
    cfg.rrt.minimumPartialProgress;
defaults.guideConfigurations = ...
    cfg.rrt.guideConfigurations;
defaults.startRetractionOffsets = ...
    cfg.rrt.startRetractionOffsets;
defaults.guideSampleRate = cfg.rrt.guideSampleRate;
defaults.oppositeTreeSampleRate = ...
    cfg.rrt.oppositeTreeSampleRate;
defaults.repairSampleRate = cfg.rrt.repairSampleRate;
defaults.informedSampleRate = ...
    cfg.rrt.informedSampleRate;
defaults.informedCorridorRadius = ...
    cfg.rrt.informedCorridorRadius;
defaults.localTreeSampleRate = ...
    cfg.rrt.localTreeSampleRate;
defaults.localTreeSampleRadius = ...
    cfg.rrt.localTreeSampleRadius;
defaults.maximumGoalBias = ...
    cfg.rrt.maximumGoalBias;
defaults.repairRadius = cfg.rrt.repairRadius;
defaults.repairQueueLimit = cfg.rrt.repairQueueLimit;
defaults.repairsPerFailure = cfg.rrt.repairsPerFailure;
defaults.useLowDiscrepancySampling = ...
    cfg.rrt.useLowDiscrepancySampling;
defaults.adaptiveStepReduction = ...
    cfg.rrt.adaptiveStepReduction;
defaults.minimumAdaptiveStep = ...
    cfg.rrt.minimumAdaptiveStep;
defaults.failurePenaltyDistance = ...
    cfg.rrt.failurePenaltyDistance;
defaults.maximumFailurePenaltyCount = ...
    cfg.rrt.maximumFailurePenaltyCount;
defaults.duplicateNodeTolerance = ...
    cfg.rrt.duplicateNodeTolerance;

defaults.tryDirectConnection = ...
    cfg.ik.tryDirectConnection;
defaults.directConnectionTimePerGoal = ...
    cfg.ik.directConnectionTimePerGoal;

defaults.shortcutAttempts = ...
    cfg.postprocess.shortcutAttempts;
defaults.shortcutTimeBudget = ...
    cfg.postprocess.shortcutTime;
defaults.rawValidationTimeBudget = ...
    cfg.postprocess.rawValidationTime;
defaults.minimumTailTime = ...
    cfg.postprocess.minimumTailTime;
defaults.minimumShortcutTime = ...
    cfg.postprocess.minimumShortcutTime;
defaults.minimumSmoothingTime = ...
    cfg.postprocess.minimumSmoothingTime;
defaults.smoothDegree = cfg.postprocess.smoothDegree;
defaults.smoothSampleCount = ...
    cfg.postprocess.smoothingSampleCount;
defaults.controlPointStep = ...
    cfg.postprocess.controlPointStep;
defaults.smoothingRefinementFactors = ...
    cfg.postprocess.smoothingRefinementFactors;
defaults.smoothingValidationTimeBudget = ...
    cfg.postprocess.smoothingValidationTime;
defaults.fallbackToShortcut = ...
    cfg.postprocess.fallbackToShortcut;
defaults.requireC2Cubic = ...
    cfg.postprocess.requireC2Cubic;
defaults.maximumSmoothedLengthRatio = ...
    cfg.postprocess.maximumSmoothedLengthRatio;
defaults.nonlocalRepeatTolerance = ...
    cfg.postprocess.nonlocalRepeatTolerance;

defaults.desiredTrajectoryTime = ...
    cfg.trajectory.desiredTime;
defaults.maximumExecutionTime = ...
    cfg.trajectory.maximumExecutionTime;
defaults.enforceMaximumExecutionTime = ...
    cfg.trajectory.enforceMaximumExecutionTime;
defaults.preferTOPPRA = ...
    cfg.trajectory.preferTOPPRA;
defaults.sampleTime = cfg.trajectory.sampleTime;
defaults.autoScaleIfInfeasible = ...
    cfg.trajectory.autoScaleIfInfeasible;
defaults.timeScaleSafetyFactor = ...
    cfg.trajectory.timeScaleSafetyFactor;
defaults.limitSafetyFactor = ...
    cfg.trajectory.limitSafetyFactor;
defaults.solverSamples = cfg.trajectory.solverSamples;
defaults.checkToppCollision = ...
    cfg.trajectory.checkToppCollision;
defaults.checkFinalControlCollision = ...
    cfg.trajectory.checkFinalControlCollision;
defaults.finalCollisionTimeBudget = ...
    cfg.postprocess.finalCollisionTime;

defaults.enableFixedBaseCollisionFastPath = ...
    cfg.runtime.enableFixedBaseCollisionFastPath;
defaults.storeTrees = cfg.runtime.storeTrees;
defaults.returnSimulinkInput = ...
    cfg.runtime.returnSimulinkInput;
defaults.printSummary = cfg.runtime.printSummary;
% 第一步：先把缺失的默认字段补入options
names = fieldnames(defaults);

for k = 1:numel(names)

    name = names{k};

    if ~isfield(options,name) || ...
            isempty(options.(name))

        options.(name) = defaults.(name);
    end
end

if ~isfield(options,"ik") || isempty(options.ik)
    options.ik = struct();
end

ikDefaults = cfg.ik;
ikDefaults.maxSolveTime = options.ikTimeBudget;

ikNames = fieldnames(ikDefaults);
for k = 1:numel(ikNames)
    name = ikNames{k};
    if ~isfield(options.ik,name) || ...
            isempty(options.ik.(name))
        options.ik.(name) = ikDefaults.(name);
    end
end

validateattributes(options.maxComputationTime, ...
    {'numeric'},{'scalar','real','finite','positive'});
validateattributes(options.ikTimeBudget, ...
    {'numeric'},{'scalar','real','finite','positive'});
validateattributes(options.rrtTimeBudget, ...
    {'numeric'},{'scalar','real','finite','positive'});
validateattributes(options.postprocessReserve, ...
    {'numeric'},{'scalar','real','finite','nonnegative'});
validateattributes(options.desiredTrajectoryTime, ...
    {'numeric'},{'scalar','real','finite','positive'});
validateattributes(options.maximumExecutionTime, ...
    {'numeric'},{'scalar','real','finite','positive'});
validateattributes(options.sampleTime, ...
    {'numeric'},{'scalar','real','finite','positive'});
validateattributes(options.quickProbeTimePerGoal, ...
    {'numeric'},{'scalar','real','finite','positive'});
validateattributes(options.directConnectionTimePerGoal, ...
    {'numeric'},{'scalar','real','finite','positive'});
validateattributes(options.maxGoalCandidates, ...
    {'numeric'},{'scalar','integer','>=',1});

if ~(islogical(options.adaptivePartialExtension) && ...
        isscalar(options.adaptivePartialExtension))
    error( ...
        "plan_world_target_rrt:InvalidAdaptiveExtension", ...
        "adaptivePartialExtension必须是逻辑标量。");
end

logicalOptionNames = [ ...
    "tryDirectConnection", ...
    "retryBestGoalWithRemainingTime", ...
    "useMultiGoalForest", ...
    "useCombinedFastSearchCollision", ...
    "requireC2Cubic", ...
    "enforceMaximumExecutionTime", ...
    "preferTOPPRA"];

for logicalIndex = 1:numel(logicalOptionNames)
    logicalName = logicalOptionNames(logicalIndex);
    value = options.(logicalName);
    if ~(islogical(value) && isscalar(value))
        error( ...
            "plan_world_target_rrt:InvalidLogicalOption", ...
            "%s必须是逻辑标量。",logicalName);
    end
end

if options.desiredTrajectoryTime > ...
        options.maximumExecutionTime + eps
    error( ...
        "plan_world_target_rrt:InvalidExecutionTime", ...
        "期望执行时间不能超过最大执行时间。");
end

if ~isnumeric(options.guideConfigurations) || ...
        size(options.guideConfigurations,2) ~= cfg.nq || ...
        any(~isfinite(options.guideConfigurations),"all")
    error( ...
        "plan_world_target_rrt:InvalidGuideConfigurations", ...
        "guideConfigurations必须是有限的M×%d数值矩阵。", ...
        cfg.nq);
end
if options.ikTimeBudget >= ...
        options.maxComputationTime
    error( ...
        "plan_world_target_rrt:InvalidIKBudget", ...
        "ikTimeBudget必须小于maxComputationTime。");
end

if ~ismember(options.smoothDegree,[0,3,5])
    error( ...
        "plan_world_target_rrt:InvalidSmoothDegree", ...
        "smoothDegree只能是0、3或5。");
end

end


function method = degreeToMethod(degree)

switch degree
    case 0
        method = "none";
    case 3
        method = "cubic";
    case 5
        method = "quintic";
    otherwise
        error("不支持的B样条次数：%g。",degree);
end

end


function value = getReportField(report,name,defaultValue)

if isstruct(report) && isfield(report,name)
    value = report.(name);
else
    value = defaultValue;
end

end
