function [qSolution,result] = ...
    au_i5_ik(cfg,targetWorld,options)
%AU_I5_IK 使用MATLAB inverseKinematics求世界坐标目标的关节解。
%
% 调用1：输入完整世界位姿
%   [q,result] = au_i5_ik(cfg,TWorldTCPGoal,options);
%
% 调用2：输入世界位置
%   options.targetRPYWorld = deg2rad([roll,pitch,yaw]);
%   [q,result] = au_i5_ik(cfg,xyzWorld,options);
%
% 如果只给世界位置且未指定targetRPYWorld，本函数保持initialGuess
% 对应的TCP世界姿态。IK结果必须再次通过FK误差、规划关节限位以及
% （提供obstacle时）碰撞检查，不能只依据solInfo.Status判断成功。

if nargin < 3 || isempty(options)
    options = struct();
end

options = applyDefaults(cfg,options);
TWorldTCPRequested = resolveTargetTransform( ...
    cfg,targetWorld,options);
[targetTransforms,toolRollCandidates,approachTiltPairs] = ...
    createTargetTransforms( ...
        TWorldTCPRequested,options);

qSolution = nan(1,cfg.nq);

result = struct();
result.success = false;
result.reason = "";
result.q = qSolution;
result.TWorldTCPGoal = TWorldTCPRequested;
result.requestedTWorldTCPGoal = TWorldTCPRequested;
result.selectedTWorldTCPGoal = nan(4);
result.selectedTargetRPYWorld = nan(1,3);
result.selectedApproachTilt = [NaN,NaN];
result.selectedToolRoll = NaN;
result.selectedOrientationDeviation = Inf;
result.targetPositionWorld = ...
    tform2trvec(TWorldTCPRequested);
result.targetRPYWorld = ...
    rotationToRPY(TWorldTCPRequested(1:3,1:3));
result.actualTWorldTCP = nan(4);
result.actualPositionWorld = nan(1,3);
result.positionError = Inf;
result.orientationError = Inf;
result.stateValid = false;
result.stateDetail = [];
result.attempts = struct([]);
result.goalCandidates = zeros(0,cfg.nq);
result.goalCandidateAttemptIndices = zeros(0,1);
result.goalCandidateTransforms = zeros(4,4,0);
result.goalCandidateScores = zeros(0,1);
result.elapsedTime = 0;
result.timedOut = false;
result.attemptedSeeds = 0;
result.attemptedPairs = 0;
result.numberOfTargetVariants = ...
    size(targetTransforms,3);
result.targetVariantPoseValidCount = zeros( ...
    result.numberOfTargetVariants,1);
result.targetVariantLimitValidCount = zeros( ...
    result.numberOfTargetVariants,1);
result.targetVariantCollisionFreeCount = zeros( ...
    result.numberOfTargetVariants,1);
result.failureClassAtDeadline = "";
result.analyticalIKAvailable = false;
result.analyticalIKUsed = false;
result.analyticalVariantsTried = 0;
result.analyticalCandidatesTried = 0;
result.analyticalCollisionFreeCount = 0;
result.analyticalEnumerationComplete = false;
result.analyticalFailureMessage = "";
result.numericAttemptedPairs = 0;
result.exactCollisionCacheHits = 0;
result.positionOnlyFallbackUsed = false;
result.positionOnlyAttempts = 0;
result.positionOnlyCollisionFreeCount = 0;

ikTimer = tic;

seedConfigurations = createSeeds( ...
    cfg,options);

numberOfSeeds = size(seedConfigurations,1);
attemptSchedule = createAttemptSchedule( ...
    numberOfSeeds,size(targetTransforms,3),options);
numberOfAttempts = size(attemptSchedule,1);
maximumAnalyticalAttempts = ...
    options.analyticalMaximumTargetVariants * ...
    options.analyticalMaximumSolutionsPerVariant;
attempts = repmat( ...
    emptyAttempt(), ...
    numberOfAttempts+maximumAnalyticalAttempts,1);

bestScore = Inf;
bestCandidate = [];
bestAttemptIndex = NaN;

poseValidCount = 0;
limitValidCount = 0;
collisionFreeCount = 0;
onlineDistinctCandidates = zeros(0,cfg.nq);
writeIndex = 0;

%% 解析IK优先：同一目标姿态直接枚举全部闭式支路

[analyticalAttempts,analyticalReport] = ...
    solveAnalyticalCandidates( ...
        cfg,targetTransforms, ...
        toolRollCandidates,approachTiltPairs, ...
        TWorldTCPRequested,options,ikTimer);

result.analyticalIKAvailable = ...
    analyticalReport.available;
result.analyticalIKUsed = ...
    analyticalReport.used;
result.analyticalVariantsTried = ...
    analyticalReport.variantsTried;
result.analyticalCandidatesTried = ...
    numel(analyticalAttempts);
result.analyticalEnumerationComplete = ...
    analyticalReport.enumerationComplete;
result.analyticalFailureMessage = ...
    analyticalReport.failureMessage;
result.exactCollisionCacheHits = ...
    analyticalReport.exactCollisionCacheHits;

for analyticalIndex = 1:numel(analyticalAttempts)
    currentAttempt = ...
        analyticalAttempts(analyticalIndex);
    writeIndex = writeIndex+1;
    currentAttempt.attemptIndex = writeIndex;
    attempts(writeIndex) = currentAttempt;

    targetIndex = ...
        currentAttempt.targetVariantIndex;

    if currentAttempt.poseValid
        poseValidCount = poseValidCount+1;
        result.targetVariantPoseValidCount(targetIndex) = ...
            result.targetVariantPoseValidCount(targetIndex)+1;
    end
    if currentAttempt.poseValid && ...
            currentAttempt.limitValid
        limitValidCount = limitValidCount+1;
        result.targetVariantLimitValidCount(targetIndex) = ...
            result.targetVariantLimitValidCount(targetIndex)+1;
    end
    if currentAttempt.stateValid
        collisionFreeCount = collisionFreeCount+1;
        result.analyticalCollisionFreeCount = ...
            result.analyticalCollisionFreeCount+1;
        result.targetVariantCollisionFreeCount(targetIndex) = ...
            result.targetVariantCollisionFreeCount(targetIndex)+1;
        [onlineDistinctCandidates,isNew] = ...
            appendDistinctCandidate( ...
                onlineDistinctCandidates, ...
                currentAttempt.q, ...
                options.deduplicationTolerance);

        if isNew && currentAttempt.score < bestScore
            bestScore = currentAttempt.score;
            bestCandidate = currentAttempt.q;
            bestAttemptIndex = writeIndex;
        end
    end
end

% 只有解析支路没有填满目标森林时才构造数值IK对象。该对象的初始化
% 也计入4 s在线预算；延迟构造可把闭式IK可用时的预算留给分支枚举和
% 碰撞筛选，而不是支付一个最终不会使用的数值求解器启动开销。
ikSolver = [];
if size(onlineDistinctCandidates,1) < ...
        options.maxGoalCandidates && ...
        toc(ikTimer) < options.maxSolveTime
    ikSolver = inverseKinematics( ...
        "RigidBodyTree",cfg.robot);

    solverParameters = ikSolver.SolverParameters;

    if isfield(solverParameters,"AllowRandomRestart")
        solverParameters.AllowRandomRestart = ...
            logical(options.allowRandomRestart);
    end

    if isfield(solverParameters,"MaxIterations")
        solverParameters.MaxIterations = ...
            options.maxIterations;
    end

    if isfield(solverParameters,"SolutionTolerance")
        solverParameters.SolutionTolerance = ...
            options.solutionTolerance;
    end

    ikSolver.SolverParameters = solverParameters;
end

for scheduleIndex = 1:numberOfAttempts

    reservePositionOnly = ...
        options.allowPositionOnlyFallback && ...
        (options.alwaysAugmentPositionOnly || ...
         isempty(onlineDistinctCandidates));
    activeNumericDeadline = options.maxSolveTime;
    if reservePositionOnly
        activeNumericDeadline = max(0, ...
            options.maxSolveTime-options.positionOnlyReserveTime);
    end
    if toc(ikTimer) >= activeNumericDeadline
        result.timedOut = true;
        break;
    end

    if size(onlineDistinctCandidates,1) >= ...
            options.maxGoalCandidates
        break;
    end

    seedIndex = attemptSchedule(scheduleIndex,1);
    targetIndex = attemptSchedule(scheduleIndex,2);
    currentTarget = targetTransforms(:,:,targetIndex);

    writeIndex = writeIndex+1;
    currentAttempt = emptyAttempt();
    currentAttempt.attemptIndex = writeIndex;
    currentAttempt.seedIndex = seedIndex;
    currentAttempt.targetVariantIndex = targetIndex;
    currentAttempt.source = "numerical";
    currentAttempt.toolRoll = ...
        toolRollCandidates(targetIndex);
    currentAttempt.approachTilt = ...
        approachTiltPairs(targetIndex,:);
    currentAttempt.TWorldTCPGoal = currentTarget;
    currentAttempt.orientationDeviation = ...
        rotationAngleError( ...
            TWorldTCPRequested(1:3,1:3), ...
            currentTarget(1:3,1:3));
    currentAttempt.initialGuess = ...
        seedConfigurations(seedIndex,:);
    result.numericAttemptedPairs = scheduleIndex;

    try
        [qCandidate,solutionInfo] = ikSolver( ...
            cfg.eeName, ...
            currentTarget, ...
            options.weights, ...
            currentAttempt.initialGuess);
    catch ME
        currentAttempt.reason = ...
            "ik_solver_exception";
        currentAttempt.exceptionMessage = ...
            string(ME.message);
        attempts(writeIndex) = currentAttempt;
        continue;
    end

    qCandidate = qCandidate(:).';
    currentAttempt.q = qCandidate;
    currentAttempt.solutionInfo = solutionInfo;

    fkCandidate = au_i5_fk(cfg,qCandidate);

    positionError = norm( ...
        fkCandidate.positionWorld- ...
        result.targetPositionWorld);

    orientationError = rotationAngleError( ...
        currentTarget(1:3,1:3), ...
        fkCandidate.TWorldTCP(1:3,1:3));

    currentAttempt.positionError = ...
        positionError;
    currentAttempt.orientationError = ...
        orientationError;

    poseValid = ...
        positionError <= options.positionTolerance && ...
        orientationError <= options.orientationTolerance;

    currentAttempt.poseValid = poseValid;

    if poseValid
        poseValidCount = poseValidCount+1;
        result.targetVariantPoseValidCount(targetIndex) = ...
            result.targetVariantPoseValidCount(targetIndex)+1;
    end

    limitValid = all( ...
        qCandidate >= cfg.qPlanMin-options.jointTolerance & ...
        qCandidate <= cfg.qPlanMax+options.jointTolerance);

    currentAttempt.limitValid = limitValid;

    if ~poseValid
        currentAttempt.reason = ...
            "pose_tolerance_not_satisfied";
        attempts(writeIndex) = currentAttempt;
        continue;
    end

    if ~limitValid
        currentAttempt.reason = ...
            "planning_joint_limit_violation";
        attempts(writeIndex) = currentAttempt;
        continue;
    end

    % 这里只统计“已经满足位姿误差后”的限位有效解。
    limitValidCount = limitValidCount+1;
    result.targetVariantLimitValidCount(targetIndex) = ...
        result.targetVariantLimitValidCount(targetIndex)+1;

    if ~isempty(options.obstacle)
        [cacheHit,stateValid,stateDetail] = ...
            findExactStateCache( ...
                attempts(1:max(0,writeIndex-1)), ...
                qCandidate, ...
                options.exactDuplicateTolerance);
        if cacheHit
            result.exactCollisionCacheHits = ...
                result.exactCollisionCacheHits+1;
        else
            [stateValid,stateDetail] = ...
                RRT_StateValid( ...
                    qCandidate,options.obstacle);
        end
    else
        stateValid = true;
        stateDetail = struct("reason","not_checked");
    end

    currentAttempt.stateValid = ...
        stateValid;
    currentAttempt.stateDetail = ...
        stateDetail;

    if ~stateValid
        currentAttempt.reason = ...
            "invalid_state:" + ...
            string(stateDetail.reason);
        attempts(writeIndex) = currentAttempt;
        continue;
    end

    collisionFreeCount = collisionFreeCount+1;
    result.targetVariantCollisionFreeCount(targetIndex) = ...
        result.targetVariantCollisionFreeCount(targetIndex)+1;
    currentAttempt.reason = "valid";

    score = candidateScore( ...
        qCandidate,positionError,orientationError, ...
        currentAttempt.orientationDeviation, ...
        cfg,options);

    currentAttempt.score = score;
    attempts(writeIndex) = currentAttempt;

    if score < bestScore
        bestScore = score;
        bestCandidate = qCandidate;
        bestAttemptIndex = writeIndex;
    end

    onlineDistinctCandidates = ...
        appendDistinctCandidate( ...
            onlineDistinctCandidates,qCandidate, ...
            options.deduplicationTolerance);

    % 在线规划优先使用从当前qStart得到的首个有效解，避免为了寻找
    % 评分略低的另一支IK解继续耗尽全部随机种子。
    if options.returnFirstValid || ...
            size(onlineDistinctCandidates,1) >= ...
            options.maxGoalCandidates
        break;
    end
end

%% Position-primary fallback
% If every explicitly sampled approach orientation collides, solve the
% target position with free TCP orientation during the reserved tail.  The
% actual FK orientation is stored as this candidate's selected transform;
% downstream planning therefore still receives an exact full joint goal.
if (isempty(onlineDistinctCandidates) || ...
        options.alwaysAugmentPositionOnly) && ...
        options.allowPositionOnlyFallback && ...
        ~isempty(ikSolver)
    positionOnlySeedOrder = unique([ ...
        1:min(numberOfSeeds,options.exactPoseSeedCount), ...
        round(linspace( ...
            1,numberOfSeeds, ...
            min(numberOfSeeds,options.exactPoseSeedCount)))], ...
        "stable");
    for fallbackIndex = positionOnlySeedOrder
        if toc(ikTimer) >= options.maxSolveTime || ...
                size(onlineDistinctCandidates,1) >= ...
                options.maxGoalCandidates || ...
                writeIndex >= numel(attempts)
            break;
        end

        result.positionOnlyFallbackUsed = true;
        result.positionOnlyAttempts = ...
            result.positionOnlyAttempts+1;
        writeIndex = writeIndex+1;
        currentAttempt = emptyAttempt();
        currentAttempt.attemptIndex = writeIndex;
        currentAttempt.seedIndex = fallbackIndex;
        currentAttempt.targetVariantIndex = 1;
        currentAttempt.source = "numerical_position_only";
        currentAttempt.initialGuess = ...
            seedConfigurations(fallbackIndex,:);

        try
            [qCandidate,solutionInfo] = ikSolver( ...
                cfg.eeName,TWorldTCPRequested, ...
                options.positionOnlyWeights, ...
                currentAttempt.initialGuess);
        catch ME
            currentAttempt.reason = ...
                "position_only_solver_exception";
            currentAttempt.exceptionMessage = ...
                string(ME.message);
            attempts(writeIndex) = currentAttempt;
            continue;
        end

        qCandidate = qCandidate(:).';
        currentAttempt.q = qCandidate;
        currentAttempt.solutionInfo = solutionInfo;
        fkCandidate = au_i5_fk(cfg,qCandidate);
        positionError = norm( ...
            fkCandidate.positionWorld- ...
            result.targetPositionWorld);
        orientationDeviation = rotationAngleError( ...
            TWorldTCPRequested(1:3,1:3), ...
            fkCandidate.TWorldTCP(1:3,1:3));
        currentAttempt.positionError = positionError;
        currentAttempt.orientationError = 0;
        currentAttempt.orientationDeviation = ...
            orientationDeviation;
        currentAttempt.TWorldTCPGoal = ...
            fkCandidate.TWorldTCP;
        currentAttempt.toolRoll = NaN;
        currentAttempt.approachTilt = [NaN,NaN];
        currentAttempt.poseValid = ...
            positionError <= options.positionTolerance;
        currentAttempt.limitValid = all( ...
            qCandidate >= ...
                cfg.qPlanMin-options.jointTolerance & ...
            qCandidate <= ...
                cfg.qPlanMax+options.jointTolerance);

        if ~currentAttempt.poseValid
            currentAttempt.reason = ...
                "position_tolerance_not_satisfied";
            attempts(writeIndex) = currentAttempt;
            continue;
        end
        poseValidCount = poseValidCount+1;
        if ~currentAttempt.limitValid
            currentAttempt.reason = ...
                "planning_joint_limit_violation";
            attempts(writeIndex) = currentAttempt;
            continue;
        end
        limitValidCount = limitValidCount+1;

        if isempty(options.obstacle)
            stateValid = true;
            stateDetail = struct("reason","not_checked");
        else
            [stateValid,stateDetail] = ...
                RRT_StateValid(qCandidate,options.obstacle);
        end
        currentAttempt.stateValid = stateValid;
        currentAttempt.stateDetail = stateDetail;
        if ~stateValid
            currentAttempt.reason = ...
                "invalid_state:" + ...
                string(stateDetail.reason);
            attempts(writeIndex) = currentAttempt;
            continue;
        end

        collisionFreeCount = collisionFreeCount+1;
        result.positionOnlyCollisionFreeCount = ...
            result.positionOnlyCollisionFreeCount+1;
        currentAttempt.reason = "valid";
        currentAttempt.score = candidateScore( ...
            qCandidate,positionError,0, ...
            orientationDeviation,cfg,options);
        attempts(writeIndex) = currentAttempt;
        onlineDistinctCandidates = ...
            appendDistinctCandidate( ...
                onlineDistinctCandidates,qCandidate, ...
                options.deduplicationTolerance);
    end
end

attemptedCount = writeIndex;
result.attemptedPairs = attemptedCount;

result.attempts = attempts(1:attemptedCount);
result.numberOfSeeds = numberOfSeeds;
result.numberOfAttempts = ...
    numberOfAttempts+maximumAnalyticalAttempts;
if result.numericAttemptedPairs > 0
    result.attemptedSeeds = numel(unique( ...
        attemptSchedule( ...
            1:result.numericAttemptedPairs,1)));
else
    result.attemptedSeeds = 0;
end
result.attemptedPairs = attemptedCount;
result.poseValidCount = poseValidCount;
result.limitValidCount = limitValidCount;
result.collisionFreeCount = collisionFreeCount;
result.elapsedTime = toc(ikTimer);

[goalAttemptIndices,goalScores] = ...
    selectDistinctGoalCandidates( ...
        result.attempts,cfg,options);

result.goalCandidateAttemptIndices = ...
    goalAttemptIndices(:);
result.goalCandidateScores = goalScores(:);

for candidateIndex = 1:numel(goalAttemptIndices)
    attemptIndex = goalAttemptIndices(candidateIndex);
    result.goalCandidates(candidateIndex,:) = ...
        attempts(attemptIndex).q;
    result.goalCandidateTransforms(:,:,candidateIndex) = ...
        attempts(attemptIndex).TWorldTCPGoal;
end

result.uniqueCollisionFreeCount = ...
    size(result.goalCandidates,1);

if ~isempty(goalAttemptIndices)
    bestAttemptIndex = goalAttemptIndices(1);
    bestCandidate = attempts(bestAttemptIndex).q;
end

result.bestAttemptIndex = bestAttemptIndex;

if isempty(bestCandidate)
    result.failureClassAtDeadline = classifyFailure( ...
        result.attempts,poseValidCount, ...
        limitValidCount,collisionFreeCount);
    if result.analyticalEnumerationComplete && ...
            result.analyticalIKUsed && ...
            poseValidCount > 0 && ...
            collisionFreeCount == 0
        result.reason = ...
            "ik_all_enumerated_analytical_branches_in_collision:" + ...
            result.failureClassAtDeadline;
    elseif result.timedOut
        % Preserve the evidence collected before the deadline.  A bare
        % timeout made kinematic failure and terminal collision look like
        % an RRT failure in regression reports.
        result.reason = ...
            "ik_time_budget_exceeded:" + ...
            result.failureClassAtDeadline;
    else
        result.reason = result.failureClassAtDeadline;
    end
    return;
end

bestAttempt = attempts(bestAttemptIndex);
bestFK = au_i5_fk(cfg,bestCandidate);

qSolution = bestCandidate;
result.success = true;
result.reason = "success";
result.timedOut = false;
result.q = bestCandidate;
result.selectedTWorldTCPGoal = ...
    bestAttempt.TWorldTCPGoal;
result.selectedTargetRPYWorld = ...
    rotationToRPY(bestAttempt.TWorldTCPGoal(1:3,1:3));
result.selectedApproachTilt = ...
    bestAttempt.approachTilt;
result.selectedToolRoll = ...
    bestAttempt.toolRoll;
result.selectedOrientationDeviation = ...
    bestAttempt.orientationDeviation;
result.actualTWorldTCP = bestFK.TWorldTCP;
result.actualPositionWorld = bestFK.positionWorld;
result.positionError = bestAttempt.positionError;
result.orientationError = bestAttempt.orientationError;
result.stateValid = bestAttempt.stateValid;
result.stateDetail = bestAttempt.stateDetail;
result.solutionInfo = bestAttempt.solutionInfo;

end


function options = applyDefaults(cfg,options)

if ~isfield(options,"initialGuess") || ...
        isempty(options.initialGuess)
    options.initialGuess = cfg.qHome;
end

if ~isfield(options,"targetRPYWorld")
    options.targetRPYWorld = [];
end

% 算法参数的唯一默认来源是au_i5_config。options只用于一次调用的
% 显式实验覆盖，不能在本函数中维护第二套数值。
optionMap = {
    "weights",                    "weights"
    "maxSeedConfigurations",      "maxSeedConfigurations"
    "maxAttempts",                "maxAttempts"
    "exactPoseSeedCount",         "exactPoseSeedCount"
    "randomSeed",                 "randomSeed"
    "positionTolerance",          "positionTolerance"
    "orientationTolerance",       "orientationTolerance"
    "jointTolerance",             "jointTolerance"
    "allowRandomRestart",         "allowRandomRestart"
    "returnFirstValid",           "returnFirstValid"
    "maxIterations",              "maxIterations"
    "solutionTolerance",          "solutionTolerance"
    "allowEquivalentToolRoll",    "allowEquivalentToolRoll"
    "localToolRollCandidates",    "localToolRollCandidates"
    "allowAdaptiveApproach",      "allowAdaptiveApproach"
    "localApproachTiltPairs",     "localApproachTiltPairs"
    "useLowDiscrepancySeeds",     "useLowDiscrepancySeeds"
    "deduplicationTolerance",     "deduplicationTolerance"
    "maxGoalCandidates",          "maxGoalCandidates"
    "useAnalyticalIK",            "useAnalyticalIK"
    "analyticalFunctionName",     "analyticalFunctionName"
    "analyticalTimeFraction",     "analyticalTimeFraction"
    "analyticalMaximumTargetVariants", ...
        "analyticalMaximumTargetVariants"
    "analyticalMaximumSolutionsPerVariant", ...
        "analyticalMaximumSolutionsPerVariant"
    "numericReserveTime",         "numericReserveTime"
    "exactDuplicateTolerance",    "exactDuplicateTolerance"
    "allowPositionOnlyFallback",  "allowPositionOnlyFallback"
    "alwaysAugmentPositionOnly",  "alwaysAugmentPositionOnly"
    "positionOnlyReserveTime",    "positionOnlyReserveTime"
    "positionOnlyWeights",        "positionOnlyWeights"
    "score",                      "score"
    };

for mapIndex = 1:size(optionMap,1)
    optionName = optionMap{mapIndex,1};
    configName = optionMap{mapIndex,2};
    if ~isfield(options,optionName) || ...
            isempty(options.(optionName))
        options.(optionName) = ...
            requireField(cfg.ik,configName,"cfg.ik");
    end
end

% 兼容旧调用中的numberOfSeeds，但新代码统一使用
% maxSeedConfigurations。
if isfield(options,"numberOfSeeds") && ...
        ~isempty(options.numberOfSeeds)
    options.maxSeedConfigurations = ...
        options.numberOfSeeds;
end

if ~isfield(options,"maxSolveTime") || ...
        isempty(options.maxSolveTime)
    options.maxSolveTime = ...
        requireField(cfg.planning,"ikTime","cfg.planning");
end

if ~isfield(options,"obstacle")
    options.obstacle = [];
end

options.initialGuess = ...
    options.initialGuess(:).';
options.weights = options.weights(:).';
options.positionOnlyWeights = ...
    options.positionOnlyWeights(:).';

validateattributes( ...
    options.initialGuess, ...
    {'numeric'}, ...
    {'real','finite','numel',cfg.nq}, ...
    mfilename,"options.initialGuess");

validateattributes( ...
    options.weights, ...
    {'numeric'}, ...
    {'real','finite','nonnegative','numel',6}, ...
    mfilename,"options.weights");

validateattributes( ...
    options.positionOnlyWeights, ...
    {'numeric'}, ...
    {'real','finite','nonnegative','numel',6}, ...
    mfilename,"options.positionOnlyWeights");

validateattributes( ...
    options.maxSeedConfigurations, ...
    {'numeric'}, ...
    {'scalar','integer','>=',1}, ...
    mfilename,"options.maxSeedConfigurations");

validateattributes( ...
    options.maxAttempts, ...
    {'numeric'}, ...
    {'scalar','integer','>=',1}, ...
    mfilename,"options.maxAttempts");

validateattributes( ...
    options.exactPoseSeedCount, ...
    {'numeric'}, ...
    {'scalar','integer','>=',1}, ...
    mfilename,"options.exactPoseSeedCount");

validateattributes( ...
    options.positionTolerance, ...
    {'numeric'}, ...
    {'scalar','real','finite','positive'}, ...
    mfilename,"options.positionTolerance");

validateattributes( ...
    options.orientationTolerance, ...
    {'numeric'}, ...
    {'scalar','real','finite','positive'}, ...
    mfilename,"options.orientationTolerance");

validateattributes( ...
    options.maxSolveTime, ...
    {'numeric'}, ...
    {'scalar','real','positive'}, ...
    mfilename,"options.maxSolveTime");

if ~(islogical(options.returnFirstValid) && ...
        isscalar(options.returnFirstValid))
    error( ...
        "au_i5_ik:InvalidReturnFirstValid", ...
        "options.returnFirstValid必须是逻辑标量。");
end

if ~(islogical(options.allowEquivalentToolRoll) && ...
        isscalar(options.allowEquivalentToolRoll))
    error( ...
        "au_i5_ik:InvalidEquivalentToolRoll", ...
        "options.allowEquivalentToolRoll必须是逻辑标量。");
end

if ~(islogical(options.allowAdaptiveApproach) && ...
        isscalar(options.allowAdaptiveApproach))
    error( ...
        "au_i5_ik:InvalidAdaptiveApproach", ...
        "options.allowAdaptiveApproach必须是逻辑标量。");
end

if ~(islogical(options.allowPositionOnlyFallback) && ...
        isscalar(options.allowPositionOnlyFallback)) || ...
        ~(islogical(options.alwaysAugmentPositionOnly) && ...
        isscalar(options.alwaysAugmentPositionOnly)) || ...
        ~isscalar(options.positionOnlyReserveTime) || ...
        ~isfinite(options.positionOnlyReserveTime) || ...
        options.positionOnlyReserveTime <= 0 || ...
        options.positionOnlyReserveTime >= options.maxSolveTime
    error( ...
        "au_i5_ik:InvalidPositionOnlyFallback", ...
        "位置优先回退参数与IK总预算不一致。");
end

if ~isnumeric(options.localApproachTiltPairs) || ...
        ~ismatrix(options.localApproachTiltPairs) || ...
        size(options.localApproachTiltPairs,2) ~= 2 || ...
        any(~isfinite( ...
            options.localApproachTiltPairs),"all")
    error( ...
        "au_i5_ik:InvalidApproachTiltPairs", ...
        "options.localApproachTiltPairs必须是有限N×2数值矩阵。");
end

if options.maxGoalCandidates < 1 || ...
        options.maxGoalCandidates ~= ...
        floor(options.maxGoalCandidates)
    error( ...
        "au_i5_ik:InvalidMaxGoalCandidates", ...
        "options.maxGoalCandidates必须是正整数。");
end

if options.deduplicationTolerance <= 0
    error( ...
        "au_i5_ik:InvalidDeduplicationTolerance", ...
        "options.deduplicationTolerance必须大于0。");
end

if ~(islogical(options.useAnalyticalIK) && ...
        isscalar(options.useAnalyticalIK)) || ...
        strlength(string( ...
            options.analyticalFunctionName)) == 0 || ...
        options.analyticalTimeFraction <= 0 || ...
        options.analyticalTimeFraction >= 1 || ...
        options.analyticalMaximumTargetVariants < 1 || ...
        options.analyticalMaximumTargetVariants ~= floor( ...
            options.analyticalMaximumTargetVariants) || ...
        options.analyticalMaximumSolutionsPerVariant < 1 || ...
        options.analyticalMaximumSolutionsPerVariant ~= floor( ...
            options.analyticalMaximumSolutionsPerVariant) || ...
        options.numericReserveTime <= 0 || ...
        options.numericReserveTime >= options.maxSolveTime || ...
        options.exactDuplicateTolerance <= 0
    error( ...
        "au_i5_ik:InvalidAnalyticalIKOptions", ...
        "解析IK优先调度参数设置不一致。");
end

end


function TWorldTCPGoal = ...
    resolveTargetTransform(cfg,targetWorld,options)

validateattributes( ...
    targetWorld,{'numeric'}, ...
    {'real','finite','nonempty'}, ...
    mfilename,"targetWorld");

if isequal(size(targetWorld),[4,4])
    TWorldTCPGoal = targetWorld;
    validateHomogeneousTransform(TWorldTCPGoal);
    return;
end

targetPositionWorld = targetWorld(:).';

if numel(targetPositionWorld) ~= 3
    error( ...
        "au_i5_ik:InvalidTarget", ...
        "targetWorld必须是1×3世界位置或4×4世界位姿。");
end

if isempty(options.targetRPYWorld)
    initialFK = au_i5_fk( ...
        cfg,options.initialGuess);
    rotationWorldGoal = ...
        initialFK.TWorldTCP(1:3,1:3);
else
    targetRPYWorld = ...
        options.targetRPYWorld(:).';

    if numel(targetRPYWorld) ~= 3 || ...
            any(~isfinite(targetRPYWorld))
        error( ...
            "au_i5_ik:InvalidTargetRPY", ...
            "targetRPYWorld必须为有限1×3向量[roll,pitch,yaw]。");
    end

    rotationWorldGoal = eul2rotm( ...
        [targetRPYWorld(3), ...
         targetRPYWorld(2), ...
         targetRPYWorld(1)], ...
        "ZYX");
end

TWorldTCPGoal = eye(4);
TWorldTCPGoal(1:3,1:3) = ...
    rotationWorldGoal;
TWorldTCPGoal(1:3,4) = ...
    targetPositionWorld(:);

end


function validateHomogeneousTransform(T)

if norm(T(4,:)-[0,0,0,1],inf) > 1e-10
    error( ...
        "au_i5_ik:InvalidHomogeneousTransform", ...
        "目标变换矩阵最后一行必须为[0 0 0 1]。");
end

R = T(1:3,1:3);

if norm(R.'*R-eye(3),"fro") > 1e-8 || ...
        det(R) <= 0
    error( ...
        "au_i5_ik:InvalidRotation", ...
        "目标变换矩阵的旋转部分不是有效旋转矩阵。");
end

end


function [targetTransforms,rollCandidates,tiltPairs] = ...
    createTargetTransforms(TRequested,options)
% 原始姿态始终为第一个目标。之后先改变接近轴，再补充局部Z滚转。
% 这样固定接近轴因环境碰撞失败时，有限IK预算不会继续重复同一类
% 碰撞解。

if options.allowEquivalentToolRoll
    requestedRolls = ...
        options.localToolRollCandidates(:).';
else
    requestedRolls = 0;
end

requestedRolls = ...
    unique([0,requestedRolls],"stable");

if options.allowAdaptiveApproach
    requestedTilts = ...
        options.localApproachTiltPairs;
else
    requestedTilts = [0,0];
end

requestedTilts = unique( ...
    [[0,0];requestedTilts],"rows","stable");

% 优先级：
%   1. 完全保持用户指定姿态；
%   2. 每个接近轴只用零滚转快速探测；
%   3. 原接近轴的其余等效滚转；
%   4. 偏转接近轴的±90°滚转，解决腕部构型碰撞。
tiltPairs = [0,0];
rollCandidates = 0;

if size(requestedTilts,1) > 1
    tiltPairs = [ ...
        tiltPairs
        requestedTilts(2:end,:)
    ];
    rollCandidates = [ ...
        rollCandidates
        zeros(size(requestedTilts,1)-1,1)
    ];
end

if numel(requestedRolls) > 1
    tiltPairs = [ ...
        tiltPairs
        repmat([0,0],numel(requestedRolls)-1,1)
    ];
    rollCandidates = [ ...
        rollCandidates
        requestedRolls(2:end).'
    ];
end

adaptiveRolls = intersect( ...
    requestedRolls,deg2rad([90,-90]), ...
    "stable");

for tiltIndex = 2:size(requestedTilts,1)
    for rollIndex = 1:numel(adaptiveRolls)
        tiltPairs(end+1,:) = ...
            requestedTilts(tiltIndex,:); %#ok<AGROW>
        rollCandidates(end+1,1) = ...
            adaptiveRolls(rollIndex); %#ok<AGROW>
    end
end

rollCandidates = rollCandidates(:);
targetTransforms = ...
    repmat(TRequested,1,1,numel(rollCandidates));

for k = 1:numel(rollCandidates)
    tiltY = tiltPairs(k,1);
    tiltX = tiltPairs(k,2);
    targetTransforms(:,:,k) = ...
        TRequested * ...
        axang2tform([0,1,0,tiltY]) * ...
        axang2tform([1,0,0,tiltX]) * ...
        axang2tform([0,0,1,rollCandidates(k)]);
end

end


function schedule = createAttemptSchedule( ...
    numberOfSeeds,numberOfTargets,options)
% v14“一个种子遍历全部114个姿态”只公平覆盖了姿态，却在4 s内
% 几乎没有覆盖不同IK分支。v15采用二维分层调度：
%   A. 原始精确姿态先用多个种子找不同解析分支；
%   B. 零滚转接近方向图谱用三个错位种子层扫描；
%   C. 其余“姿态×种子”组合按互素步长低差异补齐。
% 因而任意时间前缀都同时包含姿态多样性和关节分支多样性。

maximumPairs = min( ...
    options.maxAttempts,numberOfSeeds*numberOfTargets);
schedule = zeros(maximumPairs,2);
visited = false(numberOfSeeds,numberOfTargets);
writeIndex = 0;

% A. 精确请求姿态的多分支。
exactSeedCount = min([ ...
    numberOfSeeds,options.exactPoseSeedCount,maximumPairs]);
for seedIndex = 1:exactSeedCount
    [schedule,visited,writeIndex] = appendPair( ...
        schedule,visited,writeIndex, ...
        seedIndex,1,maximumPairs);
end

% createTargetTransforms把“零滚转的全部接近方向”放在最前面。
% 由姿态图谱规模无法从此处直接获知其边界，因此前min(35,N)项作为
% 高价值方向层；重复组合由visited自动排除。
priorityTargetCount = min(numberOfTargets,35);
for layer = 1:min(3,numberOfSeeds)
    for targetIndex = 1:priorityTargetCount
        seedIndex = 1 + mod( ...
            targetIndex+7*(layer-1)-1,numberOfSeeds);
        [schedule,visited,writeIndex] = appendPair( ...
            schedule,visited,writeIndex, ...
            seedIndex,targetIndex,maximumPairs);
        if writeIndex >= maximumPairs
            schedule = schedule(1:writeIndex,:);
            return;
        end
    end
end

% C. 互素步长补齐剩余二维组合。
sequenceIndex = 0;
maximumSequence = numberOfSeeds*numberOfTargets*2;
while writeIndex < maximumPairs && ...
        sequenceIndex < maximumSequence
    seedIndex = 1 + mod(sequenceIndex,numberOfSeeds);
    targetIndex = 1 + mod( ...
        37*sequenceIndex,numberOfTargets);
    [schedule,visited,writeIndex] = appendPair( ...
        schedule,visited,writeIndex, ...
        seedIndex,targetIndex,maximumPairs);
    sequenceIndex = sequenceIndex+1;
end

% 极少数维数具有公共因子时，按行补齐仍未访问的组合。
if writeIndex < maximumPairs
    for seedIndex = 1:numberOfSeeds
        for targetIndex = 1:numberOfTargets
            [schedule,visited,writeIndex] = appendPair( ...
                schedule,visited,writeIndex, ...
                seedIndex,targetIndex,maximumPairs);
            if writeIndex >= maximumPairs
                break;
            end
        end
        if writeIndex >= maximumPairs
            break;
        end
    end
end

schedule = schedule(1:writeIndex,:);

end


function [schedule,visited,writeIndex] = appendPair( ...
    schedule,visited,writeIndex, ...
    seedIndex,targetIndex,maximumPairs)

if writeIndex >= maximumPairs || ...
        visited(seedIndex,targetIndex)
    return;
end

writeIndex = writeIndex+1;
schedule(writeIndex,:) = [seedIndex,targetIndex];
visited(seedIndex,targetIndex) = true;

end


function seeds = createSeeds(cfg,options)

seeds = [
    options.initialGuess
    cfg.qHome
    (cfg.qPlanMin+cfg.qPlanMax)/2
];

% 在低差异全局种子之前先覆盖六轴机械臂最常见的肘部/腕部支路。
% 这相当于把“速度优先的局部求解”和“可靠性优先的全局重启”两类
% 尝试交错执行；每个种子仍由同一个限时IK和严格碰撞检查验收。
branchOffsets = [
     0,  pi/3, -pi/2,  0,     0,      0
     0, -pi/3,  pi/2,  0,     0,      0
     0,  pi/2, -pi/3, -pi/2,  0,      0
     0, -pi/2,  pi/3,  pi/2,  0,      0
     0,  0,     pi/2, -pi/2,  0,      0
     0,  0,    -pi/2,  pi/2,  0,      0
     0,  0,     0,     pi/2,  0, -pi/2
     0,  0,     0,    -pi/2,  0,  pi/2
     0,  pi/4, -pi/2,  pi/4,  pi/2,  0
     0, -pi/4,  pi/2, -pi/4, -pi/2,  0
];

branchSeeds = ...
    options.initialGuess + branchOffsets;
branchSeeds = min( ...
    cfg.qPlanMax,max(cfg.qPlanMin,branchSeeds));
seeds = [seeds;branchSeeds];

% qStart、qHome、中点和系统支路模板可能相同，先去重。
seeds = unique(round(seeds,12),"rows","stable");

numberToGenerate = ...
    options.maxSeedConfigurations-size(seeds,1);

if numberToGenerate > 0
    if options.useLowDiscrepancySeeds
        unitSamples = haltonSamples( ...
            numberToGenerate,cfg.nq, ...
            options.randomSeed);
    else
        previousState = rng;
        cleanup = onCleanup(@() rng(previousState));
        rng(options.randomSeed,"twister");
        unitSamples = ...
            rand(numberToGenerate,cfg.nq);
    end

    generatedSeeds = ...
        cfg.qPlanMin + ...
        unitSamples.*(cfg.qPlanMax-cfg.qPlanMin);
    seeds = [seeds;generatedSeeds];
end

seeds = seeds( ...
    1:options.maxSeedConfigurations,:);

end


function samples = haltonSamples(numberOfSamples,dimension,offset)
% 无额外工具箱依赖的低差异Halton采样。

primeBases = [2,3,5,7,11,13,17,19,23,29];

if dimension > numel(primeBases)
    error( ...
        "au_i5_ik:HaltonDimensionTooLarge", ...
        "Halton采样最多支持%d维。", ...
        numel(primeBases));
end

samples = zeros(numberOfSamples,dimension);

for sampleIndex = 1:numberOfSamples
    sequenceIndex = ...
        sampleIndex+max(0,floor(offset));
    for dimensionIndex = 1:dimension
        samples(sampleIndex,dimensionIndex) = ...
            radicalInverse( ...
                sequenceIndex, ...
                primeBases(dimensionIndex));
    end
end

end


function value = radicalInverse(index,base)

value = 0;
factor = 1/base;

while index > 0
    digit = mod(index,base);
    value = value+digit*factor;
    index = floor(index/base);
    factor = factor/base;
end

end


% function score = candidateScore( ...
%     q,positionError,orientationError,cfg,options)
% 
% jointRange = cfg.qPlanMax-cfg.qPlanMin;
% jointDifference = ...
%     (q-options.initialGuess)./jointRange;
% 
% score = ...
%     positionError/options.positionTolerance + ...
%     orientationError/options.orientationTolerance + ...
%     0.05*norm(jointDifference);
% 
% end
function score = candidateScore( ...
    q,positionError,orientationError, ...
    orientationDeviation,cfg,options)
% 所有进入评分的候选解已经通过：
% 1. 位姿误差；
% 2. 关节限位；
% 3. 碰撞检查。
%
% 因此这里首先选择距离当前qStart最近的有效IK分支，
% 位姿残差只作为距离相近时的次级判据。

jointRange = cfg.qPlanMax-cfg.qPlanMin;

normalizedJointDifference = ...
    (q-options.initialGuess)./jointRange;

jointDistance = norm(normalizedJointDifference,2);

poseResidual = ...
    positionError/options.positionTolerance + ...
    orientationError/options.orientationTolerance;

normalizedFromCenter = ...
    2*(q-(cfg.qPlanMin+cfg.qPlanMax)/2)./ ...
    jointRange;

jointLimitPenalty = ...
    mean(normalizedFromCenter.^4);

score = ...
    options.score.jointDistance*jointDistance + ...
    options.score.jointLimit*jointLimitPenalty + ...
    options.score.poseResidual*poseResidual + ...
    options.score.orientationDeviation* ...
        orientationDeviation;

end


function [selectedIndices,selectedScores] = ...
    selectDistinctGoalCandidates(attempts,cfg,options)

if isempty(attempts)
    selectedIndices = zeros(0,1);
    selectedScores = zeros(0,1);
    return;
end

validMask = arrayfun( ...
    @(attempt) ...
        attempt.poseValid && ...
        attempt.limitValid && ...
        attempt.stateValid && ...
        ~isempty(attempt.q), ...
    attempts);

validIndices = find(validMask);

if isempty(validIndices)
    selectedIndices = zeros(0,1);
    selectedScores = zeros(0,1);
    return;
end

[~,order] = sort([attempts(validIndices).score],"ascend");
orderedIndices = validIndices(order);

selectedIndices = zeros(0,1);
selectedScores = zeros(0,1);
selectedConfigurations = zeros(0,cfg.nq);

for k = 1:numel(orderedIndices)
    attemptIndex = orderedIndices(k);
    q = attempts(attemptIndex).q;

    if isempty(selectedConfigurations)
        isDistinct = true;
    else
        maximumJointDifference = ...
            max(abs(selectedConfigurations-q),[],2);
        isDistinct = all( ...
            maximumJointDifference > ...
            options.deduplicationTolerance);
    end

    if ~isDistinct
        continue;
    end

    selectedIndices(end+1,1) = attemptIndex; %#ok<AGROW>
    selectedScores(end+1,1) = ...
        attempts(attemptIndex).score; %#ok<AGROW>
    selectedConfigurations(end+1,:) = q; %#ok<AGROW>

    if numel(selectedIndices) >= ...
            options.maxGoalCandidates
        break;
    end
end

end


function [attempts,report] = ...
    solveAnalyticalCandidates( ...
        cfg,targetTransforms,rollCandidates,tiltPairs, ...
        requestedTransform,options,ikTimer)
%SOLVEANALYTICALCANDIDATES
% 使用离线生成的Pieper型闭式IK函数，在固定在线预算前缀内枚举分支。

attempts = repmat(emptyAttempt(),0,1);
report = struct( ...
    "available",false, ...
    "used",false, ...
    "variantsTried",0, ...
    "enumerationComplete",false, ...
    "exactCollisionCacheHits",0, ...
    "failureMessage","");

if ~options.useAnalyticalIK
    report.failureMessage = ...
        "analytical_ik_disabled";
    return;
end

functionName = string( ...
    options.analyticalFunctionName);
report.available = ...
    exist(char(functionName),"file") == 2;

if ~report.available
    report.failureMessage = ...
        "generated_analytical_ik_function_not_found";
    return;
end

maximumAnalyticalTime = min( ...
    options.analyticalTimeFraction * ...
        options.maxSolveTime, ...
    options.maxSolveTime - ...
        options.numericReserveTime);

if maximumAnalyticalTime <= 0
    report.failureMessage = ...
        "no_time_reserved_for_analytical_ik";
    return;
end

numberOfVariants = min( ...
    size(targetTransforms,3), ...
    options.analyticalMaximumTargetVariants);
variantOrder = makeAnalyticalVariantOrder( ...
    numberOfVariants);
maximumAttempts = ...
    numberOfVariants * ...
    options.analyticalMaximumSolutionsPerVariant;
attempts = repmat( ...
    emptyAttempt(),maximumAttempts,1);
writeIndex = 0;
deadlineReached = false;
goalPortfolioFull = false;
distinctValidCandidates = zeros(0,cfg.nq);
requestedPosition = ...
    tform2trvec(requestedTransform);

for orderIndex = 1:numberOfVariants
    if toc(ikTimer) >= maximumAnalyticalTime
        deadlineReached = true;
        break;
    end

    targetIndex = variantOrder(orderIndex);
    currentTarget = ...
        targetTransforms(:,:,targetIndex);
    TBaseTCP = ...
        cfg.frames.TWorldBase \ currentTarget;

    try
        configurations = ...
            feval( ...
                char(functionName), ...
                TBaseTCP,false,false, ...
                options.initialGuess);
        report.used = true;
    catch ME
        report.failureMessage = ...
            "analytical_ik_call_failed:" + ...
            string(ME.message);
        attempts = attempts(1:writeIndex);
        return;
    end

    report.variantsTried = orderIndex;

    if isempty(configurations)
        continue;
    end
    if ~isnumeric(configurations) || ...
            size(configurations,2) ~= cfg.nq
        report.failureMessage = ...
            "analytical_ik_returned_invalid_dimension";
        attempts = attempts(1:writeIndex);
        return;
    end

    configurations = configurations( ...
        1:min( ...
            size(configurations,1), ...
            options.analyticalMaximumSolutionsPerVariant),:);

    for solutionIndex = 1:size(configurations,1)
        if toc(ikTimer) >= maximumAnalyticalTime
            deadlineReached = true;
            break;
        end

        writeIndex = writeIndex+1;
        currentAttempt = emptyAttempt();
        currentAttempt.source = "analytical";
        currentAttempt.seedIndex = 0;
        currentAttempt.targetVariantIndex = ...
            targetIndex;
        currentAttempt.toolRoll = ...
            rollCandidates(targetIndex);
        currentAttempt.approachTilt = ...
            tiltPairs(targetIndex,:);
        currentAttempt.TWorldTCPGoal = ...
            currentTarget;
        currentAttempt.orientationDeviation = ...
            rotationAngleError( ...
                requestedTransform(1:3,1:3), ...
                currentTarget(1:3,1:3));
        currentAttempt.solutionInfo = struct( ...
            "Status","analytical_closed_form", ...
            "Iterations",0, ...
            "ExitFlag",1);

        [qCandidate,equivalentWithinLimits] = ...
            normalizeAnalyticalConfiguration( ...
                configurations(solutionIndex,:), ...
                options.initialGuess, ...
                cfg.qPlanMin,cfg.qPlanMax);
        currentAttempt.q = qCandidate;

        if ~equivalentWithinLimits || ...
                any(~isfinite(qCandidate))
            currentAttempt.reason = ...
                "analytical_solution_outside_planning_limits";
            attempts(writeIndex) = currentAttempt;
            continue;
        end

        fkCandidate = au_i5_fk( ...
            cfg,qCandidate);
        positionError = norm( ...
            fkCandidate.positionWorld - ...
            requestedPosition);
        orientationError = rotationAngleError( ...
            currentTarget(1:3,1:3), ...
            fkCandidate.TWorldTCP(1:3,1:3));
        currentAttempt.positionError = ...
            positionError;
        currentAttempt.orientationError = ...
            orientationError;
        currentAttempt.poseValid = ...
            positionError <= ...
                options.positionTolerance && ...
            orientationError <= ...
                options.orientationTolerance;
        currentAttempt.limitValid = ...
            currentAttempt.poseValid && ...
            all(qCandidate >= ...
                    cfg.qPlanMin-options.jointTolerance) && ...
            all(qCandidate <= ...
                    cfg.qPlanMax+options.jointTolerance);

        if ~currentAttempt.poseValid
            currentAttempt.reason = ...
                "analytical_pose_tolerance_not_satisfied";
            attempts(writeIndex) = currentAttempt;
            continue;
        end
        if ~currentAttempt.limitValid
            currentAttempt.reason = ...
                "analytical_planning_joint_limit_violation";
            attempts(writeIndex) = currentAttempt;
            continue;
        end

    if ~isempty(options.obstacle)
        [cacheHit,stateValid,stateDetail] = ...
            findExactStateCache( ...
                attempts(1:max(0,writeIndex-1)), ...
                qCandidate, ...
                options.exactDuplicateTolerance);
        if ~cacheHit
            [stateValid,stateDetail] = ...
                RRT_StateValid( ...
                    qCandidate,options.obstacle);
        else
            report.exactCollisionCacheHits = ...
                report.exactCollisionCacheHits+1;
        end
        else
            stateValid = true;
            stateDetail = struct( ...
                "reason","not_checked");
        end
        currentAttempt.stateValid = ...
            stateValid;
        currentAttempt.stateDetail = ...
            stateDetail;

        if ~stateValid
            currentAttempt.reason = ...
                "invalid_state:" + ...
                string(stateDetail.reason);
            attempts(writeIndex) = currentAttempt;
            continue;
        end

        currentAttempt.reason = "valid";
        currentAttempt.score = candidateScore( ...
            qCandidate,positionError, ...
            orientationError, ...
            currentAttempt.orientationDeviation, ...
            cfg,options);
        attempts(writeIndex) = currentAttempt;

        distinctValidCandidates = ...
            appendDistinctCandidate( ...
                distinctValidCandidates, ...
                qCandidate, ...
                options.deduplicationTolerance);
        if size(distinctValidCandidates,1) >= ...
                options.maxGoalCandidates
            goalPortfolioFull = true;
            break;
        end
    end

    if deadlineReached || goalPortfolioFull
        break;
    end
end

attempts = attempts(1:writeIndex);
report.enumerationComplete = ...
    ~deadlineReached && ...
    report.variantsTried == numberOfVariants;

if report.failureMessage == ""
    if report.enumerationComplete
        report.failureMessage = ...
            "analytical_enumeration_complete";
    elseif deadlineReached
        report.failureMessage = ...
            "analytical_time_slice_exhausted";
    elseif goalPortfolioFull
        report.failureMessage = ...
            "analytical_goal_portfolio_full";
    else
        report.failureMessage = ...
            "analytical_enumeration_stopped";
    end
end

end


function order = ...
    makeAnalyticalVariantOrder(numberOfVariants)
% 精确姿态始终第一；随后在全部姿态索引上分层覆盖，再顺序补齐。

if numberOfVariants <= 1
    order = 1:numberOfVariants;
    return;
end

coverageCount = min( ...
    numberOfVariants-1,31);
coverage = unique(round(linspace( ...
    2,numberOfVariants,coverageCount)));
order = unique([ ...
    1,coverage,2:numberOfVariants], ...
    "stable");

end


function [q,valid] = ...
    normalizeAnalyticalConfiguration( ...
        qRaw,qReference,qMinimum,qMaximum)

qRaw = qRaw(:).';
qReference = qReference(:).';
qMinimum = qMinimum(:).';
qMaximum = qMaximum(:).';
q = nan(size(qRaw));
valid = numel(qRaw) == numel(qReference) && ...
    numel(qRaw) == numel(qMinimum) && ...
    numel(qRaw) == numel(qMaximum) && ...
    all(isfinite(qRaw));

if ~valid
    return;
end

for jointIndex = 1:numel(qRaw)
    minimumTurn = ceil( ...
        (qMinimum(jointIndex)- ...
         qRaw(jointIndex))/(2*pi));
    maximumTurn = floor( ...
        (qMaximum(jointIndex)- ...
         qRaw(jointIndex))/(2*pi));

    if minimumTurn > maximumTurn
        valid = false;
        return;
    end

    turnCandidates = ...
        minimumTurn:maximumTurn;
    equivalentCandidates = ...
        qRaw(jointIndex) + ...
        2*pi*turnCandidates;
    [~,bestIndex] = min(abs( ...
        equivalentCandidates - ...
        qReference(jointIndex)));
    q(jointIndex) = ...
        equivalentCandidates(bestIndex);
end

end


function [cacheHit,stateValid,stateDetail] = ...
    findExactStateCache( ...
        priorAttempts,q,tolerance)

cacheHit = false;
stateValid = false;
stateDetail = [];

for attemptIndex = numel(priorAttempts):-1:1
    prior = priorAttempts(attemptIndex);
    if isempty(prior.q) || ...
            isempty(prior.stateDetail) || ...
            ~prior.poseValid || ...
            ~prior.limitValid
        continue;
    end

    if max(abs(prior.q-q)) <= tolerance
        cacheHit = true;
        stateValid = prior.stateValid;
        stateDetail = prior.stateDetail;
        return;
    end
end

end


function [candidates,isNew] = ...
    appendDistinctCandidate( ...
        candidates,q,tolerance)

if isempty(candidates)
    candidates = q(:).';
    isNew = true;
    return;
end

difference = candidates-q(:).';
wrappedDifference = atan2( ...
    sin(difference),cos(difference));
distance = sqrt(sum( ...
    wrappedDifference.^2,2));
isNew = all(distance > tolerance);

if isNew
    candidates(end+1,:) = q(:).'; %#ok<AGROW>
end

end


function reason = classifyFailure( ...
    attempts,poseValidCount,limitValidCount,collisionFreeCount)

if isempty(attempts)
    reason = "ik_no_attempt_completed";
elseif all( ...
        arrayfun( ...
            @(x) x.reason == "ik_solver_exception", ...
            attempts))
    reason = "ik_solver_exception";
elseif poseValidCount == 0
    reason = "ik_no_pose_solution";
elseif limitValidCount == 0
    reason = "ik_solution_outside_planning_limits";
elseif collisionFreeCount == 0
    invalidReasons = string( ...
        {attempts.reason});
    invalidReasons = invalidReasons( ...
        startsWith(invalidReasons,"invalid_state:"));

    if isempty(invalidReasons)
        reason = "ik_solution_not_state_valid";
    else
        reason = "ik_solution_in_collision_or_clearance:" + ...
            strjoin(unique(invalidReasons),",");
    end
else
    reason = "ik_no_acceptable_solution";
end

end


function attempt = emptyAttempt()

attempt = struct( ...
    "attemptIndex",NaN, ...
    "source","", ...
    "seedIndex",NaN, ...
    "targetVariantIndex",NaN, ...
    "toolRoll",NaN, ...
    "approachTilt",[NaN,NaN], ...
    "orientationDeviation",Inf, ...
    "TWorldTCPGoal",[], ...
    "initialGuess",[], ...
    "q",[], ...
    "solutionInfo",[], ...
    "positionError",Inf, ...
    "orientationError",Inf, ...
    "poseValid",false, ...
    "limitValid",false, ...
    "stateValid",false, ...
    "stateDetail",[], ...
    "score",Inf, ...
    "reason","", ...
    "exceptionMessage","");

end


function value = requireField(data,name,owner)

if ~isstruct(data) || ...
        ~isfield(data,name) || ...
        isempty(data.(name))
    error( ...
        "au_i5_ik:MissingConfiguration", ...
        "%s缺少必需字段%s。", ...
        owner,name);
end

value = data.(name);

end


function angle = rotationAngleError( ...
    desiredRotation,actualRotation)

relativeRotation = ...
    desiredRotation.'*actualRotation;

cosineValue = ...
    (trace(relativeRotation)-1)/2;

cosineValue = min(1,max(-1,cosineValue));
angle = acos(cosineValue);

end


function rpy = rotationToRPY(rotationMatrix)

yawPitchRoll = rotm2eul( ...
    rotationMatrix,"ZYX");

rpy = [ ...
    yawPitchRoll(3), ...
    yawPitchRoll(2), ...
    yawPitchRoll(1)];

end
