function [isFree,detail] = ...
    RRT_ObstacleFree( ...
        qFrom,qTo,obstacle,startAlreadyValid,maxTime)
%RRT_OBSTACLEFREE 离散验证两个关节状态之间的整条边
%
% 第四个可选参数startAlreadyValid默认为false。只有调用者已经用同一
% obstacle验证过qFrom时才能设为true，用于避免相邻边重复检查端点。

if nargin < 4 || isempty(startAlreadyValid)
    startAlreadyValid = false;
end
if nargin < 5 || isempty(maxTime)
    maxTime = Inf;
end

if ~(islogical(startAlreadyValid) && isscalar(startAlreadyValid))
    error( ...
        "RRT_ObstacleFree:InvalidStartValidityFlag", ...
        "startAlreadyValid必须是逻辑标量。");
end

validateattributes(maxTime, ...
    {'numeric'},{'scalar','real','positive'}, ...
    mfilename,"maxTime");

edgeTimer = tic;

validateattributes( ...
    obstacle.validationStep,{'numeric'}, ...
    {'scalar','real','finite','positive'}, ...
    mfilename,"obstacle.validationStep");
validateattributes( ...
    obstacle.zeroEdgeTolerance,{'numeric'}, ...
    {'scalar','real','finite','nonnegative'}, ...
    mfilename,"obstacle.zeroEdgeTolerance");
validateattributes( ...
    obstacle.maxEdgeSamples,{'numeric'}, ...
    {'scalar','real','finite','integer','positive'}, ...
    mfilename,"obstacle.maxEdgeSamples");

isFree = false;
detail = struct();
detail.reason = "";
detail.qFrom = [];
detail.qTo = [];
detail.weightedDistance = NaN;
detail.maximumJointDifference = NaN;
detail.numberByWeightedDistance = NaN;
detail.numberByJointStep = NaN;
detail.numberOfSegments = NaN;
detail.numberOfCheckedStates = 0;
detail.startStateSkipped = startAlreadyValid;
detail.failedSampleIndex = NaN;
detail.failedAlpha = NaN;
detail.failedConfiguration = [];
detail.stateDetail = [];
detail.timedOut = false;
detail.elapsedTime = 0;

qFrom = qFrom(:).';
qTo = qTo(:).';
detail.qFrom = qFrom;
detail.qTo = qTo;

if numel(qFrom) ~= obstacle.nq || ...
        numel(qTo) ~= obstacle.nq
    detail.reason = "configuration_dimension_mismatch";
    return;
end

if any(~isfinite(qFrom)) || any(~isfinite(qTo))
    detail.reason = "configuration_contains_nan_or_inf";
    return;
end

weight = obstacle.Weight(:).';
if numel(weight) ~= obstacle.nq || ...
        any(~isfinite(weight)) || any(weight <= 0)
    error( ...
        "RRT_ObstacleFree:InvalidWeight", ...
        "obstacle.Weight必须包含nq个有限正数。");
end

maxJointStep = obstacle.maxJointStep;
if isscalar(maxJointStep)
    maxJointStep = repmat(maxJointStep,1,obstacle.nq);
else
    maxJointStep = maxJointStep(:).';
end

if numel(maxJointStep) ~= obstacle.nq || ...
        any(~isfinite(maxJointStep)) || ...
        any(maxJointStep <= 0)
    error( ...
        "RRT_ObstacleFree:InvalidMaxJointStep", ...
        "obstacle.maxJointStep必须是正标量或nq个有限正数。");
end

difference = qTo-qFrom;
maximumJointDifference = max(abs(difference));
detail.maximumJointDifference = maximumJointDifference;

if maximumJointDifference <= obstacle.zeroEdgeTolerance
    if maximumJointDifference == 0
        if startAlreadyValid
            isFree = true;
            detail.reason = "free_zero_length_edge";
            detail.numberOfSegments = 0;
            return;
        end
        statesToCheck = qFrom;
        alphaToCheck = 0;
        detail.numberOfSegments = 0;
    else
        if startAlreadyValid
            statesToCheck = qTo;
            alphaToCheck = 1;
        else
            statesToCheck = [qFrom;qTo];
            alphaToCheck = [0;1];
        end
        detail.numberOfSegments = 1;
    end

    if size(statesToCheck,1) > obstacle.maxEdgeSamples
        detail.reason = "too_many_edge_samples";
        return;
    end

    [isFree,detail] = checkStateList( ...
        statesToCheck,alphaToCheck,obstacle,detail, ...
        "invalid_zero_length_edge", ...
        "free_zero_length_edge", ...
        edgeTimer,maxTime);
    return;
end

weightedDistance = sqrt(sum(weight.*difference.^2));
numberByWeightedDistance = ceil( ...
    weightedDistance/obstacle.validationStep);
numberByJointStep = max( ...
    ceil(abs(difference)./maxJointStep));
numberOfSegments = max([ ...
    1,numberByWeightedDistance,numberByJointStep]);

detail.weightedDistance = weightedDistance;
detail.numberByWeightedDistance = ...
    numberByWeightedDistance;
detail.numberByJointStep = numberByJointStep;
detail.numberOfSegments = numberOfSegments;

% maxEdgeSamples表示完整边上的总采样点数，不因跳过已知起点而放宽。
if numberOfSegments+1 > obstacle.maxEdgeSamples
    detail.reason = "too_many_edge_samples";
    return;
end

firstSample = 0;
if startAlreadyValid
    firstSample = 1;
end

for k = firstSample:numberOfSegments
    if toc(edgeTimer) >= maxTime
        detail.reason = "edge_check_time_budget_exceeded";
        detail.timedOut = true;
        detail.elapsedTime = toc(edgeTimer);
        return;
    end

    alpha = k/numberOfSegments;
    qCheck = qFrom + alpha*difference;

    [stateValid,stateDetail] = ...
        RRT_StateValid(qCheck,obstacle);
    detail.numberOfCheckedStates = ...
        detail.numberOfCheckedStates+1;

    if ~stateValid
        detail.reason = "edge_not_collision_free";
        detail.failedSampleIndex = k+1;
        detail.failedAlpha = alpha;
        detail.failedConfiguration = qCheck;
        detail.stateDetail = stateDetail;
        detail.elapsedTime = toc(edgeTimer);
        return;
    end
end

isFree = true;
detail.reason = "free";
detail.elapsedTime = toc(edgeTimer);

end


function [isFree,detail] = checkStateList( ...
    states,alphas,obstacle,detail,failedReason,freeReason, ...
    edgeTimer,maxTime)

isFree = false;

for k = 1:size(states,1)
    if toc(edgeTimer) >= maxTime
        detail.reason = "edge_check_time_budget_exceeded";
        detail.timedOut = true;
        detail.elapsedTime = toc(edgeTimer);
        return;
    end

    [stateValid,stateDetail] = ...
        RRT_StateValid(states(k,:),obstacle);
    detail.numberOfCheckedStates = ...
        detail.numberOfCheckedStates+1;

    if ~stateValid
        detail.reason = failedReason;
        detail.failedSampleIndex = k;
        detail.failedAlpha = alphas(k);
        detail.failedConfiguration = states(k,:);
        detail.stateDetail = stateDetail;
        detail.elapsedTime = toc(edgeTimer);
        return;
    end
end

isFree = true;
detail.reason = freeReason;
detail.elapsedTime = toc(edgeTimer);

end
