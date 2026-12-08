function [isValid,detail] = RRT_StateValid(q,obstacle)
%RRT_STATEVALID 检查单个关节状态是否合法

isValid = false;

detail = struct();
detail.reason = "";
detail.q = [];
detail.invalidJointIndex = [];
detail.dimensionMismatch = false;
detail.nonFiniteConfiguration = false;
detail.jointLimitViolation = false;
detail.selfCollision = false;
detail.environmentCollision = false;
detail.safetyDistanceViolation = false;
detail.minimumSelfDistance = Inf;
detail.minimumEnvironmentDistance = Inf;
detail.backendResult = [];
detail.exceptionMessage = "";
detail.exceptionIdentifier = "";

% 新增：用于诊断具体碰撞对象
detail.collidingEnvironmentPairs = strings(0,2);
detail.allowedBaseContactPairsRemoved = strings(0,2);
detail.environmentCollisionMask = [];

q = q(:).';
detail.q = q;

%% 1. 维度检查

if numel(q) ~= obstacle.nq
    detail.reason = "configuration_dimension_mismatch";
    detail.dimensionMismatch = true;
    return;
end

%% 2. NaN / Inf 检查

if any(~isfinite(q))
    detail.reason = "configuration_contains_nan_or_inf";
    detail.nonFiniteConfiguration = true;
    return;
end

%% 3. 关节限位检查

tolerance = 1e-10;

belowMinimum = q < obstacle.qMin - tolerance;
aboveMaximum = q > obstacle.qMax + tolerance;
invalidMask = belowMinimum | aboveMaximum;

if any(invalidMask)
    detail.reason = "joint_limit_violation";
    detail.jointLimitViolation = true;
    detail.invalidJointIndex = find(invalidMask);
    detail.lowerViolation = belowMinimum;
    detail.upperViolation = aboveMaximum;
    return;
end

%% 4. 碰撞后端检查

try
    backendResult = collision_backend_check(q,obstacle);
catch ME
    detail.reason = "collision_backend_exception";
    detail.exceptionMessage = string(ME.message);
    detail.exceptionIdentifier = string(ME.identifier);
    return;
end

detail.backendResult = backendResult;

% 透传 backend 诊断字段
if isfield(backendResult,"collidingEnvironmentPairs")
    detail.collidingEnvironmentPairs = ...
        backendResult.collidingEnvironmentPairs;
end

if isfield(backendResult,"allowedBaseContactPairsRemoved")
    detail.allowedBaseContactPairsRemoved = ...
        backendResult.allowedBaseContactPairsRemoved;
end

if isfield(backendResult,"environmentCollisionMask")
    detail.environmentCollisionMask = ...
        backendResult.environmentCollisionMask;
end

if ~backendResult.success
    detail.reason = "collision_backend_failed";
    detail.exceptionMessage = backendResult.exceptionMessage;

    if isfield(backendResult,"exceptionIdentifier")
        detail.exceptionIdentifier = ...
            backendResult.exceptionIdentifier;
    end

    return;
end

%% 5. 复制碰撞结果

detail.selfCollision = backendResult.selfCollision;
detail.environmentCollision = backendResult.environmentCollision;
detail.safetyDistanceViolation = ...
    backendResult.safetyDistanceViolation;

detail.minimumSelfDistance = ...
    backendResult.minimumSelfDistance;

detail.minimumEnvironmentDistance = ...
    backendResult.minimumEnvironmentDistance;

%% 6. 分类失败原因

if detail.selfCollision
    detail.reason = "self_collision";
    return;
end

if detail.environmentCollision
    detail.reason = "environment_collision";
    return;
end

if detail.safetyDistanceViolation
    detail.reason = "safety_distance_violation";
    return;
end

%% 7. 有效状态

isValid = true;
detail.reason = "valid";

end