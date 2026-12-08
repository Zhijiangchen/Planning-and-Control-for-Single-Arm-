function [obstacle,report] = ...
    prepare_collision_fast_mode(obstacle,qReference)
%PREPARE_COLLISION_FAST_MODE
% 为“固定机器人基座允许接触固定支撑物”建立安全快速碰撞后端。
%
% 原始后端为了只忽略指定的 base_link--pedestal/table 接触，需要在
% 每个关节状态计算完整分离距离矩阵。若允许接触刚体和环境均固定，
% 这部分关系不会随 q 改变，可以只在准备阶段严格验证一次。
%
% 准备成功后，每个状态执行最多两个可提前退出的布尔检查：
%   1. 清除允许接触刚体碰撞几何后的机器人副本与完整环境检查
%      （保留全部运动连杆--环境检查）；
%   2. 仅当环境自由时，再用原机器人做完整自碰撞检查
%      （保留运动连杆--基座检查）。
%
% 这不是近似后端。由于允许接触刚体和环境都固定，参考构型已经用
% 原Exhaustive="on"后端排除了所有非白名单的固定接触；清除该刚体
% 后忽略的关系不会随q改变。与v15不同，本实现不读取
% rigidBody.Collisions来复制代理，因为MathWorks公开的Collisions属性
% 是几何描述字符数组，不是collisionBox/collisionMesh对象。
%
% 只有同时满足以下条件才启用快速模式：
%   - allowedBaseContactObjects 非空；
%   - minimumDistance == 0；
%   - computeMinimumDistances == false；
%   - 没有活动动态环境；
%   - allowedBaseContactBodyName 沿机器人基座方向的祖先关节均为 fixed；
%   - 参考状态通过原始 Exhaustive="on" 严格检查。
%
% 任一条件不满足时返回原 obstacle，后端继续使用原严格模式。

report = struct();
report.requested = false;
report.enabled = false;
report.reason = "";
report.referenceCheck = struct();
report.allowedContactBodyName = "";
report.fixedBodyProxyCount = 0;
report.backendMode = "";
report.equivalenceCheck = struct();

% 清除可能由旧调用遗留的运行时缓存，确保本次重新验证。
if isfield(obstacle,"fastFixedBaseContact")
    obstacle = rmfield(obstacle,"fastFixedBaseContact");
end

if ~isfield(obstacle,"allowedBaseContactObjects") || ...
        isempty(obstacle.allowedBaseContactObjects)
    report.reason = "no_allowed_base_contacts";
    return;
end

report.requested = true;

minimumDistance = 0;
if isfield(obstacle,"minimumDistance")
    minimumDistance = obstacle.minimumDistance;
end

computeMinimumDistances = false;
if isfield(obstacle,"computeMinimumDistances")
    computeMinimumDistances = ...
        logical(obstacle.computeMinimumDistances);
end

if minimumDistance > 0
    report.reason = "minimum_distance_requires_exhaustive_mode";
    return;
end

if computeMinimumDistances
    report.reason = "distance_reporting_requires_exhaustive_mode";
    return;
end

if hasActiveDynamicEnvironment(obstacle)
    report.reason = "dynamic_environment_active";
    return;
end

bodyName = "base_link";
if isfield(obstacle,"allowedBaseContactBodyName")
    bodyName = string( ...
        obstacle.allowedBaseContactBodyName);
end

report.allowedContactBodyName = bodyName;

robot = obstacle.robot;
robotNames = [ ...
    string(robot.BodyNames), ...
    string(robot.BaseName)];

if ~any(robotNames == bodyName)
    report.reason = "allowed_contact_body_not_found";
    return;
end

if bodyName == string(robot.BaseName)
    % rigidBodyTree的Base本身没有可清除的普通body碰撞几何。
    report.reason = "robot_tree_base_not_supported";
    return;
end

if ~isBodyFixedToRobotBase(robot,bodyName)
    report.reason = "allowed_contact_body_is_not_fixed_to_robot_base";
    return;
end

qReference = qReference(:).';

if numel(qReference) ~= obstacle.nq || ...
        any(~isfinite(qReference))
    report.reason = "invalid_reference_configuration";
    return;
end

% 此时尚未写入fastFixedBaseContact，因此必然走原始完整矩阵后端。
referenceCheck = ...
    collision_backend_check(qReference,obstacle);
report.referenceCheck = referenceCheck;

if ~referenceCheck.success
    report.reason = "reference_backend_failed";
    return;
end

if referenceCheck.selfCollision || ...
        referenceCheck.environmentCollision || ...
        referenceCheck.safetyDistanceViolation
    report.reason = "reference_configuration_invalid";
    return;
end

try
    environmentRobot = copy(robot);
    contactBody = getBody( ...
        environmentRobot,char(bodyName));
    clearCollision(contactBody);
    if ~isempty(contactBody.Collisions)
        error( ...
            "prepare_collision_fast_mode:CollisionClearFailed", ...
            "clearCollision后%s仍保留碰撞几何。",bodyName);
    end
catch ME
    report.reason = "failed_to_build_environment_robot";
    report.exceptionIdentifier = string(ME.identifier);
    report.exceptionMessage = string(ME.message);
    return;
end

fastData = struct();
fastData.enabled = true;
fastData.environmentRobot = environmentRobot;
fastData.allowedContactBodyName = bodyName;
fastData.allowedContactObjects = ...
    string(obstacle.allowedBaseContactObjects(:));
fastData.referenceConfiguration = qReference;
fastData.originalEnvironmentObjectCount = ...
    numel(obstacle.env);
fastData.fixedBodyProxyCount = 0;
fastData.environment = obstacle.env(:);
fastData.environmentObjectCount = ...
    numel(fastData.environment);

% 由collision_backend_check按环境→自碰撞顺序执行：
%   清除固定接触体的副本--环境碰撞 + 原机器人--自碰撞。
% 不允许makeSearchObstacle切换成遗漏运动连杆--基座检查的单次调用。
fastData.exactCombinedMode = false;
fastData.combinedSearchMode = false;
fastData.staticDualPassExact = true;
fastData.backendMode = "exact_static_dual_pass";

if isfield(obstacle,"phase")
    fastData.phase = string(obstacle.phase);
else
    fastData.phase = "";
end

obstacle.fastFixedBaseContact = fastData;

% 在启用前用参考构型比较新旧后端。任何不一致都关闭快路径，不能
% 为了速度改变碰撞语义。
equivalenceCheck = ...
    collision_backend_check(qReference,obstacle);
report.equivalenceCheck = equivalenceCheck;
report.fixedBodyProxyCount = ...
    fastData.fixedBodyProxyCount;
report.backendMode = fastData.backendMode;

sameValidity = ...
    equivalenceCheck.success && ...
    equivalenceCheck.selfCollision == ...
        referenceCheck.selfCollision && ...
    equivalenceCheck.environmentCollision == ...
        referenceCheck.environmentCollision && ...
    equivalenceCheck.safetyDistanceViolation == ...
        referenceCheck.safetyDistanceViolation;

if ~sameValidity
    obstacle = rmfield( ...
        obstacle,"fastFixedBaseContact");
    report.reason = ...
        "static_dual_pass_backend_not_equivalent_at_reference";
    return;
end

report.enabled = true;
report.reason = ...
    "exact_static_dual_pass_mode_enabled";

end


function active = hasActiveDynamicEnvironment(obstacle)

active = false;

if ~isfield(obstacle,"dynamic") || ...
        isempty(obstacle.dynamic)
    return;
end

if isfield(obstacle.dynamic,"active") && ...
        logical(obstacle.dynamic.active)
    active = true;
    return;
end

if isfield(obstacle.dynamic,"env") && ...
        ~isempty(obstacle.dynamic.env)
    active = true;
end

end


function fixed = ...
    isBodyFixedToRobotBase(robot,bodyName)

fixed = true;
baseName = string(robot.BaseName);
currentBody = getBody(robot,char(bodyName));

while string(currentBody.Name) ~= baseName
    jointType = string(currentBody.Joint.Type);

    if jointType ~= "fixed"
        fixed = false;
        return;
    end

    parentBody = currentBody.Parent;

    if isempty(parentBody)
        fixed = false;
        return;
    end

    if string(parentBody.Name) == baseName
        return;
    end

    currentBody = parentBody;
end

end
