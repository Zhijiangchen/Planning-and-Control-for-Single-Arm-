function result = collision_backend_check(q,obstacle)
%COLLISION_BACKEND_CHECK 单次checkCollision调用的MATLAB碰撞后端
%
% 默认快速模式：
%   minimumDistance==0且computeMinimumDistances==false时，只判断碰撞，
%   使用Exhaustive="off"提前退出。固定基座允许接触时，
%   prepare_collision_fast_mode建立严格等价的静态双通道后端：
%   原机器人检查自碰撞，清除固定接触体的副本检查环境碰撞。
%
% 距离审计模式：
%   minimumDistance>0、computeMinimumDistances==true，或者配置了允许的
%   基座-支撑物接触时，使用一次Exhaustive="on"调用，同时解析自碰撞、
%   环境碰撞和最小分离距离。

result = struct();
result.success = false;
result.selfCollision = false;
result.environmentCollision = false;
result.safetyDistanceViolation = false;
result.minimumSelfDistance = Inf;
result.minimumEnvironmentDistance = Inf;
result.exceptionMessage = "";
result.exceptionIdentifier = "";
result.distanceComputed = false;
result.fastModeUsed = false;
result.fastModeExact = false;
result.rawStatus = [];
result.fastPassOrder = "";
result.classificationShortCircuited = false;
result.collidingEnvironmentPairs = ...
    strings(0,2);
result.allowedBaseContactPairsRemoved = strings(0,2);
result.environmentCollisionMask = [];
q = q(:).';
robot = obstacle.robot;

% 规范化安装接触白名单：
% 1. 支持多个机器人底座body；
% 2. 兼容旧字段 allowedBaseContactBodyName；
% 3. 自动过滤本次没有创建的环境对象，避免 pedestal/table 不存在时报错。
obstacle = normalizeAllowedBaseContacts(robot,obstacle);

checkSelf = logical(obstacle.SelfCollision);
checkEnvironment = logical(obstacle.checkEnvironment) && ...
    isfield(obstacle,"env") && ~isempty(obstacle.env);

skippedSelfCollisions = ...
    resolveSkippedSelfCollisions(robot,obstacle);
allowedWorldMaskRequested = ...
    isfield(obstacle,"allowedBaseContactObjects") && ...
    ~isempty(obstacle.allowedBaseContactObjects) && ...
    isfield(obstacle,"allowedBaseContactBodies") && ...
    ~isempty(obstacle.allowedBaseContactBodies);
% 分开保存两个含义：
%   computeMinimumDistancesRequested：用户是否明确要求逐状态输出最小距离；
%   computeDistances：当前严格后端是否因安全距离或允许接触白名单而
%   必须计算完整距离矩阵。
%
% 固定基座快路径只能由前者决定是否禁用。若直接使用computeDistances，
% allowedBaseContactObjects非空会让它恒为true，从而错误关闭快路径。
computeMinimumDistancesRequested = false;
if isfield(obstacle,"computeMinimumDistances")
    computeMinimumDistancesRequested = ...
        logical(obstacle.computeMinimumDistances);
end

computeDistances = computeMinimumDistancesRequested || ...
    obstacle.minimumDistance > 0 || ...
    allowedWorldMaskRequested;

fastFixedBaseMode = ...
    isfield(obstacle,"fastFixedBaseContact") && ...
    isstruct(obstacle.fastFixedBaseContact) && ...
    isfield(obstacle.fastFixedBaseContact,"enabled") && ...
    logical(obstacle.fastFixedBaseContact.enabled);
% 只要存在安装接触白名单，就暂时禁用旧fast mode。
% 否则旧fast mode无法处理多个底座body，也无法过滤不存在的支撑物。
if allowedWorldMaskRequested
    fastFixedBaseMode = false;
end
% 固定基座允许接触已经在prepare_collision_fast_mode中用完整距离矩阵
% 严格验证一次。v16默认使用exact static dual pass：
%   1. 原机器人自碰撞，保留运动连杆--基座；
%   2. 清除固定接触体的机器人副本与环境，保留运动连杆--环境。
if fastFixedBaseMode && ...
        ~computeMinimumDistancesRequested && ...
        obstacle.minimumDistance <= 0
    try
        selfStatus = false;
        environmentStatus = false;
        exactCombinedMode = ...
            isfield(obstacle.fastFixedBaseContact, ...
                "exactCombinedMode") && ...
            logical(obstacle.fastFixedBaseContact.exactCombinedMode);
        staticDualPassExact = ...
            isfield(obstacle.fastFixedBaseContact, ...
                "staticDualPassExact") && ...
            logical(obstacle.fastFixedBaseContact.staticDualPassExact);

        if exactCombinedMode
            result.fastModeUsed = true;
            searchOnlyCombined = ...
                isfield(obstacle.fastFixedBaseContact, ...
                    "combinedSearchMode") && ...
                logical(obstacle.fastFixedBaseContact. ...
                    combinedSearchMode);
            result.fastModeExact = ~searchOnlyCombined;
            environmentRobot = ...
                obstacle.fastFixedBaseContact.environmentRobot;
            collisionEnvironment = obstacle.env;

            if isfield(obstacle.fastFixedBaseContact, ...
                    "environment")
                collisionEnvironment = ...
                    obstacle.fastFixedBaseContact.environment;
            end

            if numel(collisionEnvironment) ~= ...
                    obstacle.fastFixedBaseContact.environmentObjectCount
                error( ...
                "collision_backend_check:FastEnvironmentChanged", ...
                "快速碰撞模式准备后环境对象数量发生变化" + ...
                "请重新调用prepare_collision_fast_mode");
            end

            combinedStatus = checkCollision( ...
                environmentRobot,q,collisionEnvironment, ...
                "IgnoreSelfCollision",onOff(~checkSelf), ...
                "Exhaustive","off", ...
                "SkippedSelfCollisions", ...
                skippedSelfCollisions);

            if checkSelf
                result.selfCollision = ...
                    logical(combinedStatus(1));
            end
            result.environmentCollision = ...
                logical(combinedStatus(end));
            result.rawStatus = combinedStatus;

            if result.selfCollision
                result.minimumSelfDistance = 0;
            end
            if result.environmentCollision
                result.minimumEnvironmentDistance = 0;
            end

            result.success = true;
            return;
        end

        result.fastModeUsed = true;
        result.fastModeExact = staticDualPassExact;

        % v16固定先做自碰撞，再做环境碰撞。五目标回归中超过98%的
        % 失败边由环境碰撞导致，因而每个无效状态都白做了一次自碰撞。
        % v17先查环境；若已碰撞，状态必然无效，可安全短路。只有环境
        % 自由时才检查完整原机器人自碰撞，最终有效/无效语义完全不变。
        result.fastPassOrder = "environment_then_self";
        if checkEnvironment
            environmentRobot = ...
                obstacle.fastFixedBaseContact.environmentRobot;

            if numel(obstacle.env) ~= ...
                    obstacle.fastFixedBaseContact.originalEnvironmentObjectCount
                error( ...
                "collision_backend_check:FastEnvironmentChanged", ...
                "快速碰撞模式准备后环境对象数量发生变化" + ...
                "请重新调用prepare_collision_fast_mode");
            end

            environmentStatus = checkCollision( ...
                environmentRobot,q,obstacle.env, ...
                "IgnoreSelfCollision","on", ...
                "Exhaustive","off");

            result.environmentCollision = ...
                logical(environmentStatus(end));

            if result.environmentCollision
                result.minimumEnvironmentDistance = 0;
                result.rawStatus = ...
                    logical(environmentStatus(:).');
                result.classificationShortCircuited = ...
                    checkSelf;
                result.success = true;
                return;
            end
        end

        if checkSelf
            selfStatus = checkCollision( ...
                robot,q, ...
                "Exhaustive","off", ...
                "SkippedSelfCollisions", ...
                skippedSelfCollisions);
            result.selfCollision = ...
                any(logical(selfStatus),"all");
        end

        result.rawStatus = [ ...
            logical(selfStatus(:).'), ...
            logical(environmentStatus(:).')];

        if result.selfCollision
            result.minimumSelfDistance = 0;
        end
        if result.environmentCollision
            result.minimumEnvironmentDistance = 0;
        end

        result.success = true;
        return;
    catch ME
        result.exceptionMessage = string(ME.message);
        result.exceptionIdentifier = string(ME.identifier);
        return;
    end
end

try
    if checkEnvironment
        if computeDistances
            [status,separation] = checkCollision( ...
                robot,q,obstacle.env, ...
                "IgnoreSelfCollision",onOff(~checkSelf), ...
                "Exhaustive","on", ...
                "SkippedSelfCollisions",skippedSelfCollisions);

            [selfDistance,environmentDistance] = ...
                splitSeparationMatrix( ...
                    separation,robot.NumBodies, ...
                    numel(obstacle.env),checkSelf);

            result.minimumSelfDistance = ...
                minimumFinitePositive(selfDistance);
            result.minimumEnvironmentDistance = ...
                minimumFinitePositive(environmentDistance);
            result.distanceComputed = true;

            result.selfCollision = ...
                checkSelf && logical(status(1));

            environmentCollisionMask = ...
                isnan(environmentDistance);
            [environmentCollisionMask,removedAllowedPairs] = ...
                removeAllowedBaseContacts( ...
                    environmentCollisionMask, ...
                    robot,obstacle);
            
            result.allowedBaseContactPairsRemoved = ...
                removedAllowedPairs;
        
            result.environmentCollisionMask = ...
                environmentCollisionMask;
            
            result.environmentCollision = ...
                any(environmentCollisionMask,"all");
            
            [robotObjectIndex,environmentIndex] = ...
                find(environmentCollisionMask);
            
            if ~isempty(robotObjectIndex)
            
                robotObjectNames = [ ...
                    string(robot.BodyNames), ...
                    string(robot.BaseName)];
                robotObjectNames = robotObjectNames(:);
            
                environmentNames = ...
                    resolveEnvironmentNames(obstacle);
                environmentNames = environmentNames(:);
            
                result.collidingEnvironmentPairs = [ ...
                    robotObjectNames(robotObjectIndex), ...
                    environmentNames(environmentIndex)];
            end
            
        else
            status = checkCollision( ...
                robot,q,obstacle.env, ...
                "IgnoreSelfCollision",onOff(~checkSelf), ...
                "Exhaustive","off", ...
                "SkippedSelfCollisions",skippedSelfCollisions);

            result.selfCollision = ...
                checkSelf && logical(status(1));
            result.environmentCollision = ...
                logical(status(end));
        end

        result.rawStatus = status;

    elseif checkSelf
        if computeDistances
            [status,selfDistance] = checkCollision( ...
                robot,q, ...
                "Exhaustive","on", ...
                "SkippedSelfCollisions",skippedSelfCollisions);
            result.minimumSelfDistance = ...
                minimumFinitePositive(selfDistance);
            result.distanceComputed = true;
        else
            status = checkCollision( ...
                robot,q, ...
                "Exhaustive","off", ...
                "SkippedSelfCollisions",skippedSelfCollisions);
        end

        result.selfCollision = logical(status);
        result.rawStatus = status;
    end
catch ME
    result.exceptionMessage = string(ME.message);
    result.exceptionIdentifier = string(ME.identifier);
    return;
end

if result.selfCollision
    result.minimumSelfDistance = 0;
end
if result.environmentCollision
    result.minimumEnvironmentDistance = 0;
end

if obstacle.minimumDistance > 0
    result.safetyDistanceViolation = ...
        result.minimumSelfDistance < obstacle.minimumDistance || ...
        result.minimumEnvironmentDistance < obstacle.minimumDistance;
end

result.success = true;

end


function value = onOff(condition)

if condition
    value = "on";
else
    value = "off";
end

end


function skippedSelfCollisions = ...
    resolveSkippedSelfCollisions(robot,obstacle)
% 优先使用MathWorks原生"parent"模式。只有用户确实配置了额外允许
% 碰撞对时，才构造完整的p×2 cell数组。这样既避免不必要的名称解析，
% 也保持与修改前碰撞后端完全相同的父子碰撞跳过语义。

skipParents = logical(obstacle.skipParentCollision);

hasExtraPairs = ...
    isfield(obstacle,"allowedPairs") && ...
    ~isempty(obstacle.allowedPairs);

if skipParents && ~hasExtraPairs
    skippedSelfCollisions = "parent";
    return;
end

skipPairs = cell(0,2);

if skipParents
    skipPairs = cell(robot.NumBodies,2);
    for k = 1:robot.NumBodies
        body = robot.Bodies{k};
        skipPairs(k,:) = { ...
            char(string(body.Parent.Name)), ...
            char(string(body.Name))};
    end
end

if hasExtraPairs
    extraPairs = cellstr(string(obstacle.allowedPairs));
    if size(extraPairs,2) ~= 2
        error( ...
            "collision_backend_check:InvalidAllowedPairs", ...
            "obstacle.allowedPairs必须是N×2名称数组。");
    end
    skipPairs = [skipPairs;extraPairs];
end

validNames = [ ...
    string(robot.BodyNames), ...
    string(robot.Base.Name)];

if ~isempty(skipPairs)
    requestedNames = string(skipPairs);
    unknownNames = setdiff( ...
        unique(requestedNames(:)),validNames);

    if ~isempty(unknownNames)
        error( ...
            "collision_backend_check:UnknownSkippedBody", ...
            "SkippedSelfCollisions包含未知刚体：%s", ...
            strjoin(unknownNames,", "));
    end

    canonical = sort(requestedNames,2);
    [~,keep] = unique(canonical,"rows","stable");
    skipPairs = skipPairs(sort(keep),:);
end

% 空的0×2 cell明确表示“不跳过任何自碰撞对”。当skipParents=false
% 且没有额外白名单时，不能省略此参数，否则MATLAB默认仍跳过父子对。
skippedSelfCollisions = skipPairs;

end


function [selfDistance,environmentDistance] = ...
    splitSeparationMatrix( ...
        separation,numberOfBodies,numberOfWorldObjects,checkSelf)

numberOfRobotObjects = numberOfBodies+1;

if checkSelf
    expectedColumns = ...
        numberOfRobotObjects+numberOfWorldObjects;
    if size(separation,2) ~= expectedColumns
        error( ...
            "collision_backend_check:UnexpectedSeparationSize", ...
            "checkCollision距离矩阵列数为%d，预期%d。", ...
            size(separation,2),expectedColumns);
    end
    selfDistance = ...
        separation(:,1:numberOfRobotObjects);
    environmentDistance = ...
        separation(:,numberOfRobotObjects+1:end);
else
    selfDistance = zeros(0,0);
    environmentDistance = separation;
end

end


function [collisionMask,removedPairs] = removeAllowedBaseContacts( ...
    collisionMask,robot,obstacle)
%REMOVEALLOWEDBASECONTACTS 从环境碰撞mask中移除合法安装接触。
%
% 支持：
%   1. 多个机器人底座刚体，例如 elfin_base_link、elfin_base；
%   2. 多个支撑物，例如 table、pedestal；
%   3. 兼容旧字段 allowedBaseContactBodyName；
%   4. 本次没有创建的支撑物自动忽略，不再报 UnknownAllowedContactObject。

removedPairs = strings(0,2);

if isempty(collisionMask)
    return;
end

if ~isfield(obstacle,"allowedBaseContactObjects") || ...
        isempty(obstacle.allowedBaseContactObjects)
    return;
end

if ~isfield(obstacle,"allowedBaseContactBodies") || ...
        isempty(obstacle.allowedBaseContactBodies)
    return;
end

robotObjectNames = [
    string(robot.BodyNames), ...
    string(robot.BaseName)
];
robotObjectNames = robotObjectNames(:);

environmentNames = resolveEnvironmentNames(obstacle);
environmentNames = environmentNames(:);

allowedBodyNames = string(obstacle.allowedBaseContactBodies(:));
allowedObjectNames = string(obstacle.allowedBaseContactObjects(:));

% 只保留真实存在的机器人body
allowedBodyNames = intersect( ...
    allowedBodyNames, ...
    robotObjectNames, ...
    "stable");

% 只保留本次真实创建出来的环境对象
allowedObjectNames = intersect( ...
    allowedObjectNames, ...
    environmentNames, ...
    "stable");

if isempty(allowedBodyNames) || isempty(allowedObjectNames)
    return;
end

for bodyIndexCandidate = 1:numel(allowedBodyNames)

    bodyName = allowedBodyNames(bodyIndexCandidate);
    bodyIndex = find(robotObjectNames == bodyName,1);

    if isempty(bodyIndex)
        continue;
    end

    for objectIndexCandidate = 1:numel(allowedObjectNames)

        objectName = allowedObjectNames(objectIndexCandidate);
        environmentIndex = find(environmentNames == objectName,1);

        if isempty(environmentIndex)
            continue;
        end

        if bodyIndex <= size(collisionMask,1) && ...
                environmentIndex <= size(collisionMask,2) && ...
                collisionMask(bodyIndex,environmentIndex)

            collisionMask(bodyIndex,environmentIndex) = false;

            removedPairs(end+1,:) = [ ...
                bodyName, ...
                objectName]; %#ok<AGROW>
        end
    end
end

end
function names = resolveEnvironmentNames(obstacle)

names = strings(0,1);

if isfield(obstacle,"fixed") && ...
        isfield(obstacle.fixed,"metadata") && ...
        ~isempty(obstacle.fixed.metadata)
    names = [names;string({obstacle.fixed.metadata.name}).'];
end

if isfield(obstacle,"dynamic") && ...
        isfield(obstacle.dynamic,"metadata") && ...
        ~isempty(obstacle.dynamic.metadata)
    names = [names;string({obstacle.dynamic.metadata.name}).'];
end

if numel(names) ~= numel(obstacle.env)
    names = "environment_"+string((1:numel(obstacle.env)).');
end

end

function obstacle = normalizeAllowedBaseContacts(robot,obstacle)
%NORMALIZEALLOWEDBASECONTACTS 规范化安装接触白名单。
%
% 输出字段：
%   obstacle.allowedBaseContactBodies
%   obstacle.allowedBaseContactObjects
%
% 兼容旧字段：
%   obstacle.allowedBaseContactBodyName

robotObjectNames = [
    string(robot.BodyNames), ...
    string(robot.BaseName)
];
robotObjectNames = robotObjectNames(:);

%% 1. 机器人允许接触body

if isfield(obstacle,"allowedBaseContactBodies") && ...
        ~isempty(obstacle.allowedBaseContactBodies)

    allowedBodies = string(obstacle.allowedBaseContactBodies(:));

elseif isfield(obstacle,"allowedBaseContactBodyName") && ...
        ~isempty(obstacle.allowedBaseContactBodyName)

    % 兼容旧字段，同时补充E03固定底座的第二级 elfin_base。
    allowedBodies = [
        string(obstacle.allowedBaseContactBodyName(:))
        "elfin_base_link"
        "elfin_base"
    ];

else

    % 默认候选：兼容E03和常见URDF命名。
    allowedBodies = [
        "elfin_base_link"
        "elfin_base"
        "base_link"
    ];
end

allowedBodies = unique(allowedBodies,"stable");
allowedBodies = intersect( ...
    allowedBodies, ...
    robotObjectNames, ...
    "stable");

obstacle.allowedBaseContactBodies = allowedBodies(:);

%% 2. 环境允许接触对象

if isfield(obstacle,"allowedBaseContactObjects") && ...
        ~isempty(obstacle.allowedBaseContactObjects)

    allowedObjects = string(obstacle.allowedBaseContactObjects(:));
else
    allowedObjects = strings(0,1);
end

environmentNames = resolveEnvironmentNames(obstacle);
environmentNames = environmentNames(:);

% 关键：只保留本次 obstacle.env 真实存在的对象。
% 这样 only table / only boxes 测试时不会因为残留 pedestal 而报错。
allowedObjects = intersect( ...
    allowedObjects, ...
    environmentNames, ...
    "stable");

obstacle.allowedBaseContactObjects = allowedObjects(:);

end
function value = minimumFinitePositive(matrix)

values = matrix(isfinite(matrix) & matrix >= 0);

if isempty(values)
    value = Inf;
else
    value = min(values);
end

end
