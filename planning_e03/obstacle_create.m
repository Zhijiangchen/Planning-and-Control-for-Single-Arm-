function obstacle = obstacle_create(cfg)
%OBSTACLE_CREATE 创建RRT碰撞检测环境
%
% 当前版本：
%   1. 创建固定工作台
%   2. 创建固定底座
%   3. 创建固定禁入区域
%   4. 为未来视觉障碍物预留接口
%
% 输出：
%   obstacle.robot
%   obstacle.fixed.env
%   obstacle.dynamic.env
%   obstacle.env
%   obstacle.qMin/qMax
%   obstacle.collision参数

%% 1. 检查必要字段

requiredFields = [
    "robot"
    "qPlanMin"
    "qPlanMax"
    "rrt"
    "collision"
    "environment"
];

for k = 1:numel(requiredFields)
    if ~isfield(cfg,requiredFields(k))
        error("cfg缺少字段：%s",requiredFields(k));
    end
end

%% 2. 初始化结构
obstacle = struct();
obstacle.robot = cfg.robot;
obstacle.robot.DataFormat = "row";

% RRT有效状态采用安全规划限位，而不是机械极限
obstacle.qMin = cfg.qPlanMin(:).';
obstacle.qMax = cfg.qPlanMax(:).';

obstacle.nq = numel(obstacle.qMin);
obstacle.maxIterations = ...
    cfg.rrt.maxIterations;

% 新版RRT-Connect只有到达同一数值构型并验证最后一条边才算连接。
% 旧版connectTolerance不是必需字段；保留兼容值仅供旧脚本读取，
% 规划器本身不会用它跳过连接边。
if isfield(cfg.rrt,"connectTolerance")
    obstacle.connectTolerance = ...
        cfg.rrt.connectTolerance;
else
    obstacle.connectTolerance = 0;
end
%% 3. RRT-Connect规划参数

% 加权关节空间距离
obstacle.Weight = ...
    cfg.rrt.distanceWeight(:).';

if numel(obstacle.Weight) ~= obstacle.nq || ...
        any(~isfinite(obstacle.Weight)) || ...
        any(obstacle.Weight <= 0)

    error("cfg.rrt.distanceWeight必须是1×%d有限正数向量。", ...
        obstacle.nq);
end

% RRT单次扩展步长
obstacle.stepSize = ...
    cfg.rrt.extendStep;

% 目标偏置采样概率
obstacle.goalBias = ...
    cfg.rrt.goalBias;

% 随机种子
obstacle.randomSeed = ...
    cfg.rrt.randomSeed;

% Dynamic-domain与bridge-test运行参数随碰撞环境一起传递，避免在
% plan_world_target_rrt和plan_rrt_trajectory_fast之间出现字段断链。
obstacle.dynamicDomain = struct( ...
    "enabled",logical(cfg.rrt.useDynamicDomain), ...
    "radius",cfg.rrt.dynamicDomainRadius, ...
    "shrinkFactor",cfg.rrt.dynamicDomainShrinkFactor, ...
    "minimumRadius",cfg.rrt.minimumDynamicDomainRadius);

obstacle.bridgeTest = struct( ...
    "enabled",logical(cfg.rrt.useBridgeTest), ...
    "period",cfg.rrt.bridgeTestPeriod, ...
    "radius",cfg.rrt.bridgeTestRadius, ...
    "attempts",cfg.rrt.bridgeTestAttempts, ...
    "failureCooldownThreshold", ...
        cfg.rrt.bridgeFailureCooldownThreshold, ...
    "cooldownMultiplier", ...
        cfg.rrt.bridgeCooldownMultiplier);

obstacle.directEdgeTimePerGoal = ...
    cfg.rrt.directEdgeTimePerGoal;

%% 4. 碰撞检测参数

obstacle.backend = cfg.collision.backend;

obstacle.SelfCollision = ...
    cfg.collision.checkSelfCollision;

obstacle.checkEnvironment = ...
    cfg.collision.checkEnvironment;

obstacle.skipParentCollision = ...
    cfg.collision.skipParentCollision;

obstacle.allowedPairs = ...
    cfg.collision.allowedPairs;

obstacle.minimumDistance = ...
    cfg.collision.minimumDistance;

obstacle.validationStep = ...
    cfg.collision.validationStep;

obstacle.maxJointStep = ...
    cfg.collision.maxJointStep;

obstacle.maxEdgeSamples = ...
    cfg.collision.maxEdgeSamples;

obstacle.zeroEdgeTolerance = ...
    cfg.collision.zeroEdgeTolerance;

%% 5. 创建固定障碍物

fixedEnv = {};
fixedMetadata = struct( ...
    "name",{}, ...
    "type",{}, ...
    "physicalSize",{}, ...
    "planningSize",{});


%% 5.1 工作台

if cfg.collision.useTable

    physicalSize = ...
        cfg.environment.table.size;

    physicalXYZ = ...
        cfg.environment.table.xyz;

    tablemargin = ...
        cfg.collision.tableSafetyMargin;

    % 支撑物只在XY方向增加安全裕度
    planningSize = physicalSize + ...
        [2*tablemargin,2*tablemargin,0];

    tableObject = collisionBox( ...
        planningSize(1), ...
        planningSize(2), ...
        planningSize(3));

    tableObject.Pose = resolveWorldPose( ...
    cfg.environment.table,cfg);

    fixedEnv{end+1,1} = tableObject;

    fixedMetadata(end+1).name = ...
        "table";
    
    fixedMetadata(end).type = ...
        "box";
    
    fixedMetadata(end).physicalSize = ...
        physicalSize;
    
    fixedMetadata(end).planningSize = ...
        planningSize;
end

%% 5.2 机械臂安装底座

if cfg.collision.usePedestal

    physicalSize = ...
        cfg.environment.pedestal.size;

    physicalXYZ = ...
        cfg.environment.pedestal.xyz;

    pedestalmargin = ...
        cfg.collision.pedestalSafetyMargin;

    planningSize = physicalSize + ...
        [2*pedestalmargin,2*pedestalmargin,0];

    pedestalObject = collisionBox( ...
        planningSize(1), ...
        planningSize(2), ...
        planningSize(3));

    pedestalObject.Pose = resolveWorldPose( ...
    cfg.environment.pedestal,cfg);

    fixedEnv{end+1,1} = pedestalObject;

    fixedMetadata(end+1).name = ...
        "pedestal";
    
    fixedMetadata(end).type = ...
        "box";
    
    fixedMetadata(end).physicalSize = ...
        physicalSize;
    
    fixedMetadata(end).planningSize = ...
        planningSize;
end
%% 5.3 创建通用长方体障碍物

if cfg.collision.useBoxes

    if ~isfield(cfg.environment,"boxes")
        error( ...
            "obstacle_create:MissingBoxes", ...
            "已启用通用长方体，但cfg.environment缺少boxes字段。");
    end

    boxSpecifications = ...
        cfg.environment.boxes;

    for k = 1:numel(boxSpecifications)

        currentBox = ...
            boxSpecifications(k);

        % 可以单独禁用某个障碍物
        if isfield(currentBox,"enabled") && ...
                ~currentBox.enabled
            continue;
        end

        name = string(currentBox.name);

        physicalSize = validateSize( ...
            currentBox.size,name);

        %% 安全膨胀量

        if isfield(currentBox,"safetyMargin")

            safetyMargin = ...
                currentBox.safetyMargin;

        else

            safetyMargin = ...
                cfg.collision.defaultBoxSafetyMargin;
        end

        safetyMargin = ...
            validateSafetyMargin( ...
                safetyMargin,name);

        planningSize = ...
            physicalSize + ...
            2.*safetyMargin;

        %% 创建碰撞长方体

        boxObject = collisionBox( ...
            planningSize(1), ...
            planningSize(2), ...
            planningSize(3));

        % 所有环境碰撞体最终都转换为rigidBodyTree根坐标系world。
        boxObject.Pose = ...
            resolveWorldPose( ...
                currentBox,cfg);

        %% 碰撞对象和元数据使用同一个索引

        fixedEnv{end+1,1} = boxObject;
        objectIndex = numel(fixedEnv);

        if isfield(currentBox,"type") && ...
                strlength(strtrim( ...
                    string(currentBox.type))) > 0
            objectType = ...
                string(currentBox.type);
        else
            objectType = "box";
        end

        if ~any(objectType == ...
                ["box","forbidden_box"])
            error( ...
                "obstacle_create:InvalidBoxType", ...
                "障碍物%s具有不支持的type：%s。", ...
                name,objectType);
        end

        fixedMetadata(objectIndex).name = ...
            name;

        fixedMetadata(objectIndex).type = ...
            objectType;

        fixedMetadata(objectIndex).physicalSize = ...
            physicalSize;

        fixedMetadata(objectIndex).planningSize = ...
            planningSize;
    end
end
%%
if isfield( ...
        cfg.collision, ...
        "allowedBaseContactObjects")

    obstacle.allowedBaseContactObjects = ...
        string( ...
            cfg.collision.allowedBaseContactObjects);

    obstacle.allowedBaseContactObjects = ...
        obstacle.allowedBaseContactObjects(:);

else

    obstacle.allowedBaseContactObjects = ...
        strings(0,1);
end

if isfield(cfg.collision,"allowedBaseContactBodies")
    obstacle.allowedBaseContactBodies = ...
        string(cfg.collision.allowedBaseContactBodies);
    obstacle.allowedBaseContactBodies = ...
        obstacle.allowedBaseContactBodies(:);

elseif isfield(cfg.collision,"allowedBaseContactBodyName")
    obstacle.allowedBaseContactBodies = ...
        string(cfg.collision.allowedBaseContactBodyName);
    obstacle.allowedBaseContactBodies = ...
        obstacle.allowedBaseContactBodies(:);

else
    obstacle.allowedBaseContactBodies = [
        "elfin_base_link"
        "elfin_base"
    ];
end

robotBodyNames = string(obstacle.robot.BodyNames);
robotBaseName  = string(obstacle.robot.BaseName);

for i = 1:numel(obstacle.allowedBaseContactBodies)
    bodyName = obstacle.allowedBaseContactBodies(i);

    contactBodyExists = ...
        any(robotBodyNames == bodyName) || ...
        robotBaseName == bodyName;

    if ~contactBodyExists
        error( ...
            "obstacle_create:UnknownAllowedContactBody", ...
            "允许安装接触的刚体%s不存在于机器人模型中。", ...
            bodyName);
    end
end
validSupportNames = ...
    ["table","pedestal"];

unknownNames = setdiff( ...
    obstacle.allowedBaseContactObjects, ...
    validSupportNames);

if ~isempty(unknownNames)

    error( ...
        "obstacle_create:InvalidAllowedContactObject", ...
        "未知的基座允许接触对象：%s", ...
        strjoin(unknownNames,", "));
end
%% 6. 保存固定环境

assert( ...
    numel(fixedEnv) == numel(fixedMetadata), ...
    "obstacle_create:FixedEnvironmentMismatch", ...
    ["固定障碍物数量%d与元数据数量%d不一致。" ...
     "请检查fixedEnv和fixedMetadata的添加过程。"], ...
    numel(fixedEnv),numel(fixedMetadata));

obstacle.fixed.env = fixedEnv;
obstacle.fixed.metadata = fixedMetadata;

%% 7. 为未来视觉环境预留接口

obstacle.dynamic.active = false;
obstacle.dynamic.env = {};
obstacle.dynamic.metadata = struct([]);
obstacle.dynamic.timestamp = NaN;

%% 8. 当前总环境

obstacle.env = obstacle.fixed.env;

%% 9. 规划阶段标记

obstacle.phase = "fixed_environment_only";

%% 10. 统计量

obstacle.statistics.stateChecks = 0;
obstacle.statistics.edgeChecks = 0;
obstacle.statistics.collisionChecks = 0;

end


function sizeVector = validateSize(sizeVector,name)

sizeVector = sizeVector(:).';

if numel(sizeVector) ~= 3
    error("%s的size必须为1×3向量。",name);
end

if any(~isfinite(sizeVector)) || ...
        any(sizeVector <= 0)

    error("%s的尺寸必须为有限正数。",name);
end

end


function TWorldObject = resolveWorldPose(definition,cfg)

TFrameObject = poseFromXYZRPY( ...
    definition.xyz, ...
    definition.rpy);

objectFrame = string(definition.frame);

if objectFrame == cfg.worldName

    TWorldObject = TFrameObject;

elseif objectFrame == cfg.baseName

    TWorldObject = ...
        cfg.frames.TWorldBase*TFrameObject;

else

    error( ...
        "obstacle_create:UnknownFrame", ...
        "物体%s使用了未知坐标系：%s。", ...
        string(definition.name),objectFrame);
end

end
function T = poseFromXYZRPY(xyz,rpy)
%POSEFROMXYZRPY 根据位置和RPY角生成齐次变换矩阵
%
% 输入：
%   xyz = [x,y,z]，单位m
%   rpy = [roll,pitch,yaw]，单位rad
%
% 输出：
%   T：物体局部坐标系到父坐标系的4×4齐次变换矩阵
%
% 旋转约定：
%   R = Rz(yaw)*Ry(pitch)*Rx(roll)

xyz = xyz(:).';
rpy = rpy(:).';

if numel(xyz) ~= 3
    error( ...
        "poseFromXYZRPY:InvalidXYZ", ...
        "xyz必须为1×3向量。");
end

if numel(rpy) ~= 3
    error( ...
        "poseFromXYZRPY:InvalidRPY", ...
        "rpy必须为1×3向量[roll,pitch,yaw]。");
end

if any(~isfinite(xyz))
    error( ...
        "poseFromXYZRPY:InvalidXYZ", ...
        "xyz必须包含有限数值。");
end

if any(~isfinite(rpy))
    error( ...
        "poseFromXYZRPY:InvalidRPY", ...
        "rpy必须包含有限数值。");
end

roll  = rpy(1);
pitch = rpy(2);
yaw   = rpy(3);

% MATLAB的ZYX欧拉角输入顺序是：
% [yaw,pitch,roll]
rotationTransform = eul2tform( ...
    [yaw,pitch,roll], ...
    "ZYX");

translationTransform = trvec2tform(xyz);

% 先建立局部旋转，再把物体原点放到父坐标系中的xyz位置
T = translationTransform*rotationTransform;

end
function marginVector = ...
    validateSafetyMargin(marginVector,name)

marginVector = marginVector(:).';

if isscalar(marginVector)
    marginVector = ...
        repmat(marginVector,1,3);
end

if numel(marginVector) ~= 3
    error( ...
        "%s的safetyMargin必须是标量或1×3向量。", ...
        name);
end

if any(~isfinite(marginVector)) || ...
        any(marginVector < 0)

    error( ...
        "%s的安全裕度必须为有限非负数。", ...
        name);
end

end
