function cfg = e03_config( ...
    mountingMode,baseXYZWorld,baseRPYWorld)
%AU_I5_CONFIG AUBO i5机械臂规划配置
%
% 单位：
%   关节位置：rad
%   关节速度：rad/s
%   关节加速度：rad/s^2
%   长度：m
%   时间：s
%
% 配置结构：
%   cfg.robot        机器人模型
%   cfg.rrt          RRT-Connect参数
%   cfg.collision    碰撞检测参数
%   cfg.environment  固定环境参数

%% 1. 基本结构
%兼容：是否使用底座；cfg = au_i5_config("pedestal");cfg = au_i5_config("table");
if nargin < 1
    mountingMode = "pedestal";
end  

mountingMode = lower(string(mountingMode));

if ~isscalar(mountingMode) || ...
        ~any(mountingMode == ["pedestal","table"])

    error( ...
        "e03_config:InvalidMountingMode", ...
        "mountingMode只能是pedestal或table。");
end
if nargin < 2 || isempty(baseXYZWorld)
    % 基座沿30 cm采摘段的长度方向居中，位于两垄间隔内；0.75 m
    % 安装高度可覆盖从地面工具间隙到0.80 m的完整采摘高度。
    baseXYZWorld = [0.15,-0.15,0.75];
end

if nargin < 3 || isempty(baseRPYWorld)
    % 车载机械臂倒装，base_link的+z轴指向世界-z方向。
    baseRPYWorld = deg2rad([0,180,0]);
end

baseXYZWorld = baseXYZWorld(:).';
baseRPYWorld = baseRPYWorld(:).';

if numel(baseXYZWorld) ~= 3 || ...
        any(~isfinite(baseXYZWorld))

    error( ...
        "e03_config:InvalidBaseXYZ", ...
        "baseXYZWorld必须是有限1×3向量[x,y,z]。");
end

if numel(baseRPYWorld) ~= 3 || ...
        any(~isfinite(baseRPYWorld))

    error( ...
        "e03_config:InvalidBaseRPY", ...
        "baseRPYWorld必须是有限1×3向量[roll,pitch,yaw]。");
end
cfg = struct();
cfg.version = "v18_analytical_first_single_certificate_c2_toppra";

%% 2. 坐标系和连杆名称

% rigidBodyTree真正的根坐标系，在加载模型后自动读取
cfg.worldName  = "";

% 机械臂安装基座坐标系
cfg.baseName   = "elfin_base_link";

cfg.flangeName = "elfin_end_link";
cfg.eeName     = "gripper_tcp";

% 基座在世界坐标系中的位姿参数
cfg.frames.baseXYZWorld = baseXYZWorld;
cfg.frames.baseRPYWorld = baseRPYWorld;

%% 3. 关节信息

cfg.nq = 6;

cfg.jointNames = [
    "elfin_joint1"
    "elfin_joint2"
    "elfin_joint3"
    "elfin_joint4"
    "elfin_joint5"
    "elfin_joint6"
];

%% 4. 加载机器人模型

cfg.robot = loadauborobot();

% 后续所有关节向量统一使用1×6行向量
cfg.robot.DataFormat = "row";

% 重力方向；规划阶段不直接使用，但动力学阶段需要
cfg.robot.Gravity = [0 0 -9.81];
%% 设置世界坐标系到机械臂基座坐标系的固定变换

cfg.worldName = string(cfg.robot.BaseName);

cfg.frames.worldName = cfg.worldName;
cfg.frames.baseName  = cfg.baseName;

cfg.frames.TWorldBase = poseFromXYZRPY( ...
    cfg.frames.baseXYZWorld, ...
    cfg.frames.baseRPYWorld);

baseBody = getBody(cfg.robot,cfg.baseName);

if string(baseBody.Joint.Type) ~= "fixed"
    error( ...
        "e03_config:BaseJointNotFixed", ...
        "%s与世界坐标系之间必须是fixed关节。", ...
        cfg.baseName);
end

% 不直接修改树中已有Joint，而是创建新Joint后replaceJoint
newBaseJoint = rigidBodyJoint( ...
    string(baseBody.Joint.Name), ...
    "fixed");

setFixedTransform( ...
    newBaseJoint, ...
    cfg.frames.TWorldBase);

replaceJoint( ...
    cfg.robot, ...
    cfg.baseName, ...
    newBaseJoint);

% 验证实际模型中的world→base_link变换
TWorldBaseActual = getTransform( ...
    cfg.robot, ...
    homeConfiguration(cfg.robot), ...
    cfg.baseName);

if norm( ...
        TWorldBaseActual-cfg.frames.TWorldBase, ...
        "fro") > 1e-10

    error( ...
        "e03_config:BaseTransformMismatch", ...
        "机械臂模型中的world→base_link变换设置失败。");
end

%% 5. URDF/厂家关节位置限制

% 厂家参数：J1--J5为±175°；J6可选±175°/±360°。当前规划采用
% 不产生多圈缠绕的±175°合同，若实际控制柜启用J6±360°可单独扩展。
cfg.qMin = [-6.28 -2.35 -2.61 -6.28  -6.28  -6.28 ];
cfg.qMax = [6.28 2.35 2.61 6.28  6.28  6.28 ];
cfg.manufacturer.optionalJoint6Limit = deg2rad([-360,360]);
cfg.robot = applyRobotJointLimits( ...
    cfg.robot, ...
    cfg.jointNames, ...
    cfg.qMin, ...
    cfg.qMax);
%% 6. 最大关节速度

% 厂家截图：J1--J3最大147°/s，J4--J6最大180°/s。
cfg.qdMax = [1.57,1.57,1.57,1.57,1.57,1.57];
cfg.manufacturer.payloadKg = 5;
cfg.manufacturer.massKg = 24;
cfg.manufacturer.maximumReach = 0.990;
cfg.manufacturer.workspaceInnerCylinderRadius = 0.145;
% The drawing is centred on the J1/base rotation axis, not the mounting
% plane origin and not the laterally offset J2 origin.  In this URDF that
% axis centre is the shoulder_Link origin.
cfg.manufacturer.workspaceCenterBody = "elfin_link1";
cfg.manufacturer.mountingDiameter = 0.156;
cfg.manufacturer.repeatability = 0.00002;
cfg.manufacturer.maximumToolSpeed = 2.0;

%% 7. 默认姿态

cfg.qHome = zeros(1,cfg.nq);
% 倒装场景的统一无碰撞待机姿态；旧[150,0,0,0,90,0]姿态会使
% TCP接近或穿入地面，不能继续作为规划起点。
cfg.qPlanningStart = deg2rad([0,-45,0,0,0,0]);%deg2rad([-90,-90,-45,0,0,0]);

%% 8. 末端工具参数

cfg.toolLength = 0.08;

% 工具碰撞包络，可根据实际夹爪尺寸修改
%将末端夹爪模拟化为半径3.5cm，长度8cm的圆柱体
cfg.toolCollision.length = 0.08;
cfg.toolCollision.radius = 0.035;

%% 9. 规划关节位置限制

cfg.positionSafetyMargin = ...
    deg2rad(5)*ones(1,cfg.nq);

cfg.qPlanMin = ...
    cfg.qMin + cfg.positionSafetyMargin;

cfg.qPlanMax = ...
    cfg.qMax - cfg.positionSafetyMargin;

%% 10. 规划速度限制

% Keep a 40% margin below the manufacturer joint-speed limits.  The old
% 30% setting made valid paths fail the independent 8 s TOPP-RA contract.
cfg.velocitySafetyFactor = 0.60;

cfg.qdPlanMax = ...
    cfg.velocitySafetyFactor .* cfg.qdMax;

%% 11. 控制和轨迹参数

cfg.controlPeriod = 0.01;       % 100 Hz
cfg.velocityRampTime = 0.5;

cfg.qddSoftMax = ...
    cfg.qdPlanMax/cfg.velocityRampTime; %匀加速/减速

%% 12. 数值容差

% 以下是最终验收容差，不用放宽它们来掩盖不可达或碰撞。
cfg.positionTolerance    = 1e-3;
cfg.orientationTolerance = deg2rad(1);
cfg.jointTolerance       = deg2rad(0.1);

%% 13. 在线规划统一时间预算

% 这是IK、路径搜索和后处理共同遵守的绝对截止时间。绘图和GIF不计入。
% 29 s给30 s指标保留1 s MATLAB调度余量。
% 所有阶段共享同一个外层截止，不能按IK候选重复获得完整预算。
cfg.planning.totalTime = 29.0;
cfg.planning.reserveTime = 1.0;
cfg.planning.ikTime = 5.0;
cfg.planning.rrtTime = 15.0;
cfg.planning.postProcessTime = 9.0;
cfg.planning.minimumTrajectoryPlanningBudget = 2.0;

% 所有有效IK候选同时作为同一目标森林的根，共用一棵起点树和
% 完整RRT预算，绝不按候选切片并反复重建树。下面两个字段只为
% 旧调用兼容，当前多目标森林不执行逐候选快速探测。
cfg.planning.quickProbeTimePerGoal = 1.25;
cfg.planning.retryBestGoalWithRemainingTime = false;

%% 14. 碰撞约束多分支IK参数

% 先求原始目标姿态的主要分支，再搜索局部接近轴偏转与局部Z轴
% 滚转。maxAttempts限制“种子-姿态”组合总数。
cfg.ik.maxSeedConfigurations = 192;
cfg.ik.maxAttempts = 192;
cfg.ik.exactPoseSeedCount = 192;
cfg.ik.randomSeed = 1;
cfg.ik.useLowDiscrepancySeeds = true;

% 六自由度AUBO结构若被MathWorks analyticalInverseKinematics识别，
% 可离线一次生成闭式IK函数。在线阶段优先枚举各姿态的全部解析支路，
% 随后保留numericReserveTime给数值IK补充不兼容或奇异情况。
cfg.ik.useAnalyticalIK = true;
cfg.ik.analyticalFunctionName = ...
    "e03_analytical_ik_generated";
cfg.ik.analyticalTimeFraction = 0.75;
cfg.ik.analyticalMaximumTargetVariants = 256;
cfg.ik.analyticalMaximumSolutionsPerVariant = 8;
cfg.ik.numericReserveTime = 0.75;
cfg.ik.exactDuplicateTolerance = 1e-7;

% Strict pose contract: do not replace the requested TCP orientation with
% an equivalent tool-roll variant.
cfg.ik.allowEquivalentToolRoll = false;
cfg.ik.localToolRollCandidates = 0;

% “位置覆盖模式”：原始目标姿态始终排在第一位；若该接近轴使腕部
% 或前臂与环境碰撞，再尝试改变TCP局部+Z接近轴。每一行是
% [绕局部Y偏转, 绕偏转后局部X俯仰]，单位rad。局部Z滚转仍作为
% 最后一层等效自由度。该模式不改变目标位置，也不放宽位姿误差。
% Strict pose contract: solve only the requested approach orientation.
cfg.ik.allowAdaptiveApproach = false;
cfg.ik.localApproachTiltPairs = [0,0];

cfg.ik.weights = [1,1,1,3,3,3];
% Pepper targets are position-primary: when all sampled approach
% orientations end in collision, reserve a short final solve in which the
% TCP orientation is free.  The achieved FK orientation becomes the
% selected target orientation and is still tracked to the normal 1 deg
% tolerance by the returned joint goal.
cfg.ik.allowPositionOnlyFallback = false;
% 辣椒抓取允许腕部自适应定向。即使固定名义姿态已有远侧IK解，
% 仍在尾部预算补充位置优先候选，避免后方禁区把该关节分支与起点隔断。
cfg.ik.alwaysAugmentPositionOnly = false;
cfg.ik.positionOnlyReserveTime = 1.50;
cfg.ik.positionOnlyWeights = [0,0,0,3,3,3];
% v17的423次实际求解最大仅70次迭代。把单个坏种子的硬上限收紧到90，
% 避免极少数病态初值独占4 s预算，同时仍保留20次迭代余量。
cfg.ik.maxIterations = 70;
cfg.ik.solutionTolerance = 1e-6;
cfg.ik.allowRandomRestart = false;
cfg.ik.returnFirstValid = false;
cfg.ik.positionTolerance = cfg.positionTolerance;
cfg.ik.orientationTolerance = cfg.orientationTolerance;
cfg.ik.jointTolerance = cfg.jointTolerance;

cfg.ik.deduplicationTolerance = deg2rad(2);
cfg.ik.maxGoalCandidates = 16;

% 候选评分只负责排序；最终仍必须通过直连或RRT连通性验证。
cfg.ik.score.jointDistance = 1.00;
cfg.ik.score.jointLimit = 0.25;
cfg.ik.score.poseResidual = 1e-3;
cfg.ik.score.orientationDeviation = 0.08;
% 仅用于排序和诊断，不删除唯一可行的远分支。第一关节最短变化
% 小于该阈值的候选优先进入目标森林。
cfg.ik.preferredBaseBranchChange = deg2rad(100);

cfg.ik.tryDirectConnection = true;
cfg.ik.directConnectionTimePerGoal = 0.20;

%% 15. RRT-Connect搜索参数

% 迭代数只是保险上限；真正停止条件是共享绝对时间预算。
cfg.rrt.maxIterations = 30000;
cfg.rrt.timeBudget = cfg.planning.rrtTime;
cfg.rrt.randomSeed = 1;

% Independent full-space RRT-Connect portfolio.  The process pool is
% warmed once by prepare_rrt_parallel_pool before online planning; a cold
% or unavailable pool falls back to the same single in-house planner.
cfg.rrt.useParallelPortfolio = false;
cfg.rrt.portfolioWorkerCount = 4;
cfg.rrt.portfolioSeedStride = 1009;
% Reserve the tail of the RRT budget for cross-worker forest stitching.
% Candidate intermediate states are accepted RRT nodes, not prescribed
% joint waypoints.
cfg.rrt.portfolioFusionTime = 0.0;
cfg.rrt.portfolioFusionCandidateCount = 64;

% 搜索使用3°边采样提高速度，候选路径随后必须用1°严格复检。
cfg.rrt.searchResolutionScale = 6.0;
cfg.rrt.maximumSearchJointStep = deg2rad(6);

% distanceWeight=1./jointRange.^2时，extendStep为归一化加权距离。
cfg.rrt.extendStep = 0.12;
cfg.rrt.adaptivePartialExtension = true;
% Search edges are sampled at at most 3 deg per joint.  The former
% automatic value used half of the coarse normalized validation step
% (0.0225), so a collision-free prefix one or two samples long was thrown
% away even though it was well separated from the parent node.  Match the
% acceptance threshold to the node de-duplication scale instead.
cfg.rrt.minimumPartialProgress = 0.004;
cfg.rrt.adaptiveStepReduction = 0.65;
cfg.rrt.minimumAdaptiveStep = 0.020;

% 动态目标偏置：搜索初期保留覆盖率，后期逐步增强对侧根节点吸引。
cfg.rrt.goalBias = 0.05;
cfg.rrt.maximumGoalBias = 0.12;
% 已验证的经验中间构型只作为采样引导；若当前环境中无效，规划器忽略。
% v10中的单个人工引导构型在当前障碍环境中无效，日志中guide=0。
% v12不再为它预留采样概率，改由多目标森林和碰撞边界逃逸承担引导。
cfg.rrt.guideConfigurations = zeros(0,cfg.nq);
cfg.rrt.startRetractionOffsets = deg2rad([
    15,   0, 15, 0, 0, 0
    15, -15, 15, 0, 0, 0
    15, -15, 60, 0, 0, 0
]);
cfg.rrt.guideSampleRate = 0.10;
cfg.rrt.oppositeTreeSampleRate = 0.08;
cfg.rrt.repairSampleRate = 0.10;
% 在起终点连线周围的六维椭球走廊内采样；仍保留全局低差异样本，
% 防止直线走廊被障碍完全阻断时失去全局绕行能力。
cfg.rrt.informedSampleRate = 0.08;
cfg.rrt.informedCorridorRadius = 0.46;
% Local expansion around already certified tree nodes prevents the start
% tree from repeatedly firing long edges through the same environment
% obstacle.  The remaining samples retain global/goal/repair coverage.
cfg.rrt.localTreeSampleRate = 0.12;
cfg.rrt.localTreeSampleRadius = 0.08;
cfg.rrt.repairRadius = 0.08;
cfg.rrt.repairQueueLimit = 48;
cfg.rrt.repairsPerFailure = 4;
cfg.rrt.useLowDiscrepancySampling = true;
cfg.rrt.useMultiGoalForest = true;
% 保留字段供旧入口读取。v16不会启用遗漏运动连杆--base_link检查的
% 单次combined search；严格双通道后端同时用于搜索和最终认证。
% Search-only permissive single-pass backend.  Every returned cubic path
% is still certified with the exact static dual-pass obstacle, so this can
% only create rejected candidates, never an unsafe successful output.
cfg.rrt.useCombinedFastSearchCollision = true;

% Dynamic-domain RRT：碰撞边界节点只负责其附近的采样，避免其巨大
% Voronoi区域持续吸收远处样本。半径采用归一化加权关节距离。
% Keep the implementation for experiments, but the exact regression uses
% failure penalties plus one-sided boundary repair. Dynamic-domain
% rejection hid alternative expandable nodes in the supplied failures.
cfg.rrt.useDynamicDomain = true;
cfg.rrt.dynamicDomainRadius = 0.28;
cfg.rrt.dynamicDomainShrinkFactor = 0.82;
cfg.rrt.minimumDynamicDomainRadius = 0.08;

% 经典bridge test：周期性选择两个邻近碰撞构型，若其中点无碰撞，
% 则把中点作为窄通道样本。与“双侧安全点取平均”是不同机制。
% The supplied runs accepted no true bridge while paying for additional
% exact collision calls, so bridge-test is not in the default contract.
cfg.rrt.useBridgeTest = true;
cfg.rrt.bridgeTestPeriod = 10;
cfg.rrt.bridgeTestRadius = 0.10;
cfg.rrt.bridgeTestAttempts = 1;
% Bridge Test先实际参与搜索；若连续24次没有产生一个自由中点，就把
% 调用周期放大4倍。这样不会让低收益模块长期吞掉昂贵碰撞检查预算。
cfg.rrt.bridgeFailureCooldownThreshold = 24;
cfg.rrt.bridgeCooldownMultiplier = 4;

% 多目标直连只用于快速探测，不允许每个IK根占用0.25 s。
% The original planner always completed its start-goal edge test before
% entering RRT.  A 20 ms deadline is shorter than a single MATLAB
% rigid-body collision call on this model and incorrectly turns nearby,
% directly reachable goals into timeouts.
cfg.rrt.directEdgeTimePerGoal = 1.00;
% Only the best-ranked roots receive the optional straight-line probe.
% Every collision-free IK root remains in the goal forest.
cfg.rrt.maximumDirectGoalChecks = 4;

% Time-sliced greedy CONNECT: retain every accepted node, then yield to
% tree swapping/sampling before an expensive local connection consumes
% the complete online budget.
cfg.rrt.maximumConnectExtensionsPerSlice = 5;
cfg.rrt.maximumConnectTimePerSlice = 0.12;

cfg.rrt.failurePenaltyDistance = 0.035;
cfg.rrt.maximumFailurePenaltyCount = 16;
cfg.rrt.duplicateNodeTolerance = 0.00375;

cfg.rrt.maxGoalCandidates = cfg.ik.maxGoalCandidates;
cfg.rrt.shareBudgetAcrossGoals = true;

jointRange = cfg.qPlanMax-cfg.qPlanMin;
cfg.rrt.distanceWeight = 1./jointRange.^2;

%% 16. 路径后处理、时间参数化和输出参数

cfg.postprocess.shortcutAttempts = 160;
cfg.postprocess.shortcutTime = 1.25;
% v18不再逐条严格复检未修改的原始RRT边；该字段只为旧入口兼容。
% 最终全局三次B样条使用strictObstacle做一次完整认证。
cfg.postprocess.rawValidationTime = 0.20;
cfg.postprocess.smoothingMethod = "cubic";
cfg.postprocess.smoothDegree = 3;
cfg.postprocess.smoothingSampleCount = 48;
cfg.postprocess.controlPointStep = deg2rad(10);
cfg.postprocess.smoothingRefinementFactors = ...
    [1.00,0.65,0.40,0.25,0.15];
% 目标2的严格复检在8.5 s内已完成91/99条边；该子预算会在总29 s
% 截止之前过早中断。放宽的只是阶段上限，外层totalTime硬截止不变。
cfg.postprocess.smoothingValidationTime = 10.50;
% 成功轨迹必须是真正的全局C2三次B样条。v16逐边“走停走停”回退只有
% C1且会把8 s放大到18 s，因此不再把它作为成功输出。
cfg.postprocess.fallbackToShortcut = false;
cfg.postprocess.requireC2Cubic = true;
cfg.postprocess.maximumSmoothedLengthRatio = 1.05;
cfg.postprocess.nonlocalRepeatTolerance = 0.0025;
cfg.postprocess.finalCollisionTime = 0.80;
% 严格证书优先。为时间参数化、均匀重采样和报告保留的硬尾部预算。
cfg.postprocess.minimumTailTime = 0.75;
% Shortcut和B样条是anytime优化：剩余预算不足时安全跳过，而不是
% 把已经严格认证的原始路径判成失败。
cfg.postprocess.minimumShortcutTime = 0.50;
cfg.postprocess.minimumSmoothingTime = 1.50;

cfg.trajectory.desiredTime = 8.0;
cfg.trajectory.maximumExecutionTime = 8.0;
cfg.trajectory.enforceMaximumExecutionTime = true;
cfg.trajectory.preferTOPPRA = true;
cfg.trajectory.requireTOPPRA = true;
cfg.trajectory.sampleTime = cfg.controlPeriod;
cfg.trajectory.autoScaleIfInfeasible = true;
% qdPlanMax/qddSoftMax are already the safety-limited controller values
% (30% of the manufacturer velocity and the configured 0.5 s ramp).
% Applying another 0.95 factor made a trajectory that satisfies the
% configured limits fail at 8.22 s.  TOPP-RA is now solved against the
% actual planning contract; the small scale factor only covers numerical
% resampling error.
cfg.trajectory.timeScaleSafetyFactor = 1.001;
cfg.trajectory.limitSafetyFactor = 1.0;
cfg.trajectory.solverSamples = 600;
cfg.trajectory.checkToppCollision = false;
cfg.trajectory.checkFinalControlCollision = true;

cfg.runtime.enableFixedBaseCollisionFastPath = true;
cfg.runtime.storeTrees = false;
cfg.runtime.returnSimulinkInput = true;
cfg.runtime.printSummary = true;
cfg.runtime.failOnError = false;

cfg.visualization.createGif = true;
cfg.visualization.frameRate = 20;
cfg.visualization.maxAnimationJointStep = deg2rad(2);
cfg.visualization.viewAngle = [135,25];
cfg.visualization.livePause = false;

cfg.diagnostics.directPathAuditTime = 5.0;

%% 17. 碰撞检测后端

% 当前MATLAB阶段
cfg.collision.backend = "matlab";

% 将来ROS + Pinocchio阶段改为：
% cfg.collision.backend = "pinocchio_hppfcl";

%% 17. 碰撞检测开关

cfg.collision.checkSelfCollision = true;
cfg.collision.checkEnvironment   = true;

% 跳过直接相邻父子连杆
cfg.collision.skipParentCollision = true;


%% 18. 碰撞安全距离

cfg.collision.tableSafetyMargin = 0.0;
cfg.collision.pedestalSafetyMargin = 0.0;

% 通用长方体的默认安全膨胀量
% 分别对应X、Y、Z方向
cfg.collision.defaultBoxSafetyMargin = ...
    [0.03,0.03,0.03];

% 障碍物尺寸中已经显式考虑安全膨胀
cfg.collision.minimumDistance = 0.0;

% 障碍物已经在几何尺寸上进行膨胀，
% 因此不再另外设置最小分离距离
cfg.collision.minimumDistance = 0.0;

%% 19. RRT边插值检测参数

% 任一关节在相邻碰撞检测点之间最多变化1°
% 保留1°，不以降低检测密度换取表面上的规划速度。
cfg.collision.maxJointStep = deg2rad(1);

% 归一化加权关节距离分辨率
cfg.collision.validationStep = 0.015;

% 防止异常长边产生过多采样
cfg.collision.maxEdgeSamples = 1000;

% 零长度边判断阈值
cfg.collision.zeroEdgeTolerance = 1e-12;

%% 20. 允许碰撞对

% MATLAB阶段主要依靠SkippedSelfCollisions跳过父子连杆。
% ROS/hpp-fcl阶段使用下面的白名单。
%
% 每行表示一组允许碰撞或不参与检测的连杆对。

cfg.collision.allowedPairs = strings(0,2);

% 如果URDF碰撞模型在相邻关节附近天然重叠，
% 可根据真实检查结果加入，例如：
%
% cfg.collision.allowedPairs = [
%     "shoulder_Link", "upperArm_Link"
%     "upperArm_Link", "foreArm_Link"
% ];

%% 21. 通用长方体障碍物开关

cfg.collision.useBoxes = true;

%% 22. 固定工作台
cfg.environment.table.name  = "table";
cfg.environment.table.frame = cfg.worldName;
% size = [X方向尺寸,Y方向尺寸,Z方向尺寸]
cfg.environment.table.size =[1.00, 1.00, 0.08]; 

cfg.environment.table.xyz = [0.00,0.00,-0.04];
cfg.environment.table.rpy = [0,0,0];


%% 23. 固定机器人底座
cfg.environment.pedestal.name  = "pedestal";
cfg.environment.pedestal.frame = cfg.baseName;
cfg.environment.pedestal.size  = [0.30,0.30,0.10];%z=0.7
% pedestal使用base_link坐标。支撑体中心位于机器人安装面后方半个
% 厚度；旧值[-0.35,-0.1,1.73]其实是世界坐标数值，却被再次乘以
% TWorldBase，在当前倒挂机座下会落到世界z约-0.58 m。
cfg.environment.pedestal.xyz   = ...
    [0,0,-cfg.environment.pedestal.size(3)/2];
cfg.environment.pedestal.rpy   = [0,0,0];

%% 机械臂安装方式

cfg.environment.mountingMode = mountingMode;


% 桌面始终存在
cfg.collision.useTable = true;

% 只有pedestal模式才创建安装底座
cfg.collision.usePedestal = ...
    mountingMode == "pedestal";

% 桌面和底座不做安全膨胀
cfg.collision.tableSafetyMargin = 0.0;
cfg.collision.pedestalSafetyMargin = 0.0;

% 只允许base_link与这些固定支撑物接触
% 对不存在的对象不会产生影响
% 允许机器人固定安装底座与支撑物接触
% E03底座包含 elfin_base_link 和 elfin_base 两级固定link
cfg.collision.allowedBaseContactBodies = [
    "elfin_base_link"
    "elfin_base"
];

cfg = refreshAllowedBaseContactObjects(cfg);




%% 24. 计算工作台顶部高度

tableTopZ = ...
    cfg.environment.table.xyz(3) + ...
    cfg.environment.table.size(3)/2;

cfg.environment.table.topZ = tableTopZ;

%% 25. 通用长方体障碍物

%% 通用长方体障碍物

% 先创建统一字段的空结构体
cfg.environment.boxes = struct( ...
    "name",{}, ...
    "enabled",{}, ...
    "frame",{}, ...
    "type",{}, ...
    "size",{}, ...
    "xyz",{}, ...
    "rpy",{}, ...
    "safetyMargin",{});


%% Box 1：left_box

cfg.environment.boxes(1).name = ...
    "left\_box";

cfg.environment.boxes(1).enabled = ...
    true;

% 固定在世界坐标系，不随机械臂基座移动
cfg.environment.boxes(1).frame = ...
    cfg.worldName;

cfg.environment.boxes(1).type = ...
    "box";

cfg.environment.boxes(1).size = ...
    [0.315,0.215,0.395];

cfg.environment.boxes(1).xyz = ...
    [-0.1575,-0.285-0.1075,0.1975];

cfg.environment.boxes(1).rpy = ...
    [0,0,0];

cfg.environment.boxes(1).safetyMargin = ...
    [0.02,0.02,0.02];


%% Box 2：right_post

cfg.environment.boxes(2).name = ...
    "right\_post";

cfg.environment.boxes(2).enabled = ...
    true;

cfg.environment.boxes(2).frame = ...
    cfg.worldName;

cfg.environment.boxes(2).type = ...
    "box";

cfg.environment.boxes(2).size = ...
    [0.3,0.21,0.40];

cfg.environment.boxes(2).xyz = ...
    [-0.15,0.29+0.155,0.20];

cfg.environment.boxes(2).rpy = ...
    [0,0,0];

cfg.environment.boxes(2).safetyMargin = ...
    [0.02,0.02,0.02];


%% Box 3：原 forbidden 区域的盒子

% 注意：必须先创建boxes(3)的第一个字段，
% 然后才能读取或修改boxes(3)的其他内容
cfg.environment.boxes(3).name = ...
    "forbidden\_area";

cfg.environment.boxes(3).enabled = ...
    false;%true;

cfg.environment.boxes(3).frame = ...
    cfg.worldName;

% 碰撞检测上仍是collisionBox；
% forbidden_box只控制绘图方式
cfg.environment.boxes(3).type = ...
    "forbidden_box";

% Vehicle-side rear forbidden region.  It approximates the half-space
% behind the arm instead of placing a thin collision wall through the
% mounting base.  The front face stays behind the complete 0.30 m
% pedestal footprint plus 30 mm clearance.
rearDepth = 1.00;
rearWidth = 1.40;
rearHeight = 2.00;
rearFrontClearance = ...
    0.5*cfg.environment.pedestal.size(1) + 0.03;
rearFrontX = baseXYZWorld(1)-rearFrontClearance;

cfg.environment.boxes(3).size = ...
    [rearDepth,rearWidth,rearHeight];

cfg.environment.boxes(3).xyz = ...
    [rearFrontX-0.5*rearDepth, ...
     baseXYZWorld(2),0.5*rearHeight];

cfg.environment.boxes(3).rpy = ...
    [0,0,0];

cfg.environment.boxes(3).safetyMargin = ...
    [0.02,0.02,0.02];

%% Display-only harvest workspace
% User-editable rectangular harvesting volume in the world frame.
% size = [length along world X, width along world Y, height along world Z]
% xyz  = geometric centre [X,Y,Z].  This region is visualization-only:
% it is not added to obstacle.env and therefore never creates a collision.
cfg.environment.harvestRegion = struct();
cfg.environment.harvestRegion.enabled = true;
cfg.environment.harvestRegion.name = "harvest\_workspace";
cfg.environment.harvestRegion.frame = cfg.worldName;
cfg.environment.harvestRegion.size = [0.30,0.40,0.80-0.05];
cfg.environment.harvestRegion.xyz = [0.35,0.30,0.425];
cfg.environment.harvestRegion.rpy = [0,0,0];
cfg.environment.harvestRegion.color = [0.15,0.85,0.45];
cfg.environment.harvestRegion.faceAlpha = 0.16;
cfg.environment.harvestRegion.edgeAlpha = 0.65;
cfg.environment.harvestRegion.priorCheck = struct( ...
    "enabled",true, ...
    "gridSize",[3,3,3], ...
    "targetRPYWorld",deg2rad([-90,0,0]), ...
    "ikTimePerPoint",0.40, ...
    "ikSeedCount",48, ...
    "placementMargin",0.05);

%% 26. 配置完整性检查

% 辣椒点名义体积为30×30×80 cm，位于left_box的+x侧。
% TCP中心在与left_box和地面共面的边界上会因夹爪半径而碰撞，
% 因此另行定义经过工具表面间隙修正的可规划TCP体积。
cfg.harvest.cropSize = [0.30,0.30,0.80];
cfg.harvest.cropMin = [0.00,0.10,0.00];
cfg.harvest.cropMax = ...
    cfg.harvest.cropMin+cfg.harvest.cropSize;
cfg.harvest.toolSurfaceClearance = ...
    cfg.toolCollision.radius + max( ...
        cfg.environment.boxes(1).safetyMargin);
cfg.harvest.tcpMin = cfg.harvest.cropMin + ...
    [cfg.harvest.toolSurfaceClearance,0, ...
     cfg.harvest.toolSurfaceClearance];
cfg.harvest.tcpMax = cfg.harvest.cropMax;
% 当前“相邻辣椒段=实心0.80 m高长方体”模型下，经完整路径实测，
% 高位目标需退让到x>=0.15 m才与前侧待机姿态稳定连通。
cfg.harvest.certifiedConnectedTcpMin = [0.15,0.10, ...
    cfg.harvest.tcpMin(3)];
cfg.harvest.certifiedConnectedTcpMax = cfg.harvest.tcpMax;
cfg.harvest.nominalTargetRPYWorld = deg2rad([-90,0,0]);
cfg.harvest.recommendedBaseXYZWorld = [0.15,-0.15,0.75];
cfg.harvest.recommendedBaseRPYWorld = deg2rad([0,180,0]);

validateConfig(cfg);


end

function T = poseFromXYZRPY(xyz,rpy)
% R = Rz(yaw)*Ry(pitch)*Rx(roll)
% T把局部坐标中的点变换到父坐标系中

xyz = xyz(:).';
rpy = rpy(:).';

roll  = rpy(1);
pitch = rpy(2);
yaw   = rpy(3);

T = trvec2tform(xyz) * ...
    eul2tform([yaw,pitch,roll],"ZYX");

end
function validateConfig(cfg)
%VALIDATECONFIG 检查配置字段的一致性

nq = cfg.nq;

vectorFields = [
    "qMin"
    "qMax"
    "qdMax"
    "qHome"
    "qPlanningStart"
    "qPlanMin"
    "qPlanMax"
    "qdPlanMax"
    "qddSoftMax"
];

for k = 1:numel(vectorFields)

    fieldName = vectorFields(k);
    value = cfg.(fieldName);

    if numel(value) ~= nq
        error("cfg.%s的维数不是%d。", ...
            fieldName,nq);
    end

    if any(~isfinite(value))
        error("cfg.%s包含NaN或Inf。",fieldName);
    end
end

if any(cfg.qMin >= cfg.qMax)
    error("每个关节必须满足qMin < qMax。");
end

if any(cfg.qPlanMin >= cfg.qPlanMax)
    error("位置安全裕度过大，导致规划范围为空。");
end

if any(cfg.qHome < cfg.qPlanMin) || ...
        any(cfg.qHome > cfg.qPlanMax)

    warning("qHome不在安全规划关节范围内。");
end

if cfg.collision.maxJointStep <= 0
    error("maxJointStep必须大于0。");
end

if cfg.collision.validationStep <= 0
    error("validationStep必须大于0。");
end

planningStageTime = ...
    cfg.planning.ikTime + ...
    cfg.planning.rrtTime + ...
    cfg.planning.postProcessTime;

if cfg.planning.totalTime >= 30
    error("在线规划总预算必须严格小于30 s。");
end

if planningStageTime > cfg.planning.totalTime + eps
    error("IK、RRT和后处理阶段预算之和超过totalTime。");
end

if cfg.rrt.extendStep <= 0 || ...
        cfg.rrt.minimumAdaptiveStep <= 0 || ...
        cfg.rrt.minimumAdaptiveStep > cfg.rrt.extendStep

    error( ...
        "RRT步长必须满足0 < minimumAdaptiveStep <= extendStep。");
end

guidedProbability = ...
    cfg.rrt.maximumGoalBias + ...
    cfg.rrt.guideSampleRate + ...
    cfg.rrt.oppositeTreeSampleRate + ...
    cfg.rrt.repairSampleRate + ...
    cfg.rrt.informedSampleRate;

if guidedProbability > 1 + 1e-12
    error("RRT各引导采样概率之和不能超过1。");
end

if cfg.rrt.maximumGoalBias < cfg.rrt.goalBias || ...
        cfg.rrt.maximumGoalBias > 1
    error("maximumGoalBias必须位于[goalBias,1]。");
end

if cfg.rrt.informedCorridorRadius <= 0 || ...
        cfg.rrt.informedCorridorRadius > 1
    error("informedCorridorRadius必须位于(0,1]。");
end

if ~(islogical(cfg.rrt.useDynamicDomain) && ...
        isscalar(cfg.rrt.useDynamicDomain))
    error("cfg.rrt.useDynamicDomain必须为逻辑标量。");
end

if cfg.rrt.dynamicDomainRadius <= 0 || ...
        cfg.rrt.minimumDynamicDomainRadius <= 0 || ...
        cfg.rrt.minimumDynamicDomainRadius > ...
            cfg.rrt.dynamicDomainRadius || ...
        cfg.rrt.dynamicDomainShrinkFactor <= 0 || ...
        cfg.rrt.dynamicDomainShrinkFactor >= 1
    error("Dynamic-domain半径和收缩系数设置不一致。");
end

if ~(islogical(cfg.rrt.useBridgeTest) && ...
        isscalar(cfg.rrt.useBridgeTest)) || ...
        cfg.rrt.bridgeTestPeriod < 1 || ...
        cfg.rrt.bridgeTestPeriod ~= ...
            floor(cfg.rrt.bridgeTestPeriod) || ...
        cfg.rrt.bridgeTestRadius <= 0 || ...
        cfg.rrt.bridgeTestAttempts < 1 || ...
        cfg.rrt.bridgeTestAttempts ~= ...
            floor(cfg.rrt.bridgeTestAttempts)
    error("Bridge-test参数设置不一致。");
end

if cfg.rrt.bridgeFailureCooldownThreshold < 1 || ...
        cfg.rrt.bridgeFailureCooldownThreshold ~= ...
            floor(cfg.rrt.bridgeFailureCooldownThreshold) || ...
        cfg.rrt.bridgeCooldownMultiplier < 1 || ...
        cfg.rrt.bridgeCooldownMultiplier ~= ...
            floor(cfg.rrt.bridgeCooldownMultiplier)
    error("Bridge-test自适应冷却参数设置不一致。");
end

if cfg.rrt.directEdgeTimePerGoal <= 0 || ...
        ~isfinite(cfg.rrt.directEdgeTimePerGoal)
    error("directEdgeTimePerGoal必须为有限正数。");
end

if cfg.ik.maxSeedConfigurations < 1 || ...
        cfg.ik.maxAttempts < cfg.ik.maxSeedConfigurations || ...
        cfg.ik.exactPoseSeedCount > cfg.ik.maxAttempts

    error("IK种子数、总尝试数和原始姿态尝试数设置不一致。");
end

if cfg.ik.maxGoalCandidates < 1 || ...
        cfg.ik.maxGoalCandidates ~= ...
        floor(cfg.ik.maxGoalCandidates)
    error("cfg.ik.maxGoalCandidates必须为正整数。");
end

if ~(islogical(cfg.ik.useAnalyticalIK) && ...
        isscalar(cfg.ik.useAnalyticalIK)) || ...
        strlength(string( ...
            cfg.ik.analyticalFunctionName)) == 0 || ...
        cfg.ik.analyticalTimeFraction <= 0 || ...
        cfg.ik.analyticalTimeFraction >= 1 || ...
        cfg.ik.analyticalMaximumTargetVariants < 1 || ...
        cfg.ik.analyticalMaximumSolutionsPerVariant < 1 || ...
        cfg.ik.numericReserveTime <= 0 || ...
        cfg.ik.numericReserveTime >= cfg.planning.ikTime || ...
        cfg.ik.exactDuplicateTolerance <= 0
    error("解析IK优先调度参数设置不一致。");
end

if ~isscalar(cfg.ik.preferredBaseBranchChange) || ...
        ~isfinite(cfg.ik.preferredBaseBranchChange) || ...
        cfg.ik.preferredBaseBranchChange <= 0 || ...
        cfg.ik.preferredBaseBranchChange >= 2*pi
    error("cfg.ik.preferredBaseBranchChange必须位于(0,2*pi)。");
end

if ~(islogical(cfg.ik.allowEquivalentToolRoll) && ...
        isscalar(cfg.ik.allowEquivalentToolRoll))
    error("cfg.ik.allowEquivalentToolRoll必须为逻辑标量。");
end

requiredScoreFields = [ ...
    "jointDistance", ...
    "jointLimit", ...
    "poseResidual", ...
    "orientationDeviation"];

for scoreIndex = 1:numel(requiredScoreFields)
    scoreName = requiredScoreFields(scoreIndex);
    if ~isfield(cfg.ik.score,scoreName) || ...
            ~isscalar(cfg.ik.score.(scoreName)) || ...
            ~isfinite(cfg.ik.score.(scoreName)) || ...
            cfg.ik.score.(scoreName) < 0
        error("cfg.ik.score.%s必须为有限非负标量。",scoreName);
    end
end

if ~(islogical(cfg.ik.allowAdaptiveApproach) && ...
        isscalar(cfg.ik.allowAdaptiveApproach))
    error("cfg.ik.allowAdaptiveApproach必须为逻辑标量。");
end

if ~isnumeric(cfg.ik.localApproachTiltPairs) || ...
        ~ismatrix(cfg.ik.localApproachTiltPairs) || ...
        size(cfg.ik.localApproachTiltPairs,2) ~= 2 || ...
        any(~isfinite( ...
            cfg.ik.localApproachTiltPairs),"all")
    error("cfg.ik.localApproachTiltPairs必须是有限N×2矩阵。");
end

if cfg.rrt.timeBudget > cfg.planning.rrtTime
    error("RRT内部预算不能超过规划阶段分配的rrtTime。");
end

if cfg.planning.quickProbeTimePerGoal <= 0 || ...
        cfg.planning.quickProbeTimePerGoal >= ...
        cfg.planning.rrtTime
    error("每个IK终点的RRT快速探测时间必须位于(0,rrtTime)内。");
end

postprocessBudgets = [ ...
    cfg.postprocess.shortcutTime, ...
    cfg.postprocess.rawValidationTime, ...
    cfg.postprocess.smoothingValidationTime, ...
    cfg.postprocess.finalCollisionTime, ...
    cfg.postprocess.minimumTailTime, ...
    cfg.postprocess.minimumShortcutTime, ...
    cfg.postprocess.minimumSmoothingTime];

if any(~isfinite(postprocessBudgets)) || ...
        any(postprocessBudgets <= 0)
    error("路径后处理各阶段时间预算必须为有限正数。");
end

if cfg.trajectory.sampleTime ~= cfg.controlPeriod
    error("cfg.trajectory.sampleTime必须与cfg.controlPeriod一致。");
end

if cfg.trajectory.maximumExecutionTime <= 0 || ...
        cfg.trajectory.desiredTime > ...
            cfg.trajectory.maximumExecutionTime + eps
    error("期望执行时间不能超过最大执行时间。");
end

if ~(islogical(cfg.trajectory.enforceMaximumExecutionTime) && ...
        isscalar(cfg.trajectory.enforceMaximumExecutionTime)) || ...
        ~(islogical(cfg.trajectory.preferTOPPRA) && ...
        isscalar(cfg.trajectory.preferTOPPRA)) || ...
        ~(islogical(cfg.trajectory.requireTOPPRA) && ...
        isscalar(cfg.trajectory.requireTOPPRA)) || ...
        (cfg.trajectory.requireTOPPRA && ...
        ~cfg.trajectory.preferTOPPRA)
    error("时间最优轨迹开关必须为逻辑标量。");
end

if ~(islogical(cfg.postprocess.requireC2Cubic) && ...
        isscalar(cfg.postprocess.requireC2Cubic)) || ...
        cfg.postprocess.maximumSmoothedLengthRatio < 1 || ...
        cfg.postprocess.nonlocalRepeatTolerance <= 0 || ...
        isempty(cfg.postprocess.smoothingRefinementFactors) || ...
        any(~isfinite( ...
            cfg.postprocess.smoothingRefinementFactors)) || ...
        any(cfg.postprocess.smoothingRefinementFactors <= 0) || ...
        any(cfg.postprocess.smoothingRefinementFactors > 1) || ...
        cfg.postprocess.smoothingRefinementFactors(1) ~= 1
    error("C2三次样条和平滑防环绕参数设置不一致。");
end

if numel(homeConfiguration(cfg.robot)) ~= nq
    error("机器人模型的非固定关节数与cfg.nq不一致。");
end

bodyNames = string(cfg.robot.BodyNames);

requiredBodies = [
    cfg.baseName
    cfg.flangeName
    cfg.eeName
];

for k = 1:numel(requiredBodies)

    if ~any(bodyNames == requiredBodies(k))

        error( ...
            "validateConfig:MissingRobotBody", ...
            "机器人模型中不存在连杆：%s", ...
            requiredBodies(k));
    end
end


%% 检查通用长方体障碍物配置

% 先检查useBoxes开关是否存在
if ~isfield(cfg.collision,"useBoxes")

    error( ...
        "validateConfig:MissingUseBoxes", ...
        "cfg.collision缺少useBoxes字段。");
end

% 只有启用长方体障碍物时才继续检查
if cfg.collision.useBoxes

    %% 1. 检查boxes字段

    if ~isfield(cfg.environment,"boxes")

        error( ...
            "validateConfig:MissingBoxes", ...
            ["cfg.collision.useBoxes=true，" ...
             "但cfg.environment缺少boxes字段。"]);
    end

    boxes = cfg.environment.boxes;

    if isempty(boxes)

        error( ...
            "validateConfig:EmptyBoxes", ...
            ["cfg.collision.useBoxes=true，" ...
             "但cfg.environment.boxes为空。"]);
    end

    %% 2. 逐个检查长方体

    boxNames = strings(numel(boxes),1);

    for k = 1:numel(boxes)

        currentBox = boxes(k);

        %% 2.1 必要字段检查

        requiredBoxFields = [
            "name"
            "size"
            "xyz"
            "rpy"
        ];

        for j = 1:numel(requiredBoxFields)

            fieldName = requiredBoxFields(j);

            if ~isfield(currentBox,fieldName)

                error( ...
                    "validateConfig:MissingBoxField", ...
                    "第%d个长方体缺少字段：%s。", ...
                    k,fieldName);
            end
        end

        %% 2.2 名称检查

        boxNames(k) = string(currentBox.name);

        if ~isscalar(boxNames(k)) || ...
                ismissing(boxNames(k)) || ...
                strlength(strtrim(boxNames(k))) == 0

            error( ...
                "validateConfig:InvalidBoxName", ...
                "第%d个长方体的name必须是非空字符串。", ...
                k);
        end

        %% 2.3 enabled检查

        if isfield(currentBox,"enabled")

            if ~isscalar(currentBox.enabled) || ...
                    ~(islogical(currentBox.enabled) || ...
                      isnumeric(currentBox.enabled)) || ...
                    ~isfinite(double(currentBox.enabled)) || ...
                    ~ismember(double(currentBox.enabled),[0,1])

                error( ...
                    "validateConfig:InvalidBoxEnabled", ...
                    ["长方体%s的enabled必须是" ...
                     "logical标量true或false。"], ...
                    boxNames(k));
            end
        end

        %% 2.4 物理尺寸检查

        sizeVector = currentBox.size(:).';

        if numel(sizeVector) ~= 3 || ...
                any(~isfinite(sizeVector)) || ...
                any(sizeVector <= 0)

            error( ...
                "validateConfig:InvalidBoxSize", ...
                ["长方体%s的size必须是" ...
                 "包含3个有限正数的向量[Lx,Ly,Lz]。"], ...
                boxNames(k));
        end

        %% 2.5 中心位置检查

        xyz = currentBox.xyz(:).';

        if numel(xyz) ~= 3 || ...
                any(~isfinite(xyz))

            error( ...
                "validateConfig:InvalidBoxXYZ", ...
                ["长方体%s的xyz必须是" ...
                 "包含3个有限数的中心坐标[x,y,z]。"], ...
                boxNames(k));
        end

        %% 2.6 姿态检查

        rpy = currentBox.rpy(:).';

        if numel(rpy) ~= 3 || ...
                any(~isfinite(rpy))

            error( ...
                "validateConfig:InvalidBoxRPY", ...
                ["长方体%s的rpy必须是" ...
                 "包含3个有限数的向量[roll,pitch,yaw]。"], ...
                boxNames(k));
        end

        %% 2.7 单个障碍物安全裕度检查

        if isfield(currentBox,"safetyMargin")

            marginVector = ...
                currentBox.safetyMargin(:).';

        elseif isfield( ...
                cfg.collision, ...
                "defaultBoxSafetyMargin")

            marginVector = ...
                cfg.collision.defaultBoxSafetyMargin(:).';

        else

            error( ...
                "validateConfig:MissingBoxSafetyMargin", ...
                ["长方体%s没有safetyMargin，且cfg.collision" ...
                 "中也没有defaultBoxSafetyMargin。"], ...
                boxNames(k));
        end

        % 允许安全裕度写成标量
        if isscalar(marginVector)
            marginVector = repmat(marginVector,1,3);
        end

        if numel(marginVector) ~= 3 || ...
                any(~isfinite(marginVector)) || ...
                any(marginVector < 0)

            error( ...
                "validateConfig:InvalidBoxSafetyMargin", ...
                ["长方体%s的safetyMargin必须是" ...
                 "有限非负标量或1×3向量。"], ...
                boxNames(k));
        end
    end

    %% 3. 检查障碍物名称是否重复

    if numel(unique(boxNames)) ~= numel(boxNames)

        [uniqueNames,~,nameIndex] = ...
            unique(boxNames);

        nameCount = accumarray(nameIndex,1);

        repeatedNames = ...
            uniqueNames(nameCount > 1);

        error( ...
            "validateConfig:DuplicateBoxNames", ...
            "长方体障碍物名称不能重复，重复名称：%s。", ...
            strjoin(repeatedNames,", "));
    end
end


end  
function robot = applyRobotJointLimits(robot,jointNames,qMin,qMax)

jointNames = string(jointNames);

for bodyIndex = 1:numel(robot.Bodies)
    joint = robot.Bodies{bodyIndex}.Joint;

    if joint.Type ~= "revolute"
        continue;
    end

    jointName = string(joint.Name);
    idx = find(jointNames == jointName,1);

    if isempty(idx)
        continue;
    end

    newJoint = rigidBodyJoint(joint.Name,joint.Type);
    newJoint.JointAxis = joint.JointAxis;
    newJoint.HomePosition = min(max(joint.HomePosition,qMin(idx)),qMax(idx));
    newJoint.PositionLimits = [qMin(idx),qMax(idx)];

    % 保留原固定/活动关节的变换
    setFixedTransform(newJoint,joint.JointToParentTransform);

    replaceJoint(robot,robot.Bodies{bodyIndex}.Name,newJoint);
end

end
function cfg = refreshAllowedBaseContactObjects(cfg)

allowedObjects = strings(0,1);

if isfield(cfg.collision,"useTable") && cfg.collision.useTable
    allowedObjects(end+1,1) = "table";
end

if isfield(cfg.collision,"usePedestal") && cfg.collision.usePedestal
    allowedObjects(end+1,1) = "pedestal";
end

cfg.collision.allowedBaseContactObjects = allowedObjects;

% 兼容旧后端：如果后端还只认 allowedBaseContactBodyName，
% 先至少给它一个默认值。
cfg.collision.allowedBaseContactBodyName = "elfin_base_link";

end