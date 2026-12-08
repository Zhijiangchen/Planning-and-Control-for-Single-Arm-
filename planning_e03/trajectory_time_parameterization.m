function [trajectory,report] = trajectory_time_parameterization( ...
    PFinal,cfg,obstacle,options)
%TRAJECTORY_TIME_PARAMETERIZATION 沿已验证的关节路径进行五次时间参数化。
%
% 该函数不重新规划几何路径。它先按加权关节弧长建立 q(s)，再使用
%
%   s(t) = 10*tau^3 - 15*tau^4 + 6*tau^5,  tau = t/T
%
% 将 PFinal 转换为带时间戳的关节位置、速度和加速度轨迹。
%
% 基本调用：
%   options = struct();
%   options.desiredTime = 8.0;
%   [trajectory,report] = trajectory_time_parameterization( ...
%       PFinal,cfg,obstacle,options);
%
% 输入：
%   PFinal  - N×nq最终几何关节路径，单位rad
%   cfg     - au_i5_config生成的配置结构
%   obstacle- obstacle_create生成的碰撞环境
%   options - 可选参数结构：
%       desiredTime             期望完成时间，单位s，必须指定
%       sampleTime              采样周期，默认cfg.controlPeriod
%       velocityLimits          标量或1×nq速度限制，默认cfg.qdPlanMax
%       accelerationLimits      标量或1×nq加速度限制，默认cfg.qddSoftMax
%       pathWeights             标量或1×nq路径弧长权重，默认obstacle.Weight
%       autoScaleIfInfeasible   时间过短时是否自动延长，默认false
%       timeScaleSafetyFactor   自动延长安全系数，默认1.01
%       maxAutoScaleIterations  自动延长最大复检次数，默认12
%       feasibilityTolerance    限制比容差，默认1e-6
%       duplicateTolerance      重复路径点阈值，默认1e-12
%       checkCollision          是否再次碰撞复检，默认true
%
% 输出trajectory：
%   time          M×1时间戳，单位s
%   position      M×nq关节角，单位rad
%   velocity      M×nq关节速度，单位rad/s
%   acceleration  M×nq关节加速度，单位rad/s^2
%   pathParameter M×1归一化路径参数s
%   desiredTime   用户输入的期望时间
%   actualTime    实际使用的完成时间
%   sampleTime    实际均匀采样周期
%   jointNames    关节名称
%
% 输出report：
%   desiredTimeFeasible         期望时间是否满足速度、加速度限制
%   isFeasible                  最终输出轨迹是否全部可行
%   requiredTimeEstimate        当前时间规律下的估计最短时间
%   autoScaleIterations         实际执行的自动延长次数
%   autoScaleConverged          自动延长是否收敛到动力学可行
%   maximumVelocityRatio        最大速度限制占比
%   maximumAccelerationRatio    最大加速度限制占比
%   maximumVelocityPerJoint     每个关节的最大绝对速度
%   maximumAccelerationPerJoint 每个关节的最大绝对加速度
%   collisionFree               时间轨迹碰撞复检结果
%   collisionReport             RRT_ValidatePath详细报告

if nargin < 4 || isempty(options)
    options = struct();
end

validateattributes(PFinal, ...
    {'numeric'},{'2d','real','finite','nonempty'}, ...
    mfilename,"PFinal",1);

if size(PFinal,1) < 2
    error( ...
        "trajectory_time_parameterization:PathTooShort", ...
        "PFinal至少需要两个不同的路径点。");
end

nq = size(PFinal,2);

if isfield(cfg,"nq") && nq ~= cfg.nq
    error( ...
        "trajectory_time_parameterization:DimensionMismatch", ...
        "PFinal有%d列，但cfg.nq=%d。",nq,cfg.nq);
end

options = applyDefaults(options,cfg,obstacle,nq);
validateOptions(options,nq);

% 删除连续重复点，否则弧长参数中会出现重复自变量。
[path,pathParameterNodes] = prepareGeometricPath( ...
    PFinal,options.pathWeights,options.duplicateTolerance);

% 先严格使用用户输入的期望完成时间进行计算和可行性判断。
desiredTrajectory = buildTimedTrajectory( ...
    path,pathParameterNodes,options.desiredTime, ...
    options.sampleTime,cfg);

desiredMetrics = evaluateDynamicLimits( ...
    desiredTrajectory, ...
    options.velocityLimits, ...
    options.accelerationLimits, ...
    options.feasibilityTolerance);

initialTimeScale = max([ ...
    1, ...
    desiredMetrics.maximumVelocityRatio, ...
    sqrt(desiredMetrics.maximumAccelerationRatio)]);

initialRequiredTimeEstimate = ...
    options.desiredTime*initialTimeScale;
requiredTimeEstimate = initialRequiredTimeEstimate;
desiredTimeFeasible = desiredMetrics.velocityFeasible && ...
    desiredMetrics.accelerationFeasible;

actualTime = options.desiredTime;
trajectory = desiredTrajectory;
actualMetrics = desiredMetrics;
autoScaleIterations = 0;

% 一次时间缩放只能根据当前离散采样点估计峰值。延长时间后采样点
% 数量会增加，可能发现原先未采到的局部加速度峰值，因此必须对
% 重新生成的轨迹继续复检并迭代缩放，不能只缩放一次。
if ~desiredTimeFeasible && options.autoScaleIfInfeasible
    while ~(actualMetrics.velocityFeasible && ...
            actualMetrics.accelerationFeasible) && ...
            autoScaleIterations < options.maxAutoScaleIterations

        dynamicTimeScale = max([ ...
            1, ...
            actualMetrics.maximumVelocityRatio, ...
            sqrt(actualMetrics.maximumAccelerationRatio)]);

        requiredTimeEstimate = actualTime*dynamicTimeScale;
        actualTime = requiredTimeEstimate* ...
            options.timeScaleSafetyFactor;

        trajectory = buildTimedTrajectory( ...
            path,pathParameterNodes,actualTime, ...
            options.sampleTime,cfg);

        actualMetrics = evaluateDynamicLimits( ...
            trajectory, ...
            options.velocityLimits, ...
            options.accelerationLimits, ...
            options.feasibilityTolerance);

        autoScaleIterations = autoScaleIterations+1;
    end
end

autoScaleConverged = ...
    actualMetrics.velocityFeasible && ...
    actualMetrics.accelerationFeasible;

trajectory.desiredTime = options.desiredTime;
trajectory.actualTime = actualTime;

% 时间参数化后再次检查整条离散轨迹及其相邻边。
collisionFree = true;
collisionReport = struct( ...
    "reason","collision_check_disabled");

if options.checkCollision
    [collisionFree,collisionReport] = ...
        RRT_ValidatePath(trajectory.position,obstacle);
end

startPositionError = max(abs( ...
    trajectory.position(1,:)-path(1,:)));

goalPositionError = max(abs( ...
    trajectory.position(end,:)-path(end,:)));

startVelocityError = max(abs(trajectory.velocity(1,:)));
goalVelocityError = max(abs(trajectory.velocity(end,:)));

startAccelerationError = ...
    max(abs(trajectory.acceleration(1,:)));

goalAccelerationError = ...
    max(abs(trajectory.acceleration(end,:)));

boundaryTolerance = 1e-10;
boundaryConditionsSatisfied = ...
    startPositionError <= boundaryTolerance && ...
    goalPositionError <= boundaryTolerance && ...
    startVelocityError <= boundaryTolerance && ...
    goalVelocityError <= boundaryTolerance && ...
    startAccelerationError <= boundaryTolerance && ...
    goalAccelerationError <= boundaryTolerance;

report = struct();
report.timeLaw = "quintic";
report.pathInterpolation = "pchip";
report.originalPathPointCount = size(PFinal,1);
report.uniquePathPointCount = size(path,1);
report.trajectorySampleCount = numel(trajectory.time);
report.desiredTime = options.desiredTime;
report.actualTime = actualTime;
report.desiredTimeFeasible = desiredTimeFeasible;
report.autoScaled = actualTime > options.desiredTime;
report.requiredTimeEstimate = requiredTimeEstimate;
report.initialRequiredTimeEstimate = ...
    initialRequiredTimeEstimate;
report.initialTimeScaleFactor = initialTimeScale;
report.timeScaleFactor = actualTime/options.desiredTime;
report.autoScaleIterations = autoScaleIterations;
report.autoScaleConverged = autoScaleConverged;

report.velocityLimits = options.velocityLimits;
report.accelerationLimits = options.accelerationLimits;
report.maximumVelocityPerJoint = ...
    actualMetrics.maximumVelocityPerJoint;
report.maximumAccelerationPerJoint = ...
    actualMetrics.maximumAccelerationPerJoint;
report.maximumVelocityRatio = ...
    actualMetrics.maximumVelocityRatio;
report.maximumAccelerationRatio = ...
    actualMetrics.maximumAccelerationRatio;
report.velocityFeasible = actualMetrics.velocityFeasible;
report.accelerationFeasible = ...
    actualMetrics.accelerationFeasible;

report.desiredMaximumVelocityRatio = ...
    desiredMetrics.maximumVelocityRatio;
report.desiredMaximumAccelerationRatio = ...
    desiredMetrics.maximumAccelerationRatio;

report.collisionFree = collisionFree;
report.collisionReport = collisionReport;
report.startPositionError = startPositionError;
report.goalPositionError = goalPositionError;
report.startVelocityError = startVelocityError;
report.goalVelocityError = goalVelocityError;
report.startAccelerationError = startAccelerationError;
report.goalAccelerationError = goalAccelerationError;
report.boundaryConditionsSatisfied = ...
    boundaryConditionsSatisfied;

report.isFeasible = ...
    actualMetrics.velocityFeasible && ...
    actualMetrics.accelerationFeasible && ...
    collisionFree && ...
    boundaryConditionsSatisfied;

end


function options = applyDefaults(options,cfg,obstacle,nq)

if ~isfield(options,"desiredTime")
    error( ...
        "trajectory_time_parameterization:MissingDesiredTime", ...
        "必须通过options.desiredTime输入期望完成时间。");
end

if ~isfield(options,"sampleTime") || ...
        isempty(options.sampleTime)

    if isfield(cfg,"controlPeriod")
        options.sampleTime = cfg.controlPeriod;
    else
        options.sampleTime = 0.01;
    end
end

if ~isfield(options,"velocityLimits") || ...
        isempty(options.velocityLimits)

    if isfield(cfg,"qdPlanMax")
        options.velocityLimits = cfg.qdPlanMax;
    elseif isfield(cfg,"qdMax")
        options.velocityLimits = cfg.qdMax;
    else
        error( ...
            "trajectory_time_parameterization:MissingVelocityLimits", ...
            "cfg中没有qdPlanMax或qdMax，请在options中指定velocityLimits。");
    end
end

if ~isfield(options,"accelerationLimits") || ...
        isempty(options.accelerationLimits)

    if isfield(cfg,"qddSoftMax")
        options.accelerationLimits = cfg.qddSoftMax;
    else
        error( ...
            "trajectory_time_parameterization:MissingAccelerationLimits", ...
            "cfg中没有qddSoftMax，请在options中指定accelerationLimits。");
    end
end

if ~isfield(options,"pathWeights") || ...
        isempty(options.pathWeights)

    if isfield(obstacle,"Weight")
        options.pathWeights = obstacle.Weight;
    else
        options.pathWeights = ones(1,nq);
    end
end

if ~isfield(options,"autoScaleIfInfeasible") || ...
        isempty(options.autoScaleIfInfeasible)
    options.autoScaleIfInfeasible = false;
end

if ~isfield(options,"timeScaleSafetyFactor") || ...
        isempty(options.timeScaleSafetyFactor)
    options.timeScaleSafetyFactor = 1.01;
end

if ~isfield(options,"maxAutoScaleIterations") || ...
        isempty(options.maxAutoScaleIterations)
    options.maxAutoScaleIterations = 12;
end

if ~isfield(options,"feasibilityTolerance") || ...
        isempty(options.feasibilityTolerance)
    options.feasibilityTolerance = 1e-6;
end

if ~isfield(options,"duplicateTolerance") || ...
        isempty(options.duplicateTolerance)
    options.duplicateTolerance = 1e-12;
end

if ~isfield(options,"checkCollision") || ...
        isempty(options.checkCollision)
    options.checkCollision = true;
end

% 每关节参数既允许输入一个公共标量，也允许输入nq个独立数值。
% 在正式校验和后续逐关节运算前，统一展开成1×nq行向量。
options.velocityLimits = expandPerJointOption( ...
    options.velocityLimits,nq);

options.accelerationLimits = expandPerJointOption( ...
    options.accelerationLimits,nq);

options.pathWeights = expandPerJointOption( ...
    options.pathWeights,nq);

end


function value = expandPerJointOption(value,nq)

value = value(:).';

if isscalar(value)
    value = repmat(value,1,nq);
end

end


function validateOptions(options,nq)

validateattributes(options.desiredTime, ...
    {'numeric'},{'scalar','real','finite','positive'}, ...
    mfilename,"options.desiredTime");

validateattributes(options.sampleTime, ...
    {'numeric'},{'scalar','real','finite','positive'}, ...
    mfilename,"options.sampleTime");

validateattributes(options.velocityLimits, ...
    {'numeric'},{'vector','real','finite','positive'}, ...
    mfilename,"options.velocityLimits");

validateattributes(options.accelerationLimits, ...
    {'numeric'},{'vector','real','finite','positive'}, ...
    mfilename,"options.accelerationLimits");

validateattributes(options.pathWeights, ...
    {'numeric'},{'vector','real','finite','nonnegative'}, ...
    mfilename,"options.pathWeights");

if numel(options.velocityLimits) ~= nq
    error( ...
        "trajectory_time_parameterization:VelocityLimitDimension", ...
        "velocityLimits必须包含%d个元素。",nq);
end

if numel(options.accelerationLimits) ~= nq
    error( ...
        "trajectory_time_parameterization:AccelerationLimitDimension", ...
        "accelerationLimits必须包含%d个元素。",nq);
end

if numel(options.pathWeights) ~= nq || ...
        ~any(options.pathWeights > 0)
    error( ...
        "trajectory_time_parameterization:PathWeightDimension", ...
        "pathWeights必须包含%d个元素，并且至少一个元素大于0。",nq);
end

validateattributes(options.timeScaleSafetyFactor, ...
    {'numeric'},{'scalar','real','finite','>=',1}, ...
    mfilename,"options.timeScaleSafetyFactor");

validateattributes(options.maxAutoScaleIterations, ...
    {'numeric'},{'scalar','real','finite','integer','positive'}, ...
    mfilename,"options.maxAutoScaleIterations");

validateattributes(options.feasibilityTolerance, ...
    {'numeric'},{'scalar','real','finite','nonnegative'}, ...
    mfilename,"options.feasibilityTolerance");

validateattributes(options.duplicateTolerance, ...
    {'numeric'},{'scalar','real','finite','nonnegative'}, ...
    mfilename,"options.duplicateTolerance");

autoScaleIsLogical = ...
    islogical(options.autoScaleIfInfeasible) && ...
    isscalar(options.autoScaleIfInfeasible);

autoScaleIsBinaryNumeric = ...
    isnumeric(options.autoScaleIfInfeasible) && ...
    isscalar(options.autoScaleIfInfeasible) && ...
    isfinite(options.autoScaleIfInfeasible) && ...
    ismember(options.autoScaleIfInfeasible,[0,1]);

if ~(autoScaleIsLogical || autoScaleIsBinaryNumeric)
    error( ...
        "trajectory_time_parameterization:AutoScaleType", ...
        "autoScaleIfInfeasible必须是逻辑标量或数值0/1。");
end

collisionCheckIsLogical = ...
    islogical(options.checkCollision) && ...
    isscalar(options.checkCollision);

collisionCheckIsBinaryNumeric = ...
    isnumeric(options.checkCollision) && ...
    isscalar(options.checkCollision) && ...
    isfinite(options.checkCollision) && ...
    ismember(options.checkCollision,[0,1]);

if ~(collisionCheckIsLogical || collisionCheckIsBinaryNumeric)
    error( ...
        "trajectory_time_parameterization:CollisionCheckType", ...
        "checkCollision必须是逻辑标量或数值0/1。");
end

end


function [path,sNodes] = prepareGeometricPath( ...
    path,pathWeights,duplicateTolerance)

weightedSegmentLength = sqrt(sum( ...
    diff(path,1,1).^2 .* pathWeights,2));

keepPoint = [true; ...
    weightedSegmentLength > duplicateTolerance];

path = path(keepPoint,:);

if size(path,1) < 2
    error( ...
        "trajectory_time_parameterization:ZeroLengthPath", ...
        "PFinal删除重复点后没有形成有效运动路径。");
end

weightedSegmentLength = sqrt(sum( ...
    diff(path,1,1).^2 .* pathWeights,2));

cumulativeLength = [0;cumsum(weightedSegmentLength)];
totalLength = cumulativeLength(end);

if totalLength <= duplicateTolerance
    error( ...
        "trajectory_time_parameterization:ZeroLengthPath", ...
        "PFinal的加权关节路径长度为零。");
end

sNodes = cumulativeLength/totalLength;

end


function trajectory = buildTimedTrajectory( ...
    path,sNodes,totalTime,sampleTime,cfg)

numberOfIntervals = max(1,ceil(totalTime/sampleTime));
time = linspace(0,totalTime,numberOfIntervals+1).';
tau = time/totalTime;

pathParameter = ...
    10*tau.^3 - 15*tau.^4 + 6*tau.^5;

pathParameterVelocity = ...
    (30*tau.^2 - 60*tau.^3 + 30*tau.^4)/totalTime;

pathParameterAcceleration = ...
    (60*tau - 180*tau.^2 + 120*tau.^3)/totalTime^2;

nq = size(path,2);
numberOfSamples = numel(time);

position = zeros(numberOfSamples,nq);
pathFirstDerivative = zeros(numberOfSamples,nq);
pathSecondDerivative = zeros(numberOfSamples,nq);

for jointIndex = 1:nq
    pathPP = pchip(sNodes,path(:,jointIndex).');
    firstDerivativePP = differentiatePiecewisePolynomial(pathPP);
    secondDerivativePP = ...
        differentiatePiecewisePolynomial(firstDerivativePP);

    position(:,jointIndex) = reshape( ...
        ppval(pathPP,pathParameter),[],1);

    pathFirstDerivative(:,jointIndex) = reshape( ...
        ppval(firstDerivativePP,pathParameter),[],1);

    pathSecondDerivative(:,jointIndex) = reshape( ...
        ppval(secondDerivativePP,pathParameter),[],1);
end

velocity = pathFirstDerivative .* pathParameterVelocity;

acceleration = ...
    pathSecondDerivative .* pathParameterVelocity.^2 + ...
    pathFirstDerivative .* pathParameterAcceleration;

% 明确写回端点，消除浮点数在tau=1处的微小残差。
position(1,:) = path(1,:);
position(end,:) = path(end,:);
velocity([1,end],:) = 0;
acceleration([1,end],:) = 0;

trajectory = struct();
trajectory.time = time;
trajectory.position = position;
trajectory.velocity = velocity;
trajectory.acceleration = acceleration;
trajectory.pathParameter = pathParameter;
trajectory.pathParameterVelocity = ...
    pathParameterVelocity;
trajectory.pathParameterAcceleration = ...
    pathParameterAcceleration;
trajectory.sampleTime = ...
    totalTime/numberOfIntervals;

if isfield(cfg,"jointNames")
    trajectory.jointNames = string(cfg.jointNames(:)).';
else
    trajectory.jointNames = ...
        "joint_"+string(1:nq);
end

end


function derivativePP = ...
    differentiatePiecewisePolynomial(pp)

[breaks,coefficients,~,order,dimension] = unmkpp(pp);

if order <= 1
    derivativeCoefficients = ...
        zeros(size(coefficients,1),1);
else
    powers = (order-1):-1:1;
    derivativeCoefficients = ...
        coefficients(:,1:end-1) .* powers;
end

derivativePP = mkpp( ...
    breaks,derivativeCoefficients,dimension);

end


function metrics = evaluateDynamicLimits( ...
    trajectory,velocityLimits,accelerationLimits,tolerance)

maximumVelocityPerJoint = ...
    max(abs(trajectory.velocity),[],1);

maximumAccelerationPerJoint = ...
    max(abs(trajectory.acceleration),[],1);

velocityRatioPerJoint = ...
    maximumVelocityPerJoint ./ velocityLimits;

accelerationRatioPerJoint = ...
    maximumAccelerationPerJoint ./ accelerationLimits;

metrics = struct();
metrics.maximumVelocityPerJoint = ...
    maximumVelocityPerJoint;
metrics.maximumAccelerationPerJoint = ...
    maximumAccelerationPerJoint;
metrics.velocityRatioPerJoint = ...
    velocityRatioPerJoint;
metrics.accelerationRatioPerJoint = ...
    accelerationRatioPerJoint;
metrics.maximumVelocityRatio = ...
    max(velocityRatioPerJoint);
metrics.maximumAccelerationRatio = ...
    max(accelerationRatioPerJoint);
metrics.velocityFeasible = ...
    metrics.maximumVelocityRatio <= 1+tolerance;
metrics.accelerationFeasible = ...
    metrics.maximumAccelerationRatio <= 1+tolerance;

end
