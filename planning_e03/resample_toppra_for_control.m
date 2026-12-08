function [controlTrajectory,resampleReport,simulinkInput] = ...
    resample_toppra_for_control( ...
        toppraTrajectory,cfg,obstacle,options)
%RESAMPLE_TOPPRA_FOR_CONTROL 将已时间参数化轨迹重采样为固定周期参考。
%
% 输入
%   toppraTrajectory
%       trajectory_time_parameterization_toppra的输出，至少包含：
%       time          M×1，严格递增，单位s
%       position      M×nq，单位rad
%       velocity      M×nq，单位rad/s
%       acceleration  M×nq，单位rad/s^2
%
%   cfg
%       机器人配置。默认读取：
%       controlPeriod、qPlanMin、qPlanMax、qdPlanMax（或qdMax）、
%       qddSoftMax、jointNames。
%
%   obstacle
%       RRT碰撞环境。若为空，则跳过碰撞复检。
%
%   options（可选）
%       sampleTime             固定控制周期，默认cfg.controlPeriod
%       outputFile             MAT输出路径，默认当前目录下
%                              aubo_i5_toppra_control_reference.mat
%       saveOutput             是否保存MAT，默认true
%       checkCollision         是否复检碰撞，默认~isempty(obstacle)
%       collisionTimeBudget    最终碰撞复检时间预算，默认Inf
%       failOnInvalid          复检失败时是否报错，默认true
%       velocityLimits         速度上限，默认cfg.qdPlanMax或cfg.qdMax
%       accelerationLimits     加速度上限，默认cfg.qddSoftMax
%       positionLowerLimits    位置下限，默认cfg.qPlanMin
%       positionUpperLimits    位置上限，默认cfg.qPlanMax
%       feasibilityTolerance   动态限制比例容差，默认5e-3
%       boundaryTolerance      起终点位置/速度容差，默认1e-6
%       timeGridTolerance      总时间整除控制周期的容差，默认自动
%
% 输出
%   controlTrajectory
%       time、position、velocity、acceleration均为固定周期数据；
%       另外提供q、dq、ddq同义字段以及sampleTime、jointNames。
%
%   resampleReport
%       均匀性、动态限制、碰撞、边界及综合可行性复检结果。
%
%   simulinkInput
%       qDesiredRef、dqDesiredRef、ddqDesiredRef三个timeseries，
%       可直接供From Workspace模块使用。
%
% 说明
%   每个TOPP-RA时间区间均使用位置、速度、加速度边界条件构造五次
%   Hermite多项式。q、dq、ddq由同一多项式解析求得，避免分别interp1
%   导致参考位置、速度、加速度彼此不一致。

if nargin < 4 || isempty(options)
    options = struct();
end

if nargin < 3
    obstacle = [];
end

validateattributes(toppraTrajectory, ...
    {'struct'},{'scalar'},mfilename,"toppraTrajectory",1);
validateattributes(cfg, ...
    {'struct'},{'scalar'},mfilename,"cfg",2);

requiredFields = ["time","position","velocity","acceleration"];

for fieldIndex = 1:numel(requiredFields)
    fieldName = requiredFields(fieldIndex);

    if ~isfield(toppraTrajectory,fieldName)
        error( ...
            "resample_toppra_for_control:MissingTrajectoryField", ...
            "toppraTrajectory缺少字段%s。",fieldName);
    end
end

[sourceTime,sourcePosition,sourceVelocity,sourceAcceleration, ...
    inputWasTransposed] = normalizeTrajectoryArrays(toppraTrajectory);

numberOfJoints = size(sourcePosition,2);

if isfield(cfg,"nq") && cfg.nq ~= numberOfJoints
    error( ...
        "resample_toppra_for_control:JointCountMismatch", ...
        "轨迹包含%d个关节，但cfg.nq=%d。", ...
        numberOfJoints,cfg.nq);
end

options = applyDefaults( ...
    options,cfg,obstacle,numberOfJoints,sourceTime);
validateOptions(options,numberOfJoints,obstacle);

sourceStartTime = sourceTime(1);
sourceTime = sourceTime-sourceStartTime;
sourceDuration = sourceTime(end);

numberOfIntervalsReal = sourceDuration/options.sampleTime;
numberOfIntervals = round(numberOfIntervalsReal);
timeAlignmentError = abs( ...
    sourceDuration-numberOfIntervals*options.sampleTime);

if numberOfIntervals < 1 || ...
        timeAlignmentError > options.timeGridTolerance
    error( ...
        "resample_toppra_for_control:TimeNotOnControlGrid", ...
        "TOPP-RA总时间%.12g s不能被控制周期%.12g s整除。请令desiredTime为控制周期的整数倍，或修改options.sampleTime。当前最近网格终点为%.12g s，偏差%.3e s。", ...
        sourceDuration, ...
        options.sampleTime, ...
        numberOfIntervals*options.sampleTime, ...
        timeAlignmentError);
end

uniformTime = ...
    (0:numberOfIntervals).'*options.sampleTime;

% 消除TOPP求解及整体时间缩放产生的机器精度终点残差。
uniformTime(end) = sourceDuration;

% 如果源轨迹已经位于目标控制时间网格上，则直接复用源数据。
% trajectory_time_parameterization_bspline本身已经输出固定周期轨迹，
% 不应再进行一次Hermite重建。
sourceGridReused = ...
    numel(sourceTime) == numel(uniformTime) && ...
    max(abs(sourceTime-uniformTime)) <= ...
        options.timeGridTolerance;

if sourceGridReused
    uniformPosition = sourcePosition;
    uniformVelocity = sourceVelocity;
    uniformAcceleration = sourceAcceleration;
else
    [uniformPosition,uniformVelocity,uniformAcceleration] = ...
        evaluatePiecewiseQuinticHermite( ...
            sourceTime, ...
            sourcePosition, ...
            sourceVelocity, ...
            sourceAcceleration, ...
            uniformTime);
end
% 严格保留原轨迹的端点数据。
uniformPosition(1,:) = sourcePosition(1,:);
uniformPosition(end,:) = sourcePosition(end,:);
uniformVelocity(1,:) = sourceVelocity(1,:);
uniformVelocity(end,:) = sourceVelocity(end,:);
uniformAcceleration(1,:) = sourceAcceleration(1,:);
uniformAcceleration(end,:) = sourceAcceleration(end,:);

jointNames = resolveJointNames( ...
    toppraTrajectory,cfg,numberOfJoints);

controlTrajectory = struct();
controlTrajectory.time = uniformTime;
controlTrajectory.position = uniformPosition;
controlTrajectory.velocity = uniformVelocity;
controlTrajectory.acceleration = uniformAcceleration;
controlTrajectory.q = uniformPosition;
controlTrajectory.dq = uniformVelocity;
controlTrajectory.ddq = uniformAcceleration;
controlTrajectory.sampleTime = options.sampleTime;
controlTrajectory.actualTime = sourceDuration;
controlTrajectory.isUniformTime = isUniformTimeVector( ...
    uniformTime,options.sampleTime,options.timeGridTolerance);
controlTrajectory.jointNames = jointNames;
controlTrajectory.source = ...
    "uniform control resampling of parameterized trajectory";

qDesiredRef = timeseries(uniformPosition,uniformTime);
qDesiredRef.Name = 'qDesiredRef';

dqDesiredRef = timeseries(uniformVelocity,uniformTime);
dqDesiredRef.Name = 'dqDesiredRef';

ddqDesiredRef = timeseries(uniformAcceleration,uniformTime);
ddqDesiredRef.Name = 'ddqDesiredRef';

simulinkInput = struct();
simulinkInput.qDesiredRef = qDesiredRef;
simulinkInput.dqDesiredRef = dqDesiredRef;
simulinkInput.ddqDesiredRef = ddqDesiredRef;

resampleReport = evaluateResampledTrajectory( ...
    controlTrajectory, ...
    sourcePosition, ...
    sourceVelocity, ...
    cfg, ...
    obstacle, ...
    options);

resampleReport.sourceSampleCount = numel(sourceTime);
resampleReport.controlSampleCount = numel(uniformTime);
resampleReport.sourceStartTime = sourceStartTime;
resampleReport.sourceDuration = sourceDuration;
resampleReport.requestedSampleTime = options.sampleTime;
resampleReport.timeAlignmentError = timeAlignmentError;
resampleReport.inputWasTransposed = inputWasTransposed;
resampleReport.sourceGridReused = sourceGridReused;

if sourceGridReused
    resampleReport.interpolationMethod = ...
        "exact source-grid reuse";
else
    resampleReport.interpolationMethod = ...
        "piecewise quintic Hermite using q, dq and ddq";
end

if options.failOnInvalid && ~resampleReport.isFeasible
    error( ...
        "resample_toppra_for_control:ValidationFailed", ...
        "%s",resampleReport.validationMessage);
end

if options.saveOutput
    outputFile = char(options.outputFile);
    outputDirectory = fileparts(outputFile);

    if ~isempty(outputDirectory) && ~isfolder(outputDirectory)
        error( ...
            "resample_toppra_for_control:OutputDirectoryMissing", ...
            "输出目录不存在：%s",outputDirectory);
    end

    referenceMatrix = [ ...
        uniformTime, ...
        uniformPosition, ...
        uniformVelocity, ...
        uniformAcceleration];

    referenceColumnNames = [ ...
        "time", ...
        "q_"+jointNames, ...
        "dq_"+jointNames, ...
        "ddq_"+jointNames];

    metadata = struct();
    metadata.units = struct( ...
        "time","s", ...
        "position","rad", ...
        "velocity","rad/s", ...
        "acceleration","rad/s^2");
    metadata.generatedBy = mfilename;
    metadata.generatedAt = string(datetime("now"));
    metadata.sourceTrajectory = ...
        "parameterized_trajectory";

    resampleReport.outputFile = string(outputFile);

    save( ...
        outputFile, ...
        "controlTrajectory", ...
        "resampleReport", ...
        "qDesiredRef", ...
        "dqDesiredRef", ...
        "ddqDesiredRef", ...
        "referenceMatrix", ...
        "referenceColumnNames", ...
        "metadata");

else
    resampleReport.outputFile = "";
end

fprintf( ...
    "\n------------ 均匀控制轨迹输出 ------------\n");
fprintf("控制周期：%.6f s（%.2f Hz）\n", ...
    options.sampleTime,1/options.sampleTime);
fprintf("轨迹总时间：%.6f s\n",sourceDuration);
fprintf("原时间参数化点数：%d\n",numel(sourceTime));
fprintf("均匀控制点数：%d\n",numel(uniformTime));
fprintf("时间采样是否均匀：%d\n", ...
    controlTrajectory.isUniformTime);
fprintf("最大速度限制占比：%.4f\n", ...
    resampleReport.maximumVelocityRatio);
fprintf("最大加速度限制占比：%.4f\n", ...
    resampleReport.maximumAccelerationRatio);
fprintf("关节位置限制：%d\n", ...
    resampleReport.positionFeasible);
fprintf("碰撞复检：%d\n", ...
    resampleReport.collisionFree);
fprintf("起终点边界条件：%d\n", ...
    resampleReport.boundaryConditionsSatisfied);
fprintf("最终均匀轨迹综合可行：%d\n", ...
    resampleReport.isFeasible);

if options.saveOutput
    fprintf("控制参考数据：%s\n",char(options.outputFile));
end

fprintf("------------------------------------------\n");

end


function [time,position,velocity,acceleration,inputWasTransposed] = ...
    normalizeTrajectoryArrays(trajectory)

time = trajectory.time(:);
position = trajectory.position;
velocity = trajectory.velocity;
acceleration = trajectory.acceleration;

validateattributes(time, ...
    {'numeric'},{'vector','real','finite','nonempty'}, ...
    mfilename,"toppraTrajectory.time");
validateattributes(position, ...
    {'numeric'},{'2d','real','finite','nonempty'}, ...
    mfilename,"toppraTrajectory.position");
validateattributes(velocity, ...
    {'numeric'},{'2d','real','finite','nonempty'}, ...
    mfilename,"toppraTrajectory.velocity");
validateattributes(acceleration, ...
    {'numeric'},{'2d','real','finite','nonempty'}, ...
    mfilename,"toppraTrajectory.acceleration");

inputWasTransposed = false;

if size(position,1) ~= numel(time) && ...
        size(position,2) == numel(time)
    position = position.';
    velocity = velocity.';
    acceleration = acceleration.';
    inputWasTransposed = true;
end

expectedSize = size(position);

if expectedSize(1) ~= numel(time) || ...
        ~isequal(size(velocity),expectedSize) || ...
        ~isequal(size(acceleration),expectedSize)
    error( ...
        "resample_toppra_for_control:TrajectorySizeMismatch", ...
        "time长度必须等于position、velocity、acceleration的行数，且三个数据矩阵尺寸必须完全一致。");
end

if numel(time) < 2 || any(diff(time) <= 0)
    error( ...
        "resample_toppra_for_control:InvalidTime", ...
        "TOPP-RA时间必须包含至少两个点并严格递增。");
end

end


function options = applyDefaults( ...
    options,cfg,obstacle,numberOfJoints,sourceTime)

if ~isfield(options,"sampleTime") || isempty(options.sampleTime)
    if isfield(cfg,"controlPeriod")
        options.sampleTime = cfg.controlPeriod;
    else
        options.sampleTime = 0.01;
    end
end

if ~isfield(options,"outputFile") || isempty(options.outputFile)
    options.outputFile = fullfile( ...
        pwd,"aubo_i5_toppra_control_reference.mat");
end

if ~isfield(options,"saveOutput") || isempty(options.saveOutput)
    options.saveOutput = true;
end

if ~isfield(options,"checkCollision") || ...
        isempty(options.checkCollision)
    options.checkCollision = ~isempty(obstacle);
end

if ~isfield(options,"collisionTimeBudget") || ...
        isempty(options.collisionTimeBudget)
    options.collisionTimeBudget = Inf;
end

if ~isfield(options,"failOnInvalid") || ...
        isempty(options.failOnInvalid)
    options.failOnInvalid = true;
end

if ~isfield(options,"velocityLimits") || ...
        isempty(options.velocityLimits)
    if isfield(cfg,"qdPlanMax")
        options.velocityLimits = cfg.qdPlanMax;
    elseif isfield(cfg,"qdMax")
        options.velocityLimits = cfg.qdMax;
    else
        options.velocityLimits = inf(1,numberOfJoints);
    end
end

if ~isfield(options,"accelerationLimits") || ...
        isempty(options.accelerationLimits)
    if isfield(cfg,"qddSoftMax")
        options.accelerationLimits = cfg.qddSoftMax;
    else
        options.accelerationLimits = inf(1,numberOfJoints);
    end
end

if ~isfield(options,"positionLowerLimits") || ...
        isempty(options.positionLowerLimits)
    if isfield(cfg,"qPlanMin")
        options.positionLowerLimits = cfg.qPlanMin;
    elseif isfield(cfg,"qMin")
        options.positionLowerLimits = cfg.qMin;
    else
        options.positionLowerLimits = ...
            -inf(1,numberOfJoints);
    end
end

if ~isfield(options,"positionUpperLimits") || ...
        isempty(options.positionUpperLimits)
    if isfield(cfg,"qPlanMax")
        options.positionUpperLimits = cfg.qPlanMax;
    elseif isfield(cfg,"qMax")
        options.positionUpperLimits = cfg.qMax;
    else
        options.positionUpperLimits = ...
            inf(1,numberOfJoints);
    end
end

if ~isfield(options,"feasibilityTolerance") || ...
        isempty(options.feasibilityTolerance)
    options.feasibilityTolerance = 5e-3;
end

if ~isfield(options,"boundaryTolerance") || ...
        isempty(options.boundaryTolerance)
    options.boundaryTolerance = 1e-6;
end

if ~isfield(options,"timeGridTolerance") || ...
        isempty(options.timeGridTolerance)
    options.timeGridTolerance = max( ...
        1e-10,1e-8*max(sourceTime(end)-sourceTime(1),1));
end

options.velocityLimits = expandPerJoint( ...
    options.velocityLimits,numberOfJoints);
options.accelerationLimits = expandPerJoint( ...
    options.accelerationLimits,numberOfJoints);
options.positionLowerLimits = expandPerJoint( ...
    options.positionLowerLimits,numberOfJoints);
options.positionUpperLimits = expandPerJoint( ...
    options.positionUpperLimits,numberOfJoints);

end


function validateOptions(options,numberOfJoints,obstacle)

validateattributes(options.sampleTime, ...
    {'numeric'},{'scalar','real','finite','positive'}, ...
    mfilename,"options.sampleTime");
validateattributes(options.velocityLimits, ...
    {'numeric'},{'vector','real','positive'}, ...
    mfilename,"options.velocityLimits");
validateattributes(options.accelerationLimits, ...
    {'numeric'},{'vector','real','positive'}, ...
    mfilename,"options.accelerationLimits");
validateattributes(options.positionLowerLimits, ...
    {'numeric'},{'vector','real'}, ...
    mfilename,"options.positionLowerLimits");
validateattributes(options.positionUpperLimits, ...
    {'numeric'},{'vector','real'}, ...
    mfilename,"options.positionUpperLimits");
validateattributes(options.feasibilityTolerance, ...
    {'numeric'},{'scalar','real','finite','nonnegative'}, ...
    mfilename,"options.feasibilityTolerance");
validateattributes(options.boundaryTolerance, ...
    {'numeric'},{'scalar','real','finite','nonnegative'}, ...
    mfilename,"options.boundaryTolerance");
validateattributes(options.timeGridTolerance, ...
    {'numeric'},{'scalar','real','finite','nonnegative'}, ...
    mfilename,"options.timeGridTolerance");
validateattributes(options.collisionTimeBudget, ...
    {'numeric'},{'scalar','real','positive'}, ...
    mfilename,"options.collisionTimeBudget");

logicalOptions = ["saveOutput","checkCollision","failOnInvalid"];

for optionIndex = 1:numel(logicalOptions)
    optionName = logicalOptions(optionIndex);

    if ~(islogical(options.(optionName)) && ...
            isscalar(options.(optionName)))
        error( ...
            "resample_toppra_for_control:InvalidLogicalOption", ...
            "options.%s必须是逻辑标量。",optionName);
    end
end

if numel(options.velocityLimits) ~= numberOfJoints || ...
        numel(options.accelerationLimits) ~= numberOfJoints || ...
        numel(options.positionLowerLimits) ~= numberOfJoints || ...
        numel(options.positionUpperLimits) ~= numberOfJoints
    error( ...
        "resample_toppra_for_control:LimitDimensionMismatch", ...
        "所有关节限制必须是标量或包含%d个元素。",numberOfJoints);
end

if any(options.positionLowerLimits >= ...
        options.positionUpperLimits)
    error( ...
        "resample_toppra_for_control:InvalidPositionLimits", ...
        "每个关节的位置下限必须严格小于上限。");
end

if options.checkCollision && isempty(obstacle)
    error( ...
        "resample_toppra_for_control:MissingObstacle", ...
        "启用碰撞复检时必须输入obstacle。");
end

end


function value = expandPerJoint(value,numberOfJoints)

value = value(:).';

if isscalar(value)
    value = repmat(value,1,numberOfJoints);
end

end


function jointNames = resolveJointNames( ...
    trajectory,cfg,numberOfJoints)

if isfield(trajectory,"jointNames") && ...
        numel(trajectory.jointNames) == numberOfJoints
    jointNames = string(trajectory.jointNames(:)).';
elseif isfield(cfg,"jointNames") && ...
        numel(cfg.jointNames) == numberOfJoints
    jointNames = string(cfg.jointNames(:)).';
else
    jointNames = "joint_"+string(1:numberOfJoints);
end

end


function [position,velocity,acceleration] = ...
    evaluatePiecewiseQuinticHermite( ...
        sourceTime,sourcePosition,sourceVelocity, ...
        sourceAcceleration,queryTime)

numberOfQueries = numel(queryTime);
numberOfJoints = size(sourcePosition,2);

position = zeros(numberOfQueries,numberOfJoints);
velocity = zeros(numberOfQueries,numberOfJoints);
acceleration = zeros(numberOfQueries,numberOfJoints);
queryAssigned = false(numberOfQueries,1);

for segmentIndex = 1:numel(sourceTime)-1
    time0 = sourceTime(segmentIndex);
    time1 = sourceTime(segmentIndex+1);
    duration = time1-time0;

    if segmentIndex < numel(sourceTime)-1
        queryMask = queryTime >= time0 & queryTime < time1;
    else
        queryMask = queryTime >= time0 & queryTime <= time1;
    end

    if ~any(queryMask)
        continue;
    end

    normalizedTime = (queryTime(queryMask)-time0)/duration;

    q0 = sourcePosition(segmentIndex,:);
    q1 = sourcePosition(segmentIndex+1,:);
    v0 = sourceVelocity(segmentIndex,:);
    v1 = sourceVelocity(segmentIndex+1,:);
    a0 = sourceAcceleration(segmentIndex,:);
    a1 = sourceAcceleration(segmentIndex+1,:);

    deltaQ = q1-q0;
    scaledV0 = duration*v0;
    scaledV1 = duration*v1;
    scaledA0 = duration^2*a0;
    scaledA1 = duration^2*a1;

    coefficient0 = q0;
    coefficient1 = scaledV0;
    coefficient2 = 0.5*scaledA0;
    coefficient3 = ...
        10*deltaQ-6*scaledV0-4*scaledV1- ...
        1.5*scaledA0+0.5*scaledA1;
    coefficient4 = ...
        -15*deltaQ+8*scaledV0+7*scaledV1+ ...
        1.5*scaledA0-scaledA1;
    coefficient5 = ...
        6*deltaQ-3*scaledV0-3*scaledV1- ...
        0.5*scaledA0+0.5*scaledA1;

    u = normalizedTime;
    u2 = u.^2;
    u3 = u.^3;
    u4 = u.^4;
    u5 = u.^5;

    position(queryMask,:) = ...
        coefficient0 + ...
        u*coefficient1 + ...
        u2*coefficient2 + ...
        u3*coefficient3 + ...
        u4*coefficient4 + ...
        u5*coefficient5;

    velocity(queryMask,:) = ( ...
        coefficient1 + ...
        2*u*coefficient2 + ...
        3*u2*coefficient3 + ...
        4*u3*coefficient4 + ...
        5*u4*coefficient5)/duration;

    acceleration(queryMask,:) = ( ...
        2*coefficient2 + ...
        6*u*coefficient3 + ...
        12*u2*coefficient4 + ...
        20*u3*coefficient5)/duration^2;

    queryAssigned(queryMask) = true;
end

if ~all(queryAssigned)
    error( ...
        "resample_toppra_for_control:InterpolationCoverageFailure", ...
        "部分均匀采样时刻未落入TOPP-RA时间范围。");
end

end


function report = evaluateResampledTrajectory( ...
    trajectory,sourcePosition,sourceVelocity, ...
    cfg,obstacle,options)

maximumVelocityPerJoint = ...
    max(abs(trajectory.velocity),[],1);
maximumAccelerationPerJoint = ...
    max(abs(trajectory.acceleration),[],1);

velocityRatioPerJoint = ...
    maximumVelocityPerJoint ./ options.velocityLimits;
accelerationRatioPerJoint = ...
    maximumAccelerationPerJoint ./ options.accelerationLimits;

maximumVelocityRatio = max(velocityRatioPerJoint);
maximumAccelerationRatio = max(accelerationRatioPerJoint);

positionLowerMarginPerJoint = min( ...
    trajectory.position-options.positionLowerLimits,[],1);
positionUpperMarginPerJoint = min( ...
    options.positionUpperLimits-trajectory.position,[],1);

positionFeasible = ...
    all(positionLowerMarginPerJoint >= -options.boundaryTolerance) && ...
    all(positionUpperMarginPerJoint >= -options.boundaryTolerance);

velocityFeasible = ...
    maximumVelocityRatio <= 1+options.feasibilityTolerance;
accelerationFeasible = ...
    maximumAccelerationRatio <= 1+options.feasibilityTolerance;

startPositionError = max(abs( ...
    trajectory.position(1,:)-sourcePosition(1,:)));
goalPositionError = max(abs( ...
    trajectory.position(end,:)-sourcePosition(end,:)));
startVelocityError = max(abs( ...
    trajectory.velocity(1,:)-sourceVelocity(1,:)));
goalVelocityError = max(abs( ...
    trajectory.velocity(end,:)-sourceVelocity(end,:)));
startVelocityMagnitude = max(abs(trajectory.velocity(1,:)));
goalVelocityMagnitude = max(abs(trajectory.velocity(end,:)));

boundaryConditionsSatisfied = ...
    startPositionError <= options.boundaryTolerance && ...
    goalPositionError <= options.boundaryTolerance && ...
    startVelocityError <= options.boundaryTolerance && ...
    goalVelocityError <= options.boundaryTolerance && ...
    startVelocityMagnitude <= options.boundaryTolerance && ...
    goalVelocityMagnitude <= options.boundaryTolerance;

collisionFree = true;
collisionReport = struct("reason","collision_check_disabled");

if options.checkCollision
    [collisionFree,collisionReport] = ...
        RRT_ValidatePath( ...
            trajectory.position,obstacle, ...
            options.collisionTimeBudget);
end

uniformTime = isUniformTimeVector( ...
    trajectory.time, ...
    options.sampleTime, ...
    options.timeGridTolerance);

isFeasible = ...
    uniformTime && ...
    positionFeasible && ...
    velocityFeasible && ...
    accelerationFeasible && ...
    collisionFree && ...
    boundaryConditionsSatisfied;

report = struct();
report.isUniformTime = uniformTime;
report.positionFeasible = positionFeasible;
report.velocityFeasible = velocityFeasible;
report.accelerationFeasible = accelerationFeasible;
report.collisionFree = collisionFree;
report.boundaryConditionsSatisfied = ...
    boundaryConditionsSatisfied;
report.isFeasible = isFeasible;
report.maximumVelocityPerJoint = ...
    maximumVelocityPerJoint;
report.maximumAccelerationPerJoint = ...
    maximumAccelerationPerJoint;
report.velocityRatioPerJoint = velocityRatioPerJoint;
report.accelerationRatioPerJoint = ...
    accelerationRatioPerJoint;
report.maximumVelocityRatio = maximumVelocityRatio;
report.maximumAccelerationRatio = ...
    maximumAccelerationRatio;
report.positionLowerMarginPerJoint = ...
    positionLowerMarginPerJoint;
report.positionUpperMarginPerJoint = ...
    positionUpperMarginPerJoint;
report.collisionReport = collisionReport;
report.startPositionError = startPositionError;
report.goalPositionError = goalPositionError;
report.startVelocityError = startVelocityError;
report.goalVelocityError = goalVelocityError;
report.startVelocityMagnitude = startVelocityMagnitude;
report.goalVelocityMagnitude = goalVelocityMagnitude;

if isfield(cfg,"nq")
    report.configurationJointCount = cfg.nq;
else
    report.configurationJointCount = ...
        size(trajectory.position,2);
end

if isFeasible
    report.validationMessage = ...
        "均匀控制轨迹通过时间、位置、速度、加速度、碰撞和边界复检。";
else
    report.validationMessage = sprintf( ...
        "均匀控制轨迹复检失败：uniform=%d, position=%d, velocity=%d, acceleration=%d, collision=%d, boundary=%d。", ...
        uniformTime, ...
        positionFeasible, ...
        velocityFeasible, ...
        accelerationFeasible, ...
        collisionFree, ...
        boundaryConditionsSatisfied);
end

end


function result = isUniformTimeVector( ...
    time,expectedSampleTime,tolerance)

timeStep = diff(time);
result = ...
    ~isempty(timeStep) && ...
    max(abs(timeStep-expectedSampleTime)) <= tolerance;

end
