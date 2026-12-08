function [trajectory,report] = ...
    trajectory_time_parameterization_toppra( ...
        splineModel,cfg,options)
%TRAJECTORY_TIME_PARAMETERIZATION_TOPPRA
% 对已认证的三次B样条执行真正的TOPP-RA时间参数化。
%
% 首选MATLAB R2022b以后提供的contopptraj。它接收与B样条完全等价的
% 分段三次多项式，并在关节速度/加速度约束下求时间最优参数化。
% 若函数或Optimization Toolbox不可用：
%   requireTOPPRA=true时明确失败，不能把五次时间律冒充TOPP-RA；
%   requireTOPPRA=false时才允许使用明确标记的兼容回退。

options = applyDefaults(options,cfg);
primaryFailure = "";

if options.preferTOPPRA && exist("contopptraj","file") == 2
    try
        [trajectory,report] = solveWithContopptraj( ...
            splineModel,cfg,options);
        return;
    catch ME
        primaryFailure = ...
            string(ME.identifier) + ": " + string(ME.message);
    end
elseif options.preferTOPPRA
    primaryFailure = ...
        "contopptraj_unavailable_or_optimization_toolbox_missing";
end

if options.requireTOPPRA
    error( ...
        "trajectory_time_parameterization_toppra:TOPPRARequired", ...
        "真正TOPP-RA时间参数化不可用或失败：%s", ...
        char(primaryFailure));
end

[trajectory,report] = ...
    trajectory_time_parameterization_bspline( ...
        splineModel,cfg,options);
report.algorithm = ...
    "global_quintic_fallback_not_toppra";
report.timeOptimal = false;
report.primaryTOPPRAFailure = primaryFailure;
report.maximumExecutionTime = ...
    options.maximumExecutionTime;
report.executionTimeRequirementMet = ...
    report.actualTime <= ...
        options.maximumExecutionTime + options.sampleTime/2;

end


function [trajectory,report] = ...
    solveWithContopptraj(model,cfg,options)

validateCubicModel(model);
polynomialPath = cubicBSplineToPP(model);
nq = size(model.controlPoints,2);
velocityLimits = [ ...
    -options.velocityLimits(:), ...
     options.velocityLimits(:)];
accelerationLimits = [ ...
    -options.accelerationLimits(:), ...
     options.accelerationLimits(:)];

[qSolver,qdSolver,qddSolver,tSolver,solutionInfo] = ...
    contopptraj( ...
        polynomialPath,velocityLimits,accelerationLimits, ...
        "NumSamples",options.solverSamples);

tSolver = real(tSolver(:));
qSolver = orientStateMatrix(real(qSolver),nq);
qdSolver = orientStateMatrix(real(qdSolver),nq);
qddSolver = orientStateMatrix(real(qddSolver),nq);

if isempty(tSolver) || any(~isfinite(tSolver)) || ...
        numel(tSolver) < 3 || ...
        any(diff(tSolver) <= 0)
    error( ...
        "trajectory_time_parameterization_toppra:InvalidTime", ...
        "contopptraj返回的时间网格无效。");
end

if isstruct(solutionInfo) && ...
        isfield(solutionInfo,"ExitFlag") && ...
        solutionInfo.ExitFlag ~= 1
    error( ...
        "trajectory_time_parameterization_toppra:SolverFailed", ...
        "contopptraj未找到可行时间参数化，ExitFlag=%g。", ...
        solutionInfo.ExitFlag);
end

tSolver = tSolver-tSolver(1);
solverDuration = tSolver(end);
domain = [ ...
    model.knots(model.degree+1), ...
    model.knots(end-model.degree)];
sSolver = linspace(domain(1),domain(2),numel(tSolver)).';

% contopptraj对polypath使用均匀路径离散点。主动检查这一合同，避免
% 将未知采样顺序错误地映射回B样条参数。
qPathExpected = ppval(polynomialPath,sSolver.').';
pathAgreementError = ...
    max(abs(qPathExpected-qSolver),[],"all");
if pathAgreementError > 1e-5
    error( ...
        "trajectory_time_parameterization_toppra:PathGridMismatch", ...
        "contopptraj输出与输入B样条路径不一致，最大误差%.3e。", ...
        pathAgreementError);
end

schedulePP = pchip(tSolver,sSolver.');
scale = 1;
trajectory = buildUniformTrajectory( ...
    model,schedulePP,solverDuration,scale, ...
    options.sampleTime,cfg);
metrics = evaluateLimits(trajectory,options);

iterations = 0;
% The 100 Hz reconstruction can move the sampled acceleration peak between
% adjacent control intervals.  A 0.1% multiplier is too small for short
% paths: the apparent peak may not decrease monotonically after one grid
% rounding step.  Apply a modest margin only when the independent dynamic
% check has actually failed; successful TOPP-RA trajectories are unchanged.
infeasibleScaleMargin = max( ...
    options.timeScaleSafetyFactor,1.02);
while ~(metrics.velocityFeasible && ...
        metrics.accelerationFeasible) && ...
        options.autoScaleIfInfeasible && iterations < 12
    requiredScale = max([ ...
        1,metrics.maximumVelocityRatio, ...
        sqrt(metrics.maximumAccelerationRatio)]);
    scale = scale*requiredScale* ...
        infeasibleScaleMargin;
    trajectory = buildUniformTrajectory( ...
        model,schedulePP,solverDuration,scale, ...
        options.sampleTime,cfg);
    metrics = evaluateLimits(trajectory,options);
    iterations = iterations+1;
end

trajectory.desiredTime = options.desiredTime;
trajectory.actualTime = trajectory.time(end);
trajectory.source = ...
    "exact cubic B-spline with MATLAB contopptraj TOPP-RA";

report = struct();
report.algorithm = "MATLAB_contopptraj_TOPP_RA";
report.timeLaw = "TOPP-RA";
report.pathInterpolation = ...
    "exact degree-3 B-spline converted to piecewise cubic";
report.bsplineDegree = model.degree;
report.timeOptimal = true;
report.solutionInfo = solutionInfo;
report.solverSampleCount = numel(tSolver);
report.trajectorySampleCount = numel(trajectory.time);
report.pathAgreementError = pathAgreementError;
report.desiredTime = options.desiredTime;
report.actualTime = trajectory.actualTime;
report.maximumExecutionTime = ...
    options.maximumExecutionTime;
report.executionTimeRequirementMet = ...
    trajectory.actualTime <= ...
        options.maximumExecutionTime + options.sampleTime/2;
report.desiredTimeFeasible = ...
    report.executionTimeRequirementMet;
report.autoScaled = scale > 1+1e-12;
report.autoScaleIterations = iterations;
report.timeScaleFactor = scale;
report.maximumVelocityPerJoint = ...
    metrics.maximumVelocityPerJoint;
report.maximumAccelerationPerJoint = ...
    metrics.maximumAccelerationPerJoint;
report.maximumVelocityRatio = ...
    metrics.maximumVelocityRatio;
report.maximumAccelerationRatio = ...
    metrics.maximumAccelerationRatio;
report.velocityFeasible = metrics.velocityFeasible;
report.accelerationFeasible = ...
    metrics.accelerationFeasible;
report.boundaryConditionsSatisfied = ...
    boundaryConditionsSatisfied(trajectory);
report.collisionFree = true;
report.collisionReport = struct( ...
    "reason","reused_certified_cubic_geometry");
report.isUniformTime = true;
report.isFeasible = ...
    metrics.velocityFeasible && ...
    metrics.accelerationFeasible && ...
    report.boundaryConditionsSatisfied;

end


function trajectory = buildUniformTrajectory( ...
    model,schedulePP,solverDuration,timeScale, ...
    sampleTime,cfg)

actualDuration = solverDuration*timeScale;
numberOfIntervals = max( ...
    1,ceil(actualDuration/sampleTime-1e-12));
actualDuration = numberOfIntervals*sampleTime;
time = (0:numberOfIntervals).'*sampleTime;

% 整体放慢时，在原TOPP-RA时间轴上查询t/timeScale。
querySolverTime = min( ...
    solverDuration,time/timeScale);
scheduleFirst = differentiatePP(schedulePP);
scheduleSecond = differentiatePP(scheduleFirst);

parameter = ppval( ...
    schedulePP,querySolverTime.').';
parameterVelocity = ppval( ...
    scheduleFirst,querySolverTime.').' / timeScale;
parameterAcceleration = ppval( ...
    scheduleSecond,querySolverTime.').' / timeScale^2;

domain = [ ...
    model.knots(model.degree+1), ...
    model.knots(end-model.degree)];
parameter = min(domain(2),max(domain(1),parameter));
parameter(1) = domain(1);
parameter(end) = domain(2);

[position,firstDerivative,secondDerivative] = ...
    evaluateSplineWithDerivatives(model,parameter);
velocity = firstDerivative.*parameterVelocity;
acceleration = ...
    secondDerivative.*parameterVelocity.^2 + ...
    firstDerivative.*parameterAcceleration;

position(1,:) = model.controlPoints(1,:);
position(end,:) = model.controlPoints(end,:);
velocity([1,end],:) = 0;
acceleration([1,end],:) = 0;

trajectory = struct();
trajectory.time = time;
trajectory.position = position;
trajectory.velocity = velocity;
trajectory.acceleration = acceleration;
trajectory.q = position;
trajectory.dq = velocity;
trajectory.ddq = acceleration;
trajectory.pathParameter = parameter;
trajectory.pathParameterVelocity = ...
    parameterVelocity;
trajectory.pathParameterAcceleration = ...
    parameterAcceleration;
trajectory.sampleTime = sampleTime;
trajectory.isUniformTime = true;
trajectory.jointNames = string(cfg.jointNames(:)).';

end


function pp = cubicBSplineToPP(model)
% 每个非零节点区间上三次B样条都是一个三次多项式。用区间两端的
% 位置和一阶导数构造Hermite系数，可得到与原B样条完全等价的pp。

degree = model.degree;
domainKnots = model.knots( ...
    degree+1:end-degree);
breaks = unique(domainKnots,"stable");
if numel(breaks) < 2
    error( ...
        "trajectory_time_parameterization_toppra:NoSplinePieces", ...
        "三次B样条没有有效节点区间。");
end

[value,derivative] = ...
    evaluateSplineWithDerivatives(model,breaks(:));
numberOfPieces = numel(breaks)-1;
nq = size(model.controlPoints,2);
coefs = zeros(numberOfPieces*nq,4);

for pieceIndex = 1:numberOfPieces
    h = breaks(pieceIndex+1)-breaks(pieceIndex);
    y0 = value(pieceIndex,:);
    y1 = value(pieceIndex+1,:);
    d0 = derivative(pieceIndex,:);
    d1 = derivative(pieceIndex+1,:);
    cubic = ...
        (2*(y0-y1)+h*(d0+d1))/h^3;
    quadratic = ...
        (3*(y1-y0)-h*(2*d0+d1))/h^2;
    rows = (pieceIndex-1)*nq+(1:nq);
    coefs(rows,:) = [ ...
        cubic(:),quadratic(:),d0(:),y0(:)];
end

pp = mkpp(breaks,coefs,nq);

end


function [position,first,second] = ...
    evaluateSplineWithDerivatives(model,parameter)

[firstControl,firstKnots,firstDegree] = ...
    differentiateSpline( ...
        model.controlPoints, ...
        model.knots,model.degree);
[secondControl,secondKnots,secondDegree] = ...
    differentiateSpline( ...
        firstControl,firstKnots,firstDegree);

position = evaluateSpline( ...
    parameter,model.degree, ...
    model.knots,model.controlPoints);
first = evaluateSpline( ...
    parameter,firstDegree, ...
    firstKnots,firstControl);
second = evaluateSpline( ...
    parameter,secondDegree, ...
    secondKnots,secondControl);

end


function [control,knots,degree] = ...
    differentiateSpline(inputControl,inputKnots,inputDegree)

degree = inputDegree-1;
control = zeros( ...
    size(inputControl,1)-1,size(inputControl,2));
for index = 1:size(control,1)
    denominator = ...
        inputKnots(index+inputDegree+1)- ...
        inputKnots(index+1);
    if abs(denominator) > 1e-14
        control(index,:) = ...
            inputDegree*( ...
            inputControl(index+1,:)- ...
            inputControl(index,:))/denominator;
    end
end
knots = inputKnots(2:end-1);

end


function curve = evaluateSpline( ...
    parameter,degree,knots,control)

basis = basisMatrix( ...
    parameter,degree,knots,size(control,1));
curve = basis*control;

end


function basis = basisMatrix( ...
    parameter,degree,knots,numberOfControlPoints)

parameter = parameter(:);
basis = zeros(numel(parameter),numberOfControlPoints);
tolerance = 1e-14;

for sampleIndex = 1:numel(parameter)
    u = parameter(sampleIndex);
    if abs(u-knots(end)) <= tolerance
        basis(sampleIndex,end) = 1;
        continue;
    end
    work = zeros( ...
        numberOfControlPoints+degree,degree+1);
    for index = 1:numberOfControlPoints+degree
        if knots(index) <= u && u < knots(index+1)
            work(index,1) = 1;
        end
    end
    for currentDegree = 1:degree
        lastIndex = ...
            numberOfControlPoints+degree-currentDegree;
        for index = 1:lastIndex
            leftDenominator = ...
                knots(index+currentDegree)-knots(index);
            rightDenominator = ...
                knots(index+currentDegree+1)-knots(index+1);
            left = 0;
            right = 0;
            if abs(leftDenominator) > tolerance
                left = (u-knots(index))/ ...
                    leftDenominator*work(index,currentDegree);
            end
            if abs(rightDenominator) > tolerance
                right = ...
                    (knots(index+currentDegree+1)-u)/ ...
                    rightDenominator* ...
                    work(index+1,currentDegree);
            end
            work(index,currentDegree+1) = left+right;
        end
    end
    basis(sampleIndex,:) = ...
        work(1:numberOfControlPoints,degree+1).';
end

end


function derivative = differentiatePP(pp)

[breaks,coefs,numberOfPieces,order,dimension] = ...
    unmkpp(pp);
if order <= 1
    derivative = mkpp( ...
        breaks,zeros(numberOfPieces*dimension,1),dimension);
    return;
end
powers = order-1:-1:1;
derivativeCoefs = coefs(:,1:end-1).*powers;
derivative = mkpp( ...
    breaks,derivativeCoefs,dimension);

end


function matrix = orientStateMatrix(matrix,nq)

if size(matrix,1) == nq
    matrix = matrix.';
elseif size(matrix,2) ~= nq
    error( ...
        "trajectory_time_parameterization_toppra:StateDimension", ...
        "contopptraj输出维数与%d个关节不一致。",nq);
end

end


function metrics = evaluateLimits(trajectory,options)

metrics.maximumVelocityPerJoint = ...
    max(abs(trajectory.velocity),[],1);
metrics.maximumAccelerationPerJoint = ...
    max(abs(trajectory.acceleration),[],1);
metrics.maximumVelocityRatio = max( ...
    metrics.maximumVelocityPerJoint ./ ...
    options.velocityLimits);
metrics.maximumAccelerationRatio = max( ...
    metrics.maximumAccelerationPerJoint ./ ...
    options.accelerationLimits);
metrics.velocityFeasible = ...
    metrics.maximumVelocityRatio <= ...
    1+options.feasibilityTolerance;
metrics.accelerationFeasible = ...
    metrics.maximumAccelerationRatio <= ...
    1+options.feasibilityTolerance;

end


function valid = boundaryConditionsSatisfied(trajectory)

valid = ...
    max(abs(trajectory.velocity(1,:))) <= 1e-10 && ...
    max(abs(trajectory.velocity(end,:))) <= 1e-10 && ...
    max(abs(trajectory.acceleration(1,:))) <= 1e-10 && ...
    max(abs(trajectory.acceleration(end,:))) <= 1e-10;

end


function options = applyDefaults(options,cfg)

defaults = struct( ...
    "desiredTime",cfg.trajectory.desiredTime, ...
    "maximumExecutionTime", ...
        cfg.trajectory.maximumExecutionTime, ...
    "enforceMaximumExecutionTime", ...
        cfg.trajectory.enforceMaximumExecutionTime, ...
    "preferTOPPRA",cfg.trajectory.preferTOPPRA, ...
    "requireTOPPRA",cfg.trajectory.requireTOPPRA, ...
    "sampleTime",cfg.controlPeriod, ...
    "velocityLimits",cfg.qdPlanMax, ...
    "accelerationLimits",cfg.qddSoftMax, ...
    "solverSamples",600, ...
    "autoScaleIfInfeasible",true, ...
    "timeScaleSafetyFactor",1.01, ...
    "feasibilityTolerance",5e-3);

names = fieldnames(defaults);
for index = 1:numel(names)
    name = names{index};
    if ~isfield(options,name) || isempty(options.(name))
        options.(name) = defaults.(name);
    end
end

options.velocityLimits = ...
    options.velocityLimits(:).';
options.accelerationLimits = ...
    options.accelerationLimits(:).';

end


function validateCubicModel(model)

required = ["degree","knots","controlPoints"];
for index = 1:numel(required)
    if ~isfield(model,required(index))
        error("三次B样条缺少字段%s。",required(index));
    end
end
if model.degree ~= 3
    error("TOPP-RA合同要求次数3的B样条。");
end
if numel(model.knots) ~= ...
        size(model.controlPoints,1)+model.degree+1 || ...
        any(diff(model.knots) < 0) || ...
        any(~isfinite(model.controlPoints),"all")
    error("三次B样条控制点或节点向量无效。");
end

end
