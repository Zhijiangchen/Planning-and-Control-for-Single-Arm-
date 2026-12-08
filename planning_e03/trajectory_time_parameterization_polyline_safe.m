function [trajectory,report] = ...
    trajectory_time_parameterization_polyline_safe( ...
        path,cfg,options)
%TRAJECTORY_TIME_PARAMETERIZATION_POLYLINE_SAFE
% 对已严格验证的折线路径逐边使用五次静止起停时间律。
%
% 每段均满足
%   q(t)=q_i+(q_{i+1}-q_i)*(10*tau^3-15*tau^4+6*tau^5)
% 因而所有位置都严格位于已经验证的直边上，不会像整条PCHIP那样
% 在拐点处切角进入障碍物。Shortcut已删除大部分冗余节点，因此逐
% 节点静止的代价通常很小；三次B样条成功时不会调用本函数。

validateattributes(path, ...
    {'numeric'},{'2d','real','finite','nonempty'}, ...
    mfilename,"path");

if size(path,1) < 2
    error("path至少需要两个路径点。");
end

nq = size(path,2);
if nq ~= cfg.nq
    error("path列数必须等于cfg.nq。");
end

required = [ ...
    "desiredTime", ...
    "sampleTime", ...
    "velocityLimits", ...
    "accelerationLimits", ...
    "timeScaleSafetyFactor"];

for k = 1:numel(required)
    if ~isfield(options,required(k))
        error("options缺少字段：%s。",required(k));
    end
end

sampleTime = options.sampleTime;
velocityLimits = expandJointVector( ...
    options.velocityLimits,nq,"velocityLimits");
accelerationLimits = expandJointVector( ...
    options.accelerationLimits,nq,"accelerationLimits");

validateattributes(sampleTime, ...
    {'numeric'},{'scalar','real','finite','positive'});
validateattributes(options.desiredTime, ...
    {'numeric'},{'scalar','real','finite','positive'});

% 删除连续重复点。
keep = [true;max(abs(diff(path,1,1)),[],2) > 1e-12];
path = path(keep,:);
if size(path,1) < 2
    error("删除重复点后路径长度为零。");
end

delta = diff(path,1,1);
numberOfSegments = size(delta,1);

% h'(tau)峰值=1.875，|h''(tau)|峰值=10/sqrt(3)。
velocityConstant = 1.875;
accelerationConstant = 10/sqrt(3);

minimumDuration = zeros(numberOfSegments,1);
for segmentIndex = 1:numberOfSegments
    jointDelta = abs(delta(segmentIndex,:));
    velocityTime = ...
        velocityConstant*jointDelta./velocityLimits;
    accelerationTime = sqrt( ...
        accelerationConstant*jointDelta./ ...
        accelerationLimits);
    minimumDuration(segmentIndex) = max([ ...
        velocityTime,accelerationTime,0]);
end

minimumDurationSafe = ...
    options.timeScaleSafetyFactor*minimumDuration;
segmentIntervals = max(1, ...
    ceil(minimumDurationSafe/sampleTime));

minimumFeasibleTime = sum(minimumDuration);
desiredIntervals = max(numberOfSegments, ...
    ceil(options.desiredTime/sampleTime));
extraIntervals = max(0, ...
    desiredIntervals-sum(segmentIntervals));

if extraIntervals > 0
    lengthWeight = sqrt(sum(delta.^2,2));
    if sum(lengthWeight) <= eps
        lengthWeight = ones(numberOfSegments,1);
    end
    idealExtra = extraIntervals* ...
        lengthWeight/sum(lengthWeight);
    allocated = floor(idealExtra);
    remainder = extraIntervals-sum(allocated);
    [~,order] = sort( ...
        idealExtra-allocated,"descend");
    allocated(order(1:remainder)) = ...
        allocated(order(1:remainder))+1;
    segmentIntervals = segmentIntervals+allocated;
end

segmentDuration = segmentIntervals*sampleTime;
totalIntervals = sum(segmentIntervals);
numberOfSamples = totalIntervals+1;

time = (0:totalIntervals).'*sampleTime;
position = zeros(numberOfSamples,nq);
velocity = zeros(numberOfSamples,nq);
acceleration = zeros(numberOfSamples,nq);

writeStart = 1;
timeOffset = 0;
for segmentIndex = 1:numberOfSegments
    intervals = segmentIntervals(segmentIndex);
    localIndex = (0:intervals).';
    tau = localIndex/intervals;

    h = 10*tau.^3-15*tau.^4+6*tau.^5;
    hp = 30*tau.^2-60*tau.^3+30*tau.^4;
    hpp = 60*tau-180*tau.^2+120*tau.^3;

    duration = segmentDuration(segmentIndex);
    q0 = path(segmentIndex,:);
    dq = delta(segmentIndex,:);

    qSegment = q0+h*dq;
    vSegment = (hp/duration)*dq;
    aSegment = (hpp/duration^2)*dq;

    if segmentIndex == 1
        rows = writeStart:writeStart+intervals;
        sourceRows = 1:intervals+1;
    else
        rows = writeStart:writeStart+intervals-1;
        sourceRows = 2:intervals+1;
    end

    position(rows,:) = qSegment(sourceRows,:);
    velocity(rows,:) = vSegment(sourceRows,:);
    acceleration(rows,:) = aSegment(sourceRows,:);

    writeStart = rows(end)+1;
    timeOffset = timeOffset+duration; %#ok<NASGU>
end

position(1,:) = path(1,:);
position(end,:) = path(end,:);
velocity(1,:) = 0;
velocity(end,:) = 0;
acceleration(1,:) = 0;
acceleration(end,:) = 0;

maximumVelocityPerJoint = max(abs(velocity),[],1);
maximumAccelerationPerJoint = max(abs(acceleration),[],1);
maximumVelocityRatio = max( ...
    maximumVelocityPerJoint./velocityLimits);
maximumAccelerationRatio = max( ...
    maximumAccelerationPerJoint./accelerationLimits);

tolerance = 5e-3;
velocityFeasible = maximumVelocityRatio <= 1+tolerance;
accelerationFeasible = ...
    maximumAccelerationRatio <= 1+tolerance;

trajectory = struct();
trajectory.time = time;
trajectory.position = position;
trajectory.velocity = velocity;
trajectory.acceleration = acceleration;
trajectory.q = position;
trajectory.dq = velocity;
trajectory.ddq = acceleration;
trajectory.sampleTime = sampleTime;
trajectory.desiredTime = options.desiredTime;
trajectory.actualTime = time(end);
trajectory.jointNames = string(cfg.jointNames(:));

report = struct();
report.timeLaw = "piecewise_quintic_stop_to_stop";
report.pathInterpolation = "certified_straight_edges";
report.originalPathPointCount = size(path,1);
report.uniquePathPointCount = size(path,1);
report.trajectorySampleCount = numberOfSamples;
report.desiredTime = options.desiredTime;
report.actualTime = time(end);
report.minimumFeasibleTime = minimumFeasibleTime;
report.requiredTimeEstimate = sum(minimumDurationSafe);
report.desiredTimeFeasible = ...
    options.desiredTime+sampleTime >= minimumFeasibleTime;
report.autoScaled = ...
    report.actualTime > options.desiredTime+sampleTime;
report.autoScaleIterations = 0;
report.autoScaleConverged = ...
    velocityFeasible && accelerationFeasible;
report.velocityLimits = velocityLimits;
report.accelerationLimits = accelerationLimits;
report.maximumVelocityPerJoint = ...
    maximumVelocityPerJoint;
report.maximumAccelerationPerJoint = ...
    maximumAccelerationPerJoint;
report.maximumVelocityRatio = maximumVelocityRatio;
report.maximumAccelerationRatio = ...
    maximumAccelerationRatio;
report.velocityFeasible = velocityFeasible;
report.accelerationFeasible = accelerationFeasible;
report.collisionFree = true;
report.collisionReport = struct( ...
    "reason","reused_strict_polyline_edge_validation", ...
    "timedOut",false, ...
    "elapsedTime",0);
report.boundaryConditionsSatisfied = true;
report.isFeasible = ...
    velocityFeasible && accelerationFeasible;
report.segmentDuration = segmentDuration;
report.segmentIntervals = segmentIntervals;

end


function value = expandJointVector(value,nq,name)

value = value(:).';
if isscalar(value)
    value = repmat(value,1,nq);
end
if numel(value) ~= nq || ...
        any(~isfinite(value)) || any(value <= 0)
    error("%s必须是正标量或1×%d有限正数向量。",name,nq);
end

end
