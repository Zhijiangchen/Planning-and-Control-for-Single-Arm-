function [PSmooth,splineModel,report] = ...
    RRT_BSplineSmooth( ...
        PShort,obstacle,numberOfSamples, ...
        degree,controlPointStep,maxValidationTime,guardOptions)
%RRT_BSPLINESMOOTH 快速B样条关节路径平滑
%
% v18验证网格只负责表达曲线形状，真正的1°安全分辨率统一由
% RRT_ValidatePath在相邻样本间自适应插值。这样不会先把曲线固定
% 过采样，再逐点调用昂贵的机器人碰撞后端。

if nargin < 3 || isempty(numberOfSamples)
    numberOfSamples = 300;
end
if nargin < 4 || isempty(degree)
    degree = 3;
end
if nargin < 5 || isempty(controlPointStep)
    controlPointStep = deg2rad(10);
end
if nargin < 6 || isempty(maxValidationTime)
    maxValidationTime = Inf;
end
if nargin < 7 || isempty(guardOptions)
    guardOptions = struct();
end
if ~isfield(guardOptions,"maximumLengthRatio")
    guardOptions.maximumLengthRatio = 1.05;
end
if ~isfield(guardOptions,"nonlocalRepeatTolerance")
    guardOptions.nonlocalRepeatTolerance = 0.0025;
end

if size(PShort,1) < 2
    error("PShort至少必须包含起点和终点。");
end
if size(PShort,2) ~= obstacle.nq
    error("PShort列数必须等于机械臂自由度。");
end
if any(~isfinite(PShort(:)))
    error("PShort包含NaN或Inf。");
end
if ~ismember(degree,[3,5])
    error("degree只能选择3或5。");
end
validateattributes(numberOfSamples, ...
    {'numeric'},{'scalar','real','finite','integer','>=',2}, ...
    mfilename,"numberOfSamples");
validateattributes(maxValidationTime, ...
    {'numeric'},{'scalar','real','positive'}, ...
    mfilename,"maxValidationTime");

nq = size(PShort,2);
controlPointStep = expandPositiveStep( ...
    controlPointStep,nq,"controlPointStep");

degree = double(degree);
order = degree+1;

PControl = densifyPathLocal( ...
    PShort,controlPointStep);

if size(PControl,1) < order
    PControl = resamplePolylineLocal(PControl,order);
end

numberOfControlPoints = size(PControl,1);
numberOfInternalKnots = ...
    numberOfControlPoints-degree-1;

if numberOfInternalKnots > 0
    % 用加权弦长而非控制点序号构造节点。长边不再和短边占相同参数
    % 区间，可显著降低局部参数导数峰值，也避免控制点聚集处卷绕。
    controlDelta = diff(PControl,1,1);
    controlSegmentLength = sqrt(sum( ...
        controlDelta.^2.*obstacle.Weight(:).',2));
    controlParameter = [0;cumsum(controlSegmentLength)];
    if controlParameter(end) <= eps
        controlParameter = linspace( ...
            0,1,numberOfControlPoints).';
    else
        controlParameter = ...
            controlParameter/controlParameter(end);
    end
    internalKnots = zeros(1,numberOfInternalKnots);
    for knotIndex = 1:numberOfInternalKnots
        internalKnots(knotIndex) = mean( ...
            controlParameter( ...
            knotIndex+1:knotIndex+degree));
    end
else
    internalKnots = [];
end

knots = [ ...
    zeros(1,order), ...
    internalKnots, ...
    ones(1,order)];

if numel(knots) ~= numberOfControlPoints+degree+1
    error("节点向量长度计算错误。");
end

% 每个控制点4个几何样本足以表示三次基函数的局部变化；后续路径
% 验证仍会按obstacle.maxJointStep和validationStep自动补齐1°状态。
% 这改变的是调用分组，不改变最终严格采样上限。
% 每个控制点保留两个曲线节点即可表达局部三次基函数变化。随后
% RRT_ValidatePath仍会按strictObstacle.maxJointStep（当前1°）
% 对每条曲线弦重新插值，因此减少的是重复函数调用，不是碰撞分辨率。
numberOfSamples = max( ...
    round(numberOfSamples), ...
    2*numberOfControlPoints);

pathParameter = linspace(0,1,numberOfSamples).';
basisMatrix = coxDeBoorBasisMatrixLocal( ...
    pathParameter,degree,knots,numberOfControlPoints);

PSmooth = basisMatrix*PControl;
PSmooth(1,:) = PShort(1,:);
PSmooth(end,:) = PShort(end,:);

basisSum = sum(basisMatrix,2);
partitionOfUnityError = ...
    max(abs(basisSum-1));
minimumBasisValue = min(basisMatrix,[],"all");
basisValid = ...
    partitionOfUnityError <= 1e-10 && ...
    minimumBasisValue >= -1e-12;

startError = norm( ...
    PSmooth(1,:)-PShort(1,:),Inf);
goalError = norm( ...
    PSmooth(end,:)-PShort(end,:),Inf);
endpointValid = ...
    startError <= 1e-12 && goalError <= 1e-12;

jointLimitValid = all( ...
    PSmooth >= obstacle.qMin-1e-12 & ...
    PSmooth <= obstacle.qMax+1e-12,"all");

if basisValid && endpointValid && jointLimitValid
    [pathValid,pathReport] = ...
        RRT_ValidatePath( ...
            PSmooth,obstacle,maxValidationTime);
else
    pathValid = false;
    pathReport = struct( ...
        "reason","bspline_prevalidation_failed", ...
        "failedEdgeIndex",NaN, ...
        "checkedEdges",0, ...
        "numberOfCheckedStates",0);
end

[loopFree,loopReport] = loopGuard( ...
    PShort,PSmooth,obstacle.Weight,guardOptions);

if pathValid && ~loopFree
    pathValid = false;
    pathReport.reason = ...
        "bspline_loop_or_winding_guard_failed";
end

splineModel = struct();
splineModel.degree = degree;
splineModel.order = order;
splineModel.knots = knots;
splineModel.controlPoints = PControl;
splineModel.parameter = pathParameter;
splineModel.basisMatrix = basisMatrix;
splineModel.sampledCurve = PSmooth;
splineModel.source = ...
    "global_chord_length_clamped_cubic_bspline";
splineModel.continuity = "C2";

report = struct();
report.degree = degree;
report.order = order;
report.controlPointCount = numberOfControlPoints;
report.originalSplineSampleCount = size(PSmooth,1);
report.outputSampleCount = size(PSmooth,1);
report.partitionOfUnityError = partitionOfUnityError;
report.minimumBasisValue = minimumBasisValue;
report.basisValid = basisValid;
report.startError = startError;
report.goalError = goalError;
report.endpointValid = endpointValid;
report.jointLimitValid = jointLimitValid;
report.pathValid = pathValid;
report.continuity = "C2";
report.loopFree = loopFree;
report.loopReport = loopReport;
report.valid = ...
    basisValid && endpointValid && ...
    jointLimitValid && pathValid && loopFree;
report.validation = pathReport;

if size(PSmooth,1) >= 2
    report.maximumAdjacentJointStep = ...
        max(abs(diff(PSmooth,1,1)),[],"all");
else
    report.maximumAdjacentJointStep = 0;
end


function [valid,report] = loopGuard( ...
    sourcePath,curve,weight,options)
%LOOPGUARD 数值验证三次样条没有增加环绕、回头或非局部重复状态。

weight = weight(:).';
sourceLength = weightedPathLength(sourcePath,weight);
curveLength = weightedPathLength(curve,weight);
lengthRatio = curveLength/max(sourceLength,eps);

sourceReversals = reversalCounts(sourcePath);
curveReversals = reversalCounts(curve);
addedReversals = max(0,curveReversals-sourceReversals);

nonlocalRepeat = false;
curveSegmentLength = sqrt(sum( ...
    diff(curve,1,1).^2.*weight,2));
curveArcLength = [0;cumsum(curveSegmentLength)];
minimumArcSeparation = max( ...
    0.05*curveLength, ...
    4*options.nonlocalRepeatTolerance);
for firstIndex = 1:size(curve,1)-1
    firstComparisonIndex = find( ...
        curveArcLength-curveArcLength(firstIndex) >= ...
            minimumArcSeparation,1,"first");
    if isempty(firstComparisonIndex)
        continue;
    end
    comparison = curve(firstComparisonIndex:end,:);
    difference = comparison-curve(firstIndex,:);
    distance = sqrt(sum(difference.^2.*weight,2));
    if any(distance < options.nonlocalRepeatTolerance)
        nonlocalRepeat = true;
        break;
    end
end

valid = ...
    lengthRatio <= options.maximumLengthRatio + 1e-12 && ...
    all(addedReversals == 0) && ...
    ~nonlocalRepeat;

report = struct();
report.sourceLength = sourceLength;
report.curveLength = curveLength;
report.lengthRatio = lengthRatio;
report.maximumLengthRatio = options.maximumLengthRatio;
report.sourceReversalCountPerJoint = sourceReversals;
report.curveReversalCountPerJoint = curveReversals;
report.addedReversalCountPerJoint = addedReversals;
report.nonlocalRepeatDetected = nonlocalRepeat;
report.nonlocalRepeatTolerance = ...
    options.nonlocalRepeatTolerance;
report.minimumArcSeparation = ...
    minimumArcSeparation;
report.valid = valid;

end


function counts = reversalCounts(path)

delta = diff(path,1,1);
counts = zeros(1,size(path,2));
tolerance = 1e-8;

for jointIndex = 1:size(path,2)
    signs = sign(delta(:,jointIndex));
    signs(abs(delta(:,jointIndex)) <= tolerance) = 0;
    signs = signs(signs ~= 0);
    if numel(signs) >= 2
        counts(jointIndex) = nnz(diff(signs) ~= 0);
    end
end

end


function value = weightedPathLength(path,weight)

if size(path,1) < 2
    value = 0;
    return;
end
delta = diff(path,1,1);
value = sum(sqrt(sum(delta.^2.*weight,2)));

end

end


function basisMatrix = coxDeBoorBasisMatrixLocal( ...
    parameterValues,degree,knots,numberOfControlPoints)

numberOfSamples = numel(parameterValues);
basisMatrix = zeros( ...
    numberOfSamples,numberOfControlPoints);
tolerance = 1e-14;

for sampleIndex = 1:numberOfSamples
    u = parameterValues(sampleIndex);

    if abs(u-knots(end)) <= tolerance
        basisMatrix(sampleIndex,numberOfControlPoints) = 1;
        continue;
    end

    work = zeros( ...
        numberOfControlPoints+degree,degree+1);

    for i = 1:numberOfControlPoints+degree
        if knots(i) <= u && u < knots(i+1)
            work(i,1) = 1;
        end
    end

    for currentDegree = 1:degree
        lastBasisIndex = ...
            numberOfControlPoints+degree-currentDegree;

        for i = 1:lastBasisIndex
            leftDenominator = ...
                knots(i+currentDegree)-knots(i);
            rightDenominator = ...
                knots(i+currentDegree+1)-knots(i+1);
            leftTerm = 0;
            rightTerm = 0;

            if abs(leftDenominator) > tolerance
                leftTerm = ...
                    (u-knots(i))/leftDenominator * ...
                    work(i,currentDegree);
            end
            if abs(rightDenominator) > tolerance
                rightTerm = ...
                    (knots(i+currentDegree+1)-u)/ ...
                    rightDenominator * ...
                    work(i+1,currentDegree);
            end

            work(i,currentDegree+1) = ...
                leftTerm+rightTerm;
        end
    end

    basisMatrix(sampleIndex,:) = ...
        work(1:numberOfControlPoints,degree+1).';
end

end


function densePath = densifyPathLocal(path,maxJointStep)

maxJointStep = expandPositiveStep( ...
    maxJointStep,size(path,2),"maxJointStep");
densePath = path(1,:);

for k = 1:size(path,1)-1
    qFrom = path(k,:);
    qTo = path(k+1,:);
    numberOfSegments = max( ...
        1,max(ceil(abs(qTo-qFrom)./maxJointStep)));
    alpha = (0:numberOfSegments).'/numberOfSegments;
    segment = qFrom + alpha.*(qTo-qFrom);
    densePath = [densePath;segment(2:end,:)]; %#ok<AGROW>
end

end


function value = expandPositiveStep(value,nq,name)

value = value(:).';
if isscalar(value)
    value = repmat(value,1,nq);
end

if numel(value) ~= nq || ...
        any(~isfinite(value)) || any(value <= 0)
    error("%s必须是正标量或包含nq个有限正数。",name);
end

end


function resampledPath = ...
    resamplePolylineLocal(path,numberOfPoints)

if size(path,1) == 1
    resampledPath = repmat(path,numberOfPoints,1);
    return;
end

segmentLengths = vecnorm(diff(path,1,1),2,2);
cumulativeLength = [0;cumsum(segmentLengths)];
keepPoint = [true;diff(cumulativeLength) > 1e-14];
path = path(keepPoint,:);
cumulativeLength = cumulativeLength(keepPoint);

if cumulativeLength(end) <= 1e-14
    resampledPath = repmat( ...
        path(1,:),numberOfPoints,1);
    return;
end

cumulativeLength = ...
    cumulativeLength/cumulativeLength(end);
targetParameter = linspace(0,1,numberOfPoints).';
resampledPath = zeros(numberOfPoints,size(path,2));

for sampleIndex = 1:numberOfPoints
    u = targetParameter(sampleIndex);

    if u <= 0
        resampledPath(sampleIndex,:) = path(1,:);
        continue;
    elseif u >= 1
        resampledPath(sampleIndex,:) = path(end,:);
        continue;
    end

    leftIndex = find( ...
        cumulativeLength <= u,1,"last");
    rightIndex = leftIndex+1;
    denominator = ...
        cumulativeLength(rightIndex)- ...
        cumulativeLength(leftIndex);
    alpha = ...
        (u-cumulativeLength(leftIndex))/denominator;
    resampledPath(sampleIndex,:) = ...
        (1-alpha)*path(leftIndex,:) + ...
        alpha*path(rightIndex,:);
end

end
