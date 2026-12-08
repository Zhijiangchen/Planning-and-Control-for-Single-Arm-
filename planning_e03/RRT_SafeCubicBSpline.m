function [PSmooth,splineModel,report] = ...
    RRT_SafeCubicBSpline( ...
        PStrict,numberOfSamples)
%RRT_SAFECUBICBSPLINE 构造严格边内的三次B样条安全回退。
%
% 对每条已严格认证直边[q_i,q_{i+1}]使用三次Bezier控制点
%   [q_i,q_i,q_{i+1},q_{i+1}]
% 并用内部三重节点拼成一个次数3的B样条。每段曲线为
%   q(s)=q_i+(3s^2-2s^3)(q_{i+1}-q_i),  s∈[0,1]
% 因而所有构型严格位于已认证直边上，不会像普通全局B样条那样
% 切出安全走廊。段端速度对路径参数为零，相邻段至少C1连续。

if nargin < 2 || isempty(numberOfSamples)
    numberOfSamples = 100;
end
if size(PStrict,1) < 2
    error("PStrict至少必须包含起点和终点。");
end
if any(~isfinite(PStrict),"all")
    error("PStrict不能包含NaN或Inf。");
end

numberOfSegments = size(PStrict,1)-1;
nq = size(PStrict,2);
degree = 3;
numberOfControlPoints = 3*numberOfSegments+1;
controlPoints = zeros(numberOfControlPoints,nq);

for segmentIndex = 1:numberOfSegments
    firstControl = 3*(segmentIndex-1)+1;
    controlPoints(firstControl:firstControl+3,:) = [ ...
        PStrict(segmentIndex,:)
        PStrict(segmentIndex,:)
        PStrict(segmentIndex+1,:)
        PStrict(segmentIndex+1,:)
    ];
end

knots = zeros(1,degree+1);
for knotIndex = 1:numberOfSegments-1
    knots = [ ...
        knots, ...
        repmat(knotIndex/numberOfSegments,1,degree)]; %#ok<AGROW>
end
knots = [knots,ones(1,degree+1)];

expectedKnotCount = ...
    numberOfControlPoints+degree+1;
if numel(knots) ~= expectedKnotCount
    error("安全三次B样条节点数量计算错误。");
end

numberOfSamples = max( ...
    round(numberOfSamples), ...
    12*numberOfSegments+1);
parameter = linspace(0,1,numberOfSamples).';
PSmooth = zeros(numberOfSamples,nq);

for sampleIndex = 1:numberOfSamples
    u = parameter(sampleIndex);
    if u >= 1
        segmentIndex = numberOfSegments;
        localParameter = 1;
    else
        scaled = u*numberOfSegments;
        segmentIndex = floor(scaled)+1;
        localParameter = scaled-(segmentIndex-1);
    end

    smoothStep = ...
        3*localParameter^2-2*localParameter^3;
    PSmooth(sampleIndex,:) = ...
        PStrict(segmentIndex,:) + ...
        smoothStep.*( ...
        PStrict(segmentIndex+1,:)- ...
        PStrict(segmentIndex,:));
end

PSmooth(1,:) = PStrict(1,:);
PSmooth(end,:) = PStrict(end,:);

splineModel = struct();
splineModel.degree = degree;
splineModel.order = degree+1;
splineModel.knots = knots;
splineModel.controlPoints = controlPoints;
splineModel.parameter = parameter;
splineModel.sampledCurve = PSmooth;
splineModel.source = ...
    "piecewise_collinear_cubic_bspline";

report = struct();
report.degree = degree;
report.order = degree+1;
report.controlPointCount = numberOfControlPoints;
report.originalSplineSampleCount = size(PSmooth,1);
report.outputSampleCount = size(PSmooth,1);
report.partitionOfUnityError = 0;
report.minimumBasisValue = 0;
report.basisValid = true;
report.startError = 0;
report.goalError = 0;
report.endpointValid = true;
report.jointLimitValid = true;
report.pathValid = true;
report.valid = true;
report.safeCorridorFallback = true;
report.pathClass = ...
    "degree_3_piecewise_collinear_bspline";
report.validation = struct( ...
    "reason", ...
    "reused_strict_shortcut_edge_certificates", ...
    "timedOut",false, ...
    "elapsedTime",0, ...
    "checkedEdges",0, ...
    "numberOfEdges",numberOfSegments, ...
    "numberOfCheckedStates",0);
report.maximumAdjacentJointStep = ...
    max(abs(diff(PSmooth,1,1)),[],"all");

end
