function [PShort,report] = RRT_ShortcutPath( ...
    PRaw,obstacle,numberOfAttempts,randomSeed,maxTime, ...
    inputPathAlreadyValid,coarseObstacle)
%RRT_SHORTCUTPATH v18单证书链Shortcut。
%
% 设计原则：
%   1. 用粗分辨率按最大跨度优先提出删点候选；
%   2. 只用严格分辨率认证“新生成的长弦”；
%   3. 未被删掉的相邻RRT原始边不在这里重复认证；
%   4. 最终全局三次B样条由RRT_BSplineSmooth一次性严格认证。
%
% 因此，Shortcut阶段不会再因逐条复检原始折线而阻止B样条运行。
% 最终输出安全性没有降低：规划成功仍要求三次B样条及100 Hz控制
% 轨迹通过同一个strictObstacle合同。

if nargin < 3 || isempty(numberOfAttempts)
    numberOfAttempts = 160;
end
if nargin < 4 || isempty(randomSeed)
    randomSeed = 1;
end
if nargin < 5 || isempty(maxTime)
    maxTime = Inf;
end
if nargin < 6 || isempty(inputPathAlreadyValid)
    inputPathAlreadyValid = false;
end
if nargin < 7 || isempty(coarseObstacle)
    coarseObstacle = obstacle;
end

validateattributes(numberOfAttempts, ...
    {'numeric'},{'scalar','real','finite','integer','nonnegative'}, ...
    mfilename,"numberOfAttempts");
validateattributes(maxTime, ...
    {'numeric'},{'scalar','real','positive'}, ...
    mfilename,"maxTime");

if ~(islogical(inputPathAlreadyValid) && ...
        isscalar(inputPathAlreadyValid))
    error("inputPathAlreadyValid必须是逻辑标量。");
end
if isempty(PRaw)
    PShort = PRaw;
    report = initializeReport(PRaw);
    report.valid = true;
    report.completed = true;
    return;
end
if size(PRaw,2) ~= obstacle.nq
    error("PRaw列数必须与机械臂自由度一致。");
end
if any(~isfinite(PRaw),"all")
    error("PRaw不能包含NaN或Inf。");
end

weight = obstacle.Weight(:).';
if numel(weight) ~= size(PRaw,2) || ...
        any(~isfinite(weight)) || any(weight <= 0)
    error( ...
        "RRT_ShortcutPath:InvalidWeight", ...
        "obstacle.Weight必须包含nq个有限正数。");
end

timer = tic;
rng(randomSeed,"twister");
numberOfRawNodes = size(PRaw,1);
activeRawIndices = 1:numberOfRawNodes;
report = initializeReport(PRaw);
report.rawLength = RRT_PathLength(PRaw,weight);
report.inputPathAlreadyValid = inputPathAlreadyValid;

visibilityObstacle = coarseObstacle;
visibilityObstacle.maxJointStep = min( ...
    2.*coarseObstacle.maxJointStep,deg2rad(6));
visibilityObstacle.validationStep = ...
    2.*coarseObstacle.validationStep;

if numberOfRawNodes <= 2
    coarseDeadline = 0;
else
    coarseDeadline = min(0.45,0.30*maxTime);
end

%% A. Rope风格最大跨度粗筛

if coarseDeadline > 0 && numberOfAttempts > 0
    selected = 1;
    currentIndex = 1;

    while currentIndex < numberOfRawNodes && ...
            toc(timer) < coarseDeadline && ...
            report.systematicAttempts < numberOfAttempts

        selectedNext = currentIndex+1;
        candidateIndices = ...
            numberOfRawNodes:-1:(currentIndex+2);

        for candidateIndex = candidateIndices
            if toc(timer) >= coarseDeadline || ...
                    report.systematicAttempts >= numberOfAttempts
                break;
            end

            oldLength = RRT_PathLength( ...
                PRaw(currentIndex:candidateIndex,:),weight);
            newLength = RRT_Distance( ...
                PRaw(currentIndex,:), ...
                PRaw(candidateIndex,:),weight);

            if newLength >= oldLength-1e-12
                continue;
            end

            report.systematicAttempts = ...
                report.systematicAttempts+1;
            edgeBudget = min( ...
                0.14,max(0.001, ...
                coarseDeadline-toc(timer)));

            [coarseFree,coarseDetail] = ...
                RRT_ObstacleFree( ...
                    PRaw(currentIndex,:), ...
                    PRaw(candidateIndex,:), ...
                    visibilityObstacle,true,edgeBudget);

            report.coarseCheckedStates = ...
                report.coarseCheckedStates + ...
                reportField( ...
                    coarseDetail,"numberOfCheckedStates",0);

            if reportField(coarseDetail,"timedOut",false)
                report.edgeTimeouts = ...
                    report.edgeTimeouts+1;
                continue;
            end

            if coarseFree
                selectedNext = candidateIndex;
                report.systematicAccepted = ...
                    report.systematicAccepted+1;
                break;
            end
        end

        selected(end+1) = selectedNext; %#ok<AGROW>
        currentIndex = selectedNext;
    end

    if selected(end) < numberOfRawNodes
        selected = [ ...
            selected,selected(end)+1:numberOfRawNodes];
    end

    activeRawIndices = unique(selected,"stable");
end

report.systematicComplete = ...
    activeRawIndices(end) == numberOfRawNodes;
report.coarseElapsedTime = toc(timer);
report.coarseSelectedNodeCount = ...
    numel(activeRawIndices);

%% B. 只认证新增长弦；失败或超时就恢复原始节点

edgeIndex = 1;
strictTimer = tic;

while edgeIndex < numel(activeRawIndices)
    rawFrom = activeRawIndices(edgeIndex);
    rawTo = activeRawIndices(edgeIndex+1);

    if rawTo == rawFrom+1
        edgeIndex = edgeIndex+1;
        continue;
    end

    remainingTime = maxTime-toc(timer);
    if remainingTime <= 0.01
        activeRawIndices = restoreAllRemainingRawNodes( ...
            activeRawIndices,edgeIndex,numberOfRawNodes);
        report.budgetExhausted = true;
        break;
    end

    [edgeFree,edgeDetail] = ...
        RRT_ObstacleFree( ...
            PRaw(rawFrom,:),PRaw(rawTo,:), ...
            obstacle,true,remainingTime);

    report.strictCheckedShortcutEdges = ...
        report.strictCheckedShortcutEdges+1;
    report.strictCheckedStates = ...
        report.strictCheckedStates + ...
        reportField( ...
            edgeDetail,"numberOfCheckedStates",0);
    report.lastEdgeDetail = edgeDetail;

    edgeTimedOut = logical( ...
        reportField(edgeDetail,"timedOut",false));

    if edgeFree && ~edgeTimedOut
        report.strictCertifiedShortcutEdgeCount = ...
            report.strictCertifiedShortcutEdgeCount+1;
        edgeIndex = edgeIndex+1;
        continue;
    end

    if edgeTimedOut
        % 不把预算不足误报为路径无效。恢复这条及其后所有原始节点，
        % 把严格安全结论统一交给最终B样条验证。
        activeRawIndices = restoreAllRemainingRawNodes( ...
            activeRawIndices,edgeIndex,numberOfRawNodes);
        report.edgeTimeouts = ...
            report.edgeTimeouts+1;
        report.budgetExhausted = true;
        break;
    end

    % 粗检误判为可见：恢复该区间中点，并继续尝试更短的严格捷径。
    splitRaw = floor((rawFrom+rawTo)/2);
    activeRawIndices = [ ...
        activeRawIndices(1:edgeIndex), ...
        splitRaw, ...
        activeRawIndices(edgeIndex+1:end)];
    report.lazySplits = report.lazySplits+1;
    report.restoredNodes = report.restoredNodes+1;
end

PShort = PRaw(activeRawIndices,:);
report.strictElapsedTime = toc(strictTimer);
report.attempts = report.systematicAttempts;
report.accepted = max(0, ...
    numberOfRawNodes-size(PShort,1));
report.randomAttempts = 0;
report.randomAccepted = 0;
report.shortNodeCount = size(PShort,1);
report.shortLength = RRT_PathLength(PShort,weight);
report.lengthReductionRatio = max(0, ...
    1-report.shortLength/max(report.rawLength,eps));
report.nodeReductionRatio = max(0, ...
    1-report.shortNodeCount/max(report.rawNodeCount,1));
report.totalEdgeCount = max(0,size(PShort,1)-1);
report.strictCertifiedEdgeCount = ...
    report.strictCertifiedShortcutEdgeCount;
report.deferredRawEdgeCount = ...
    report.totalEdgeCount - ...
    report.strictCertifiedShortcutEdgeCount;
report.finalCertificationDeferred = true;
report.valid = true;
report.completed = true;
report.timedOut = false;
report.elapsedTime = toc(timer);
report.validation = struct( ...
    "reason","final_certification_deferred_to_cubic_bspline", ...
    "timedOut",false, ...
    "elapsedTime",report.strictElapsedTime, ...
    "checkedEdges",report.strictCheckedShortcutEdges, ...
    "numberOfEdges",report.totalEdgeCount, ...
    "numberOfCheckedStates",report.strictCheckedStates, ...
    "failedEdgeIndex",NaN, ...
    "edgeDetail",report.lastEdgeDetail);

end


function indices = restoreAllRemainingRawNodes( ...
    indices,edgeIndex,numberOfRawNodes)

firstRaw = indices(edgeIndex);
indices = unique([ ...
    indices(1:edgeIndex), ...
    firstRaw+1:numberOfRawNodes], ...
    "stable");

end


function report = initializeReport(path)

report = struct();
report.attempts = 0;
report.systematicAttempts = 0;
report.systematicAccepted = 0;
report.randomAttempts = 0;
report.randomAccepted = 0;
report.accepted = 0;
report.systematicComplete = false;
report.edgeTimeouts = 0;
report.lazySplits = 0;
report.restoredNodes = 0;
report.rawNodeCount = size(path,1);
report.shortNodeCount = size(path,1);
report.rawLength = 0;
report.shortLength = 0;
report.lengthReductionRatio = 0;
report.nodeReductionRatio = 0;
report.coarseElapsedTime = 0;
report.strictElapsedTime = 0;
report.elapsedTime = 0;
report.coarseSelectedNodeCount = size(path,1);
report.coarseCheckedStates = 0;
report.strictCheckedShortcutEdges = 0;
report.strictCertifiedShortcutEdgeCount = 0;
report.strictCertifiedEdgeCount = 0;
report.strictCheckedStates = 0;
report.totalEdgeCount = max(0,size(path,1)-1);
report.deferredRawEdgeCount = report.totalEdgeCount;
report.finalCertificationDeferred = true;
report.budgetExhausted = false;
report.valid = false;
report.completed = false;
report.timedOut = false;
report.inputPathAlreadyValid = false;
report.lastEdgeDetail = [];
report.validation = struct( ...
    "reason","not_run", ...
    "timedOut",false, ...
    "elapsedTime",0, ...
    "checkedEdges",0, ...
    "numberOfEdges",report.totalEdgeCount, ...
    "numberOfCheckedStates",0, ...
    "failedEdgeIndex",NaN, ...
    "edgeDetail",[]);

end


function value = reportField(data,name,defaultValue)

if isstruct(data) && isfield(data,name) && ...
        ~isempty(data.(name))
    value = data.(name);
else
    value = defaultValue;
end

end
