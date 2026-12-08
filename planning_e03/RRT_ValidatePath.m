function [isValid,report] = ...
    RRT_ValidatePath(P,obstacle,maxTime)
%RRT_VALIDATEPATH 验证完整路径，支持可选时间预算。

if nargin < 3 || isempty(maxTime)
    maxTime = Inf;
end

validateattributes(maxTime, ...
    {'numeric'},{'scalar','real','positive'}, ...
    mfilename,"maxTime");

validationTimer = tic;

isValid = false;
report = struct();
report.reason = "";
report.numberOfNodes = size(P,1);
report.numberOfEdges = max(0,size(P,1)-1);
report.checkedEdges = 0;
report.numberOfCheckedStates = 0;
report.failedEdgeIndex = NaN;
report.edgeDetail = [];
report.firstStateDetail = [];
report.timedOut = false;
report.elapsedTime = 0;

if isempty(P)
    report.reason = "empty_path";
    return;
end

if size(P,2) ~= obstacle.nq
    report.reason = "path_dimension_mismatch";
    return;
end

if any(~isfinite(P(:)))
    report.reason = "path_contains_nan_or_inf";
    return;
end

% 先检查首点。随后每条边只检查alpha>0的状态；上一条边的终点就是
% 下一条边已知有效的起点。
[firstValid,firstDetail] = ...
    RRT_StateValid(P(1,:),obstacle);
report.numberOfCheckedStates = 1;
report.firstStateDetail = firstDetail;

if ~firstValid
    report.reason = "invalid_first_path_state";
    report.edgeDetail = firstDetail;
    report.elapsedTime = toc(validationTimer);
    return;
end

if size(P,1) == 1
    isValid = true;
    report.reason = "valid_single_node_path";
    report.elapsedTime = toc(validationTimer);
    return;
end

for k = 1:size(P,1)-1
    remainingTime = ...
        maxTime-toc(validationTimer);

    if remainingTime <= 0
        report.reason = ...
            "path_validation_time_budget_exceeded";
        report.timedOut = true;
        report.elapsedTime = toc(validationTimer);
        return;
    end

    [edgeValid,edgeDetail] = ...
        RRT_ObstacleFree( ...
            P(k,:),P(k+1,:),obstacle,true, ...
            remainingTime);

    report.checkedEdges = k;
    report.numberOfCheckedStates = ...
        report.numberOfCheckedStates + ...
        edgeDetail.numberOfCheckedStates;

    if ~edgeValid
        if isfield(edgeDetail,"timedOut") && ...
                edgeDetail.timedOut
            report.reason = ...
                "path_validation_time_budget_exceeded";
            report.timedOut = true;
        else
            report.reason = "invalid_path_edge";
        end
        report.failedEdgeIndex = k;
        report.edgeDetail = edgeDetail;
        report.elapsedTime = toc(validationTimer);
        return;
    end
end

isValid = true;
report.reason = "valid";
report.elapsedTime = toc(validationTimer);

end
