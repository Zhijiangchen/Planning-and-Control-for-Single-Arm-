function nearestIndex = RRT_Nearest(G,qTarget,weight)
%RRT_NEAREST Return the nearest tree vertex under the weighted metric.
qTarget = qTarget(:).'; weight = weight(:).';
if ~isfield(G,"V") || isempty(G.V) || size(G.V,2) ~= numel(qTarget)
    error("G.V为空或维数错误。");
end
if numel(weight) ~= size(G.V,2) || any(weight <= 0)
    error("weight维数错误或包含非正值。");
end
difference = G.V-qTarget;
distanceSquared = sum(weight.*difference.^2,2);
[~,nearestIndex] = min(distanceSquared);
end
