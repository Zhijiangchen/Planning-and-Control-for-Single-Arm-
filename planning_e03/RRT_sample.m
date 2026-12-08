function qRand = RRT_sample(iteration,qMin,qMax,qBias,goalBias)
%RRT_SAMPLE Uniform sample with optional bias toward the opposite root.
qMin=qMin(:).'; qMax=qMax(:).'; qBias=qBias(:).';
if iteration < 1 || fix(iteration) ~= iteration
    error("iteration必须为正整数。");
end
if numel(qMin)~=numel(qMax) || numel(qBias)~=numel(qMin) || any(qMin>=qMax)
    error("qMin、qMax或qBias无效。");
end
if ~isscalar(goalBias) || goalBias<0 || goalBias>1
    error("goalBias必须位于[0,1]。");
end
if any(qBias<qMin) || any(qBias>qMax)
    error("qBias不在规划关节范围内。");
end
if rand < goalBias
    qRand = qBias;
else
    qRand = qMin+rand(size(qMin)).*(qMax-qMin);
end
end
