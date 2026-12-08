function qNew = RRT_Steer(qNearest,qTarget,stepSize,weight)
%RRT_STEER Move at most stepSize in the weighted metric.
qNearest=qNearest(:).'; qTarget=qTarget(:).'; weight=weight(:).';
if ~isscalar(stepSize) || ~isfinite(stepSize) || stepSize<=0
    error("stepSize必须为有限正数。");
end
distance = RRT_Distance(qNearest,qTarget,weight);
if distance <= 1e-14
    qNew = qNearest;
else
    qNew = qNearest + min(1,stepSize/distance)*(qTarget-qNearest);
end
end
