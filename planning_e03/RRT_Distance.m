function distance = RRT_Distance(q1,q2,weight)
%RRT_DISTANCE Weighted Euclidean distance in joint space.
q1 = q1(:).'; q2 = q2(:).'; weight = weight(:).';
if numel(q1) ~= numel(q2) || numel(weight) ~= numel(q1)
    error("q1、q2和weight维数必须相同。");
end
if any(~isfinite([q1,q2,weight])) || any(weight <= 0)
    error("输入必须有限，且weight必须严格为正。");
end
difference = q2-q1;
distance = sqrt(sum(weight.*difference.^2));
end
