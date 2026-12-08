function lengthValue = RRT_PathLength(P,weight)
%RRT_PATHLENGTH Weighted geometric length of a joint-space polyline.
if isempty(P), lengthValue = 0; return; end
if size(P,2) ~= numel(weight) || any(~isfinite(P(:)))
    error("P或weight无效。");
end
difference = diff(P,1,1);
lengthValue = sum(sqrt(sum(difference.^2.*weight(:).',2)));
end
