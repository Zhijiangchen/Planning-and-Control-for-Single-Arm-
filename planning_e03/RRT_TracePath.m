function path = RRT_TracePath(G,nodeIndex)
%RRT_TRACEPATH Return vertices ordered from root to nodeIndex.
indices = zeros(0,1);
while nodeIndex ~= 0
    if nodeIndex < 1 || nodeIndex > size(G.V,1)
        error("树的parent索引无效。");
    end
    indices(end+1,1)=nodeIndex; %#ok<AGROW>
    nodeIndex=G.parent(nodeIndex);
end
path=G.V(flipud(indices),:);
end
