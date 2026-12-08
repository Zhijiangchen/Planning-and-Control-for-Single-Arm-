function regionHandle = show_harvest_workspace(ax,cfg)
%SHOW_HARVEST_WORKSPACE Draw the display-only harvesting box.

regionHandle = gobjects(0);
if ~isfield(cfg,"environment") || ...
        ~isfield(cfg.environment,"harvestRegion")
    return;
end

region = cfg.environment.harvestRegion;
if ~isfield(region,"enabled") || ~region.enabled
    return;
end

sizeVector = region.size(:).';
xyz = region.xyz(:).';
rpy = region.rpy(:).';
validateattributes(sizeVector,{'numeric'}, ...
    {'real','finite','positive','numel',3});
validateattributes(xyz,{'numeric'}, ...
    {'real','finite','numel',3});
validateattributes(rpy,{'numeric'}, ...
    {'real','finite','numel',3});

halfSize = 0.5*sizeVector;
verticesLocal = [ ...
    -1,-1,-1
     1,-1,-1
     1, 1,-1
    -1, 1,-1
    -1,-1, 1
     1,-1, 1
     1, 1, 1
    -1, 1, 1] .* halfSize;
faces = [ ...
    1,2,3,4
    5,8,7,6
    1,5,6,2
    2,6,7,3
    3,7,8,4
    4,8,5,1];

TWorldRegion = trvec2tform(xyz)* ...
    eul2tform([rpy(3),rpy(2),rpy(1)],"ZYX");
homogeneous = [verticesLocal,ones(8,1)].';
verticesWorld = (TWorldRegion*homogeneous).';

regionHandle = patch( ...
    ax,"Vertices",verticesWorld(:,1:3), ...
    "Faces",faces, ...
    "FaceColor",region.color, ...
    "FaceAlpha",region.faceAlpha, ...
    "EdgeColor",0.65*region.color, ...
    "EdgeAlpha",region.edgeAlpha, ...
    "LineWidth",1.8, ...
    "DisplayName",string(region.name));

text(ax,xyz(1),xyz(2),xyz(3), ...
    "  "+string(region.name), ...
    "Color",0.55*region.color, ...
    "FontWeight","bold", ...
    "HandleVisibility","off");

end
