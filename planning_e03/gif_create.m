function [gifFile,figureRobot] = gif_create( ...
    cfg,obstacle,PRaw,PShort,options)
%GIF_CREATE 显示AUBO i5最终路径动画并保存为循环播放的GIF。
%
% 基本调用：
%   gifFile = gif_create(cfg,obstacle,PRaw,PShort);
%
% 带参数调用：
%   options = struct();
%   options.frameRate = 20;
%   options.maxAnimationJointStep = deg2rad(2);
%   options.viewAngle = [135,25];
%   options.gifFile = "RRT_Connect_Animation.gif";
%   gifFile = gif_create(cfg,obstacle,PRaw,PShort,options);
%
% 输入：
%   cfg       - au_i5_config生成的配置结构体
%   obstacle  - obstacle_create生成的障碍物结构体
%   PRaw      - RRT原始路径，N×6
%   PShort    - 捷径化后的最终路径，M×6
%   options   - 可选参数结构体
%
% 输出：
%   gifFile     - GIF的绝对保存路径
%   figureRobot - 动画窗口句柄

if nargin < 5 || isempty(options)
    options = struct();
end

options = fillGifDefaults(options);

if isempty(PShort)
    error( ...
        "gif_create:EmptyPath", ...
        "PShort为空，无法创建机械臂路径动画。");
end

numberOfJoints = numel(cfg.robot.homeConfiguration);

if size(PShort,2) ~= numberOfJoints
    error( ...
        "gif_create:InvalidPathSize", ...
        "PShort应为N×%d矩阵，当前列数为%d。", ...
        numberOfJoints,size(PShort,2));
end

if isempty(PRaw)
    PRaw = PShort;
end

animationPath = densifyJointPath( ...
    PShort,options.maxAnimationJointStep);

rawTCP = calculateTCPPositions( ...
    cfg.robot,PRaw,cfg.eeName);

shortTCP = calculateTCPPositions( ...
    cfg.robot,PShort,cfg.eeName);

animationTCP = calculateTCPPositions( ...
    cfg.robot,animationPath,cfg.eeName);

if isempty(options.plotLimits) && options.showWorkspaceEnvelope
    plotLimits = calculateWorkspacePlotLimits( ...
        cfg,[rawTCP;shortTCP;animationTCP]);
elseif isempty(options.plotLimits) && options.showEnvironment
    plotLimits = calculatePlotLimits( ...
        obstacle,[rawTCP;shortTCP;animationTCP]);
elseif isempty(options.plotLimits)
    plotLimits = calculatePathPlotLimits( ...
        [rawTCP;shortTCP;animationTCP]);
else
    plotLimits = options.plotLimits;
end

validatePlotLimits(plotLimits);

gifFile = char(options.gifFile);
gifFolder = fileparts(gifFile);

if ~isempty(gifFolder) && ~isfolder(gifFolder)
    mkdir(gifFolder);
end

gifFile = char(string(whichAbsolutePath(gifFile)));

% 删除同名旧GIF，避免imwrite错误地追加到旧文件。
if isfile(gifFile)
    delete(gifFile);
end

figureRobot = figure( ...
    "Name","AUBO i5沿RRT路径动态运动并保存GIF", ...
    "Color","w", ...
    "Position",options.figurePosition);

axRobot = axes( ...
    "Parent",figureRobot, ...
    "Position",[0.07 0.13 0.73 0.81]);

show( ...
    cfg.robot, ...
    animationPath(1,:), ...
    "Parent",axRobot, ...
    "PreservePlot",false, ...
    "FastUpdate",false, ...
    "Frames","off", ...
    "Visuals","on", ...
    "Collisions","off");

hold(axRobot,"on");
grid(axRobot,"on");
box(axRobot,"on");
axis(axRobot,"equal");

if options.showEnvironment
    showFixedEnvironment(axRobot,obstacle,true);
end
if options.showWorkspaceEnvelope
    show_goal_workspace_volume(axRobot,cfg,obstacle);
end
if options.showHarvestWorkspace
    show_harvest_workspace(axRobot,cfg);
end

% 机械臂和障碍物已经创建完成。关闭它们的图例可见性，
% 避免legend自动生成data1、data2、...。
fixedSceneHandles = axRobot.Children;
set(fixedSceneHandles,"HandleVisibility","off");

rawTCPLine = plot3(axRobot,rawTCP(:,1),rawTCP(:,2),rawTCP(:,3), ...
    "--", ...
    "Color",[0.20 0.20 0.20], ...
    "LineWidth",1.5, ...
    "DisplayName","RRT原始TCP轨迹");

finalTCPLine = plot3(axRobot,shortTCP(:,1),shortTCP(:,2),shortTCP(:,3), ...
    "-", ...
    "Color",[0.10 0.80 0.20], ...
    "LineWidth",2.5, ...
    "DisplayName","最终TCP轨迹");

startTCPMarker = scatter3(axRobot, ...
    shortTCP(1,1),shortTCP(1,2),shortTCP(1,3), ...
    90,[0.10 0.80 0.20],"filled", ...
    "MarkerEdgeColor","k", ...
    "DisplayName","起点TCP");

goalTCPMarker = scatter3(axRobot, ...
    shortTCP(end,1),shortTCP(end,2),shortTCP(end,3), ...
    90,[0.95 0.10 0.10],"filled", ...
    "MarkerEdgeColor","k", ...
    "DisplayName","目标TCP");

currentTCPMarker = scatter3(axRobot, ...
    animationTCP(1,1),animationTCP(1,2),animationTCP(1,3), ...
    100,[0.10 0.40 1.00],"filled", ...
    "MarkerEdgeColor","k", ...
    "DisplayName","当前TCP");

executedTCPLine = animatedline(axRobot, ...
    "Color",[0.10 0.40 1.00], ...
    "LineWidth",2.0, ...
    "DisplayName","已执行TCP轨迹");

xlabel(axRobot,"X / m");
ylabel(axRobot,"Y / m");
zlabel(axRobot,"Z / m");
xlim(axRobot,plotLimits(1,:));
ylim(axRobot,plotLimits(2,:));
zlim(axRobot,plotLimits(3,:));

view(axRobot,options.viewAngle(1),options.viewAngle(2));
camproj(axRobot,"orthographic");
axis(axRobot,"vis3d");

axRobot.XLimMode = "manual";
axRobot.YLimMode = "manual";
axRobot.ZLimMode = "manual";
axRobot.DataAspectRatioMode = "manual";

% 此时只有上面创建的六个轨迹/TCP对象允许进入图例。
% 使用"show"可避免因复制代码不完整而在这里引用未定义句柄。
legendHandle = legend(axRobot,"show");
legendHandle.Location = "best";
legendHandle.AutoUpdate = "off";

jointTextHandle = annotation( ...
    figureRobot, ...
    "textbox",[0.03 0.015 0.94 0.070], ...
    "String",formatJointAngleText(animationPath(1,:)), ...
    "HorizontalAlignment","center", ...
    "VerticalAlignment","middle", ...
    "FontSize",11, ...
    "FontWeight","bold", ...
    "FontName","Consolas", ...
    "Color",[0.10 0.10 0.10], ...
    "BackgroundColor",[0.95 0.95 0.95], ...
    "EdgeColor",[0.70 0.70 0.70], ...
    "LineWidth",1, ...
    "FitBoxToText","off");

numberOfFrames = size(animationPath,1);
delayTime = 1/options.frameRate;

fprintf("\n开始创建GIF，共%d帧：\n%s\n", ...
    numberOfFrames,gifFile);

for k = 1:numberOfFrames

    if ~isvalid(figureRobot)
        error( ...
            "gif_create:FigureClosed", ...
            "GIF尚未保存完成，但机械臂动画窗口已被关闭。");
    end

    show( ...
        cfg.robot, ...
        animationPath(k,:), ...
        "Parent",axRobot, ...
        "PreservePlot",false, ...
        "FastUpdate",true, ...
        "Frames","off", ...
        "Visuals","on", ...
        "Collisions","off");

    currentTCPMarker.XData = animationTCP(k,1);
    currentTCPMarker.YData = animationTCP(k,2);
    currentTCPMarker.ZData = animationTCP(k,3);

    addpoints(executedTCPLine, ...
        animationTCP(k,1), ...
        animationTCP(k,2), ...
        animationTCP(k,3));

    jointTextHandle.String = ...
        formatJointAngleText(animationPath(k,:));

    title(axRobot,sprintf( ...
        "AUBO i5无碰撞路径动态回放  %d / %d", ...
        k,numberOfFrames));

    drawnow;

    currentFrame = getframe(figureRobot);
    rgbImage = frame2im(currentFrame);
    [indexedImage,colorMap] = rgb2ind(rgbImage,256);

    if k == 1
        imwrite( ...
            indexedImage,colorMap,gifFile,"gif", ...
            "LoopCount",inf, ...
            "DelayTime",delayTime);
    else
        imwrite( ...
            indexedImage,colorMap,gifFile,"gif", ...
            "WriteMode","append", ...
            "DelayTime",delayTime);
    end

    if options.livePause
        pause(delayTime);
    end
end

title(axRobot,"AUBO i5到达目标点：GIF保存完成");
drawnow;

fprintf("GIF动画保存完成：\n%s\n\n",gifFile);

end


function options = fillGifDefaults(options)

if ~isfield(options,"frameRate")
    options.frameRate = 20;
end

if ~isfield(options,"maxAnimationJointStep")
    options.maxAnimationJointStep = deg2rad(2);
end

if ~isfield(options,"viewAngle")
    options.viewAngle = [135,25];
end

if ~isfield(options,"plotLimits")
    options.plotLimits = [];
end

if ~isfield(options,"figurePosition")
    options.figurePosition = [120 70 1050 800];
end

if ~isfield(options,"livePause")
    options.livePause = true;
end

if ~isfield(options,"showEnvironment")
    options.showEnvironment = true;
end

if ~isfield(options,"showWorkspaceEnvelope")
    options.showWorkspaceEnvelope = true;
end

if ~isfield(options,"showHarvestWorkspace")
    options.showHarvestWorkspace = true;
end

if ~isfield(options,"gifFile") || ...
        strlength(string(options.gifFile)) == 0

    timeStamp = string( ...
        datetime("now","Format","yyyyMMdd_HHmmss"));

    options.gifFile = fullfile( ...
        pwd,"RRT_Connect_Animation_"+timeStamp+".gif");
end

if ~isscalar(options.frameRate) || ...
        ~isfinite(options.frameRate) || ...
        options.frameRate <= 0

    error( ...
        "gif_create:InvalidFrameRate", ...
        "options.frameRate必须是有限正数。");
end

if ~isscalar(options.maxAnimationJointStep) || ...
        ~isfinite(options.maxAnimationJointStep) || ...
        options.maxAnimationJointStep <= 0

    error( ...
        "gif_create:InvalidAnimationStep", ...
        "options.maxAnimationJointStep必须是有限正数。");
end

if numel(options.viewAngle) ~= 2 || ...
        any(~isfinite(options.viewAngle))

    error( ...
        "gif_create:InvalidViewAngle", ...
        "options.viewAngle必须为有限的1×2向量[azimuth,elevation]。");
end

if ~(islogical(options.showEnvironment) && ...
        isscalar(options.showEnvironment))
    error( ...
        "gif_create:InvalidShowEnvironment", ...
        "options.showEnvironment must be a logical scalar.");
end

if ~(islogical(options.showWorkspaceEnvelope) && ...
        isscalar(options.showWorkspaceEnvelope))
    error( ...
        "gif_create:InvalidShowWorkspaceEnvelope", ...
        "options.showWorkspaceEnvelope must be a logical scalar.");
end

if ~(islogical(options.showHarvestWorkspace) && ...
        isscalar(options.showHarvestWorkspace))
    error( ...
        "gif_create:InvalidShowHarvestWorkspace", ...
        "options.showHarvestWorkspace must be a logical scalar.");
end

options.gifFile = string(options.gifFile);
options.viewAngle = options.viewAngle(:).';

end


function absolutePath = whichAbsolutePath(filePath)

filePath = char(filePath);

if isAbsolutePath(filePath)
    absolutePath = string(filePath);
else
    absolutePath = string(fullfile(pwd,filePath));
end

end


function result = isAbsolutePath(filePath)

if ispc
    result = ~isempty(regexp( ...
        filePath,"^[A-Za-z]:[\\/]|^\\\\","once"));
else
    result = startsWith(filePath,filesep);
end

end


function positions = calculateTCPPositions( ...
    robot,path,eeName)

positions = zeros(size(path,1),3);

for k = 1:size(path,1)
    % 不指定target body：返回TCP相对于rigidBodyTree根world的位姿。
    % 只有这样才能与world坐标中的obstacle.env叠加显示。
    T = getTransform( ...
        robot,path(k,:),eeName);
    positions(k,:) = tform2trvec(T);
end

end


function densePath = densifyJointPath(path,maxJointStep)

densePath = path(1,:);

for k = 1:size(path,1)-1

    qFrom = path(k,:);
    qTo = path(k+1,:);

    numberOfSegments = max( ...
        1,ceil(max(abs(qTo-qFrom))/maxJointStep));

    alpha = (0:numberOfSegments).'/numberOfSegments;
    segment = qFrom + alpha.*(qTo-qFrom);

    densePath = [densePath;segment(2:end,:)]; %#ok<AGROW>
end

end


function showFixedEnvironment(ax,obstacle,showNames)

for k = 1:numel(obstacle.env)

    objectType = "box";

    if isfield(obstacle,"fixed") && ...
            isfield(obstacle.fixed,"metadata") && ...
            k <= numel(obstacle.fixed.metadata)

        objectType = ...
            string(obstacle.fixed.metadata(k).type);
    end

    if objectType == "forbidden_box"
        drawTransparentCollisionBox( ...
            ax,obstacle.env{k},[1.00 0.10 0.10],0.22);
    else
        show(obstacle.env{k},"Parent",ax);
    end

    if showNames && ...
            isfield(obstacle,"fixed") && ...
            isfield(obstacle.fixed,"metadata") && ...
            k <= numel(obstacle.fixed.metadata)

        center = tform2trvec(obstacle.env{k}.Pose);

        text(ax,center(1),center(2),center(3), ...
            "  "+string(obstacle.fixed.metadata(k).name), ...
            "FontWeight","bold", ...
            "Color",[0.00 0.35 0.90], ...
            "HandleVisibility","off");
    end
end

end


function patchHandle = drawTransparentCollisionBox( ...
    ax,collisionObject,faceColor,faceAlpha)

if ~isa(collisionObject,"collisionBox")
    error( ...
        "gif_create:UnsupportedForbiddenRegion", ...
        "透明禁入区域当前只支持collisionBox对象。");
end

halfSize = [ ...
    collisionObject.X, ...
    collisionObject.Y, ...
    collisionObject.Z]/2;

localVertices = [ ...
    -1 -1 -1
     1 -1 -1
     1  1 -1
    -1  1 -1
    -1 -1  1
     1 -1  1
     1  1  1
    -1  1  1] .* halfSize;

homogeneousVertices = [ ...
    localVertices,ones(8,1)].';

worldVertices = ...
    (collisionObject.Pose*homogeneousVertices).';

faces = [ ...
    1 2 3 4
    5 8 7 6
    1 5 6 2
    2 6 7 3
    3 7 8 4
    4 8 5 1];

patchHandle = patch( ...
    ax, ...
    "Vertices",worldVertices(:,1:3), ...
    "Faces",faces, ...
    "FaceColor",faceColor, ...
    "FaceAlpha",faceAlpha, ...
    "EdgeColor",0.65*faceColor, ...
    "EdgeAlpha",0.90, ...
    "LineWidth",1.5, ...
    "DisplayName","禁入区域");

end


function limits = calculatePlotLimits(obstacle,tcpPositions)

minimumPoint = min(tcpPositions,[],1);
maximumPoint = max(tcpPositions,[],1);

if isfield(obstacle,"fixed") && ...
        isfield(obstacle.fixed,"metadata")

    for k = 1:min( ...
            numel(obstacle.env), ...
            numel(obstacle.fixed.metadata))

        center = tform2trvec(obstacle.env{k}.Pose);
        sizeVector = ...
            obstacle.fixed.metadata(k).planningSize;

        radius = 0.5*norm(sizeVector);

        minimumPoint = min( ...
            minimumPoint,center-radius);

        maximumPoint = max( ...
            maximumPoint,center+radius);
    end
end


rangeValue = maximumPoint-minimumPoint;
margin = max(0.08,0.08*max(rangeValue));

limits = [ ...
    minimumPoint(1)-margin,maximumPoint(1)+margin
    minimumPoint(2)-margin,maximumPoint(2)+margin
    minimumPoint(3)-margin,maximumPoint(3)+margin
];

end


function limits = calculatePathPlotLimits(tcpPositions)

minimumPoint = min(tcpPositions,[],1);
maximumPoint = max(tcpPositions,[],1);
rangeValue = maximumPoint-minimumPoint;
margin = max(0.12,0.15*max(rangeValue));
limits = [ ...
    minimumPoint(1)-margin,maximumPoint(1)+margin
    minimumPoint(2)-margin,maximumPoint(2)+margin
    max(0,minimumPoint(3)-margin),maximumPoint(3)+margin
];

end


function limits = calculateWorkspacePlotLimits(cfg,tcpPositions)

TWorldCenter = getTransform( ...
    cfg.robot,cfg.qHome, ...
    cfg.manufacturer.workspaceCenterBody);
center = TWorldCenter(1:3,4).';
TFlangeTCP = getTransform( ...
    cfg.robot,cfg.qHome,cfg.eeName,cfg.flangeName);
radius = cfg.manufacturer.maximumReach + ...
    norm(tform2trvec(TFlangeTCP));
minimumPoint = min([tcpPositions;center-radius],[],1);
maximumPoint = max([tcpPositions;center+radius],[],1);
margin = 0.05;
limits = [ ...
    minimumPoint(1)-margin,maximumPoint(1)+margin
    minimumPoint(2)-margin,maximumPoint(2)+margin
    minimumPoint(3)-margin,maximumPoint(3)+margin
];

end


function validatePlotLimits(plotLimits)

if ~isequal(size(plotLimits),[3,2]) || ...
        any(~isfinite(plotLimits),"all") || ...
        any(plotLimits(:,2) <= plotLimits(:,1))

    error( ...
        "gif_create:InvalidPlotLimits", ...
        "options.plotLimits必须是有效的3×2矩阵[x;y;z]。");
end

end


function textValue = formatJointAngleText(q)

qDegree = rad2deg(q(:).');
textValue = "joint angle:";

for k = 1:numel(qDegree)
    textValue = textValue + sprintf( ...
        "   q%d = %7.2f°",k,qDegree(k));
end

end
