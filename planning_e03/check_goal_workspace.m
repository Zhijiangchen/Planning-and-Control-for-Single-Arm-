function report = check_goal_workspace( ...
    cfg,obstacle,TWorldTCPGoal)
%CHECK_GOAL_WORKSPACE Fast necessary geometric test before IK/RRT.
%
% The manufacturer envelope is represented by a sphere with the coaxial
% central cylinder removed.  The supplied goal is a TCP pose, so the
% fixed flange-to-TCP transform is removed before testing the manufacturer
% flange envelope.  The complete flange-to-TCP tool segment, expanded by
% the configured tool radius, is then tested against every environment box.
%
% Passing this test means "geometrically possible", not guaranteed IK.
% Orientation, joint limits, self collision and whole-arm/environment
% collision remain the responsibility of the downstream exact checks.

validateattributes(TWorldTCPGoal,{'numeric'}, ...
    {"real","finite","size",[4,4]},mfilename,"TWorldTCPGoal");

TFlangeTCP = getTransform( ...
    cfg.robot,cfg.qHome,cfg.eeName,cfg.flangeName);
TWorldFlangeGoal = TWorldTCPGoal/TFlangeTCP;

TWorldCenter = getTransform( ...
    cfg.robot,cfg.qHome, ...
    cfg.manufacturer.workspaceCenterBody);
TWorldWorkspace = cfg.frames.TWorldBase;
TWorldWorkspace(1:3,4) = TWorldCenter(1:3,4);
TWorkspaceFlange = TWorldWorkspace\TWorldFlangeGoal;

flangeWorkspace = tform2trvec(TWorkspaceFlange);
sphericalRadius = norm(flangeWorkspace);
cylindricalRadius = norm(flangeWorkspace(1:2));
outerRadius = cfg.manufacturer.maximumReach;
innerRadius = ...
    cfg.manufacturer.workspaceInnerCylinderRadius;
tolerance = 1e-9;

report = struct();
report.accepted = false;
report.reason = "";
report.classification = "geometrically_unreachable";
report.TWorldFlangeGoal = TWorldFlangeGoal;
report.TFlangeTCP = TFlangeTCP;
report.workspaceCenterWorld = TWorldCenter(1:3,4).';
report.flangePositionWorkspace = flangeWorkspace;
report.sphericalRadius = sphericalRadius;
report.cylindricalRadius = cylindricalRadius;
report.outerRadius = outerRadius;
report.innerCylinderRadius = innerRadius;
report.toolObstacleName = "";

if sphericalRadius > outerRadius+tolerance
    report.reason = "outside_manufacturer_outer_sphere";
    return;
end

if cylindricalRadius < innerRadius-tolerance
    report.reason = "inside_manufacturer_excluded_cylinder";
    return;
end

flangeWorld = tform2trvec(TWorldFlangeGoal);
tcpWorld = tform2trvec(TWorldTCPGoal);
toolRadius = cfg.toolCollision.radius;

if isfield(obstacle,"checkEnvironment") && ...
        obstacle.checkEnvironment && ...
        isfield(obstacle,"env")
    for objectIndex = 1:numel(obstacle.env)
        object = obstacle.env{objectIndex};
        if ~isa(object,"collisionBox")
            continue;
        end

        segmentObject = transformSegmentToObject( ...
            flangeWorld,tcpWorld,object.Pose);
        halfSize = 0.5*[object.X,object.Y,object.Z] + ...
            toolRadius;

        if segmentIntersectsBox( ...
                segmentObject(1,:),segmentObject(2,:),halfSize)
            report.reason = "goal_tool_inside_environment_obstacle";
            if isfield(obstacle,"fixed") && ...
                    isfield(obstacle.fixed,"metadata") && ...
                    objectIndex <= numel(obstacle.fixed.metadata)
                report.toolObstacleName = string( ...
                    obstacle.fixed.metadata(objectIndex).name);
            else
                report.toolObstacleName = ...
                    "environment_object_"+objectIndex;
            end
            return;
        end
    end
end

report.accepted = true;
report.reason = "inside_geometric_candidate_workspace";
report.classification = "geometrically_possible_requires_exact_ik";

end


function segmentObject = transformSegmentToObject(p0,p1,TWorldObject)

TObjectWorld = inv(TWorldObject);
segmentObject = zeros(2,3);
segmentObject(1,:) = tform2trvec( ...
    TObjectWorld*trvec2tform(p0));
segmentObject(2,:) = tform2trvec( ...
    TObjectWorld*trvec2tform(p1));

end


function intersects = segmentIntersectsBox(p0,p1,halfSize)

direction = p1-p0;
tMinimum = 0;
tMaximum = 1;

for axisIndex = 1:3
    if abs(direction(axisIndex)) < 1e-12
        if abs(p0(axisIndex)) > halfSize(axisIndex)
            intersects = false;
            return;
        end
        continue;
    end

    t1 = (-halfSize(axisIndex)-p0(axisIndex))/ ...
        direction(axisIndex);
    t2 = ( halfSize(axisIndex)-p0(axisIndex))/ ...
        direction(axisIndex);
    tNear = min(t1,t2);
    tFar = max(t1,t2);
    tMinimum = max(tMinimum,tNear);
    tMaximum = min(tMaximum,tFar);

    if tMinimum > tMaximum
        intersects = false;
        return;
    end
end

intersects = true;

end
