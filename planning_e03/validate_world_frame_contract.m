function report = ...
    validate_world_frame_contract(cfg,obstacle,qTest)
%VALIDATE_WORLD_FRAME_CONTRACT 检查world/base_link/TCP/障碍物坐标一致性。

if nargin < 3 || isempty(qTest)
    qTest = cfg.qHome;
end

qTest = qTest(:).';

if string(cfg.robot.BaseName) ~= string(cfg.worldName)
    error( ...
        "validate_world_frame_contract:RootMismatch", ...
        "rigidBodyTree根坐标系与cfg.worldName不一致。");
end

fk = au_i5_fk(cfg,qTest);

baseTransformError = norm( ...
    fk.TWorldBase-cfg.frames.TWorldBase, ...
    "fro");

if baseTransformError > 1e-9
    error( ...
        "validate_world_frame_contract:BaseTransformMismatch", ...
        "模型world→base_link与cfg.frames.TWorldBase不一致。");
end

if numel(obstacle.env) ~= ...
        numel(obstacle.fixed.metadata)
    error( ...
        "validate_world_frame_contract:EnvironmentMetadataMismatch", ...
        "obstacle.env有%d项，但metadata有%d项。", ...
        numel(obstacle.env), ...
        numel(obstacle.fixed.metadata));
end

environmentNames = string( ...
    {obstacle.fixed.metadata.name});

environmentPositionsWorld = zeros( ...
    numel(obstacle.env),3);

for k = 1:numel(obstacle.env)
    environmentPositionsWorld(k,:) = ...
        tform2trvec(obstacle.env{k}.Pose);
end

report = struct();
report.valid = true;
report.worldName = string(cfg.worldName);
report.robotRootName = string(cfg.robot.BaseName);
report.baseName = string(cfg.baseName);
report.eeName = string(cfg.eeName);
report.TWorldBase = fk.TWorldBase;
report.baseTransformError = baseTransformError;
report.fkCompositionError = fk.compositionError;
report.environmentCount = numel(obstacle.env);
report.environmentNames = environmentNames(:);
report.environmentPositionsWorld = ...
    environmentPositionsWorld;

fprintf( ...
    "坐标契约通过：world=%s，base=%s，TCP=%s，环境对象=%d。\n", ...
    report.worldName,report.baseName, ...
    report.eeName,report.environmentCount);

end
