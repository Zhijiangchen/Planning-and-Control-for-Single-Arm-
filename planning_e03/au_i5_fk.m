function result = au_i5_fk(cfg,q)
%AU_I5_FK AUBO i5正运动学统一接口。
%
% 输入：
%   cfg  - au_i5_config生成的配置
%   q    - 1×6或6×1关节角，单位rad
%
% 输出result：
%   TWorldBase, TBaseTCP, TWorldTCP
%   positionWorld, rpyWorld
%   positionBase,  rpyBase
%   compositionError
%
% 坐标约定：
%   TWorldTCP = TWorldBase*TBaseTCP
%   这里的world是rigidBodyTree真正的BaseName。

q = q(:).';

if numel(q) ~= cfg.nq
    error( ...
        "au_i5_fk:ConfigurationDimension", ...
        "q必须包含%d个关节角，当前为%d个。", ...
        cfg.nq,numel(q));
end

if any(~isfinite(q))
    error( ...
        "au_i5_fk:NonFiniteConfiguration", ...
        "q包含NaN或Inf。");
end

robotRootName = string(cfg.robot.BaseName);

if robotRootName ~= string(cfg.worldName)
    error( ...
        "au_i5_fk:WorldNameMismatch", ...
        "cfg.worldName=%s，但rigidBodyTree.BaseName=%s。", ...
        string(cfg.worldName),robotRootName);
end

% 不指定目标坐标系时，getTransform返回TCP相对于树根world的位姿。
TWorldTCP = getTransform( ...
    cfg.robot,q,cfg.eeName);

TWorldBase = getTransform( ...
    cfg.robot,q,cfg.baseName);

TBaseTCP = getTransform( ...
    cfg.robot,q,cfg.eeName,cfg.baseName);

compositionError = norm( ...
    TWorldTCP-TWorldBase*TBaseTCP, ...
    "fro");

if compositionError > 1e-9
    error( ...
        "au_i5_fk:TransformCompositionFailure", ...
        "TWorldTCP与TWorldBase*TBaseTCP不一致，误差为%.3e。", ...
        compositionError);
end

result = struct();
result.q = q;
result.worldName = string(cfg.worldName);
result.baseName = string(cfg.baseName);
result.eeName = string(cfg.eeName);

result.TWorldBase = TWorldBase;
result.TBaseTCP = TBaseTCP;
result.TWorldTCP = TWorldTCP;

result.positionWorld = tform2trvec(TWorldTCP);
result.rpyWorld = rotationToRPY(TWorldTCP(1:3,1:3));

result.positionBase = tform2trvec(TBaseTCP);
result.rpyBase = rotationToRPY(TBaseTCP(1:3,1:3));

result.compositionError = compositionError;

end


function rpy = rotationToRPY(rotationMatrix)
% MATLAB rotm2eul(...,"ZYX")返回[yaw,pitch,roll]。

yawPitchRoll = rotm2eul( ...
    rotationMatrix,"ZYX");

rpy = [ ...
    yawPitchRoll(3), ...
    yawPitchRoll(2), ...
    yawPitchRoll(1)];

end
