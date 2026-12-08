function report = prepare_au_i5_analytical_ik( ...
    cfg,outputFolder,forceRegenerate)
%PREPARE_AU_I5_ANALYTICAL_IK 一次性生成AUBO i5闭式IK函数。
%
% 该准备步骤不计入每个目标的29 s在线规划时间。若当前URDF的六轴
% 结构不满足Pieper型解析IK条件，函数会明确报告不兼容；在线规划器
% 随后自动使用限时数值IK，不会降低原有能力。

if nargin < 1 || isempty(cfg)
    cfg = au_i5_config( ...
        "pedestal",[-0.35,-0.2,1.15], ...
        deg2rad([0,180,0]));
end
if nargin < 2 || isempty(outputFolder)
    outputFolder = fileparts(mfilename("fullpath"));
end
if nargin < 3 || isempty(forceRegenerate)
    forceRegenerate = false;
end

if ~(islogical(forceRegenerate) && ...
        isscalar(forceRegenerate))
    error("forceRegenerate必须是逻辑标量。");
end

outputFolder = string(outputFolder);
if ~isscalar(outputFolder) || ...
        ~isfolder(outputFolder)
    error("outputFolder必须是已存在的文件夹。");
end

functionName = string( ...
    cfg.ik.analyticalFunctionName);
if ~isvarname(char(functionName))
    error("解析IK函数名不是有效MATLAB标识符：%s", ...
        functionName);
end

outputFile = fullfile( ...
    outputFolder,functionName+".m");

report = struct();
report.success = false;
report.generated = false;
report.reusedExisting = false;
report.functionName = functionName;
report.outputFile = outputFile;
report.isValidGroupForIK = false;
report.kinematicGroup = [];
report.kinematicGroupConfigIdx = [];
report.message = "";

if isfile(outputFile) && ~forceRegenerate
    addpath(outputFolder);
    rehash;
    report.success = ...
        exist(char(functionName),"file") == 2;
    report.reusedExisting = report.success;
    report.message = ...
        "existing_analytical_ik_function_reused";
    return;
end

kinematicGroup = struct( ...
    "BaseName",char(cfg.baseName), ...
    "EndEffectorBodyName",char(cfg.eeName));

try
    analyticalSolver = ...
        analyticalInverseKinematics( ...
            cfg.robot, ...
            "KinematicGroup",kinematicGroup);
catch ME
    report.message = ...
        "analytical_solver_construction_failed:" + ...
        string(ME.message);
    return;
end

report.isValidGroupForIK = ...
    logical(analyticalSolver.IsValidGroupForIK);
report.kinematicGroup = ...
    analyticalSolver.KinematicGroup;
report.kinematicGroupConfigIdx = ...
    analyticalSolver.KinematicGroupConfigIdx;

if ~report.isValidGroupForIK
    report.message = ...
        "urdf_kinematic_group_not_supported_by_analytical_ik";
    return;
end

% 在线求解器按cfg的完整六关节行向量解释解析IK输出。当前AUBO模型
% 的目标组应覆盖全部六个活动关节且顺序一致；若URDF改变导致映射不再
% 是1:nq，宁可明确回退数值IK，也不能静默错配关节。
if ~isequal( ...
        analyticalSolver.KinematicGroupConfigIdx(:).', ...
        1:cfg.nq)
    report.message = ...
        "analytical_ik_joint_mapping_is_not_full_identity";
    return;
end

previousFolder = pwd;
cleanup = onCleanup(@() cd(previousFolder));
cd(outputFolder);

try
    generateIKFunction( ...
        analyticalSolver,functionName);
catch ME
    report.message = ...
        "analytical_function_generation_failed:" + ...
        string(ME.message);
    return;
end

rehash;
report.generated = isfile(outputFile);
report.success = ...
    report.generated && ...
    exist(char(functionName),"file") == 2;

if report.success
    report.message = "analytical_ik_function_ready";
else
    report.message = ...
        "generated_function_not_found_after_generation";
end

end
