clc;close all;clear
%%
%% 1. 文件
urdfFile = fullfile(pwd, ...
    "urdf","elfin3.urdf");

trajectoryFile = fullfile(pwd, ...
    "e03_rrt_control_reference.mat");

%% 2. 采样时间
Ts_ctrl = 0.004;          % 250 Hz
plantMaxStep = 0.001;     % Simscape最大步长

%% 3. 导入控制器标称模型
% robotNom = importrobot(urdfFile);
% robotNom.DataFormat = "column";
% robotNom.Gravity = [0 0 -9.81];
% show(robotNom)
% showdetails(robotNom);
robotNom = importrobot(urdfFile, ...
    "DataFormat", "column", ...
    "MaxNumBodies", 12);

robot.Gravity = [0 0 -9.81];

%% 4. 读入轨迹
%% 读取轨迹timeseries
D = load(trajectoryFile);

qTS   = D.qDesiredRef;
dqTS  = D.dqDesiredRef;
ddqTS = D.ddqDesiredRef;

assert(isa(qTS,   "timeseries"), ...
    "qDesiredRef必须是timeseries");

assert(isa(dqTS,  "timeseries"), ...
    "dqDesiredRef必须是timeseries");

assert(isa(ddqTS, "timeseries"), ...
    "ddqDesiredRef必须是timeseries");

%% 提取时间和数据
t       = double(qTS.Time(:));
q_ref   = double(squeeze(qTS.Data));
dq_ref  = double(squeeze(dqTS.Data));
ddq_ref = double(squeeze(ddqTS.Data));

%% 检查时间是否一致
assert(numel(dqTS.Time) == numel(t));
assert(numel(ddqTS.Time) == numel(t));

assert(max(abs(dqTS.Time(:) - t)) < 1e-10, ...
    "q和dq的时间向量不一致");

assert(max(abs(ddqTS.Time(:) - t)) < 1e-10, ...
    "q和ddq的时间向量不一致");

%% 检查数据尺寸
assert(size(q_ref,1) == numel(t));
assert(size(q_ref,2) == 6);

assert(isequal(size(q_ref),size(dq_ref)));
assert(isequal(size(q_ref),size(ddq_ref)));

assert(all(diff(t) > 0), ...
    "轨迹时间必须严格递增");

assert(all(isfinite(q_ref),"all"));
assert(all(isfinite(dq_ref),"all"));
assert(all(isfinite(ddq_ref),"all"));

%% 检查轨迹采样周期
dtTrajectory = diff(t);
Ts_traj = median(dtTrajectory);

fprintf("轨迹点数       = %d\n",numel(t));
fprintf("轨迹采样周期   = %.6f s\n",Ts_traj);
fprintf("轨迹采样频率   = %.2f Hz\n",1/Ts_traj);
fprintf("采样周期最大差 = %.3e s\n", ...
    max(abs(dtTrajectory - Ts_traj)));

%% 重新生成供Simulink使用的timeseries
%这一步可以统一名称，并确保Data为N×6
q_ref_ts = timeseries(q_ref,t);
q_ref_ts.Name = "q_ref";

dq_ref_ts = timeseries(dq_ref,t);
dq_ref_ts.Name = "dq_ref";

ddq_ref_ts = timeseries(ddq_ref,t);
ddq_ref_ts.Name = "ddq_ref";

%% 初始状态
q_initial  = q_ref(1,:).';
q_initial1 = reshape(q_initial,6,1);
dq_initial = dq_ref(1,:).';
disp(qTS.TimeInfo.Units);

fprintf("最大关节角   = %.3f\n",max(abs(q_ref),[],"all"));
fprintf("最大关节速度 = %.3f\n",max(abs(dq_ref),[],"all"));
fprintf("最大关节加速度 = %.3f\n",max(abs(ddq_ref),[],"all"));
%%
% T_hold = 5.0;
% t_hold = (0:Ts_ctrl:T_hold).';
% 
% q_ref_hold   = repmat(q_initial.', numel(t_hold), 1);
% dq_ref_hold  = zeros(numel(t_hold),6);
% ddq_ref_hold = zeros(numel(t_hold),6);
% 
% q_ref_ts = timeseries(q_ref_hold,t_hold);
% q_ref_ts.Name = "q_ref";
% 
% dq_ref_ts = timeseries(dq_ref_hold,t_hold);
% dq_ref_ts.Name = "dq_ref";
% 
% ddq_ref_ts = timeseries(ddq_ref_hold,t_hold);
% ddq_ref_ts.Name = "ddq_ref";
% 
% simulationStopTime = T_hold;
%% 6. 初始位置的等效关节惯量
M0 = massMatrix(robotNom,q_initial);
Jeq = diag(M0);  

%% 7. 位置内环PD初始参数
zetaPos = 1.10;

wnPos = [
    4.0
    4.0
    7.5
    8.8
    5.2
    5.2
];
Ksp = diag(Jeq .* wnPos.^2);
Ksd = diag(2 .* zetaPos .* Jeq .* wnPos);
%% 8. 速度内环PI初始参数
zetaVel = 0.7;
wnVel = [8;8;8;10;10;10];

Kvp = diag(2*zetaVel .* Jeq .* wnVel);
Kvi = diag(Jeq .* wnVel.^2);

%% 9. 速度模式外层位置修正
KqOuter = diag([2 2 2 3 3 3]);

%% 10. 速度限制
% 使用E03实际速度限制替换
dqMax = [3.14 2.35 2.61 3.14 2.56 3.14];

%% 11. 力矩限制
% 必须从厂家资料获得，以下不能直接作为最终实机参数
tauMax = [104;104;69;69;34;34];
tauMin = -tauMax;
%
simulationStopTime = t(end) + 2;
