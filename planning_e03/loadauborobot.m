function robot = loadauborobot()
urdfFile = fullfile("urdf_e03/elfin_description/urdf","elfin3.urdf");

robot = importrobot(urdfFile);
robot.DataFormat = "row";
robot.Gravity = [0 0 -9.81];

%原机械臂末端
flangeName ="elfin_end_link";

%夹爪等效成一个长方体
L = 0.08;                  % 夹爪长度
W = 0.04;                  % 夹爪宽度
H = 0.03;                  % 夹爪厚度

%创建夹爪刚体
gripperBody = rigidBody("gripper_body");

%创建固定关节
gripperJoint = rigidBodyJoint("gripper_fixed_joint","fixed");

%夹爪坐标系相对于原末端坐标系：
% 沿法兰局部Z轴正方向平移8 cm
T_flange_gripper = trvec2tform([0 0 L/2]);

setFixedTransform(gripperJoint,T_flange_gripper);
%将固定关节连接到夹爪刚体
gripperBody.Joint = gripperJoint;

%添加视觉模型
addVisual(gripperBody,"Box",[W H L]);

% 添加碰撞模型
gripperCollision = collisionBox(W,H,L);
addCollision(gripperBody,gripperCollision);


%将夹爪添加到原末端法兰
addBody(robot,gripperBody,flangeName);

%新TCP
tcpBody = rigidBody("gripper_tcp");
tcpJoint = rigidBodyJoint("gripper_tcp_fixed_joint","fixed");

setFixedTransform(tcpJoint,trvec2tform([0 0 L/2]));

tcpBody.Joint = tcpJoint;

addBody(robot,tcpBody,"gripper_body");

tcpName = "gripper_tcp";

disp('机器人模型加载完成！');
disp(['TCP名称：', tcpName]);
showdetails(robot);  % 显示所有关节和刚体信息
end