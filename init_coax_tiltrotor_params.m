function p = init_coax_tiltrotor_params()
%INIT_COAX_TILTROTOR_PARAMS Initialize parameters for the coaxial SO(3) model.
%
% 中文说明：
% 本文件是整个 SO(3) 共轴双桨模型的参数入口。Simulink 模型、控制器、
% S-Function 和后处理脚本都从结构体 p 中读取参数。
%
% 运行本函数后，会把 p 写入 MATLAB base workspace：
%   assignin('base', 'p', p)
% 这样 Level-2 MATLAB S-Function 在仿真时可以通过 evalin('base','p')
% 读取同一套参数。

% 模型名称：
% build_coax_tiltrotor_simulink_model.m 会用这个名字创建/覆盖 .slx。
p.model_name = 'coax_tiltrotor_control_dynamics';

% 仿真设置：
% fixed_step 是固定步长求解器步长，单位 s。
% stop_time 是仿真总时长，单位 s。
% 运行 run_coax_tiltrotor_demo(show_viewers, fixed_step) 时，
% 第二个参数可以临时覆盖 p.sim.fixed_step。
p.sim.fixed_step = 0.02;
p.sim.stop_time = 15.0;
p.sim.enable_logging = true;
p.sim.enable_scopes = true;

% 实时同步设置：
%   enable_realtime_sync：
%       是否在 Simulink 模型中加入 Simulink Desktop Real-Time 的
%       Real-Time Synchronization 块。
%       普通 demo 默认为 false；接手柄实时控制时由
%       run_coax_tiltrotor_realtime.m 改为 true。
%
%   rt_sync_max_missed_ticks：
%       允许连续错过的实时节拍数。数值太小会更容易报错，数值太大则
%       可能掩盖模型跟不上真实时间的问题。
%
%   rt_sync_yield_when_waiting：
%       等待真实时间时是否把 CPU 时间片让给操作系统。接手柄和图形显示时
%       设为 true 更友好。
p.sim.enable_realtime_sync = false;
p.sim.rt_sync_max_missed_ticks = 10;
p.sim.rt_sync_yield_when_waiting = true;

% 坐标系约定：
% 地面系 E 使用 NED：
%   X_E 向前/北，Y_E 向右/东，Z_E 向下
% 机体系 B 使用 FRD：
%   x_B 向前，y_B 向右，z_B 向下
%
% 基本物理参数：
%   g：重力加速度，单位 m/s^2
%   m：飞行器质量，单位 kg
%   I：机体系下转动惯量矩阵，单位 kg*m^2
%   h：桨毂相对质心的高度，单位 m
p.g = 9.81;
p.m = 2.20;
p.I = diag([0.045, 0.050, 0.080]);
p.h = 0.18;

% 桨毂位置向量：
%   r_h^B = [0; 0; -h]
% 因为 z_B 正方向向下，所以 -h 表示桨毂在质心上方。
%
% 推力力矩公式中使用：
%   M_T^B = r_h^B x F_T^B
p.rh_B = [0; 0; -p.h];

% 共轴双桨气动系数：
%   kT：推力系数
%   kQ：反扭矩系数
%
% 对应公式：
%   T = kT * (Omega_u^2 + Omega_l^2)
%   DeltaQ = kQ * (Omega_l^2 - Omega_u^2)
%
% 其中：
%   Omega_u：上桨转速
%   Omega_l：下桨转速
%   T：总推力
%   DeltaQ：上下桨反扭矩差
p.kT = 3.00e-5;
p.kQ = 1.50e-6;

% 执行器/控制量限幅：
%   tilt：串联舵机倾转角 alpha、beta 的最大幅值
%   yaw_rate：偏航角速度指令限幅
%   total_thrust：总推力限幅
%   Omega：上下桨转速限幅
%
% 这些限幅会同时用于控制器和动力学模型，避免命令超出物理范围。
p.limits.tilt = deg2rad(15);
p.limits.yaw_rate = deg2rad(60);
p.limits.total_thrust = [0.35 * p.m * p.g; 1.80 * p.m * p.g];
p.limits.Omega = [0.0; 900.0];

% 悬停配平：
% 悬停时要求：
%   T_hover = m*g
%   DeltaQ_hover = 0
%
% 对称共轴模型下，上下桨转速相等：
%   Omega_u = Omega_l = Omega_hover
%
% 由公式：
%   m*g = kT * (Omega_hover^2 + Omega_hover^2)
% 得：
%   Omega_hover = sqrt(m*g / (2*kT))
p.trim.Omega_hover = sqrt((p.m * p.g) / (2 * p.kT));
p.trim.T_hover = 2 * p.kT * p.trim.Omega_hover^2;
p.trim.DeltaQ_hover = 0.0;

% 控制器增益：
%
% 位置环：
%   e_pos = r_ref - rE
%   a_cmd^E = Kp_pos * e_pos - Kd_pos * vE
%   a_cmd^E 会再经过 acc_limit 限幅，避免水平倾转命令过大。
%
% 姿态阻尼：
%   用显示欧拉角 phi、theta 和角速度 p、q 做滚转/俯仰阻尼，
%   抑制桨毂高度 h 带来的倾转力矩。
%
% 偏航环：
%   psi_err = psi_ref - psi
%   r_cmd = Kp_yaw * psi_err
%
% 角速度环：
%   M_cmd 近似由 rate.kp .* rate_error 给出。
%
% 当前这组是比初版更快的手柄/轨迹跟踪整定：
%   - 水平位置环明显加硬；
%   - 速度阻尼同步增加，减少来回晃；
%   - 姿态/角速度阻尼增加，抑制倾转后的摆动。
p.ctrl.pos.kp = [2.20; 2.20; 3.80];
p.ctrl.pos.kd = [2.50; 2.50; 3.10];
p.ctrl.acc_limit.xy = 3.0;
p.ctrl.acc_limit.z = 2.5;
p.ctrl.att.kp = [6.50; 6.50];
p.ctrl.yaw.kp = 2.80;
p.ctrl.rate.kp = [0.66; 0.70; 0.52];

% Demo 参考指令：
% 这些值会写入 Simulink 中的 Step 模块。
%
% t_x, t_y, t_z, t_psi：
%   各参考指令开始阶跃的时间。
%
% x_ref, y_ref, z_ref：
%   位置参考，单位 m。
%   注意 NED 中 z 向下，所以 z_ref = -0.4 表示上升 0.4 m。
%
% psi_ref：
%   偏航角参考，单位 rad。
p.demo.t_x = 2.0;
p.demo.t_y = 5.0;
p.demo.t_z = 8.0;
p.demo.t_psi = 10.0;
p.demo.x_ref = 1.0;
p.demo.y_ref = 0.6;
p.demo.z_ref = -0.4;
p.demo.psi_ref = deg2rad(20);

% 手柄参考指令设置：
%   enable：
%       false 时使用 Step 参考指令；true 时使用 Joystick Input 生成 ref_cmd。
%
%   num_axes：
%       Joystick Input 输出的 axes 向量长度。当前手柄标定得到 5 路 raw axes。
%
%   axis.forward/right/vertical/yaw：
%       来自 test_shoubing.slx 的标定结果：
%       右摇杆左右 = axis_4 -> 画面左右位置 x_ref
%       右摇杆前后 = axis_5 -> 画面上下位置 y_ref
%       左摇杆前后 = axis_2 -> 高度 z_ref
%       左摇杆左右 = axis_1 -> 偏航 psi_ref
%
%   sign.*：
%       方向修正。当前定义：
%       右摇杆右推 -> x_ref 增大；
%       右摇杆前推 -> y_ref 增大；
%       左摇杆前推 -> z_ref 减小，即 NED 坐标下上升；
%       左摇杆右推 -> psi_ref 增大。
%
%   max_*：
%       把摇杆 [-1,1] 映射为参考指令变化率。
%       JoystickReference 输出的是积分后的 [x_ref; y_ref; z_ref; psi_ref]。
p.joystick.enable = false;
p.joystick.id = 1;
p.joystick.num_axes = 5;
p.joystick.sample_time = p.sim.fixed_step;
p.joystick.deadband = 0.08;
p.joystick.axis.forward = 4;
p.joystick.axis.right = 5;
p.joystick.axis.vertical = 2;
p.joystick.axis.yaw = 1;
p.joystick.sign.forward = 1;
p.joystick.sign.right = -1;
p.joystick.sign.vertical = -1;
p.joystick.sign.yaw = 1;
p.joystick.max_xy_speed = 0.80;
p.joystick.max_z_speed = 0.35;
p.joystick.max_yaw_rate = deg2rad(35);
p.joystick.ref0 = [0; 0; 0; 0];
p.joystick.ref_limits.x = [-4.0; 4.0];
p.joystick.ref_limits.y = [-4.0; 4.0];
p.joystick.ref_limits.z = [-1.5; 0.5];
p.joystick.ref_limits.psi = deg2rad([-180; 180]);

% 显示和节拍设置：
%   enable_realtime：是否启用实时显示器
%   draw_dt：实时显示刷新间隔，单位 s
%   pacing_rate：Simulink 节拍速度，1.0 约等于真实时间
%
% open_post_dashboard：
%   是否仿真结束后自动打开 2D dashboard。
%   当前为 false，因为用户希望不自动弹出该窗口。
%
% open_post_replay：
%   是否仿真结束后自动打开 3D 回放。
%
% open_post_trajectory：
%   是否仿真结束后自动打开轨迹图。
p.viewer.enable_realtime = usejava('desktop');
p.viewer.draw_dt = 0.03;
p.viewer.history_seconds = 30.0;
p.viewer.pacing_rate = 1.0;
p.viewer.open_post_dashboard = false;
p.viewer.open_post_replay = false;
p.viewer.open_post_trajectory = true;

% SO(3) 刚体初始状态：
%
% 状态向量定义：
%   x = [rE(3); vB(3); reshape(R_EB,9,1); omegaB(3)]
%
% 各部分含义：
%   rE：地面系位置
%   vB：机体系速度
%   R_EB：姿态矩阵，机体系 B 到地面系 E
%   omegaB：机体系角速度 [p; q; r]
%
% 初始条件：
%   rE(0) = [0;0;0]
%   vB(0) = [0;0;0]
%   R_EB(0) = I
%   omegaB(0) = [0;0;0]
p.ic_rigidbody = zeros(18, 1);
p.ic_rigidbody(7:15) = reshape(eye(3), 9, 1);

% 把参数结构体 p 写入 base workspace。
% S-Function 中会用：
%   p = evalin('base', 'p')
% 来读取这些参数。
assignin('base', 'p', p);
end
