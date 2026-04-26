function coax_tiltrotor_rigidbody_sfunc(block)
%COAX_TILTROTOR_RIGIDBODY_SFUNC Level-2 MATLAB S-function for SO(3) plant.
%
% 中文说明：
% 本文件是 SO(3) 刚体动力学模型的 Simulink S-Function 外壳。
% 它负责声明连续状态、初始化状态、输出状态，并把连续导数交给
% Simulink 求解器积分。真正的动力学公式在
% coax_tiltrotor_rigidbody_rhs.m 中实现。
%
% 端口和状态一一对应：
%   输入：
%       u_cmd = [Omega_u; Omega_l; alpha; beta]
%   连续状态：
%       x = [rE(3); vB(3); vec(R_EB)(9); omegaB(3)]
%   输出：
%       x_rb = x，经 SO(3) 正交化修正后的状态
%
% SO(3) 刚体动力学公式对应关系：
%   位置运动学：
%       rE_dot = R_EB * vB
%   姿态运动学：
%       R_EB_dot = R_EB * [omegaB]_x
%   机体系速度动力学：
%       vB_dot = F_B / m - omegaB x vB
%   角速度动力学：
%       omegaB_dot = I^(-1) * (M_B - omegaB x (I * omegaB))
%
% 力和力矩公式：
%   nB = Ry(alpha) * Rx(beta) * [0;0;1]
%   T = kT * (Omega_u^2 + Omega_l^2)
%   DeltaQ = kQ * (Omega_l^2 - Omega_u^2)
%   F_B = -T * nB + R_EB' * [0;0;m*g]
%   M_B = r_h^B x (-T*nB) + DeltaQ * nB
%
% SO(3) 约束修正：
%   R_EB <- 0.5 * R_EB * (3I - R_EB' * R_EB)

setup(block);
end

function setup(block)
% 一个输入端口：执行器命令 u_cmd。
% 一个输出端口：完整刚体状态 x_rb。
block.NumInputPorts = 1;
block.NumOutputPorts = 1;

% 先创建动态端口信息，再固定端口维度和数据类型。
block.SetPreCompInpPortInfoToDynamic;
block.SetPreCompOutPortInfoToDynamic;

% 输入端口：四个执行器命令。
% u_cmd = [Omega_u; Omega_l; alpha; beta]
block.InputPort(1).Dimensions = 4;
block.InputPort(1).DatatypeID = 0;
block.InputPort(1).Complexity = 'Real';
block.InputPort(1).DirectFeedthrough = false;

% 输出端口：18 维 SO(3) 刚体状态，用于控制器反馈和日志记录。
% x_rb = [rE; vB; vec(R_EB); omegaB]
block.OutputPort(1).Dimensions = 18;
block.OutputPort(1).DatatypeID = 0;
block.OutputPort(1).Complexity = 'Real';

% 连续状态数量为 18：
% rE 3 维，vB 3 维，R_EB 9 维，omegaB 3 维。
block.NumContStates = 18;
block.SampleTimes = [0 0];
block.SimStateCompliance = 'DefaultSimState';

% 注册三个关键回调：
%   InitializeConditions：给定初始状态
%   Outputs：输出当前状态
%   Derivatives：计算状态导数 x_dot
block.RegBlockMethod('InitializeConditions', @InitializeConditions);
block.RegBlockMethod('Outputs', @Outputs);
block.RegBlockMethod('Derivatives', @Derivatives);
end

function InitializeConditions(block)
% 初始化公式对应：
%   rE(0) = [0;0;0]
%   vB(0) = [0;0;0]
%   R_EB(0) = I
%   omegaB(0) = [0;0;0]
% 这些数值在 init_coax_tiltrotor_params.m 的 p.ic_rigidbody 中定义。
p = evalin('base', 'p');
block.ContStates.Data = p.ic_rigidbody;
end

function Outputs(block)
% 输出公式对应：
%   y = x
% 但输出前对 R_EB 做一次 SO(3) 正交化修正，避免数值积分误差导致
% R_EB' * R_EB 偏离单位阵。
block.OutputPort(1).Data = project_state(block.ContStates.Data);
end

function Derivatives(block)
% 导数回调对应四条核心动力学公式：
%   rE_dot      = R_EB * vB
%   R_EB_dot   = R_EB * [omegaB]_x
%   vB_dot      = F_B/m - omegaB x vB
%   omegaB_dot = I^(-1) * (M_B - omegaB x I*omegaB)
% 这里不直接展开公式，而是调用 coax_tiltrotor_rigidbody_rhs.m。
x = project_state(block.ContStates.Data);
u = block.InputPort(1).Data;
block.Derivatives.Data = coax_tiltrotor_rigidbody_rhs([x; u]);
end

function x = project_state(x)
% 状态投影函数：
% 只修正状态向量中的 R_EB 部分：
%   x(7:15) = vec(R_EB)
% 其他状态 rE、vB、omegaB 不修改。
R = reshape(x(7:15), 3, 3);
R = so3_project(R);
x(7:15) = reshape(R, 9, 1);
end

function R = so3_project(R)
% SO(3) 正交化公式：
%   R <- 0.5 * R * (3I - R'R)
% 作用：把数值积分后的 R 拉回到 R'R = I 附近。
I3 = eye(3);
R = 0.5 * R * (3 * I3 - R.' * R);
end
