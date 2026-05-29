function coax_tiltrotor_controller_sfunc(block)
%COAX_TILTROTOR_CONTROLLER_SFUNC Level-2 MATLAB S-function wrapper.
%
% 中文说明：
% 本文件是控制器的 Simulink S-Function 外壳，真正的控制律在
% coax_tiltrotor_controller.m 中实现。它的任务是把 Simulink 端口信号
% 整理成控制器函数需要的输入，并把控制器输出送回 Simulink。
%
% 端口一一对应：
%   输入 1：SO(3) 刚体状态 x_rb，18x1
%       x_rb = [rE(3); vB(3); vec(R_EB)(9); omegaB(3)]
%   输入 2：参考指令 ref_cmd，4x1
%       ref_cmd = [x_ref; y_ref; z_ref; psi_ref]
%   输出  ：物理量命令 u_cmd，4x1
%       u_cmd = [T_total_N; M_yaw_Nm; alpha_rad; beta_rad]
%
% 控制公式对应关系：
%   位置误差：
%       e_pos = r_ref - rE
%   期望加速度：
%       a_cmd^E = Kp_pos * e_pos - Kd_pos * vE
%   期望推力：
%       F_T,des^E = m * (a_cmd^E - g * e3)
%   转到机体系：
%       F_T,des^B = R_EB' * F_T,des^E
%   桨盘法向量：
%       n_des^B = -F_T,des^B / |F_T,des^B|
%   串联舵机逆解：
%       beta  = asin(-n_y)
%       alpha = atan2(n_x, n_z)
%   物理量接口：
%       T_total_N 给动力学模型使用，也可由电机表换算为油门百分比。
%       M_yaw_Nm 先做弱阻尼/弱保持；无磁罗盘或视觉时不承诺长期 yaw hold。
%
% 注意：
%   这个 S-Function 不直接写公式代码，只负责端口包装；
%   上面的公式在 coax_tiltrotor_controller.m 中逐项实现。

setup(block);
end

function setup(block)
% 声明端口数量：
% 两个输入端口：状态 x_rb、参考 ref_cmd。
% 一个输出端口：物理量命令 u_cmd。
block.NumInputPorts = 2;
block.NumOutputPorts = 1;

% 先让 Simulink 建立动态端口信息，再在下面固定端口维度和类型。
block.SetPreCompInpPortInfoToDynamic;
block.SetPreCompOutPortInfoToDynamic;

% 输入端口 1：SO(3) 刚体完整状态。
% x_rb = [rE(3); vB(3); vec(R_EB)(9); omegaB(3)]
block.InputPort(1).Dimensions = 18;
block.InputPort(1).DatatypeID = 0;
block.InputPort(1).Complexity = 'Real';
block.InputPort(1).DirectFeedthrough = true;

% 输入端口 2：位置和偏航角参考指令。
% ref_cmd = [x_ref; y_ref; z_ref; psi_ref]
block.InputPort(2).Dimensions = 4;
block.InputPort(2).DatatypeID = 0;
block.InputPort(2).Complexity = 'Real';
block.InputPort(2).DirectFeedthrough = true;

% 输出端口：送入动力学模型的四个物理量命令。
% u_cmd = [T_total_N; M_yaw_Nm; alpha_rad; beta_rad]
block.OutputPort(1).Dimensions = 4;
block.OutputPort(1).DatatypeID = 0;
block.OutputPort(1).Complexity = 'Real';

% 连续采样时间：
% 控制器在 Simulink 求解器的主步上计算输出。
block.SampleTimes = [0 0];
block.SimStateCompliance = 'DefaultSimState';

% 控制器自身没有连续状态，只需要注册 Outputs 回调。
block.RegBlockMethod('Outputs', @Outputs);
end

function Outputs(block)
% Outputs 回调对应 Simulink 中“控制器模块”的输出计算。
% 这里把两个输入端口拼成：
%   [x_rb; ref_cmd]
% 然后调用普通 MATLAB 控制器函数：
%   u_cmd = coax_tiltrotor_controller([x_rb; ref_cmd])
x = block.InputPort(1).Data;
ref = block.InputPort(2).Data;
block.OutputPort(1).Data = coax_tiltrotor_controller([x; ref]);
end
