function coax_tiltrotor_joystick_ref_sfunc(block)
%COAX_TILTROTOR_JOYSTICK_REF_SFUNC Convert raw joystick axes to ref_cmd.
%
% 中文说明：
% 本 S-Function 接收 Joystick Input 模块的连续 axes 输出，不读取 buttons
% 或 POV。它把摇杆量积分成控制器需要的参考指令：
%
%   ref_cmd = [x_ref; y_ref; z_ref; psi_ref]
%
% 当前手柄映射：
%   右摇杆前后 axis_4 -> x_ref 变化率
%   右摇杆左右 axis_5 -> y_ref 变化率
%   左摇杆前后 axis_2 -> z_ref 变化率
%   左摇杆左右 axis_1 -> psi_ref 变化率
%
% NED 坐标中 z_E 向下，所以 z_ref 变小表示飞行器上升。

% Current cleaned mapping:
%   right stick forward/back axis_4 -> x_ref rate
%   right stick left/right    axis_5 -> y_ref rate
%   left stick forward/back  axis_2 -> z_ref rate
%   left stick left/right    axis_1 -> psi_ref rate
setup(block);
end

function setup(block)
% 中文：输入端口是 raw axes 向量，输出端口是 4 维参考指令 ref_cmd。
p = evalin('base', 'p');

block.NumInputPorts = 1;
block.NumOutputPorts = 1;

block.SetPreCompInpPortInfoToDynamic;
block.InputPort(1).Dimensions = p.joystick.num_axes;
block.InputPort(1).DatatypeID = 0;
block.InputPort(1).Complexity = 'Real';
block.InputPort(1).DirectFeedthrough = true;

block.SetPreCompOutPortInfoToDynamic;
block.OutputPort(1).Dimensions = 4;
block.OutputPort(1).DatatypeID = 0;
block.OutputPort(1).Complexity = 'Real';

sample_time = p.sim.fixed_step;
if isfield(p.joystick, 'sample_time')
    sample_time = p.joystick.sample_time;
end
block.SampleTimes = [sample_time 0];
block.SimStateCompliance = 'DefaultSimState';

block.RegBlockMethod('PostPropagationSetup', @PostPropagationSetup);
block.RegBlockMethod('InitializeConditions', @InitializeConditions);
block.RegBlockMethod('Outputs', @Outputs);
block.RegBlockMethod('Update', @Update);
end

function PostPropagationSetup(block)
% 中文：DWork 保存积分后的 [x_ref; y_ref; z_ref; psi_ref]。
block.NumDworks = 1;
block.Dwork(1).Name = 'ref_cmd';
block.Dwork(1).Dimensions = 4;
block.Dwork(1).DatatypeID = 0;
block.Dwork(1).Complexity = 'Real';
block.Dwork(1).UsedAsDiscState = true;
end

function InitializeConditions(block)
% 中文：仿真开始时参考指令从 p.joystick.ref0 开始。
p = evalin('base', 'p');
ref0 = zeros(4, 1);
if isfield(p.joystick, 'ref0')
    ref0 = p.joystick.ref0(:);
end
block.Dwork(1).Data = ref0;
end

function Outputs(block)
% 中文：输出当前积分后的参考指令。
block.OutputPort(1).Data = block.Dwork(1).Data;
end

function Update(block)
% 中文：读取 raw axes，经死区和方向修正后积分成位置/偏航参考。
p = evalin('base', 'p');
axes_vec = block.InputPort(1).Data(:);
dt = block.SampleTimes(1);

u_forward = read_axis(axes_vec, p.joystick.axis.forward, p.joystick.sign.forward, p.joystick.deadband);
u_right = read_axis(axes_vec, p.joystick.axis.right, p.joystick.sign.right, p.joystick.deadband);
u_up = read_axis(axes_vec, p.joystick.axis.vertical, p.joystick.sign.vertical, p.joystick.deadband);
u_yaw = read_axis(axes_vec, p.joystick.axis.yaw, p.joystick.sign.yaw, p.joystick.deadband);

% 公式：
%   dot(x_ref)   = max_xy_speed  * u_forward
%   dot(y_ref)   = max_xy_speed  * u_right
%   dot(z_ref)   = -max_z_speed  * u_up
%   dot(psi_ref) = max_yaw_rate  * u_yaw
% 其中 u_up > 0 表示上升，而 NED 下上升对应 z_ref 减小。
ref_dot = [p.joystick.max_xy_speed * u_forward;
           p.joystick.max_xy_speed * u_right;
          -p.joystick.max_z_speed * u_up;
           p.joystick.max_yaw_rate * u_yaw];

ref = block.Dwork(1).Data(:) + dt * ref_dot;
ref = apply_ref_limits(ref, p.joystick.ref_limits);
block.Dwork(1).Data = ref;
end

function y = read_axis(axes_vec, idx, sgn, deadband)
% 中文：读取第 idx 路 axes，做方向修正和死区处理。
y = 0.0;
if idx < 1 || idx > numel(axes_vec)
    return;
end

y = apply_deadband(sgn * axes_vec(idx), deadband);
end

function y = apply_deadband(x, deadband)
% 中文：中心死区，避免摇杆回中抖动导致参考指令漂移。
deadband = min(max(deadband, 0), 0.95);
if abs(x) <= deadband
    y = 0.0;
else
    y = sign(x) * (abs(x) - deadband) / (1 - deadband);
end
end

function ref = apply_ref_limits(ref, lim)
% 中文：限制参考范围，避免长时间推杆后参考点无限漂移。
ref(1) = saturate(ref(1), lim.x(1), lim.x(2));
ref(2) = saturate(ref(2), lim.y(1), lim.y(2));
ref(3) = saturate(ref(3), lim.z(1), lim.z(2));
ref(4) = saturate(ref(4), lim.psi(1), lim.psi(2));
end

function y = saturate(x, lo, hi)
% 中文：标量限幅函数。
y = min(max(x, lo), hi);
end
