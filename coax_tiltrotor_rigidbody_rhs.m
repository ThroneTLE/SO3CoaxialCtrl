function dx = coax_tiltrotor_rigidbody_rhs(u)
%COAX_TILTROTOR_RIGIDBODY_RHS SO(3) 刚体动力学右端项。
%
% 中文总说明：
% 本函数计算连续状态导数 dx，也就是 Simulink 积分器实际积分的
% 牛顿-欧拉刚体动力学方程。状态使用 SO(3) 姿态矩阵，而不是欧拉角。
%
% 状态向量：
%   x = [rE(3); vB(3); reshape(R_EB,9,1); omegaB(3)]
%
% 各部分含义：
%   rE      ：地面/世界坐标系 E 下的位置，NED，Z 向下
%   vB      ：机体系 B 下的平动速度
%   R_EB    ：姿态矩阵，把机体系向量转换到地面系
%             a_E = R_EB * a_B
%   omegaB  ：机体系 B 下的角速度 [p; q; r]
%
% 输入向量：
%   cmd = [Omega_u; Omega_l; alpha; beta]
%
% 各输入含义：
%   Omega_u ：上桨转速
%   Omega_l ：下桨转速
%   alpha   ：第一级串联舵机角，绕 y_B 轴
%   beta    ：第二级串联舵机角，绕内层 x' 轴
%
% 坐标系约定：
%   E 系使用 NED：X 向前/北，Y 向右/东，Z 向下
%   B 系使用 FRD：x 向前，y 向右，z 向下

% 参数结构体 p 位于 MATLAB base workspace。
% 这样 Simulink S-Function 和普通 MATLAB 调用使用同一套参数。
p = evalin('base', 'p');
u = u(:);

% Simulink 编译模型时，可能在信号尺寸尚未完全确定前调用本函数。
% 如果输入长度不足，返回 18 维零导数，避免编译阶段报错。
if numel(u) < 22
    dx = zeros(18, 1);
    return;
end

% 将拼接输入拆成：
%   x   ：18 维刚体状态
%   cmd ：4 维执行器命令
x = u(1:18);
cmd = u(19:22);

% 从状态向量中取出动力学需要的量。
% rE 没有在右端显式取出，因为位置导数只需要 R_EB 和 vB：
%   rE_dot = R_EB * vB
vB = x(4:6);
R_EB = so3_project(reshape(x(7:15), 3, 3));
omegaB = x(16:18);

% 对执行器输入做限幅保护。
% 即使未来控制器输出超限，动力学模型内部也保持在物理范围内。
Omega_u = clamp(cmd(1), p.limits.Omega(1), p.limits.Omega(2));
Omega_l = clamp(cmd(2), p.limits.Omega(1), p.limits.Omega(2));
alpha = clamp(cmd(3), -p.limits.tilt, p.limits.tilt);
beta = clamp(cmd(4), -p.limits.tilt, p.limits.tilt);

% 串联舵机桨盘法向量：
%   nB = Ry(alpha) * Rx(beta) * e3
%
% 展开后：
%   nB = [ sin(alpha)*cos(beta);
%         -sin(beta);
%          cos(alpha)*cos(beta) ]
nB = tilt_axis(alpha, beta);

% 共轴双桨推力和反扭矩差：
%   T      = kT * (Omega_u^2 + Omega_l^2)
%   DeltaQ = kQ * (Omega_l^2 - Omega_u^2)
T = p.kT * (Omega_u^2 + Omega_l^2);
DeltaQ = p.kQ * (Omega_l^2 - Omega_u^2);

% 机体系下的合力：
%
% 地面系重力：
%   Fg_E = [0; 0; m*g]
%
% 转到机体系：
%   Fg_B = R_EB' * Fg_E
%
% 推力方向与 nB 相反：
%   FT_B = -T * nB
%
% 合力：
%   F_B = FT_B + Fg_B
e3 = [0; 0; 1];
FT_B = -T * nB;
Fg_B = R_EB.' * (p.m * p.g * e3);
F_B = FT_B + Fg_B;

% 机体系下的合力矩：
%
% 桨毂相对质心位置：
%   r_h^B = [0; 0; -h]
%
% 推力产生的力矩：
%   M_T^B = r_h^B x FT_B
%
% 共轴反扭矩沿桨盘法向：
%   M_Q^B = DeltaQ * nB
%
% 总力矩：
%   M_B = M_T^B + M_Q^B
M_B = cross(p.rh_B, FT_B) + DeltaQ * nB;

% SO(3) 牛顿-欧拉刚体动力学：
%
% 1. 位置运动学：
%      rE_dot = R_EB * vB
%
% 2. 机体系速度动力学：
%      vB_dot = F_B/m - omegaB x vB
%    其中 -omegaB x vB 是旋转机体系下的导数修正项。
%
% 3. SO(3) 姿态运动学：
%      R_EB_dot = R_EB * [omegaB]_x
%
% 4. 欧拉转动方程：
%      omegaB_dot = I^(-1) * (M_B - omegaB x (I*omegaB))
rE_dot = R_EB * vB;
vB_dot = F_B / p.m - cross(omegaB, vB);
R_dot = R_EB * hat(omegaB);
omega_dot = p.I \ (M_B - cross(omegaB, p.I * omegaB));

% 将四部分导数重新拼成 18 维状态导数：
%   dx = [rE_dot; vB_dot; vec(R_EB_dot); omegaB_dot]
dx = [
    rE_dot;
    vB_dot;
    reshape(R_dot, 9, 1);
    omega_dot
];
end

function nB = tilt_axis(alpha, beta)
%TILT_AXIS 串联舵机桨盘法向量。
%
% 舵机顺序：
%   第一级：绕 y_B 轴转 alpha
%   第二级：绕内层 x' 轴转 beta
%
% 公式：
%   nB = Ry(alpha) * Rx(beta) * [0;0;1]
%
% 展开：
%   nB = [ sin(alpha)*cos(beta);
%         -sin(beta);
%          cos(alpha)*cos(beta) ]
sa = sin(alpha);
ca = cos(alpha);
sb = sin(beta);
cb = cos(beta);
nB = [sa * cb; -sb; ca * cb];
end

function S = hat(w)
%HAT 角速度向量到反对称矩阵的映射。
%
% 若：
%   w = [p; q; r]
%
% 则：
%   [w]_x = [  0  -r   q;
%              r   0  -p;
%             -q   p   0 ]
%
% 满足：
%   [w]_x * a = w x a
S = [
     0,   -w(3),  w(2);
     w(3), 0,    -w(1);
    -w(2), w(1),  0
];
end

function R = so3_project(R)
%SO3_PROJECT SO(3) 姿态矩阵正交化修正。
%
% 数值积分 R_dot = R*[omega]_x 后，R 可能轻微偏离：
%   R'R = I
%
% 这里使用一次 Newton 型修正：
%   R <- 0.5 * R * (3I - R'R)
%
% 作用：
%   把 R 拉回 SO(3) 附近，减小数值漂移。
I3 = eye(3);
R = 0.5 * R * (3 * I3 - R.' * R);
end

function y = clamp(x, lo, hi)
%CLAMP 限幅函数。
%
% 公式：
%   y = min(max(x, lo), hi)
%
% 支持标量或向量逐元素限幅。
y = min(max(x, lo), hi);
end
