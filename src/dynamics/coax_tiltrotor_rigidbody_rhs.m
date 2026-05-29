function dx = coax_tiltrotor_rigidbody_rhs(u)
%COAX_TILTROTOR_RIGIDBODY_RHS Continuous SO(3) rigid-body dynamics.
%
% Input:
%   u = [x_rb(18); cmd(4)] or [x_rb(18); x_act(2); cmd(4)].
%
% State:
%   x_rb = [rE(3); vB(3); reshape(R_EB,9,1); omegaB(3)].
%
% Command:
%   cmd = [T_total_N; M_yaw_Nm; alpha_rad; beta_rad].
%
% Optional actuator state:
%   x_act = [T_actual_N; M_yaw_actual_N]. When present, the rigid-body
%   derivative uses these lagged motor outputs and the instantaneous tilt
%   commands. The x_act derivative is owned by coax_tiltrotor_rigidbody_sfunc.
%
% Output:
%   dx - derivative of x_rb.
%
% The controller now outputs physical force/moment commands. The dynamics no
% longer require rotor-speed commands as the primary interface, which keeps the
% simulation closer to the measured thrust-table firmware path.

p = evalin('base', 'p');
u = u(:);

if numel(u) < 22
    dx = zeros(18, 1);
    return;
end

x = u(1:18);
if numel(u) >= 24
    x_act = u(19:20);
    cmd = u(21:24);
    [~, cmd_eff] = coax_tiltrotor_actuator_lag_rhs(x_act, cmd, p);
else
    cmd = u(19:22);
    cmd_eff = cmd;
end

vB = x(4:6);
R_EB = coax_tiltrotor_so3_project(reshape(x(7:15), 3, 3));
omegaB = x(16:18);

act = coax_tiltrotor_actuator_model(cmd_eff, p);
nB = coax_tiltrotor_tilt_axis(act.alpha_rad, act.beta_rad);

e3 = [0; 0; 1];
FT_B = -act.T_total_N * nB;
Fg_B = R_EB.' * (p.m * p.g * e3);
F_B = FT_B + Fg_B;

M_B = cross(p.rh_B, FT_B) + act.M_yaw_Nm * nB;

rE_dot = R_EB * vB;
vB_dot = F_B / p.m - cross(omegaB, vB);
R_dot = R_EB * coax_tiltrotor_hat(omegaB);
omega_dot = p.I \ (M_B - cross(omegaB, p.I * omegaB));

dx = [
    rE_dot;
    vB_dot;
    reshape(R_dot, 9, 1);
    omega_dot
];
end
