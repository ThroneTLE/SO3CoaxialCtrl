function cmd = coax_tiltrotor_controller_core(x_rb, ref_cmd, p)
%#codegen

x_rb = x_rb(:);
ref_cmd = ref_cmd(:);

rE = x_rb(1:3);
vB = x_rb(4:6);
R_EB = so3_project(reshape(x_rb(7:15), 3, 3));
omegaB = x_rb(16:18);

vE = R_EB * vB;
eul = rotm_to_zyx(R_EB);

e_pos = ref_cmd(1:3) - rE;
acc_cmd_E = p.ctrl.pos.kp .* e_pos - p.ctrl.pos.kd .* vE;
acc_cmd_E(1:2) = clamp(acc_cmd_E(1:2), -p.ctrl.acc_limit.xy, p.ctrl.acc_limit.xy);
acc_cmd_E(3) = clamp(acc_cmd_E(3), -p.ctrl.acc_limit.z, p.ctrl.acc_limit.z);

e3 = single([0; 0; 1]);
FT_des_E = p.m * (acc_cmd_E - p.g * e3);
FT_des_B = R_EB.' * FT_des_E;
T_des = sqrt(sum(FT_des_B .* FT_des_B));

small = single(1.0e-6);
if T_des < small
    n_des_B = e3;
else
    n_des_B = -FT_des_B / T_des;
end
n_des_B = n_des_B / max(sqrt(sum(n_des_B .* n_des_B)), small);

beta_cmd = asin(clamp(-n_des_B(2), single(-1.0), single(1.0)));
alpha_cmd = atan2(n_des_B(1), n_des_B(3));

T_for_moment = max(T_des, single(0.35) * p.trim.T_hover);
M_roll_pitch = [
    -p.ctrl.att.kp(1) * eul(1) - p.ctrl.rate.kp(1) * omegaB(1);
    -p.ctrl.att.kp(2) * eul(2) - p.ctrl.rate.kp(2) * omegaB(2)
];

beta_cmd = beta_cmd + M_roll_pitch(1) / max(p.h * T_for_moment, small);
alpha_cmd = alpha_cmd + M_roll_pitch(2) / max(p.h * T_for_moment, small);

alpha_cmd = clamp(alpha_cmd, -p.limits.tilt, p.limits.tilt);
beta_cmd = clamp(beta_cmd, -p.limits.tilt, p.limits.tilt);
T_cmd = clamp(T_des, p.limits.total_thrust(1), p.limits.total_thrust(2));

psi = eul(3);
psi_err = wrap_to_pi(ref_cmd(4) - psi);
r_cmd = clamp(p.ctrl.yaw.kp * psi_err, -p.limits.yaw_rate, p.limits.yaw_rate);

Mpsi_cmd = p.ctrl.rate.kp(3) * (r_cmd - omegaB(3));
n_cmd_B = tilt_axis(alpha_cmd, beta_cmd);
DeltaQ_cmd = Mpsi_cmd / max(abs(n_cmd_B(3)), single(0.2));

[Omega_u, Omega_l] = rotor_speeds_from_thrust_torque(T_cmd, DeltaQ_cmd, p);
cmd = single([Omega_u; Omega_l; alpha_cmd; beta_cmd]);
end

function [Omega_u, Omega_l] = rotor_speeds_from_thrust_torque(T, DeltaQ, p)
Omega_u_sq = single(0.5) * (T / p.kT - DeltaQ / p.kQ);
Omega_l_sq = single(0.5) * (T / p.kT + DeltaQ / p.kQ);
lo = p.limits.Omega(1) * p.limits.Omega(1);
hi = p.limits.Omega(2) * p.limits.Omega(2);
Omega_u = sqrt(clamp(Omega_u_sq, lo, hi));
Omega_l = sqrt(clamp(Omega_l_sq, lo, hi));
end

function nB = tilt_axis(alpha, beta)
sa = sin(alpha);
ca = cos(alpha);
sb = sin(beta);
cb = cos(beta);
nB = [sa * cb; -sb; ca * cb];
end

function eul = rotm_to_zyx(R)
theta = -asin(clamp(R(3, 1), single(-1.0), single(1.0)));
phi = atan2(R(3, 2), R(3, 3));
psi = atan2(R(2, 1), R(1, 1));
eul = [phi; theta; psi];
end

function R = so3_project(R)
I3 = single(eye(3));
R = single(0.5) * R * (single(3.0) * I3 - R.' * R);
end

function y = clamp(x, lo, hi)
y = min(max(x, lo), hi);
end

function a = wrap_to_pi(a)
a = mod(a + single(pi), single(2.0 * pi)) - single(pi);
end
