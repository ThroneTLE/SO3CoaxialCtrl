function cmd = coax_tiltrotor_controller(u)
%COAX_TILTROTOR_CONTROLLER SO(3) hover controller template.
%
% Input:
%   [rigid_body_state(18); ref(4)] or [time; rigid_body_state(18); ref(4)]
% Output:
%   [Omega_u_cmd; Omega_l_cmd; alpha_cmd; beta_cmd]

% The generated Simulink model stores parameters in the base workspace.
p = evalin('base', 'p');
u = u(:);

% Fallback trim output for compile-time calls or incomplete signals.
if numel(u) < 22
    cmd = [p.trim.Omega_hover; p.trim.Omega_hover; 0; 0];
    return;
end

% The controller accepts both direct vectors and a time-prefixed vector. The
% time-prefixed form is useful when the function is tested from other blocks.
if numel(u) >= 23
    x = u(2:19);
    ref = u(20:23);
else
    x = u(1:18);
    ref = u(19:22);
end

% Decode the SO(3) state. Euler angles are reconstructed only for feedback
% damping and display-style yaw; they are not integrated as plant states.
rE = x(1:3);
vB = x(4:6);
R_EB = so3_project(reshape(x(7:15), 3, 3));
omegaB = x(16:18);
vE = R_EB * vB;
eul = rotm_to_zyx(R_EB);

% Outer loop: position error -> desired earth-frame acceleration.
e_pos = ref(1:3) - rE;
acc_cmd_E = p.ctrl.pos.kp .* e_pos - p.ctrl.pos.kd .* vE;
acc_limit_xy = 3.0;
acc_limit_z = 2.5;
if isfield(p.ctrl, 'acc_limit')
    if isfield(p.ctrl.acc_limit, 'xy')
        acc_limit_xy = p.ctrl.acc_limit.xy;
    end
    if isfield(p.ctrl.acc_limit, 'z')
        acc_limit_z = p.ctrl.acc_limit.z;
    end
end
acc_cmd_E(1:2) = clamp(acc_cmd_E(1:2), -acc_limit_xy, acc_limit_xy);
acc_cmd_E(3) = clamp(acc_cmd_E(3), -acc_limit_z, acc_limit_z);

% Desired thrust vector in earth frame. NED gravity is +g*e3, so the thrust
% needed for acceleration a_cmd is m*(a_cmd - g*e3).
e3 = [0; 0; 1];
FT_des_E = p.m * (acc_cmd_E - p.g * e3);
FT_des_B = R_EB.' * FT_des_E;

% Convert desired body-frame thrust into a rotor normal. The plant applies
% thrust along -nB, so n_des_B points opposite the desired thrust vector.
T_des = norm(FT_des_B);
if T_des < 1.0e-6
    n_des_B = e3;
else
    n_des_B = -FT_des_B / T_des;
end

n_des_B = n_des_B / max(norm(n_des_B), eps);

% Invert nB = [sin(alpha)cos(beta); -sin(beta); cos(alpha)cos(beta)].
beta_cmd = asin(clamp(-n_des_B(2), -1.0, 1.0));
alpha_cmd = atan2(n_des_B(1), n_des_B(3));

% Hub-offset thrust also creates roll/pitch moments. These small damping
% terms keep the SO(3) demo stable while preserving the simple controller.
T_for_moment = max(T_des, 0.35 * p.trim.T_hover);
M_roll_pitch = [
    -p.ctrl.att.kp(1) * eul(1) - p.ctrl.rate.kp(1) * omegaB(1);
    -p.ctrl.att.kp(2) * eul(2) - p.ctrl.rate.kp(2) * omegaB(2)
];
beta_cmd = beta_cmd + M_roll_pitch(1) / max(p.h * T_for_moment, eps);
alpha_cmd = alpha_cmd + M_roll_pitch(2) / max(p.h * T_for_moment, eps);

% Final actuator limits for tilt and total thrust.
alpha_cmd = clamp(alpha_cmd, -p.limits.tilt, p.limits.tilt);
beta_cmd = clamp(beta_cmd, -p.limits.tilt, p.limits.tilt);
T_cmd = clamp(T_des, p.limits.total_thrust(1), p.limits.total_thrust(2));

% Yaw loop: heading error -> body yaw-rate command -> desired reaction torque.
psi = eul(3);
psi_err = wrap_to_pi(ref(4) - psi);
r_cmd = clamp(p.ctrl.yaw.kp * psi_err, -p.limits.yaw_rate, p.limits.yaw_rate);

Mpsi_cmd = p.ctrl.rate.kp(3) * (r_cmd - omegaB(3));
n_cmd_B = tilt_axis(alpha_cmd, beta_cmd);
DeltaQ_cmd = Mpsi_cmd / max(abs(n_cmd_B(3)), 0.2);

% Allocate total thrust and differential torque to upper/lower rotor speeds.
[Omega_u, Omega_l] = rotor_speeds_from_thrust_torque(T_cmd, DeltaQ_cmd, p);

cmd = [
    Omega_u;
    Omega_l;
    alpha_cmd;
    beta_cmd
];
end

function [Omega_u, Omega_l] = rotor_speeds_from_thrust_torque(T, DeltaQ, p)
%ROTOR_SPEEDS_FROM_THRUST_TORQUE Invert T and DeltaQ into rotor speeds.
Omega_u_sq = 0.5 * (T / p.kT - DeltaQ / p.kQ);
Omega_l_sq = 0.5 * (T / p.kT + DeltaQ / p.kQ);

lo = p.limits.Omega(1)^2;
hi = p.limits.Omega(2)^2;
Omega_u = sqrt(clamp(Omega_u_sq, lo, hi));
Omega_l = sqrt(clamp(Omega_l_sq, lo, hi));
end

function nB = tilt_axis(alpha, beta)
%TILT_AXIS Rotor disk normal for the series order Ry(alpha) then Rx(beta).
sa = sin(alpha);
ca = cos(alpha);
sb = sin(beta);
cb = cos(beta);
nB = [sa * cb; -sb; ca * cb];
end

function eul = rotm_to_zyx(R)
%ROTM_TO_ZYX Display-only roll, pitch, yaw from R_EB.
theta = -asin(clamp(R(3, 1), -1, 1));
phi = atan2(R(3, 2), R(3, 3));
psi = atan2(R(2, 1), R(1, 1));
eul = [phi; theta; psi];
end

function R = so3_project(R)
%SO3_PROJECT One Newton step that pulls R back toward R'R = I.
I3 = eye(3);
R = 0.5 * R * (3 * I3 - R.' * R);
end

function y = clamp(x, lo, hi)
%CLAMP Saturate scalar/vector x elementwise into [lo, hi].
y = min(max(x, lo), hi);
end

function a = wrap_to_pi(a)
%WRAP_TO_PI Wrap an angle to [-pi, pi).
a = mod(a + pi, 2 * pi) - pi;
end
