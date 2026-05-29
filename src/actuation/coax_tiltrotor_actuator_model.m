function out = coax_tiltrotor_actuator_model(u_phys, p)
%COAX_TILTROTOR_ACTUATOR_MODEL Convert physical commands into actuator facts.
%
% Inputs:
%   u_phys - [T_total_N; M_yaw_Nm; alpha_rad; beta_rad].
%   p      - project parameter struct containing limits and actuator tables.
%
% Output:
%   out - struct with limited thrust, yaw moment, tilt angles, approximate
%         upper/lower thrust split, and table-based throttle estimates.
%
% This module separates the controller from the implementation detail of PWM
% or motor speed. Simulink dynamics consume the physical quantities directly,
% while future firmware can use the same split to drive the Hammerstein map.

u_phys = u_phys(:);
T_total_N = coax_tiltrotor_clamp(u_phys(1), p.limits.total_thrust(1), p.limits.total_thrust(2));
M_yaw_Nm = u_phys(2);
alpha_rad = coax_tiltrotor_clamp(u_phys(3), -p.limits.tilt, p.limits.tilt);
beta_rad = coax_tiltrotor_clamp(u_phys(4), -p.limits.tilt, p.limits.tilt);

moment_per_newton = max(p.actuator.yaw_torque_per_newton, eps);
delta_T_N = coax_tiltrotor_clamp(M_yaw_Nm / moment_per_newton, -0.8 * T_total_N, 0.8 * T_total_N);
upper_thrust_N = coax_tiltrotor_clamp(0.5 * (T_total_N - delta_T_N), 0, T_total_N);
lower_thrust_N = coax_tiltrotor_clamp(0.5 * (T_total_N + delta_T_N), 0, T_total_N);

out.T_total_N = T_total_N;
out.M_yaw_Nm = M_yaw_Nm;
out.alpha_rad = alpha_rad;
out.beta_rad = beta_rad;
out.upper_thrust_N = upper_thrust_N;
out.lower_thrust_N = lower_thrust_N;
out.total_throttle_pct = interp1( ...
    p.actuator.motor.thrust_table_N, ...
    p.actuator.motor.thrust_table_pct, ...
    T_total_N, 'linear', 'extrap');
out.total_throttle_pct = coax_tiltrotor_clamp(out.total_throttle_pct, 0, 100);
end
