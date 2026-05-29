function [dx_act, u_eff, debug] = coax_tiltrotor_actuator_lag_rhs(x_act, u_cmd, p)
%COAX_TILTROTOR_ACTUATOR_LAG_RHS First-order Hammerstein motor lag.
%
% Inputs:
%   x_act - actuator dynamic state [T_actual_N; M_yaw_actual_N].
%   u_cmd - commanded physical vector [T_total_N; M_yaw_Nm; alpha_rad; beta_rad].
%   p     - parameter struct containing actuator.motor.tau_s and limits.
%
% Outputs:
%   dx_act - derivative of x_act for continuous Simulink integration.
%   u_eff  - effective physical command after motor lag, same shape as u_cmd.
%   debug  - limited command and time constant, useful for tests.
%
% The measured motor table is a Hammerstein model: static thrust map plus a
% first-order lag. The static map lives in coax_tiltrotor_actuator_model; this
% file adds the dynamic part without changing the controller interface.

if nargin < 3 || isempty(p)
    p = evalin('base', 'p');
end

x_act = x_act(:);
u_cmd = u_cmd(:);

cmd_limited = coax_tiltrotor_actuator_model(u_cmd, p);
target = [
    cmd_limited.T_total_N;
    cmd_limited.M_yaw_Nm
];

tau_s = p.actuator.motor.tau_s;
if isfield(p.actuator.motor, 'enable_lag') && ~p.actuator.motor.enable_lag
    tau_s = 0;
end

if tau_s <= 0
    actual = target;
    dx_act = zeros(2, 1);
else
    actual = [
        coax_tiltrotor_clamp(x_act(1), p.limits.total_thrust(1), p.limits.total_thrust(2));
        x_act(2)
    ];
    dx_act = (target - actual) / tau_s;
end

u_eff = [
    actual(1);
    actual(2);
    cmd_limited.alpha_rad;
    cmd_limited.beta_rad
];

debug.target = target;
debug.actual = actual;
debug.tau_s = tau_s;
end
