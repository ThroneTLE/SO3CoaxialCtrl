function [u_phys, est_next, debug] = coax_tiltrotor_controller_core(x_rb, ref_cmd, p, est)
%COAX_TILTROTOR_CONTROLLER_CORE Compute physical control commands.
%
% Inputs:
%   x_rb    - 18-state SO(3) rigid-body vector.
%   ref_cmd - [x_ref; y_ref; z_ref; psi_ref].
%   p       - project parameter struct.
%   est     - adaptive estimator state; pass [] for defaults.
%
% Outputs:
%   u_phys   - [T_total_N; M_yaw_Nm; alpha_rad; beta_rad].
%   est_next - updated estimator state.
%   debug    - struct with intermediate control values for tests and plots.
%
% The controller is intentionally split into small pure modules so each part
% can be tested without Simulink. This core owns the data flow only.

if nargin < 4 || isempty(est)
    est = coax_tiltrotor_default_estimator();
end

state = coax_tiltrotor_decode_state(x_rb);
outer = coax_tiltrotor_outer_loop(state, ref_cmd, p);
moments = coax_tiltrotor_attitude_damping(state, p);
yaw = coax_tiltrotor_yaw_allocator(state, ref_cmd, p);

feedforward.alpha_ff_rad = outer.alpha_ff_rad;
feedforward.beta_ff_rad = outer.beta_ff_rad;
tilt = coax_tiltrotor_tilt_allocator( ...
    outer.T_total_N, moments.roll_Nm, moments.pitch_Nm, p, est, feedforward);

T_cmd_N = coax_tiltrotor_clamp(outer.T_total_N / max(est.thrust_scale, 0.2), ...
    p.limits.total_thrust(1), p.limits.total_thrust(2));

u_phys = [
    T_cmd_N;
    yaw.M_yaw_Nm;
    tilt.alpha_rad;
    tilt.beta_rad
];

sample = struct('low_excitation', true, 'saturated', tilt.saturated);
est_next = coax_tiltrotor_adaptive_update(est, sample, p);

debug.state = state;
debug.outer = outer;
debug.moments = moments;
debug.yaw = yaw;
debug.tilt = tilt;
debug.est = est;
end
