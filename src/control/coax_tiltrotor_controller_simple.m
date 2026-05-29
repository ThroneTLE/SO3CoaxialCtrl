function [T_total_N, M_yaw_Nm, alpha_rad, beta_rad, est_dbg] = coax_tiltrotor_controller_simple(t, x_rb, ref_cmd)
%COAX_TILTROTOR_CONTROLLER_SIMPLE Single-file SO(3) coaxial tiltrotor controller.
%
% This replaces the entire controller pipeline (sfunc + wrapper + core + 10
% sub-module files) with ONE self-contained function. It is called by a thin
% MATLAB Function block via coder.extrinsic.
%
% Inputs:
%   t       - simulation time (seconds).
%   x_rb    - 18-vector [rE(3); vB(3); R_EB(9); omegaB(3)].
%   ref_cmd - 4-vector: position mode [x;y;z;psi], stabilized mode [roll; pitch; throttle; yaw].
%
% Outputs:
%   T_total_N, M_yaw_Nm, alpha_rad, beta_rad - physical commands.
%   est_dbg - 13-vector for scopes and logging.

persistent est
if isempty(est)
    est = default_estimator();
end

coder.extrinsic('evalin');
p = evalin('base', 'p');

state = decode_state(x_rb);
mode = p.ctrl.mode;
feedforward = struct('alpha_ff_rad', 0, 'beta_ff_rad', 0);

if strcmpi(mode, 'stabilized')
    % PX4-style stabilized mode: stick -> attitude/throttle -> moments.
    stab = stabilized_loop(state, ref_cmd, p);
    T_des_N  = stab.T_total_N;
    moments  = struct('roll_Nm', stab.M_roll_Nm, 'pitch_Nm', stab.M_pitch_Nm);
    yaw      = struct('M_yaw_Nm', stab.M_yaw_Nm);
    saturated = false;
else
    % Position mode: NED reference -> thrust direction -> tilt feedforward.
    outer      = outer_loop(state, ref_cmd, p);
    T_des_N    = outer.T_total_N;
    moments    = attitude_damping(state, p);
    yaw        = yaw_allocator(state, ref_cmd, p);
    feedforward.alpha_ff_rad = outer.alpha_ff_rad;
    feedforward.beta_ff_rad  = outer.beta_ff_rad;
end

tilt = tilt_allocator(T_des_N, moments.roll_Nm, moments.pitch_Nm, p, est, feedforward);

T_cmd_N = clamp(T_des_N / max(est.thrust_scale, 0.2), p.limits.total_thrust(1), p.limits.total_thrust(2));
T_total_N = T_cmd_N;
M_yaw_Nm  = yaw.M_yaw_Nm;
alpha_rad = tilt.alpha_rad;
beta_rad  = tilt.beta_rad;

% --- adaptive update ---
est = adaptive_update(est, struct('low_excitation', false, 'saturated', tilt.saturated), p);

% --- RLS inertia update ---
est = inertia_rls_update(est, t, state.omegaB, moments.roll_Nm, moments.pitch_Nm, tilt.saturated, p);

% --- debug packing ---
est_dbg = pack_debug(est);
end


% =========================================================================
%  Internal helpers – no external file dependencies
% =========================================================================

function y = clamp(x, lo, hi)
y = min(max(x, lo), hi);
end

function a = wrap_pi(a)
a = mod(a + pi, 2*pi) - pi;
end

function R = so3_project(R)
R = 0.5 * R * (3*eye(3) - R.' * R);
end

function eul = rotm2zyx(R)
R = so3_project(R);
theta = -asin(clamp(R(3,1), -1, 1));
eul = [atan2(R(3,2), R(3,3)); theta; atan2(R(2,1), R(1,1))];
end

function state = decode_state(x_rb)
x_rb = x_rb(:);
state.rE     = x_rb(1:3);
state.vB     = x_rb(4:6);
state.R_EB   = so3_project(reshape(x_rb(7:15), 3, 3));
state.omegaB = x_rb(16:18);
state.vE     = state.R_EB * state.vB;
eul           = rotm2zyx(state.R_EB);
state.roll_rad  = eul(1);
state.pitch_rad = eul(2);
state.yaw_rad   = eul(3);
end


% =========================================================================
%  Sub-module: outer_loop
% =========================================================================
function outer = outer_loop(state, ref_cmd, p)
ref_cmd = ref_cmd(:);
e_pos = ref_cmd(1:3) - state.rE;
acc_cmd_E = p.ctrl.pos.kp(:) .* e_pos - p.ctrl.pos.kd(:) .* state.vE;
acc_cmd_E(1:2) = clamp(acc_cmd_E(1:2), -p.ctrl.acc_limit.xy, p.ctrl.acc_limit.xy);
acc_cmd_E(3)   = clamp(acc_cmd_E(3),   -p.ctrl.acc_limit.z,  p.ctrl.acc_limit.z);

e3 = [0; 0; 1];
FT_des_E = p.m * (acc_cmd_E - p.g * e3);
FT_des_B = state.R_EB.' * FT_des_E;
T_des_N  = norm(FT_des_B);

if T_des_N < 1e-6
    n_des_B = e3;
else
    n_des_B = -FT_des_B / T_des_N;
end
n_des_B = n_des_B / max(norm(n_des_B), eps);

outer.T_total_N    = clamp(T_des_N, p.limits.total_thrust(1), p.limits.total_thrust(2));
outer.n_des_B      = n_des_B;
outer.alpha_ff_rad = atan2(n_des_B(1), n_des_B(3));
outer.beta_ff_rad  = asin(clamp(-n_des_B(2), -1, 1));
end


% =========================================================================
%  Sub-module: attitude_damping
% =========================================================================
function moments = attitude_damping(state, p)
moments.roll_Nm  = -p.ctrl.att.kp(1)*state.roll_rad  - p.ctrl.rate.kp(1)*state.omegaB(1);
moments.pitch_Nm = -p.ctrl.att.kp(2)*state.pitch_rad - p.ctrl.rate.kp(2)*state.omegaB(2);
end


% =========================================================================
%  Sub-module: yaw_allocator
% =========================================================================
function yaw = yaw_allocator(state, ref_cmd, p)
psi_err = wrap_pi(ref_cmd(4) - state.yaw_rad);
r_cmd   = clamp(p.ctrl.yaw.kp * psi_err, -p.limits.yaw_rate, p.limits.yaw_rate);
yaw.M_yaw_Nm = p.ctrl.rate.kp(3) * (r_cmd - state.omegaB(3));
end


% =========================================================================
%  Sub-module: stabilized_loop
% =========================================================================
function cmd = stabilized_loop(state, stick_cmd, p)
stick_cmd = stick_cmd(:);
if numel(stick_cmd) < 4, stick_cmd = [0;0;0;0]; end

roll_ref    = clamp(stick_cmd(1), -1,1) * p.ctrl.stabilized.max_tilt_rad;
pitch_ref   = clamp(stick_cmd(2), -1,1) * p.ctrl.stabilized.max_tilt_rad;
throttle_ref = clamp(stick_cmd(3), -1,1);
yaw_rate_ref = clamp(stick_cmd(4), -1,1) * p.ctrl.stabilized.max_yaw_rate_rad_s;

cmd.T_total_N = clamp(p.trim.T_hover + throttle_ref * p.ctrl.stabilized.thrust_delta_N, ...
    p.limits.total_thrust(1), p.limits.total_thrust(2));
cmd.M_roll_Nm  = p.ctrl.stabilized.angle_kp(1)*(roll_ref  - state.roll_rad)  - p.ctrl.stabilized.rate_kd(1)*state.omegaB(1);
cmd.M_pitch_Nm = p.ctrl.stabilized.angle_kp(2)*(pitch_ref - state.pitch_rad) - p.ctrl.stabilized.rate_kd(2)*state.omegaB(2);
cmd.M_yaw_Nm   = p.ctrl.rate.kp(3)*(yaw_rate_ref - state.omegaB(3));
cmd.alpha_ff_rad = 0;
cmd.beta_ff_rad  = 0;
end


% =========================================================================
%  Sub-module: tilt_allocator
% =========================================================================
function tilt = tilt_allocator(T_total_N, M_roll, M_pitch, p, est, ff)
if nargin < 6 || isempty(ff)
    ff.alpha_ff_rad = 0; ff.beta_ff_rad = 0;
end
if nargin < 5 || isempty(est), est = default_estimator(); end

scale = max(p.h * max(T_total_N, 0.35*p.trim.T_hover), 1e-6);
r_s = max(est.roll_moment_scale, 0.2);
p_s = max(est.pitch_moment_scale, 0.2);

beta_raw  = ff.beta_ff_rad  + M_roll  / (scale * r_s) + est.beta_bias_rad;
alpha_raw = ff.alpha_ff_rad + M_pitch / (scale * p_s) + est.alpha_bias_rad;

tilt.alpha_rad = clamp(alpha_raw, -p.limits.tilt, p.limits.tilt);
tilt.beta_rad  = clamp(beta_raw,  -p.limits.tilt, p.limits.tilt);
tilt.saturated = (abs(tilt.alpha_rad - alpha_raw) > 1e-9) || (abs(tilt.beta_rad - beta_raw) > 1e-9);
end


% =========================================================================
%  Sub-module: adaptive_update  (V1: scale/bias only)
% =========================================================================
function est_next = adaptive_update(est, sample, p)
est_next = est;
if ~isfield(p, 'estimator') || ~p.estimator.enable
    return;
end
if isfield(sample, 'low_excitation') && sample.low_excitation
    return;
end
if isfield(sample, 'saturated') && sample.saturated
    return;
end

alpha = p.estimator.adaptation_gain;
lo = p.estimator.scale_limits(1);
hi = p.estimator.scale_limits(2);

% thrust scale — measured/cmd ratio not available without external sensor,
% so V1 keeps this as identity. Future hardware loop: uncomment.
%
% if isfield(sample, 'T_cmd_N') && isfield(sample, 'T_meas_N') ...
%         && abs(sample.T_cmd_N) > p.estimator.min_thrust_N
%     ratio = sample.T_meas_N / sample.T_cmd_N;
%     est_next.thrust_scale = clamp((1-alpha)*est.thrust_scale + alpha*ratio, lo, hi);
% end

% roll moment scale
if isfield(sample, 'M_roll_cmd_Nm') && isfield(sample, 'M_roll_meas_Nm') ...
        && abs(sample.M_roll_cmd_Nm) > p.estimator.min_moment_Nm
    ratio = sample.M_roll_meas_Nm / sample.M_roll_cmd_Nm;
    if isfinite(ratio)
        est_next.roll_moment_scale = clamp((1-alpha)*est.roll_moment_scale + alpha*ratio, lo, hi);
    end
end

% pitch moment scale
if isfield(sample, 'M_pitch_cmd_Nm') && isfield(sample, 'M_pitch_meas_Nm') ...
        && abs(sample.M_pitch_cmd_Nm) > p.estimator.min_moment_Nm
    ratio = sample.M_pitch_meas_Nm / sample.M_pitch_cmd_Nm;
    if isfinite(ratio)
        est_next.pitch_moment_scale = clamp((1-alpha)*est.pitch_moment_scale + alpha*ratio, lo, hi);
    end
end

% alpha bias
if isfield(sample, 'alpha_bias_observed_rad')
    est_next.alpha_bias_rad = clamp(...
        (1-alpha)*est.alpha_bias_rad + alpha*sample.alpha_bias_observed_rad, ...
        -p.estimator.bias_limit_rad, p.estimator.bias_limit_rad);
end

% beta bias
if isfield(sample, 'beta_bias_observed_rad')
    est_next.beta_bias_rad = clamp(...
        (1-alpha)*est.beta_bias_rad + alpha*sample.beta_bias_observed_rad, ...
        -p.estimator.bias_limit_rad, p.estimator.bias_limit_rad);
end
end


% =========================================================================
%  Sub-module: inertia_rls_update  (scalar RLS per axis)
% =========================================================================
function est = inertia_rls_update(est, t, omegaB, M_roll, M_pitch, saturated, p)
% lazy-init persistent-like fields on est struct
if ~isfield(est, 'prev_t') || isempty(est.prev_t)
    est.prev_t = NaN;
end
if ~isfield(est, 'prev_omegaB')
    est.prev_omegaB = zeros(3,1);
end

if ~isfield(p.estimator, 'inertia_enable') || ~p.estimator.inertia_enable
    return;
end

omegaB = omegaB(:);
if numel(omegaB) ~= 3 || ~isfinite(t)
    return;
end

if ~isfinite(est.prev_t)
    est.prev_t = t; est.prev_omegaB = omegaB;
    return;
end

dt = t - est.prev_t;
if dt <= 0, return; end

if dt > p.estimator.max_estimator_dt_s
    est.prev_t = t; est.prev_omegaB = omegaB;
    return;
end

if isfield(p.estimator, 'freeze_inertia_when_saturated') ...
        && p.estimator.freeze_inertia_when_saturated && saturated
    est.prev_t = t; est.prev_omegaB = omegaB;
    return;
end

est.inertia_updated = 0;
est.last_dt = dt;
prev_omegaB = est.prev_omegaB;
est.prev_t = t;
est.prev_omegaB = omegaB;

ang_accel = (omegaB - prev_omegaB) / dt;
est.last_ax = ang_accel(1);
est.last_ay = ang_accel(2);

lambda = p.estimator.inertia_forgetting;
lims   = p.estimator.inertia_limits;
min_a  = p.estimator.min_angular_accel_rad_s2;

if abs(ang_accel(1)) >= min_a
    [est.Ixx_hat, est.P_Ixx] = rls_scalar(est.Ixx_hat, est.P_Ixx, ang_accel(1), M_roll, lambda, lims);
    est.inertia_updated = 1;
end
if abs(ang_accel(2)) >= min_a
    [est.Iyy_hat, est.P_Iyy] = rls_scalar(est.Iyy_hat, est.P_Iyy, ang_accel(2), M_pitch, lambda, lims);
    est.inertia_updated = 1;
end
end

function [theta, P] = rls_scalar(theta, P, phi, y, lambda, limits)
den = lambda + phi * P * phi;
K = (P * phi) / den;
theta = theta + K * (y - phi * theta);
P = (P - K * phi * P) / lambda;
theta = clamp(theta, limits(1), limits(2));
end


% =========================================================================
%  Sub-module: default_estimator & debug packing
% =========================================================================
function est = default_estimator()
est.thrust_scale       = 1.0;
est.roll_moment_scale  = 1.0;
est.pitch_moment_scale = 1.0;
est.alpha_bias_rad     = 0.0;
est.beta_bias_rad      = 0.0;
est.Ixx_hat = 1.812e-2;
est.Iyy_hat = 1.812e-2;
est.P_Ixx   = 20.0;
est.P_Iyy   = 20.0;
est.prev_t      = NaN;
est.prev_omegaB = zeros(3,1);
est.inertia_updated = 0;
est.last_ax = 0;
est.last_ay = 0;
est.last_dt = NaN;
end

function dbg = pack_debug(est)
dbg = [
    est.thrust_scale;
    est.roll_moment_scale;
    est.pitch_moment_scale;
    rad2deg(est.alpha_bias_rad);
    rad2deg(est.beta_bias_rad);
    est.Ixx_hat;
    est.Iyy_hat;
    est.inertia_updated;
    1000.0 * est.Ixx_hat;
    1000.0 * est.Iyy_hat;
    est.last_ax;
    est.last_ay;
    est.last_dt
];
end
