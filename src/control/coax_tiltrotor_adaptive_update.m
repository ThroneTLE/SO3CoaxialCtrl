function est_next = coax_tiltrotor_adaptive_update(est, sample, p)
%COAX_TILTROTOR_ADAPTIVE_UPDATE Update conservative scale and bias estimates.
%
% Inputs:
%   est    - current estimator state.
%   sample - struct with optional measured/commanded response fields.
%   p      - parameter struct with estimator settings.
%
% Output:
%   est_next - updated estimator state.
%
% V1 only adapts aggregate ratios. It freezes when the sample marks low
% excitation, saturation, invalid sensors, or transient flight phases.

if nargin < 1 || isempty(est)
    est = coax_tiltrotor_default_estimator();
end
if nargin < 2 || isempty(sample)
    sample = struct();
end

est_next = est;
if ~isfield(p, 'estimator') || ~p.estimator.enable
    est_next.last_update_reason = 'disabled';
    return;
end

if field_true(sample, 'low_excitation') || field_true(sample, 'saturated') || ...
        field_true(sample, 'imu_invalid') || field_true(sample, 'transient')
    est_next.last_update_reason = 'frozen';
    return;
end

alpha = p.estimator.adaptation_gain;
lo = p.estimator.scale_limits(1);
hi = p.estimator.scale_limits(2);

if has_fields(sample, {'T_cmd_N', 'T_meas_N'}) && abs(sample.T_cmd_N) > p.estimator.min_thrust_N
    ratio = sample.T_meas_N / sample.T_cmd_N;
    est_next.thrust_scale = blend_limited(est.thrust_scale, ratio, alpha, lo, hi);
    est_next.last_update_reason = 'thrust';
end

if has_fields(sample, {'M_roll_cmd_Nm', 'M_roll_meas_Nm'}) && ...
        abs(sample.M_roll_cmd_Nm) > p.estimator.min_moment_Nm
    ratio = sample.M_roll_meas_Nm / sample.M_roll_cmd_Nm;
    est_next.roll_moment_scale = blend_limited(est.roll_moment_scale, ratio, alpha, lo, hi);
    est_next.last_update_reason = 'roll';
end

if has_fields(sample, {'M_pitch_cmd_Nm', 'M_pitch_meas_Nm'}) && ...
        abs(sample.M_pitch_cmd_Nm) > p.estimator.min_moment_Nm
    ratio = sample.M_pitch_meas_Nm / sample.M_pitch_cmd_Nm;
    est_next.pitch_moment_scale = blend_limited(est.pitch_moment_scale, ratio, alpha, lo, hi);
    est_next.last_update_reason = 'pitch';
end

if has_fields(sample, {'alpha_bias_observed_rad'})
    est_next.alpha_bias_rad = coax_tiltrotor_clamp( ...
        (1 - alpha) * est.alpha_bias_rad + alpha * sample.alpha_bias_observed_rad, ...
        -p.estimator.bias_limit_rad, p.estimator.bias_limit_rad);
    est_next.last_update_reason = 'alpha_bias';
end

if has_fields(sample, {'beta_bias_observed_rad'})
    est_next.beta_bias_rad = coax_tiltrotor_clamp( ...
        (1 - alpha) * est.beta_bias_rad + alpha * sample.beta_bias_observed_rad, ...
        -p.estimator.bias_limit_rad, p.estimator.bias_limit_rad);
    est_next.last_update_reason = 'beta_bias';
end
end

function tf = has_fields(s, names)
tf = true;
for k = 1:numel(names)
    tf = tf && isfield(s, names{k});
end
end

function tf = field_true(s, name)
tf = isfield(s, name) && logical(s.(name));
end

function y = blend_limited(old, observed, alpha, lo, hi)
if ~isfinite(observed)
    y = old;
else
    y = coax_tiltrotor_clamp((1 - alpha) * old + alpha * observed, lo, hi);
end
end
