function tilt = coax_tiltrotor_tilt_allocator(T_total_N, M_roll_Nm, M_pitch_Nm, p, est, feedforward)
%COAX_TILTROTOR_TILT_ALLOCATOR Allocate desired roll/pitch moments to tilt.
%
% Inputs:
%   T_total_N  - commanded total thrust magnitude.
%   M_roll_Nm  - desired roll moment.
%   M_pitch_Nm - desired pitch moment.
%   p          - parameter struct with lever arm and tilt limits.
%   est        - adaptive scale/bias estimates.
%   feedforward - struct with alpha_ff_rad and beta_ff_rad from outer loop.
%
% Output:
%   tilt - struct with alpha/beta tilt commands.
%
% Small-angle moment model:
%   M_roll  ~= h*T*beta
%   M_pitch ~= h*T*alpha
% The signs are kept consistent with the existing Simulink convention and can
% be adjusted later through the adaptive scale/bias terms.

if nargin < 6 || isempty(feedforward)
    feedforward.alpha_ff_rad = 0.0;
    feedforward.beta_ff_rad = 0.0;
end

if nargin < 5 || isempty(est)
    est = coax_tiltrotor_default_estimator();
end

scale = max(p.h * max(T_total_N, 0.35 * p.trim.T_hover), 1.0e-6);
roll_scale = max(est.roll_moment_scale, 0.2);
pitch_scale = max(est.pitch_moment_scale, 0.2);

beta_rad = feedforward.beta_ff_rad + M_roll_Nm / (scale * roll_scale) + est.beta_bias_rad;
alpha_rad = feedforward.alpha_ff_rad + M_pitch_Nm / (scale * pitch_scale) + est.alpha_bias_rad;

tilt.alpha_rad = coax_tiltrotor_clamp(alpha_rad, -p.limits.tilt, p.limits.tilt);
tilt.beta_rad = coax_tiltrotor_clamp(beta_rad, -p.limits.tilt, p.limits.tilt);
tilt.saturated = (abs(tilt.alpha_rad - alpha_rad) > 1.0e-9) || ...
                 (abs(tilt.beta_rad - beta_rad) > 1.0e-9);
end
