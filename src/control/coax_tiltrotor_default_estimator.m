function est = coax_tiltrotor_default_estimator()
%COAX_TILTROTOR_DEFAULT_ESTIMATOR Create conservative adaptive state defaults.
%
% Output:
%   est - estimator state used by the controller core.
%
% The first adaptive version estimates only aggregate scale and bias terms.
% It deliberately does not estimate a full inertia matrix because that needs
% richer excitation and cleaner angular-acceleration measurements.

est.thrust_scale = 1.0;
est.roll_moment_scale = 1.0;
est.pitch_moment_scale = 1.0;
est.alpha_bias_rad = 0.0;
est.beta_bias_rad = 0.0;
est.last_update_reason = 'init';
end
