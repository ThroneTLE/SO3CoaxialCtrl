function p = init_coax_tiltrotor_params()
p.model_name = 'coax_tiltrotor_control_dynamics';
p.fixed_step = 0.02;
p.stop_time  = 15.0;
p.m = 0.7546;
p.g = 9.81;
p.h = 0.201;
p.I = diag([1.812e-2, 1.812e-2, 0.00035]);
p.tilt_lim      = deg2rad(10);
p.T_hover = p.m * p.g;

p.motor_pwm_us = [ ...
    1100;1142;1184;1226;1268;1310;1352;1394;1436;1478;1520; ...
    1562;1604;1646;1688;1730;1772;1814;1856;1898;1940];

p.motor_pct = [ ...
    0;5;10;15;20;25;30;35;40;45;50;55;60;65;70;75;80;85;90;95;100];

p.motor_thrust_g = [ ...
    -0.048;19.510;51.971;98.257;154.719;218.567;289.319; ...
    378.271;457.081;545.305;647.957;732.914;833.371;919.348; ...
    1003.343;1079.143;1156.662;1226.329;1297.967;1349.614;1363.410];

p.motor_thrust_N = max(p.motor_thrust_g, 0) * p.g / 1000;
p.motor_tau_s = 0.176624;

p.T_min = 0;
p.T_max = max(p.motor_thrust_N);

p.motor_hover_pct = interp1(p.motor_thrust_N, p.motor_pct, p.T_hover, 'linear', 'extrap');
p.motor_hover_refcmd = 2 * p.motor_hover_pct - 100;

% Use T_hover for air-start hover simulation. Use 0 for ground takeoff tests.
p.motor_init_thrust_N = p.T_hover;
p.M_yaw_hover   = 0;
p.max_tilt      = deg2rad(8);
p.max_yaw_rate  = deg2rad(45);
p.thrust_delta  = 0.35 * p.T_hover;
p.angle_kp      = [0.11; 0.11];
p.rate_kd       = [0.030; 0.030];
p.yaw_kp        = [0.030; 0.030; 0.010];
p.est_enable     = true;
p.est_adapt_gain = 0.02;
p.est_scale_lo   = 0.5;
p.est_scale_hi   = 2.0;
p.est_bias_limit = deg2rad(5);
p.est_inertia_enable     = true;
p.est_inertia_forgetting = 0.995;
p.est_inertia_lo = 5.0e-3;
p.est_inertia_hi = 6.0e-2;
p.est_min_accel  = 0.15;
p.est_max_dt     = 0.08;
p.ic_rigidbody = zeros(18, 1);
p.ic_rigidbody(7:15) = reshape(eye(3), 9, 1);
assignin('base', 'p', p);

% Simulink MATLAB Function blocks cannot infer fields from an untyped struct
% parameter reliably, so export scalar/vector parameters individually too.
param_names = fieldnames(p);
for k = 1:numel(param_names)
    assignin('base', param_names{k}, p.(param_names{k}));
end
assignin('base', 'I_body', p.I);

angle_kp = [0.11; 0.11];
rate_kd  = [0.030; 0.030];
yaw_kp   = [0.030; 0.030; 0.010];
assignin('base', 'angle_kp', angle_kp);
assignin('base', 'rate_kd', rate_kd);
assignin('base', 'yaw_kp', yaw_kp);
end
