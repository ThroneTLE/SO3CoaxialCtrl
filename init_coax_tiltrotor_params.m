function p = init_coax_tiltrotor_params()
%INIT_COAX_TILTROTOR_PARAMS Initialize the Simulink coaxial tiltrotor model.
%
% Output:
%   p - project parameter struct. The function also writes p into the MATLAB
%       base workspace because Level-2 MATLAB S-Functions read it during
%       simulation callbacks.
%
% This file is the human-facing parameter entry point. The values are grouped
% by model role, while legacy aliases such as p.m, p.I, and p.h are retained
% so older plotting and analysis helpers keep working.

p.model_name = 'coax_tiltrotor_control_dynamics';

% Simulation settings.
p.sim.fixed_step = 0.02;
p.sim.stop_time = 15.0;
p.sim.enable_logging = true;
p.sim.enable_scopes = true;
p.sim.enable_realtime_sync = false;
p.sim.rt_sync_max_missed_ticks = 10;
p.sim.rt_sync_yield_when_waiting = true;

% Measured physical model and actuator data from the H743 identification notes.
airframe.mass_kg = 0.7546;
airframe.cg_z_m = -0.0946;
airframe.imu_z_m = 0.0;
airframe.thrust_point_z_m = -0.2955;
airframe.thrust_lever_arm_m = 0.201;
airframe.I_CG = diag([1.812e-2, 1.812e-2, 0.00035]);
airframe.gravity_m_s2 = 9.81;
airframe.max_total_force_N = 13.375052;
airframe.hover_thrust_percent = 56.079367;
p.airframe = airframe;

motor.points = 21;
motor.pwm_us = [1100,1142,1184,1226,1268,1310,1352,1394,1436,1478,1520,1562,1604,1646,1688,1730,1772,1814,1856,1898,1940].';
motor.throttle_pct = (0:5:100).';
motor.thrust_g = [-0.048,19.510,51.971,98.257,154.719,218.567,289.319,378.271,457.081,545.305,647.957,732.914,833.371,919.348,1003.343,1079.143,1156.662,1226.329,1297.967,1349.614,1363.410].';
motor.thrust_table_pct = motor.throttle_pct;
motor.thrust_table_N = motor.thrust_g * 9.80665e-3;
motor.tau_s = 0.176624;
motor.enable_lag = true;
p.actuator.motor = motor;

servo.alpha_center_us = 1441;
servo.beta_center_us = 1877;
servo.physical_min_us = 500;
servo.physical_max_us = 2500;
servo.limit_min_us = 833;
servo.limit_max_us = 2167;
servo.travel_deg = 270.0;
servo.limit_rad = deg2rad(10.0);
servo.us_per_rad = (servo.physical_max_us - servo.physical_min_us) / deg2rad(servo.travel_deg);
servo.alpha_sign = 1.0;
servo.beta_sign = -1.0;
p.actuator.servo = servo;
p.actuator.yaw_torque_per_newton = 0.02;

% Legacy physical aliases used by existing dynamics, plotting, and linear tools.
p.g = p.airframe.gravity_m_s2;
p.m = p.airframe.mass_kg;
p.I = p.airframe.I_CG;
p.h = p.airframe.thrust_lever_arm_m;
p.rh_B = [0; 0; -p.h];

% Nominal rotor coefficients are kept for legacy analysis and yaw allocation.
p.kT = 3.00e-5;
p.kQ = 1.50e-6;

% Actuator and command limits.
p.limits.tilt = p.actuator.servo.limit_rad;
p.limits.yaw_rate = deg2rad(60);
p.limits.total_thrust = [0.35 * p.m * p.g; p.airframe.max_total_force_N];
p.limits.Omega = [0.0; 900.0];

% Hover trim in the physical command interface.
p.trim.T_hover = p.m * p.g;
p.trim.M_yaw_hover = 0.0;
p.trim.Omega_hover = sqrt(p.trim.T_hover / (2 * p.kT));
p.trim.DeltaQ_hover = 0.0;
p.trim.throttle_percent = p.airframe.hover_thrust_percent;

% Controller gains. Default mode keeps the existing truth-position demo.
p.ctrl.mode = 'position';
p.ctrl.pos.kp = [2.20; 2.20; 3.80];
p.ctrl.pos.kd = [2.50; 2.50; 3.10];
p.ctrl.acc_limit.xy = 3.0;
p.ctrl.acc_limit.z = 2.5;
p.ctrl.att.kp = [0.0; 0.0];
p.ctrl.yaw.kp = 0.8;
p.ctrl.rate.kp = [0.030; 0.030; 0.010];

% PX4-style stabilized mode. In this mode ref_cmd is interpreted as
% [roll_stick; pitch_stick; throttle_stick; yaw_stick], each normalized to
% roughly [-1, 1]. It does not require position or velocity odometry.
p.ctrl.stabilized.max_tilt_rad = deg2rad(8);
p.ctrl.stabilized.max_yaw_rate_rad_s = deg2rad(45);
p.ctrl.stabilized.thrust_delta_N = 0.35 * p.trim.T_hover;
p.ctrl.stabilized.angle_kp = [0.11; 0.11];
p.ctrl.stabilized.rate_kd = [0.030; 0.030];

% Conservative online adaptation defaults. V1 estimates scale/bias terms only,
% not the full inertia matrix.
p.estimator.enable = true;
p.estimator.adaptation_gain = 0.02;
p.estimator.scale_limits = [0.5; 2.0];
p.estimator.bias_limit_rad = deg2rad(5);
p.estimator.min_thrust_N = 0.5;
p.estimator.min_moment_Nm = 0.01;
p.estimator.inertia_enable = true;
p.estimator.inertia_method = 'rls';
p.estimator.inertia_forgetting = 0.995;
p.estimator.inertia_cov0 = 20.0;
p.estimator.inertia_limits = [5.0e-3; 6.0e-2];
p.estimator.min_angular_accel_rad_s2 = 0.15;
p.estimator.max_estimator_dt_s = 0.08;
p.estimator.freeze_inertia_when_saturated = false;

% Demo reference commands in NED coordinates.
p.demo.t_x = 2.0;
p.demo.t_y = 5.0;
p.demo.t_z = 8.0;
p.demo.t_psi = 10.0;
p.demo.x_ref = 1.0;
p.demo.y_ref = 0.6;
p.demo.z_ref = -0.4;
p.demo.psi_ref = deg2rad(20);

% Joystick reference mapping. Calibration source:
% reference/test_shoubing_calibration.slx.
p.joystick.enable = false;
p.joystick.id = 1;
p.joystick.num_axes = 5;
p.joystick.sample_time = p.sim.fixed_step;
p.joystick.deadband = 0.08;
p.joystick.axis.forward = 4;
p.joystick.axis.right = 5;
p.joystick.axis.vertical = 2;
p.joystick.axis.yaw = 1;
p.joystick.sign.forward = -1;
p.joystick.sign.right = -1;
p.joystick.sign.vertical = -1;
p.joystick.sign.yaw = 1;
p.joystick.max_xy_speed = 0.80;
p.joystick.max_z_speed = 0.35;
p.joystick.max_yaw_rate = deg2rad(35);
p.joystick.ref0 = [0; 0; 0; 0];
p.joystick.ref_limits.x = [-4.0; 4.0];
p.joystick.ref_limits.y = [-4.0; 4.0];
p.joystick.ref_limits.z = [-1.5; 0.5];
p.joystick.ref_limits.psi = deg2rad([-180; 180]);

% Viewer and plotting settings.
p.viewer.enable_realtime = usejava('desktop');
p.viewer.draw_dt = 0.03;
p.viewer.history_seconds = 30.0;
p.viewer.pacing_rate = 1.0;
p.viewer.enable_6dof_animation = usejava('desktop');
p.viewer.enable_matlab_realtime_viewer = false;
p.viewer.animation_axes = [-5 5 -5 5 -2 2];
p.viewer.animation_craft_size = 0.35;
p.viewer.animation_camera_pos = [3 3 -3];
p.viewer.animation_view_angle = 20;
p.viewer.animation_body_to_shape = [
     0, 0, 1;
     0, 1, 0;
    -1, 0, 0
];
p.viewer.open_post_dashboard = false;
p.viewer.open_post_replay = false;
p.viewer.open_post_trajectory = true;

% Initial SO(3) rigid-body state:
% x = [rE(3); vB(3); reshape(R_EB,9,1); omegaB(3)].
p.ic_rigidbody = zeros(18, 1);
p.ic_rigidbody(7:15) = reshape(eye(3), 9, 1);

assignin('base', 'p', p);
end
