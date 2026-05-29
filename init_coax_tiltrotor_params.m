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
p.airframe = coax_tiltrotor_airframe_params();
p.actuator.motor = coax_tiltrotor_motor_table();
p.actuator.servo = coax_tiltrotor_servo_geometry();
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

% Controller gains. Position is a PD loop; attitude terms are stabilizing
% damping moments around the measured lever arm.
p.ctrl.pos.kp = [2.20; 2.20; 3.80];
p.ctrl.pos.kd = [2.50; 2.50; 3.10];
p.ctrl.acc_limit.xy = 3.0;
p.ctrl.acc_limit.z = 2.5;
p.ctrl.att.kp = [0.0; 0.0];
p.ctrl.yaw.kp = 0.8;
p.ctrl.rate.kp = [0.030; 0.030; 0.010];

% Conservative online adaptation defaults. V1 estimates scale/bias terms only,
% not the full inertia matrix.
p.estimator.enable = true;
p.estimator.adaptation_gain = 0.02;
p.estimator.scale_limits = [0.5; 2.0];
p.estimator.bias_limit_rad = deg2rad(5);
p.estimator.min_thrust_N = 0.5;
p.estimator.min_moment_Nm = 0.01;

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
