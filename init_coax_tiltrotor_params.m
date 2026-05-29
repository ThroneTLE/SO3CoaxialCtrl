function p = init_coax_tiltrotor_params()
% 同轴倾转旋翼 SO(3) 仿真 — 唯一参数文件
assignin('base', 'p', p_init());
end

function p = p_init()

p.model_name = 'coax_tiltrotor_control_dynamics';

p.sim.fixed_step = 0.02;
p.sim.stop_time  = 15.0;

% === 机身结构 ===
p.m = 0.7546;
p.g = 9.81;
p.h = 0.201;
p.I = diag([1.812e-2, 1.812e-2, 0.00035]);

% === 执行器限幅 ===
p.limits.tilt         = deg2rad(10);
p.limits.yaw_rate     = deg2rad(45);
p.limits.total_thrust = [0.35*p.m*p.g; 13.375052];

% === 悬停配平 ===
p.trim.T_hover     = p.m * p.g;
p.trim.M_yaw_hover = 0;

% === 控制器 ===
p.ctrl.mode = 'stabilized';
p.ctrl.rate.kp = [0.030; 0.030; 0.010];
p.ctrl.stabilized.max_tilt_rad      = deg2rad(8);
p.ctrl.stabilized.max_yaw_rate_rad_s = deg2rad(45);
p.ctrl.stabilized.thrust_delta_N    = 0.35 * p.trim.T_hover;
p.ctrl.stabilized.angle_kp = [0.11; 0.11];
p.ctrl.stabilized.rate_kd  = [0.030; 0.030];

% === 在线自适应辨识 ===
p.estimator.enable              = true;
p.estimator.adaptation_gain     = 0.02;
p.estimator.scale_limits        = [0.5; 2.0];
p.estimator.bias_limit_rad      = deg2rad(5);
p.estimator.min_thrust_N        = 0.5;
p.estimator.min_moment_Nm       = 0.01;
p.estimator.inertia_enable      = true;
p.estimator.inertia_forgetting  = 0.995;
p.estimator.inertia_limits      = [5.0e-3; 6.0e-2];
p.estimator.min_angular_accel_rad_s2 = 0.15;
p.estimator.max_estimator_dt_s  = 0.08;
p.estimator.freeze_inertia_when_saturated = false;

% === 初始状态 ===
p.ic_rigidbody = zeros(18, 1);
p.ic_rigidbody(7:15) = reshape(eye(3), 9, 1);
end
