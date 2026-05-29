function run_coax_tiltrotor_unit_tests()
%RUN_COAX_TILTROTOR_UNIT_TESTS Run pure MATLAB tests for the controller stack.
%
% These tests do not rebuild Simulink models. They validate the modular
% physical-command controller and actuator helpers directly.

root_dir = fileparts(fileparts(mfilename('fullpath')));
addpath(root_dir);
startup_coax_tiltrotor_project();

tests = {
    @test_airframe_defaults
    @test_motor_table
    @test_servo_geometry
    @test_actuator_lag
    @test_tilt_axis_small_angle
    @test_controller_hover
    @test_rhs_uses_lagged_thrust
    @test_adaptive_update
};

for k = 1:numel(tests)
    feval(tests{k});
end

fprintf('All coax tiltrotor unit tests passed (%d tests).\n', numel(tests));
end

function test_airframe_defaults()
p = init_coax_tiltrotor_params();
assert_close(p.airframe.mass_kg, 0.7546, 1e-10, 'mass');
assert_close(p.airframe.thrust_lever_arm_m, 0.201, 1e-10, 'lever');
assert_close(p.airframe.I_CG(1, 1), 1.812e-2, 1e-12, 'Ixx');
assert_close(p.airframe.I_CG(2, 2), 1.812e-2, 1e-12, 'Iyy');
assert_close(p.airframe.I_CG(3, 3), 0.00035, 1e-12, 'Izz');
assert_close(p.m, p.airframe.mass_kg, 1e-12, 'legacy mass');
assert_close(p.h, p.airframe.thrust_lever_arm_m, 1e-12, 'legacy lever');
end

function test_motor_table()
p = init_coax_tiltrotor_params();
motor = p.actuator.motor;
assert(numel(motor.thrust_table_pct) == 21, 'Expected 21 throttle points.');
assert_close(motor.tau_s, 0.176624, 1e-12, 'motor tau');
hover_pct = interp1(motor.thrust_table_N, motor.thrust_table_pct, p.trim.T_hover, 'linear');
assert(abs(hover_pct - p.airframe.hover_thrust_percent) < 5.0, 'Hover percent out of expected range.');
end

function test_servo_geometry()
p = init_coax_tiltrotor_params();
servo = p.actuator.servo;
assert(servo.alpha_center_us == 1441, 'alpha center mismatch');
assert(servo.beta_center_us == 1877, 'beta center mismatch');
assert(servo.us_per_rad > 400 && servo.us_per_rad < 430, 'servo us/rad mismatch');
assert_close(p.limits.tilt, deg2rad(10), 1e-12, 'tilt limit');
end

function test_actuator_lag()
p = init_coax_tiltrotor_params();
x_act = [p.trim.T_hover; 0];
u_cmd = [p.trim.T_hover + 1.0; 0.02; 0.01; -0.02];
[dx_act, u_eff, dbg] = coax_tiltrotor_actuator_lag_rhs(x_act, u_cmd, p);
assert_close(dx_act(1), 1.0 / p.actuator.motor.tau_s, 1e-12, 'thrust lag derivative');
assert_close(dx_act(2), 0.02 / p.actuator.motor.tau_s, 1e-12, 'yaw lag derivative');
assert_close(u_eff(1), p.trim.T_hover, 1e-12, 'lagged thrust output');
assert_close(u_eff(2), 0, 1e-12, 'lagged yaw output');
assert_close(u_eff(3), 0.01, 1e-12, 'instant alpha output');
assert_close(u_eff(4), -0.02, 1e-12, 'instant beta output');
assert_close(dbg.tau_s, 0.176624, 1e-12, 'debug tau');
end

function test_tilt_axis_small_angle()
alpha = 0.02;
beta = -0.03;
nB = coax_tiltrotor_tilt_axis(alpha, beta);
assert_close(nB(1), alpha, 1e-3, 'small alpha axis');
assert_close(nB(2), -beta, 1e-3, 'small beta axis');
assert_close(norm(nB), 1.0, 1e-12, 'axis norm');
end

function test_controller_hover()
p = init_coax_tiltrotor_params();
x = zeros(18, 1);
x(7:15) = reshape(eye(3), 9, 1);
ref = [0; 0; 0; 0];
[u_phys, ~, debug] = coax_tiltrotor_controller_core(x, ref, p, []);
assert_close(u_phys(1), p.m * p.g, 1e-8, 'hover thrust');
assert_close(u_phys(2), 0, 1e-8, 'hover yaw moment');
assert_close(u_phys(3), 0, 1e-8, 'hover alpha');
assert_close(u_phys(4), 0, 1e-8, 'hover beta');
assert_close(debug.outer.T_total_N, p.trim.T_hover, 1e-8, 'debug hover thrust');
end

function test_rhs_uses_lagged_thrust()
p = init_coax_tiltrotor_params();
x = zeros(18, 1);
x(7:15) = reshape(eye(3), 9, 1);
cmd = [p.trim.T_hover + 1.0; 0; 0; 0];
x_act = [p.trim.T_hover; 0];

dx_lagged = coax_tiltrotor_rigidbody_rhs([x; x_act; cmd]);
dx_instant = coax_tiltrotor_rigidbody_rhs([x; cmd]);

assert_close(dx_lagged(6), 0, 1e-10, 'lagged hover vertical acceleration');
assert(abs(dx_instant(6) + 1.0 / p.m) < 1e-10, 'instant RHS should see commanded extra thrust.');
end

function test_adaptive_update()
p = init_coax_tiltrotor_params();
est = coax_tiltrotor_default_estimator();
sample.T_cmd_N = 8.0;
sample.T_meas_N = 7.2;
est_next = coax_tiltrotor_adaptive_update(est, sample, p);
assert(est_next.thrust_scale < 1.0, 'thrust scale should move downward.');

sample.low_excitation = true;
frozen = coax_tiltrotor_adaptive_update(est_next, sample, p);
assert_close(frozen.thrust_scale, est_next.thrust_scale, 1e-12, 'frozen thrust scale');
assert(strcmp(frozen.last_update_reason, 'frozen'), 'Expected frozen update reason.');
end

function assert_close(actual, expected, tol, label)
if abs(actual - expected) > tol
    error('run_coax_tiltrotor_unit_tests:AssertClose', ...
        '%s: expected %.15g, got %.15g', label, expected, actual);
end
end
