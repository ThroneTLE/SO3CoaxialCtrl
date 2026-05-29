function data = run_coax_tiltrotor_stabilized_demo(show_viewers, fixed_step)
%RUN_COAX_TILTROTOR_STABILIZED_DEMO Simulate PX4-style stabilized mode.
%
% Inputs:
%   show_viewers - true opens scopes/viewers; false runs batch-friendly.
%   fixed_step   - optional solver step override.
%
% Output:
%   data - logged simulation data from coax_tiltrotor_extract_logs.
%
% Stabilized mode uses ref_cmd as normalized sticks:
%   [roll_stick; pitch_stick; throttle_stick; yaw_stick].
% This is the mode to study IMU-only self-stabilization and online inertia
% estimate convergence without pretending to have position odometry.

startup_coax_tiltrotor_project();
if nargin < 1
    show_viewers = usejava('desktop');
end

p = init_coax_tiltrotor_params();
p.ctrl.mode = 'stabilized';
p.sim.stop_time = 6.0;
p.estimator.min_angular_accel_rad_s2 = 0.03;
if nargin >= 2 && ~isempty(fixed_step)
    validateattributes(fixed_step, {'numeric'}, {'scalar', 'positive', 'finite'});
    p.sim.fixed_step = fixed_step;
end

% Reuse the four Step blocks as stick commands. Keep the default excitation
% deliberately small: stabilized mode has no position hold, so large sustained
% tilt commands will drift away by design.
p.demo.t_x = 1.0;
p.demo.x_ref = 0.12;      % roll stick
p.demo.t_y = 2.5;
p.demo.y_ref = -0.10;     % pitch stick
p.demo.t_z = 0.0;
p.demo.z_ref = 0.00;      % throttle trim offset
p.demo.t_psi = 4.0;
p.demo.psi_ref = 0.08;    % yaw-rate stick

p.viewer.enable_realtime = logical(show_viewers);
p.viewer.enable_6dof_animation = logical(show_viewers);
p.viewer.enable_matlab_realtime_viewer = false;
assignin('base', 'p', p);

mdl = build_coax_tiltrotor_simulink_model(p);
if show_viewers
    set_param(mdl, 'EnablePacing', 'on', 'PacingRate', num2str(p.viewer.pacing_rate));
else
    set_param(mdl, 'EnablePacing', 'off');
end

sim_out = sim(mdl);
data = coax_tiltrotor_extract_logs(sim_out);
end
