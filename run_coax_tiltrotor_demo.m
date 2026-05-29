function data = run_coax_tiltrotor_demo(show_viewers, fixed_step)
%RUN_COAX_TILTROTOR_DEMO Build, simulate and plot the SO(3) model.
%
% show_viewers = true opens realtime/summary plots and enables Simulink
% pacing. fixed_step optionally overrides p.sim.fixed_step for quick tests.

startup_coax_tiltrotor_project();

% Default to GUI mode only when MATLAB Desktop is available.
if nargin < 1
    show_viewers = usejava('desktop');
end

% Start demos from a clean graphics/console state.
close all;
clc;

% Load parameters and optionally override the solver step.
p = init_coax_tiltrotor_params();

if nargin >= 2 && ~isempty(fixed_step)
    validateattributes(fixed_step, {'numeric'}, {'scalar', 'positive', 'finite'});
    p.sim.fixed_step = fixed_step;
end

p.viewer.enable_realtime = logical(show_viewers);
p.viewer.enable_6dof_animation = logical(show_viewers);
p.viewer.enable_matlab_realtime_viewer = false;

% Rebuild the model from source so the .slx always matches the MATLAB files.
mdl = build_coax_tiltrotor_simulink_model(p);
assignin('base', 'p', p);

% Pacing makes the realtime viewer human-readable; non-GUI tests run as fast
% as Simulink can execute.
if show_viewers
    set_param(mdl, 'EnablePacing', 'on', 'PacingRate', num2str(p.viewer.pacing_rate));
else
    set_param(mdl, 'EnablePacing', 'off');
end

% Print hover linearization before running the nonlinear model.
lin = coax_tiltrotor_linear_model(p);

disp('Hover small-signal A matrix:');
disp(lin.A);
disp('Hover small-signal B matrix, inputs [dT dalpha dbeta dDeltaQ]:');
disp(lin.B);
disp('Legacy hover actuator allocation [dT dMphi dMtheta dMpsi] <- [dOmega_u dOmega_l dalpha dbeta]:');
disp(lin.alloc_hover);
disp('Open-loop eigenvalues of the hover small-signal model:');
disp(lin.eigs.');

% Run Simulink and convert logged structures to a compact data struct.
sim_out = sim(mdl);
data = coax_tiltrotor_extract_logs(sim_out);

% Optional post-simulation visualization. The dashboard is disabled by
% default in init_coax_tiltrotor_params, but the function remains available.
if show_viewers
    plot_summary(data);

    if p.viewer.open_post_dashboard
        try
            coax_tiltrotor_dashboard(data);
        catch ME
            warning(ME.identifier, '%s', ME.message);
        end
    end

    if p.viewer.open_post_trajectory
        try
            coax_tiltrotor_plot_trajectory(data);
        catch ME
            warning(ME.identifier, '%s', ME.message);
        end
    end

    if p.viewer.open_post_replay
        try
            coax_tiltrotor_animate_rocket3d(data, 2.0);
        catch ME
            warning(ME.identifier, '%s', ME.message);
        end
    end
end
end

function plot_summary(data)
%PLOT_SUMMARY Create the default two summary figures after a GUI run.

% Position tracking in NED coordinates.
figure('Name', 'SO(3) Coaxial Tiltrotor Summary', 'Color', 'w');

subplot(3, 1, 1);
plot(data.t, data.pos(:, 1), 'b', 'LineWidth', 1.2); hold on;
plot(data.t, data.pos(:, 2), 'r', 'LineWidth', 1.2);
plot(data.t, data.pos(:, 3), 'k', 'LineWidth', 1.2);
plot(data.t, data.ref(:, 1), '--b');
plot(data.t, data.ref(:, 2), '--r');
plot(data.t, data.ref(:, 3), '--k');
grid on;
xlabel('Time (s)');
ylabel('Position NED (m)');
legend('x', 'y', 'z', 'x ref', 'y ref', 'z ref', 'Location', 'best');
title('SO(3) rigid-body position tracking');

% Euler values here are reconstructed from R_EB for readability only.
subplot(3, 1, 2);
plot(data.t, rad2deg(data.euler(:, 1)), 'b', 'LineWidth', 1.2); hold on;
plot(data.t, rad2deg(data.euler(:, 2)), 'r', 'LineWidth', 1.2);
plot(data.t, rad2deg(data.euler(:, 3)), 'k', 'LineWidth', 1.2);
grid on;
xlabel('Time (s)');
ylabel('Display angle (deg)');
legend('\phi', '\theta', '\psi', 'Location', 'best');
title('Euler display reconstructed from R_{EB}');

% Speed uses earth-frame velocity R_EB*vB computed during log extraction.
subplot(3, 1, 3);
plot(data.t, data.speed, 'Color', [0.02 0.47 0.33], 'LineWidth', 1.2);
grid on;
xlabel('Time (s)');
ylabel('Speed (m/s)');
title('Earth-frame speed');

figure('Name', 'SO(3) Actuator Commands', 'Color', 'w');

% Physical force/moment commands.
subplot(2, 1, 1);
plot(data.t, data.cmd(:, 1), 'b', 'LineWidth', 1.2); hold on;
plot(data.t, data.cmd(:, 2), 'r', 'LineWidth', 1.2);
grid on;
xlabel('Time (s)');
ylabel('Physical command');
legend('T_{total} N', 'M_{yaw} N*m', 'Location', 'best');
title('Total thrust and yaw moment commands');

% Series tilt commands: alpha about y_B, then beta about inner x'.
subplot(2, 1, 2);
plot(data.t, rad2deg(data.cmd(:, 3)), 'b', 'LineWidth', 1.2); hold on;
plot(data.t, rad2deg(data.cmd(:, 4)), 'r', 'LineWidth', 1.2);
grid on;
xlabel('Time (s)');
ylabel('Tilt cmd (deg)');
legend('\alpha', '\beta', 'Location', 'best');
title('Series tilt servo commands');
end
