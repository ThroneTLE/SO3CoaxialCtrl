function fig = coax_tiltrotor_plot_trajectory(data)
%COAX_TILTROTOR_PLOT_TRAJECTORY Plot spatial trajectory and SO(3) states.
%
% Input data is produced by coax_tiltrotor_extract_logs. The plant still
% stores attitude as R_EB; Euler angles in this figure are display-only.

% A 2x2 tiled figure gives trajectory, ground track, altitude, and attitude.
fig = figure('Name', 'SO(3) Trajectory View', 'Color', 'w', 'Position', [140, 110, 1220, 760]);
tiledlayout(fig, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

% 3D path in an altitude-up display coordinate system.
ax1 = nexttile;
hold(ax1, 'on');
grid(ax1, 'on');
box(ax1, 'on');
axis(ax1, 'equal');
view(ax1, 34, 22);
plot3(ax1, data.ref_xyz_plot(:, 1), data.ref_xyz_plot(:, 2), data.ref_xyz_plot(:, 3), '--', ...
    'Color', [0.45 0.50 0.56], 'LineWidth', 1.3);
plot3(ax1, data.xyz_plot(:, 1), data.xyz_plot(:, 2), data.xyz_plot(:, 3), '-', ...
    'Color', [0.07 0.40 0.85], 'LineWidth', 2.0);
plot3(ax1, data.xyz_plot(end, 1), data.xyz_plot(end, 2), data.xyz_plot(end, 3), 'o', ...
    'MarkerFaceColor', [0.07 0.40 0.85], 'MarkerEdgeColor', 'w', 'MarkerSize', 8);
xlabel(ax1, 'X (m)');
ylabel(ax1, 'Y (m)');
zlabel(ax1, 'Altitude (m)');
title(ax1, '3D trajectory');
legend(ax1, {'Reference', 'SO(3) rigid body', 'End point'}, 'Location', 'best');

% XY ground track for horizontal tracking behavior.
ax2 = nexttile;
hold(ax2, 'on');
grid(ax2, 'on');
box(ax2, 'on');
axis(ax2, 'equal');
plot(ax2, data.ref(:, 1), data.ref(:, 2), '--', 'Color', [0.45 0.50 0.56], 'LineWidth', 1.3);
plot(ax2, data.pos(:, 1), data.pos(:, 2), '-', 'Color', [0.07 0.40 0.85], 'LineWidth', 2.0);
plot(ax2, data.pos(end, 1), data.pos(end, 2), 'o', ...
    'MarkerFaceColor', [0.07 0.40 0.85], 'MarkerEdgeColor', 'w', 'MarkerSize', 8);
xlabel(ax2, 'X (m)');
ylabel(ax2, 'Y (m)');
title(ax2, 'XY ground track');
legend(ax2, {'Reference', 'SO(3) rigid body', 'End point'}, 'Location', 'best');

% Altitude profile; data.altitude = -z_NED.
ax3 = nexttile;
hold(ax3, 'on');
grid(ax3, 'on');
box(ax3, 'on');
plot(ax3, data.t, data.ref_altitude, '--', 'Color', [0.45 0.50 0.56], 'LineWidth', 1.3);
plot(ax3, data.t, data.altitude, '-', 'Color', [0.02 0.47 0.33], 'LineWidth', 2.0);
xlabel(ax3, 'Time (s)');
ylabel(ax3, 'Altitude (m)');
title(ax3, 'Altitude profile');
legend(ax3, {'Reference', 'SO(3) rigid body'}, 'Location', 'best');

% Display-only Euler angles reconstructed from R_EB.
ax4 = nexttile;
hold(ax4, 'on');
grid(ax4, 'on');
box(ax4, 'on');
plot(ax4, data.t, rad2deg(data.euler(:, 1)), 'Color', [0.07 0.40 0.85], 'LineWidth', 1.5);
plot(ax4, data.t, rad2deg(data.euler(:, 2)), 'Color', [0.86 0.20 0.18], 'LineWidth', 1.5);
plot(ax4, data.t, rad2deg(data.euler(:, 3)), 'Color', [0.25 0.25 0.25], 'LineWidth', 1.5);
xlabel(ax4, 'Time (s)');
ylabel(ax4, 'Display angle (deg)');
title(ax4, 'Euler display from R_{EB}');
legend(ax4, {'\phi', '\theta', '\psi'}, 'Location', 'best');
end
