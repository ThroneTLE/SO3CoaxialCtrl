function fig = coax_tiltrotor_animate_rocket3d(data, playback_rate)
%COAX_TILTROTOR_ANIMATE_ROCKET3D Show a rocket-style 3D animation.
%
% The animation uses MATLAB graphics only. The rocket pose is driven by the
% logged SO(3) rotation matrix R_EB and position history.

% Default playback is real-time-ish; higher values speed up replay.
if nargin < 2
    playback_rate = 1.0;
end

% Create the scene, ground plane, reference path, and vehicle trail.
fig = figure( ...
    'Name', 'SO(3) 3D Rocket View', ...
    'Color', [0.96 0.98 1.00], ...
    'Position', [120, 70, 1180, 760]);

ax = axes('Parent', fig);
hold(ax, 'on');
grid(ax, 'on');
box(ax, 'on');
axis(ax, 'equal');
view(ax, 34, 24);
xlabel(ax, 'X (m)');
ylabel(ax, 'Y (m)');
zlabel(ax, 'Altitude (m)');
title(ax, 'SO(3) rocket-style 3D flight view');

% Set axis limits from the union of reference and simulated trajectories.
xyz_all = [data.xyz_plot; data.ref_xyz_plot];
mins = min(xyz_all, [], 1) - [1.0 1.0 0.5];
maxs = max(xyz_all, [], 1) + [1.0 1.0 1.2];
xlim(ax, [mins(1), maxs(1)]);
ylim(ax, [mins(2), maxs(2)]);
zlim(ax, [min(0, mins(3)), max(1.5, maxs(3))]);

[gx, gy] = meshgrid(linspace(mins(1), maxs(1), 2), linspace(mins(2), maxs(2), 2));
surf(ax, gx, gy, zeros(size(gx)), ...
    'FaceColor', [0.90 0.93 0.96], ...
    'EdgeColor', [0.82 0.86 0.91], ...
    'FaceAlpha', 0.85);

% Reference path is gray dashed; simulated trail is blue.
plot3(ax, data.ref_xyz_plot(:, 1), data.ref_xyz_plot(:, 2), data.ref_xyz_plot(:, 3), '--', ...
    'Color', [0.45 0.50 0.56], 'LineWidth', 1.5);

trail = plot3(ax, data.xyz_plot(1, 1), data.xyz_plot(1, 2), data.xyz_plot(1, 3), '-', ...
    'Color', [0.07 0.40 0.85], 'LineWidth', 2.0);

rocket_tf = hgtransform('Parent', ax);
build_rocket_body(rocket_tf);

legend(ax, {'Ground', 'Reference', 'SO(3) rigid body'}, 'Location', 'best');

% Render at about 30 ms visual intervals independent of the solver step.
dt = mean(diff(data.t));
sample_step = max(1, floor(0.03 / max(dt * playback_rate, eps)));

for idx = 1:sample_step:numel(data.t)
    if ~isvalid(fig)
        return;
    end

    % Convert NED/FRD simulation pose to the altitude-up display frame.
    pos = data.xyz_plot(idx, :).';
    R = ned_pose_to_display_rotm(data.R_EB(:, :, idx));
    T = eye(4);
    T(1:3, 1:3) = R;
    T(1:3, 4) = pos;
    rocket_tf.Matrix = T;

    trail.XData = data.xyz_plot(1:idx, 1);
    trail.YData = data.xyz_plot(1:idx, 2);
    trail.ZData = data.xyz_plot(1:idx, 3);
    title(ax, sprintf('SO(3) rocket-style 3D flight view   t = %.2f s', data.t(idx)));
    drawnow limitrate;
    pause(dt * sample_step / max(playback_rate, eps));
end
end

function build_rocket_body(parent_tf)
%BUILD_ROCKET_BODY Build simple patch/surface geometry under hgtransform.
[xb, yb, zb] = cylinder(0.11, 28);
zb = zb * 1.00 - 0.62;
surf('XData', xb, 'YData', yb, 'ZData', zb, ...
    'Parent', parent_tf, ...
    'FaceColor', [0.92 0.95 0.98], ...
    'EdgeColor', 'none', ...
    'FaceLighting', 'gouraud', ...
    'AmbientStrength', 0.45);

[xn, yn, zn] = cylinder([0.11, 0.0], 28);
zn = zn * 0.34 + 0.38;
surf('XData', xn, 'YData', yn, 'ZData', zn, ...
    'Parent', parent_tf, ...
    'FaceColor', [0.85 0.14 0.12], ...
    'EdgeColor', 'none', ...
    'FaceLighting', 'gouraud', ...
    'AmbientStrength', 0.40);

[xe, ye, ze] = cylinder([0.05, 0.07], 22);
ze = ze * 0.16 - 0.78;
surf('XData', xe, 'YData', ye, 'ZData', ze, ...
    'Parent', parent_tf, ...
    'FaceColor', [0.20 0.22 0.26], ...
    'EdgeColor', 'none');

fin1 = [0.00, 0.11, -0.54; 0.00, 0.34, -0.74; 0.00, 0.11, -0.74];
fin2 = [0.00, -0.11, -0.54; 0.00, -0.34, -0.74; 0.00, -0.11, -0.74];
fin3 = [0.11, 0.00, -0.54; 0.34, 0.00, -0.74; 0.11, 0.00, -0.74];
fin4 = [-0.11, 0.00, -0.54; -0.34, 0.00, -0.74; -0.11, 0.00, -0.74];
patch('Vertices', fin1, 'Faces', [1 2 3], 'Parent', parent_tf, 'FaceColor', [0.20 0.48 0.80], 'EdgeColor', 'none');
patch('Vertices', fin2, 'Faces', [1 2 3], 'Parent', parent_tf, 'FaceColor', [0.20 0.48 0.80], 'EdgeColor', 'none');
patch('Vertices', fin3, 'Faces', [1 2 3], 'Parent', parent_tf, 'FaceColor', [0.20 0.48 0.80], 'EdgeColor', 'none');
patch('Vertices', fin4, 'Faces', [1 2 3], 'Parent', parent_tf, 'FaceColor', [0.20 0.48 0.80], 'EdgeColor', 'none');

camlight('headlight');
material('dull');
end

function R = ned_pose_to_display_rotm(R_EB)
%NED_POSE_TO_DISPLAY_ROTM Convert NED/FRD rotation to altitude-up graphics.
R_display_from_ned = [1 0 0; 0 1 0; 0 0 -1];
R_local_to_body = [1 0 0; 0 1 0; 0 0 -1];
R = R_display_from_ned * R_EB * R_local_to_body;
end
