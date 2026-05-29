function fig = coax_tiltrotor_dashboard(data)
%COAX_TILTROTOR_DASHBOARD Build a 2D mission page for the SO(3) vehicle.
%
% This dashboard is optional and disabled by default in
% init_coax_tiltrotor_params. It remains useful for manually inspecting a
% completed simulation by calling coax_tiltrotor_dashboard(data).

% Top-level uifigure and grid. The fixed row/column sizes keep gauges,
% plots, and playback controls stable while the slider updates.
fig = uifigure( ...
    'Name', 'SO(3) Coaxial Tiltrotor Mission Page', ...
    'Position', [80, 80, 1450, 860], ...
    'Color', [0.97, 0.98, 1.00]);

gl = uigridlayout(fig, [6, 12]);
gl.RowHeight = {42, 240, 240, 170, 48, 24};
gl.ColumnWidth = {140, 140, 140, 140, 140, 140, 140, 140, 140, 140, 140, '1x'};
gl.Padding = [14 12 14 10];
gl.RowSpacing = 10;
gl.ColumnSpacing = 10;

% Header row: title, subtitle, and current time.
titleLabel = uilabel(gl, ...
    'Text', 'SO(3) Flight Page', ...
    'FontSize', 24, ...
    'FontWeight', 'bold', ...
    'HorizontalAlignment', 'left');
titleLabel.Layout.Row = 1;
titleLabel.Layout.Column = [1 3];

subLabel = uilabel(gl, ...
    'Text', 'Position, R_EB attitude display, body rates, and physical commands', ...
    'FontSize', 13, ...
    'FontColor', [0.28 0.35 0.45]);
subLabel.Layout.Row = 1;
subLabel.Layout.Column = [4 8];

timeLabel = uilabel(gl, ...
    'Text', sprintf('t = %.2f s', data.t(end)), ...
    'FontSize', 16, ...
    'FontWeight', 'bold', ...
    'HorizontalAlignment', 'right');
timeLabel.Layout.Row = 1;
timeLabel.Layout.Column = [10 12];

% XY trajectory panel.
axXY = uiaxes(gl);
axXY.Layout.Row = 2;
axXY.Layout.Column = [1 5];
hold(axXY, 'on');
grid(axXY, 'on');
box(axXY, 'on');
title(axXY, 'XY trajectory');
xlabel(axXY, 'X (m)');
ylabel(axXY, 'Y (m)');
plot(axXY, data.ref(:, 1), data.ref(:, 2), '--', 'Color', [0.55 0.60 0.70], 'LineWidth', 1.2);
plot(axXY, data.pos(:, 1), data.pos(:, 2), '-', 'Color', [0.08 0.38 0.78], 'LineWidth', 2.0);
xyMarker = plot(axXY, data.pos(end, 1), data.pos(end, 2), 'o', ...
    'MarkerFaceColor', [0.08 0.38 0.78], 'MarkerEdgeColor', 'w', 'MarkerSize', 9);
legend(axXY, {'Reference', 'SO(3) rigid body', 'Current'}, 'Location', 'best');
axis(axXY, 'equal');

% Altitude panel. The log extractor converts NED z-down to altitude-up.
axAlt = uiaxes(gl);
axAlt.Layout.Row = 2;
axAlt.Layout.Column = [6 9];
hold(axAlt, 'on');
grid(axAlt, 'on');
box(axAlt, 'on');
title(axAlt, 'Altitude');
xlabel(axAlt, 'Time (s)');
ylabel(axAlt, 'Altitude (m)');
plot(axAlt, data.t, data.ref_altitude, '--', 'Color', [0.55 0.60 0.70], 'LineWidth', 1.2);
plot(axAlt, data.t, data.altitude, '-', 'Color', [0.02 0.47 0.33], 'LineWidth', 2.0);
altMarker = plot(axAlt, data.t(end), data.altitude(end), 'o', ...
    'MarkerFaceColor', [0.02 0.47 0.33], 'MarkerEdgeColor', 'w', 'MarkerSize', 9);
legend(axAlt, {'Reference', 'SO(3) rigid body'}, 'Location', 'best');

% Attitude panel. These Euler angles are derived from R_EB for display.
axAtt = uiaxes(gl);
axAtt.Layout.Row = 2;
axAtt.Layout.Column = [10 12];
hold(axAtt, 'on');
grid(axAtt, 'on');
box(axAtt, 'on');
title(axAtt, 'Euler display from R_{EB}');
xlabel(axAtt, 'Time (s)');
ylabel(axAtt, 'deg');
plot(axAtt, data.t, rad2deg(data.euler(:, 1)), 'Color', [0.07 0.40 0.85], 'LineWidth', 1.7);
plot(axAtt, data.t, rad2deg(data.euler(:, 2)), 'Color', [0.86 0.20 0.18], 'LineWidth', 1.7);
plot(axAtt, data.t, rad2deg(data.euler(:, 3)), 'Color', [0.25 0.25 0.25], 'LineWidth', 1.7);
attMarker1 = plot(axAtt, data.t(end), rad2deg(data.euler(end, 1)), 'o', ...
    'MarkerFaceColor', [0.07 0.40 0.85], 'MarkerEdgeColor', 'w', 'MarkerSize', 8);
attMarker2 = plot(axAtt, data.t(end), rad2deg(data.euler(end, 2)), 'o', ...
    'MarkerFaceColor', [0.86 0.20 0.18], 'MarkerEdgeColor', 'w', 'MarkerSize', 8);
attMarker3 = plot(axAtt, data.t(end), rad2deg(data.euler(end, 3)), 'o', ...
    'MarkerFaceColor', [0.25 0.25 0.25], 'MarkerEdgeColor', 'w', 'MarkerSize', 8);
legend(axAtt, {'\phi', '\theta', '\psi'}, 'Location', 'best');

% Gauges summarize the selected frame.
gAlt = uigauge(gl, 'semicircular');
gAlt.Layout.Row = 3;
gAlt.Layout.Column = [1 2];
gAlt.Limits = [min([0; data.altitude]) - 0.5, max([1; data.altitude; data.ref_altitude]) + 0.5];
gAlt.MajorTicks = round(linspace(gAlt.Limits(1), gAlt.Limits(2), 5), 2);
gAlt.Title = 'Altitude m';
gAlt.Value = data.altitude(end);

gSpeed = uigauge(gl, 'semicircular');
gSpeed.Layout.Row = 3;
gSpeed.Layout.Column = [3 4];
gSpeed.Limits = [0, max([1; data.speed]) * 1.15];
gSpeed.MajorTicks = round(linspace(gSpeed.Limits(1), gSpeed.Limits(2), 5), 2);
gSpeed.Title = 'Speed m/s';
gSpeed.Value = data.speed(end);

gYaw = uigauge(gl, 'semicircular');
gYaw.Layout.Row = 3;
gYaw.Layout.Column = [5 6];
gYaw.Limits = [-180, 180];
gYaw.MajorTicks = -180:60:180;
gYaw.Title = 'Yaw deg';
gYaw.Value = rad2deg(data.euler(end, 3));

% Command plot uses dual y axes: force/moment and tilt angle.
axCmd = uiaxes(gl);
axCmd.Layout.Row = 3;
axCmd.Layout.Column = [7 12];
hold(axCmd, 'on');
grid(axCmd, 'on');
box(axCmd, 'on');
title(axCmd, 'Actuator commands');
xlabel(axCmd, 'Time (s)');
yyaxis(axCmd, 'left');
plot(axCmd, data.t, data.cmd(:, 1), 'Color', [0.07 0.40 0.85], 'LineWidth', 1.6);
plot(axCmd, data.t, data.cmd(:, 2), 'Color', [0.86 0.20 0.18], 'LineWidth', 1.6);
cmdMarker1 = plot(axCmd, data.t(end), data.cmd(end, 1), 'o', ...
    'MarkerFaceColor', [0.07 0.40 0.85], 'MarkerEdgeColor', 'w', 'MarkerSize', 8);
cmdMarker2 = plot(axCmd, data.t(end), data.cmd(end, 2), 'o', ...
    'MarkerFaceColor', [0.86 0.20 0.18], 'MarkerEdgeColor', 'w', 'MarkerSize', 8);
ylabel(axCmd, 'Force / moment');
yyaxis(axCmd, 'right');
plot(axCmd, data.t, rad2deg(data.cmd(:, 3)), '--', 'Color', [0.00 0.60 0.50], 'LineWidth', 1.6);
plot(axCmd, data.t, rad2deg(data.cmd(:, 4)), '--', 'Color', [0.65 0.25 0.75], 'LineWidth', 1.6);
cmdMarker3 = plot(axCmd, data.t(end), rad2deg(data.cmd(end, 3)), 's', ...
    'MarkerFaceColor', [0.00 0.60 0.50], 'MarkerEdgeColor', 'w', 'MarkerSize', 7);
cmdMarker4 = plot(axCmd, data.t(end), rad2deg(data.cmd(end, 4)), 's', ...
    'MarkerFaceColor', [0.65 0.25 0.75], 'MarkerEdgeColor', 'w', 'MarkerSize', 7);
ylabel(axCmd, 'Tilt (deg)');
legend(axCmd, {'T_{total} N', 'M_{yaw} N*m', '\alpha', '\beta'}, 'Location', 'best');

% Text panel for exact state values at the selected frame.
infoPanel = uipanel(gl, ...
    'Title', 'Current state', ...
    'BackgroundColor', [0.99 0.995 1.0], ...
    'FontWeight', 'bold');
infoPanel.Layout.Row = 4;
infoPanel.Layout.Column = [1 4];

infoGrid = uigridlayout(infoPanel, [4 2]);
infoGrid.RowHeight = {28, 28, 28, 28};
infoGrid.ColumnWidth = {'1x', '1x'};

lblX = uilabel(infoGrid, 'Text', '');
lblX.Layout.Row = 1; lblX.Layout.Column = 1;
lblY = uilabel(infoGrid, 'Text', '');
lblY.Layout.Row = 1; lblY.Layout.Column = 2;
lblZ = uilabel(infoGrid, 'Text', '');
lblZ.Layout.Row = 2; lblZ.Layout.Column = 1;
lblV = uilabel(infoGrid, 'Text', '');
lblV.Layout.Row = 2; lblV.Layout.Column = 2;
lblPhi = uilabel(infoGrid, 'Text', '');
lblPhi.Layout.Row = 3; lblPhi.Layout.Column = 1;
lblTheta = uilabel(infoGrid, 'Text', '');
lblTheta.Layout.Row = 3; lblTheta.Layout.Column = 2;
lblPsi = uilabel(infoGrid, 'Text', '');
lblPsi.Layout.Row = 4; lblPsi.Layout.Column = 1;
lblRate = uilabel(infoGrid, 'Text', '');
lblRate.Layout.Row = 4; lblRate.Layout.Column = 2;

% Body-rate plot shows p, q, r and a marker for the selected yaw rate.
axRates = uiaxes(gl);
axRates.Layout.Row = 4;
axRates.Layout.Column = [5 12];
hold(axRates, 'on');
grid(axRates, 'on');
box(axRates, 'on');
title(axRates, 'Body rates');
xlabel(axRates, 'Time (s)');
ylabel(axRates, 'deg/s');
plot(axRates, data.t, rad2deg(data.rates(:, 1)), 'Color', [0.07 0.40 0.85], 'LineWidth', 1.5);
plot(axRates, data.t, rad2deg(data.rates(:, 2)), 'Color', [0.86 0.20 0.18], 'LineWidth', 1.5);
plot(axRates, data.t, rad2deg(data.rates(:, 3)), 'Color', [0.25 0.25 0.25], 'LineWidth', 1.5);
rateMarker = plot(axRates, data.t(end), rad2deg(data.rates(end, 3)), 'o', ...
    'MarkerFaceColor', [0.25 0.25 0.25], 'MarkerEdgeColor', 'w', 'MarkerSize', 8);
legend(axRates, {'p', 'q', 'r'}, 'Location', 'best');

% Playback controls. The slider index maps directly to sample number.
playBtn = uibutton(gl, 'push', ...
    'Text', 'Play', ...
    'FontWeight', 'bold', ...
    'ButtonPushedFcn', @playAnimation);
playBtn.Layout.Row = 5;
playBtn.Layout.Column = 1;

slider = uislider(gl, ...
    'Limits', [1 numel(data.t)], ...
    'Value', numel(data.t), ...
    'MajorTicks', round(linspace(1, numel(data.t), 6)), ...
    'ValueChangedFcn', @(src, evt) updateFrame(round(src.Value)), ...
    'ValueChangingFcn', @(src, evt) updateFrame(round(evt.Value)));
slider.Layout.Row = 5;
slider.Layout.Column = [2 12];

foot = uilabel(gl, ...
    'Text', 'The plant state stores R_EB directly on SO(3); Euler angles here are display-only diagnostics.', ...
    'FontAngle', 'italic', ...
    'FontColor', [0.30 0.36 0.45]);
foot.Layout.Row = 6;
foot.Layout.Column = [1 12];

% Initialize the dashboard at the final simulation frame.
updateFrame(numel(data.t));

    function updateFrame(idx)
        %UPDATEFRAME Move all markers/gauges/text to one logged sample.
        idx = max(1, min(numel(data.t), idx));
        timeLabel.Text = sprintf('t = %.2f s', data.t(idx));

        xyMarker.XData = data.pos(idx, 1);
        xyMarker.YData = data.pos(idx, 2);

        altMarker.XData = data.t(idx);
        altMarker.YData = data.altitude(idx);

        attMarker1.XData = data.t(idx); attMarker1.YData = rad2deg(data.euler(idx, 1));
        attMarker2.XData = data.t(idx); attMarker2.YData = rad2deg(data.euler(idx, 2));
        attMarker3.XData = data.t(idx); attMarker3.YData = rad2deg(data.euler(idx, 3));

        cmdMarker1.XData = data.t(idx); cmdMarker1.YData = data.cmd(idx, 1);
        cmdMarker2.XData = data.t(idx); cmdMarker2.YData = data.cmd(idx, 2);
        cmdMarker3.XData = data.t(idx); cmdMarker3.YData = rad2deg(data.cmd(idx, 3));
        cmdMarker4.XData = data.t(idx); cmdMarker4.YData = rad2deg(data.cmd(idx, 4));

        rateMarker.XData = data.t(idx);
        rateMarker.YData = rad2deg(data.rates(idx, 3));

        gAlt.Value = data.altitude(idx);
        gSpeed.Value = data.speed(idx);
        gYaw.Value = rad2deg(data.euler(idx, 3));

        lblX.Text = sprintf('X: %.3f m', data.pos(idx, 1));
        lblY.Text = sprintf('Y: %.3f m', data.pos(idx, 2));
        lblZ.Text = sprintf('Altitude: %.3f m', data.altitude(idx));
        lblV.Text = sprintf('Speed: %.3f m/s', data.speed(idx));
        lblPhi.Text = sprintf('Roll: %.2f deg', rad2deg(data.euler(idx, 1)));
        lblTheta.Text = sprintf('Pitch: %.2f deg', rad2deg(data.euler(idx, 2)));
        lblPsi.Text = sprintf('Yaw: %.2f deg', rad2deg(data.euler(idx, 3)));
        lblRate.Text = sprintf('r: %.2f deg/s', rad2deg(data.rates(idx, 3)));
    end

    function playAnimation(~, ~)
        %PLAYANIMATION Step through the log without changing simulation data.
        step = max(1, floor(numel(data.t) / 220));
        for idx = 1:step:numel(data.t)
            if ~isvalid(fig)
                return;
            end
            slider.Value = idx;
            updateFrame(idx);
            drawnow limitrate;
        end
        slider.Value = numel(data.t);
        updateFrame(numel(data.t));
    end
end
