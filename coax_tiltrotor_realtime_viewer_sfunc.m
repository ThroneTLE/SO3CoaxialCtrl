function coax_tiltrotor_realtime_viewer_sfunc(block)
%COAX_TILTROTOR_REALTIME_VIEWER_SFUNC Realtime viewer sink for SO(3) simulation.
%
% This block is display-only. It reads the SO(3) plant state, reference, and
% actuator command, then updates MATLAB graphics without affecting dynamics.
%
% 中文说明：
% 本文件是实时显示模块的 Simulink S-Function。它不是动力学模块，
% 不计算 x_dot，也不向控制器或动力学模型反馈信号；它只读取状态、
% 参考指令和执行器命令，并把它们转换成 MATLAB 图形。
%
% 端口一一对应：
%   输入 1：SO(3) 刚体状态 x_rb，18x1
%       x_rb = [rE(3); vB(3); vec(R_EB)(9); omegaB(3)]
%   输入 2：参考指令 ref_cmd，4x1
%       ref_cmd = [x_ref; y_ref; z_ref; psi_ref]
%   输入 3：执行器命令 u_cmd，4x1
%       u_cmd = [Omega_u; Omega_l; alpha; beta]
%   输出：
%       无输出。该模块是显示 Sink。
%
% 显示公式对应关系：
%   NED 坐标转显示坐标：
%       pos_display = [x_E; y_E; -z_E]
%   姿态显示坐标变换：
%       R_display = diag(1,1,-1) * R_EB * diag(1,1,-1)
%   仅用于显示的欧拉角：
%       theta = -asin(R_EB(3,1))
%       phi   = atan2(R_EB(3,2), R_EB(3,3))
%       psi   = atan2(R_EB(2,1), R_EB(1,1))
%   高度显示：
%       altitude = -z_E
%
% 注意：
%   上述欧拉角只用于显示，不作为系统状态参与积分。

setup(block);
end

function setup(block)
% Inputs are x_rb(18), ref_cmd(4), and u_cmd(4). There are no outputs because
% the block is a pure visualization sink.
% 中文：声明 3 个输入端口、0 个输出端口。该模块只显示，不反馈。
block.NumInputPorts = 3;
block.NumOutputPorts = 0;

block.SetPreCompInpPortInfoToDynamic;

% Full SO(3) plant state: [rE; vB; vec(R_EB); omegaB].
% 中文：输入端口 1 对应公式状态 x = [rE; vB; vec(R_EB); omegaB]。
block.InputPort(1).Dimensions = 18;
block.InputPort(1).DatatypeID = 0;
block.InputPort(1).Complexity = 'Real';
block.InputPort(1).DirectFeedthrough = true;

% Reference vector: [x_ref; y_ref; z_ref; psi_ref].
% 中文：输入端口 2 对应参考向量 ref_cmd = [x_ref; y_ref; z_ref; psi_ref]。
block.InputPort(2).Dimensions = 4;
block.InputPort(2).DatatypeID = 0;
block.InputPort(2).Complexity = 'Real';
block.InputPort(2).DirectFeedthrough = true;

% Actuator command: [Omega_u; Omega_l; alpha; beta].
% 中文：输入端口 3 对应执行器命令 u_cmd = [Omega_u; Omega_l; alpha; beta]。
block.InputPort(3).Dimensions = 4;
block.InputPort(3).DatatypeID = 0;
block.InputPort(3).Complexity = 'Real';
block.InputPort(3).DirectFeedthrough = true;

% Continuous sample time lets the viewer update during simulation steps.
% 中文：连续采样时间表示显示模块随仿真步更新。
block.SampleTimes = [0 0];
block.SimStateCompliance = 'DefaultSimState';

% Start clears stale figures, Outputs updates graphics, Terminate marks done.
% 中文：Start 清空旧窗口，Outputs 更新图形，Terminate 标记仿真结束。
block.RegBlockMethod('Start', @Start);
block.RegBlockMethod('Outputs', @Outputs);
block.RegBlockMethod('Terminate', @Terminate);
end

function Start(block)
% Close any previous viewer associated with this block instance.
% 中文：仿真开始时关闭同一模块上一次遗留的显示窗口。
key = viewer_key(block);

if isappdata(0, key)
    viewer = getappdata(0, key);
    if isstruct(viewer) && isfield(viewer, 'fig') && isgraphics(viewer.fig)
        close(viewer.fig);
    end
    rmappdata(0, key);
end
end

function Outputs(block)
% The viewer can be disabled from init_coax_tiltrotor_params for fast runs.
% 中文：Outputs 回调不计算动力学，只读取当前信号并刷新图形。
p = evalin('base', 'p');

if ~isfield(p, 'viewer') || ~isfield(p.viewer, 'enable_realtime') || ~p.viewer.enable_realtime
    return;
end

% Store figure handles in root appdata under a block-specific key.
% 中文：用模块句柄生成唯一 key，避免多个 viewer 互相覆盖图形句柄。
key = viewer_key(block);
viewer = [];

if isappdata(0, key)
    viewer = getappdata(0, key);
end

if isstruct(viewer) && isfield(viewer, 'disabled') && viewer.disabled
    return;
end

t = block.CurrentTime;
% 中文：读取三个输入端口，分别对应状态、参考和执行器命令。
x_rb = block.InputPort(1).Data(:);
ref = block.InputPort(2).Data(:);
cmd = block.InputPort(3).Data(:);

try
    % Lazily create the viewer on the first valid signal sample.
    % 中文：第一次运行时创建图形窗口，后续只更新已有图形句柄。
    if isempty(viewer) || ~isstruct(viewer) || ~isfield(viewer, 'fig') || ~isgraphics(viewer.fig)
        viewer = create_viewer(t, x_rb, ref, cmd, p);
    end

    % Limit graphics updates so plotting does not dominate simulation time.
    % 中文：限制刷新间隔，对应 p.viewer.draw_dt，避免绘图拖慢仿真。
    if t - viewer.last_draw_time < p.viewer.draw_dt && t > 0
        setappdata(0, key, viewer);
        return;
    end

    viewer = update_viewer(viewer, t, x_rb, ref, cmd);
    viewer.last_draw_time = t;
    setappdata(0, key, viewer);
    drawnow limitrate nocallbacks;
catch ME
    % Viewer errors should not abort the dynamics simulation.
    % 中文：显示模块出错时只禁用显示，不中断动力学仿真。
    warning('coax_tiltrotor:realtimeViewer', ...
        'Realtime viewer disabled after an internal error: %s', ME.message);
    if isstruct(viewer) && isfield(viewer, 'fig') && isgraphics(viewer.fig)
        close(viewer.fig);
    end
    viewer = struct('disabled', true, 'message', ME.message);
    setappdata(0, key, viewer);
end
end

function Terminate(block)
% Leave the final figure open and show that the run completed.
% 中文：仿真结束后保留最后一帧，并在状态框里显示结束信息。
key = viewer_key(block);

if isappdata(0, key)
    viewer = getappdata(0, key);
    if isstruct(viewer) && isfield(viewer, 'status') && isgraphics(viewer.status)
        viewer.status.String = 'Simulation finished';
    end
    setappdata(0, key, viewer);
end
end

function key = viewer_key(block)
%VIEWER_KEY Appdata key unique to this block handle.
% 中文：根据 Simulink 块句柄生成唯一字符串，用来保存 figure 句柄。
raw = num2str(double(block.BlockHandle), '%.15g');
key = matlab.lang.makeValidName(['coax_tiltrotor_rt_viewer_' raw]);
end

function viewer = create_viewer(t, x_rb, ref, cmd, p)
%CREATE_VIEWER Allocate figure, axes, graphics handles, and history buffers.
% 中文：创建实时显示窗口，包含三维轨迹、XY 轨迹、高度和姿态显示。
viewer = struct();
viewer.last_draw_time = -inf;
viewer.t_hist = [];
viewer.rb_hist = zeros(0, 3);
viewer.ref_hist = zeros(0, 3);
viewer.alt_hist = zeros(0, 1);
viewer.roll_hist = zeros(0, 1);
viewer.pitch_hist = zeros(0, 1);
viewer.yaw_hist = zeros(0, 1);
viewer.cmd_hist = zeros(0, 4);
if isfield(p, 'viewer') && isfield(p.viewer, 'history_seconds')
    viewer.history_seconds = p.viewer.history_seconds;
else
    viewer.history_seconds = inf;
end

% Figure layout: 3D scene on the left, XY and altitude panels on the right.
% 中文：左侧是三维轨迹，右侧上方是 XY 轨迹，右侧下方是高度和姿态。
viewer.fig = figure( ...
    'Name', 'SO(3) Realtime Rocket Viewer', ...
    'NumberTitle', 'off', ...
    'Color', [0.96 0.98 1.00], ...
    'Position', [110, 70, 1360, 820]);

tl = tiledlayout(viewer.fig, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

viewer.ax3d = nexttile(tl, [2 1]);
hold(viewer.ax3d, 'on');
grid(viewer.ax3d, 'on');
box(viewer.ax3d, 'on');
axis(viewer.ax3d, 'equal');
view(viewer.ax3d, 34, 24);
xlabel(viewer.ax3d, 'X (m)');
ylabel(viewer.ax3d, 'Y (m)');
zlabel(viewer.ax3d, 'Altitude (m)');
title(viewer.ax3d, 'SO(3) 3D flight view');

% Axis limits are based on demo reference values plus margin.
% 中文：坐标范围根据参考指令自动加边界，保证飞行轨迹在窗口内。
span_x = max(abs([0; p.demo.x_ref])) + 1.5;
span_y = max(abs([0; p.demo.y_ref])) + 1.5;
span_z = max(abs([0; p.demo.z_ref])) + 2.0;
xlim(viewer.ax3d, [-span_x, span_x]);
ylim(viewer.ax3d, [-span_y, span_y]);
zlim(viewer.ax3d, [0, span_z]);

[gx, gy] = meshgrid(linspace(-span_x, span_x, 2), linspace(-span_y, span_y, 2));
surf(viewer.ax3d, gx, gy, zeros(size(gx)), ...
    'FaceColor', [0.90 0.93 0.96], ...
    'EdgeColor', [0.82 0.86 0.91], ...
    'FaceAlpha', 0.90);

% Persistent plot handles are updated in update_viewer.
% 中文：以下曲线句柄只创建一次，后续由 update_viewer 更新 X/Y/ZData。
viewer.ref3d = plot3(viewer.ax3d, nan, nan, nan, '--', 'Color', [0.45 0.50 0.56], 'LineWidth', 1.3);
viewer.rb3d = plot3(viewer.ax3d, nan, nan, nan, '-', 'Color', [0.07 0.40 0.85], 'LineWidth', 2.0);
viewer.current3d = plot3(viewer.ax3d, nan, nan, nan, 'o', ...
    'MarkerFaceColor', [0.07 0.40 0.85], 'MarkerEdgeColor', 'w', 'MarkerSize', 8);

viewer.rocket_tf = hgtransform('Parent', viewer.ax3d);
build_rocket_body(viewer.rocket_tf);
legend(viewer.ax3d, {'Ground', 'Reference', 'SO(3) rigid body', 'Current'}, 'Location', 'best');

% Top-right: XY ground track.
% 中文：右上图对应地面投影轨迹，即 [x_E, y_E]。
viewer.axXY = nexttile(tl, 2);
hold(viewer.axXY, 'on');
grid(viewer.axXY, 'on');
box(viewer.axXY, 'on');
axis(viewer.axXY, 'equal');
title(viewer.axXY, 'XY trajectory');
xlabel(viewer.axXY, 'X (m)');
ylabel(viewer.axXY, 'Y (m)');
viewer.refXY = plot(viewer.axXY, nan, nan, '--', 'Color', [0.45 0.50 0.56], 'LineWidth', 1.2);
viewer.rbXY = plot(viewer.axXY, nan, nan, '-', 'Color', [0.07 0.40 0.85], 'LineWidth', 2.0);
viewer.curXY = plot(viewer.axXY, nan, nan, 'o', ...
    'MarkerFaceColor', [0.07 0.40 0.85], 'MarkerEdgeColor', 'w', 'MarkerSize', 7);
legend(viewer.axXY, {'Reference', 'SO(3) rigid body', 'Current'}, 'Location', 'best');

% Bottom-right: altitude and display-only attitude traces.
% 中文：右下图显示高度 altitude = -z_E 和由 R_EB 反解的显示欧拉角。
viewer.axAlt = nexttile(tl, 4);
hold(viewer.axAlt, 'on');
grid(viewer.axAlt, 'on');
box(viewer.axAlt, 'on');
title(viewer.axAlt, 'Altitude and display attitude');
xlabel(viewer.axAlt, 'Time (s)');
yyaxis(viewer.axAlt, 'left');
ylabel(viewer.axAlt, 'Altitude (m)');
viewer.altRef = plot(viewer.axAlt, nan, nan, '--', 'Color', [0.45 0.50 0.56], 'LineWidth', 1.2);
viewer.altRb = plot(viewer.axAlt, nan, nan, '-', 'Color', [0.02 0.47 0.33], 'LineWidth', 2.0);
yyaxis(viewer.axAlt, 'right');
ylabel(viewer.axAlt, 'Display angle (deg)');
viewer.rollLine = plot(viewer.axAlt, nan, nan, 'Color', [0.07 0.40 0.85], 'LineWidth', 1.4);
viewer.pitchLine = plot(viewer.axAlt, nan, nan, 'Color', [0.86 0.20 0.18], 'LineWidth', 1.4);
viewer.yawLine = plot(viewer.axAlt, nan, nan, 'Color', [0.28 0.28 0.28], 'LineWidth', 1.4);
legend(viewer.axAlt, {'Alt ref', 'Alt rb', 'Roll', 'Pitch', 'Yaw'}, 'Location', 'best');

% Numeric readout for the latest sample.
% 中文：状态文字框显示当前位置、显示姿态和执行器命令。
viewer.status = annotation(viewer.fig, 'textbox', [0.59 0.015 0.38 0.10], ...
    'String', '', ...
    'FitBoxToText', 'off', ...
    'Interpreter', 'none', ...
    'BackgroundColor', [1.0 1.0 1.0], ...
    'Color', [0.22 0.28 0.36], ...
    'EdgeColor', [0.83 0.87 0.92], ...
    'FontSize', 11);

viewer = update_viewer(viewer, t, x_rb, ref, cmd);
end

function viewer = update_viewer(viewer, t, x_rb, ref, cmd)
%UPDATE_VIEWER Append one sample to histories and refresh every plot handle.
% 中文：每次刷新时，把当前状态追加进历史数组，然后更新所有曲线。
R_EB = so3_project(reshape(x_rb(7:15), 3, 3));
eul = rotm_to_zyx(R_EB);
% Convert NED z-down to altitude-up graphics coordinates.
% 中文公式：pos_display = [x_E, y_E, -z_E]。
pos_rb = [x_rb(1), x_rb(2), -x_rb(3)];
pos_ref = [ref(1), ref(2), -ref(3)];

% Store histories for trails and time plots.
% 中文：保存历史数据，用于三维轨迹拖尾和时间曲线。
viewer.t_hist(end + 1, 1) = t;
viewer.rb_hist(end + 1, :) = pos_rb;
viewer.ref_hist(end + 1, :) = pos_ref;
viewer.alt_hist(end + 1, 1) = -x_rb(3);
viewer.roll_hist(end + 1, 1) = rad2deg(eul(1));
viewer.pitch_hist(end + 1, 1) = rad2deg(eul(2));
viewer.yaw_hist(end + 1, 1) = rad2deg(eul(3));
viewer.cmd_hist(end + 1, :) = [cmd(1), cmd(2), rad2deg(cmd(3)), rad2deg(cmd(4))];

% Limit stored history for long realtime/manual-control runs.
% 中文：实时接手柄时可能连续运行很久，只保留最近 history_seconds 秒，
% 避免轨迹数组越来越长导致绘图刷新逐渐变慢。
if isfield(viewer, 'history_seconds') && isfinite(viewer.history_seconds) && viewer.history_seconds > 0
    keep = viewer.t_hist >= t - viewer.history_seconds;
    viewer.t_hist = viewer.t_hist(keep);
    viewer.rb_hist = viewer.rb_hist(keep, :);
    viewer.ref_hist = viewer.ref_hist(keep, :);
    viewer.alt_hist = viewer.alt_hist(keep);
    viewer.roll_hist = viewer.roll_hist(keep);
    viewer.pitch_hist = viewer.pitch_hist(keep);
    viewer.yaw_hist = viewer.yaw_hist(keep);
    viewer.cmd_hist = viewer.cmd_hist(keep, :);
end

% Update 3D reference, vehicle trail, and current marker.
% 中文：更新三维参考轨迹、实际轨迹和当前位置标记。
set(viewer.ref3d, 'XData', viewer.ref_hist(:, 1), 'YData', viewer.ref_hist(:, 2), 'ZData', viewer.ref_hist(:, 3));
set(viewer.rb3d, 'XData', viewer.rb_hist(:, 1), 'YData', viewer.rb_hist(:, 2), 'ZData', viewer.rb_hist(:, 3));
set(viewer.current3d, 'XData', pos_rb(1), 'YData', pos_rb(2), 'ZData', pos_rb(3));

% Apply the SO(3) attitude to the rocket body transform.
% 中文公式：
%   R_display = diag(1,1,-1) * R_EB * diag(1,1,-1)
% 然后写入 hgtransform 的齐次变换矩阵 T。
R = ned_pose_to_display_rotm(R_EB);
T = eye(4);
T(1:3, 1:3) = R;
T(1:3, 4) = pos_rb(:);
viewer.rocket_tf.Matrix = T;

% Update XY panel.
% 中文：更新 XY 平面轨迹，对应地面投影。
set(viewer.refXY, 'XData', viewer.ref_hist(:, 1), 'YData', viewer.ref_hist(:, 2));
set(viewer.rbXY, 'XData', viewer.rb_hist(:, 1), 'YData', viewer.rb_hist(:, 2));
set(viewer.curXY, 'XData', pos_rb(1), 'YData', pos_rb(2));

% Autoscale XY as the path grows.
% 中文：随轨迹扩展自动调整 XY 坐标范围。
xy_all = [viewer.rb_hist(:, 1:2); viewer.ref_hist(:, 1:2)];
if ~isempty(xy_all)
    span = 0.4;
    xlim(viewer.axXY, [min(xy_all(:, 1)) - span, max(xy_all(:, 1)) + span]);
    ylim(viewer.axXY, [min(xy_all(:, 2)) - span, max(xy_all(:, 2)) + span]);
end

% Update altitude and display-angle time histories.
% 中文：更新高度曲线和显示欧拉角曲线。
yyaxis(viewer.axAlt, 'left');
set(viewer.altRef, 'XData', viewer.t_hist, 'YData', -viewer.ref_hist(:, 3));
set(viewer.altRb, 'XData', viewer.t_hist, 'YData', viewer.alt_hist);
yyaxis(viewer.axAlt, 'right');
set(viewer.rollLine, 'XData', viewer.t_hist, 'YData', viewer.roll_hist);
set(viewer.pitchLine, 'XData', viewer.t_hist, 'YData', viewer.pitch_hist);
set(viewer.yawLine, 'XData', viewer.t_hist, 'YData', viewer.yaw_hist);

% Refresh title and numeric status box.
% 中文：更新标题时间和状态文字。
title(viewer.ax3d, sprintf('SO(3) 3D flight view   t = %.2f s', t));
viewer.status.String = sprintf([ ...
    'Pos = [%.3f, %.3f, %.3f] m\n' ...
    'Ref = [%.3f, %.3f, %.3f, %.2f deg]\n' ...
    'Display attitude = [%.2f, %.2f, %.2f] deg\n' ...
    'Cmd Omega = [%.1f, %.1f] rad/s\n' ...
    'Cmd tilt = [%.2f, %.2f] deg'], ...
    x_rb(1), x_rb(2), -x_rb(3), ...
    ref(1), ref(2), -ref(3), rad2deg(ref(4)), ...
    rad2deg(eul(1)), rad2deg(eul(2)), rad2deg(eul(3)), ...
    cmd(1), cmd(2), rad2deg(cmd(3)), rad2deg(cmd(4)));
end

function build_rocket_body(parent_tf)
%BUILD_ROCKET_BODY Build simple vehicle geometry under an hgtransform.
% 中文：构造一个简单火箭外形，所有几何体挂在同一个 hgtransform 下。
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
% 中文公式：
%   R_display = diag(1,1,-1) * R_EB * diag(1,1,-1)
% 左边矩阵把 NED 的 z 向下改成显示坐标 z 向上；
% 右边矩阵把模型本体方向调整到图形火箭的本地坐标。
R_display_from_ned = [1 0 0; 0 1 0; 0 0 -1];
R_local_to_body = [1 0 0; 0 1 0; 0 0 -1];
R = R_display_from_ned * R_EB * R_local_to_body;
end

function eul = rotm_to_zyx(R)
%ROTM_TO_ZYX Display-only roll, pitch, yaw from R_EB.
% 中文公式：
%   theta = -asin(R(3,1))
%   phi   = atan2(R(3,2), R(3,3))
%   psi   = atan2(R(2,1), R(1,1))
% 注意：这里的欧拉角只用于显示，不是动力学状态。
theta = -asin(clamp(R(3, 1), -1, 1));
phi = atan2(R(3, 2), R(3, 3));
psi = atan2(R(2, 1), R(1, 1));
eul = [phi; theta; psi];
end

function R = so3_project(R)
%SO3_PROJECT One Newton step that pulls R back toward R'R = I.
% 中文公式：
%   R <- 0.5 * R * (3I - R'R)
% 作用：修正显示中使用的旋转矩阵，避免数值误差累积。
I3 = eye(3);
R = 0.5 * R * (3 * I3 - R.' * R);
end

function y = clamp(x, lo, hi)
%CLAMP Saturate scalar/vector x elementwise into [lo, hi].
% 中文：限幅函数，用于 asin 输入等显示计算的保护。
y = min(max(x, lo), hi);
end
