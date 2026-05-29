function mdl = run_coax_tiltrotor_realtime(fixed_step, duration, viewer_fps)
%RUN_COAX_TILTROTOR_REALTIME Build and start a paced realtime SO(3) run.
%
% 中文说明：
% 本函数用于“接手柄/实时控制”场景。它不会打开后处理图，不写工作区日志，
% 也不创建 Simulink Scope，只保留实时 Viewer，降低显示和日志开销。
%
% 用法：
%   run_coax_tiltrotor_realtime
%   run_coax_tiltrotor_realtime(0.01, 300, 30)
%
% 参数：
%   fixed_step：固定步长，单位 s。默认 0.01 s，对应 100 Hz 动力学更新。
%   duration：仿真总时长，单位 s。默认 300 s。
%   viewer_fps：实时 Viewer 刷新率，单位 Hz。默认 30 Hz。

startup_coax_tiltrotor_project();

if nargin < 1 || isempty(fixed_step)
    fixed_step = 0.01;
end

if nargin < 2 || isempty(duration)
    duration = 300.0;
end

if nargin < 3 || isempty(viewer_fps)
    viewer_fps = 30.0;
end

validateattributes(fixed_step, {'numeric'}, {'scalar', 'positive', 'finite'});
validateattributes(duration, {'numeric'}, {'scalar', 'positive', 'finite'});
validateattributes(viewer_fps, {'numeric'}, {'scalar', 'positive', 'finite'});

% 读取默认物理参数、控制器增益和初始条件。
p = init_coax_tiltrotor_params();

% 使用独立模型名，避免实时模式覆盖普通 demo 的 .slx 文件。
p.model_name = 'coax_tiltrotor_realtime_control';

% 实时模式关注控制延迟，不关注离线后处理；关闭日志和 Scope 可明显减负。
p.sim.fixed_step = fixed_step;
p.sim.stop_time = duration;
p.sim.enable_logging = false;
p.sim.enable_scopes = false;
p.sim.enable_realtime_sync = true;
p.sim.rt_sync_max_missed_ticks = 10;
p.sim.rt_sync_yield_when_waiting = true;

% 正式实时模式启用手柄参考：
%   左摇杆前后控制高度，左摇杆左右控制偏航；
%   右摇杆前后控制 x 位置，右摇杆左右控制 y 位置。
p.joystick.enable = true;
p.joystick.sample_time = fixed_step;

% Viewer 保持 30 Hz 左右即可；动力学可以 100 Hz 或更高，图形不必每步刷新。
p.viewer.enable_realtime = usejava('desktop');
p.viewer.draw_dt = 1.0 / viewer_fps;
p.viewer.history_seconds = 20.0;
p.viewer.pacing_rate = 1.0;
p.viewer.enable_6dof_animation = usejava('desktop');
p.viewer.enable_matlab_realtime_viewer = false;
p.viewer.open_post_dashboard = false;
p.viewer.open_post_replay = false;
p.viewer.open_post_trajectory = false;

assignin('base', 'p', p);

% 从 MATLAB 文件重新生成 Simulink 模型，保证结构和当前代码一致。
mdl = build_coax_tiltrotor_simulink_model(p);

% 实时同步由 Real-Time Synchronization 块完成；这里关闭 Simulink Pacing，
% 避免两套节拍机制同时等待。
set_param(mdl, 'EnablePacing', 'off');

open_system(mdl);

fprintf('Realtime model: %s\n', mdl);
fprintf('Fixed step: %.6g s (%.1f Hz)\n', p.sim.fixed_step, 1 / p.sim.fixed_step);
fprintf('Viewer refresh: %.1f Hz, history window: %.1f s\n', viewer_fps, p.viewer.history_seconds);
fprintf('Logging: off, Simulink scopes: off, Real-Time Synchronization: on\n');
fprintf('Joystick: on, left stick height/yaw, right stick x/y position\n');
fprintf('Use the Simulink Stop button to end a long manual-control run.\n');

% 非阻塞启动仿真；这样 MATLAB/Simulink 窗口仍可响应实时输入。
set_param(mdl, 'SimulationCommand', 'start');
end
