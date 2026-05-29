function mdl = build_coax_tiltrotor_simulink_model(p)
%BUILD_COAX_TILTROTOR_SIMULINK_MODEL Programmatically create the Simulink model.
%
% The .slx is generated from this file so the diagram stays reproducible.
% Block descriptions and diagram annotations are created here as lightweight
% documentation for the modules shown in Simulink.

% Accept an explicit parameter struct, or initialize the default one.
if nargin < 1 || isempty(p)
    p = init_coax_tiltrotor_params();
else
    assignin('base', 'p', p);
end

mdl = p.model_name;
project_root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
mdl_file = fullfile(project_root, [mdl, '.slx']);
enable_logging = ~isfield(p.sim, 'enable_logging') || p.sim.enable_logging;
enable_scopes = ~isfield(p.sim, 'enable_scopes') || p.sim.enable_scopes;
enable_realtime_sync = isfield(p.sim, 'enable_realtime_sync') && p.sim.enable_realtime_sync;
enable_joystick = isfield(p, 'joystick') && isfield(p.joystick, 'enable') && p.joystick.enable;
enable_matlab_realtime_viewer = isfield(p, 'viewer') ...
    && isfield(p.viewer, 'enable_matlab_realtime_viewer') ...
    && p.viewer.enable_matlab_realtime_viewer;
enable_6dof_animation = isfield(p, 'viewer') ...
    && isfield(p.viewer, 'enable_6dof_animation') ...
    && p.viewer.enable_6dof_animation;

% Rebuild from scratch so stale blocks/lines do not survive edits.
if bdIsLoaded(mdl)
    bdclose(mdl);
end

if exist(mdl_file, 'file')
    delete(mdl_file);
end

new_system(mdl);
open_system(mdl);

% Fixed-step ode4 is simple and deterministic for the demo model.
set_param(mdl, ...
    'Solver', 'ode4', ...
    'FixedStep', num2str(p.sim.fixed_step, '%.15g'), ...
    'StopTime', num2str(p.sim.stop_time, '%.15g'), ...
    'SaveTime', 'on', ...
    'SignalLogging', 'off');

if enable_joystick
    % Joystick mode: raw axes are integrated into [x_ref; y_ref; z_ref; psi_ref].
    % 中文：正式手柄模式只使用 Joystick Input 的连续 axes 输出。
    controller_position = [380, 115, 520, 175];
    memory_position = [560, 122, 590, 148];
    plant_position = [650, 105, 815, 165];
    load_system('vrlib');
    add_block('vrlib/Joystick Input', [mdl, '/JoystickInput'], ...
        'joyid', num2str(p.joystick.id), ...
        'adjustports', 'on', ...
        'forcefeed', 'off', ...
        'Position', [35, 112, 120, 164]);
    add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function', [mdl, '/JoystickReference'], ...
        'FunctionName', 'coax_tiltrotor_joystick_ref_sfunc', ...
        'Position', [160, 112, 320, 164]);
    ref_source = 'JoystickReference/1';
else
    controller_position = [210, 115, 350, 175];
    memory_position = [390, 122, 420, 148];
    plant_position = [460, 105, 625, 165];
    % Reference generators. Four Step blocks define the demo command:
    % [x_ref; y_ref; z_ref; psi_ref].
    add_block('simulink/Sources/Step', [mdl, '/x_ref'], ...
        'Time', 'p.demo.t_x', 'Before', '0', 'After', 'p.demo.x_ref', ...
        'Position', [35, 50, 65, 80]);
    add_block('simulink/Sources/Step', [mdl, '/y_ref'], ...
        'Time', 'p.demo.t_y', 'Before', '0', 'After', 'p.demo.y_ref', ...
        'Position', [35, 110, 65, 140]);
    add_block('simulink/Sources/Step', [mdl, '/z_ref'], ...
        'Time', 'p.demo.t_z', 'Before', '0', 'After', 'p.demo.z_ref', ...
        'Position', [35, 170, 65, 200]);
    add_block('simulink/Sources/Step', [mdl, '/psi_ref'], ...
        'Time', 'p.demo.t_psi', 'Before', '0', 'After', 'p.demo.psi_ref', ...
        'Position', [35, 230, 65, 260]);
    add_block('simulink/Signal Routing/Vector Concatenate', [mdl, '/ref_mux'], ...
        'NumInputs', '4', ...
        'Position', [100, 83, 105, 237]);
    ref_source = 'ref_mux/1';
end

% Controller: state/reference -> actuator command.
add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function', [mdl, '/Controller'], ...
    'FunctionName', 'coax_tiltrotor_controller_sfunc', ...
    'Position', controller_position);

% SO(3) rigid-body plant: integrates [rE; vB; R_EB; omegaB].
add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function', [mdl, '/SO3RigidBodyPlant'], ...
    'FunctionName', 'coax_tiltrotor_rigidbody_sfunc', ...
    'Position', plant_position);

if enable_matlab_realtime_viewer
    % Realtime viewer is a sink only; it does not feed back into the plant.
    add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function', [mdl, '/RealtimeViewer'], ...
        'FunctionName', 'coax_tiltrotor_realtime_viewer_sfunc', ...
        'Position', [745, 300, 925, 360]);
end

if enable_6dof_animation
    % Aerospace Blockset 6DoF Animation consumes NED position and ZYX Euler angles.
    animation_dt = max(p.sim.fixed_step, ceil(p.viewer.draw_dt / p.sim.fixed_step) * p.sim.fixed_step);
    load_system('E:/Program Files/matlab/toolbox/aeroblks/aeroblks/aerolibanim.slx');
    add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function', [mdl, '/PoseFor6DoFAnimation'], ...
        'FunctionName', 'coax_tiltrotor_6dof_pose_sfunc', ...
        'Position', [735, 305, 895, 365]);
    add_block('aerolibanim/6DoF Animation', [mdl, '/Aerospace6DoFAnimation'], ...
        'u1', mat2str(p.viewer.animation_axes), ...
        'u2', num2str(animation_dt, '%.15g'), ...
        'u3', num2str(p.viewer.animation_craft_size, '%.15g'), ...
        'u4', '[0 0 0]', ...
        'u5', 'Fixed position', ...
        'u6', mat2str(p.viewer.animation_camera_pos), ...
        'u7', num2str(p.viewer.animation_view_angle, '%.15g'), ...
        'u8', 'on', ...
        'Position', [970, 300, 1135, 365]);
end

% Command memory breaks the controller/plant algebraic loop and initializes
% the plant input at hover command.
add_block('simulink/Discrete/Memory', [mdl, '/CmdMemory'], ...
    'X0', '[p.trim.T_hover; p.trim.M_yaw_hover; 0; 0]', ...
    'Position', memory_position);

if enable_realtime_sync
    % Real-Time Synchronization is used for joystick/manual-control runs.
    % 中文：该块没有输入输出，只负责让仿真时间跟真实时间同步。
    load_system('sldrtlib');
    rt_sync_src = sprintf('sldrtlib/Real-Time\nSynchronization');
    rt_sync_yield = 'off';
    if isfield(p.sim, 'rt_sync_yield_when_waiting') && p.sim.rt_sync_yield_when_waiting
        rt_sync_yield = 'on';
    end
    rt_sync_max_missed_ticks = 10;
    if isfield(p.sim, 'rt_sync_max_missed_ticks')
        rt_sync_max_missed_ticks = p.sim.rt_sync_max_missed_ticks;
    end
    add_block(rt_sync_src, [mdl, '/Real-Time Synchronization'], ...
        'SampleTime', num2str(p.sim.fixed_step, '%.15g'), ...
        'MaxMissedTicks', num2str(rt_sync_max_missed_ticks), ...
        'ShowMissedTicks', 'off', ...
        'YieldWhenWaiting', rt_sync_yield, ...
        'Position', [965, 385, 1095, 455]);
end

if enable_logging
    % Logging sinks export command, state, and reference histories to MATLAB.
    add_block('simulink/Sinks/To Workspace', [mdl, '/u_cmd_log'], ...
        'VariableName', 'u_cmd', ...
        'SaveFormat', 'Structure With Time', ...
        'Position', [735, 75, 845, 105]);
    add_block('simulink/Sinks/To Workspace', [mdl, '/x_rb_log'], ...
        'VariableName', 'x_rb', ...
        'SaveFormat', 'Structure With Time', ...
        'Position', [735, 135, 845, 165]);
    add_block('simulink/Sinks/To Workspace', [mdl, '/ref_log'], ...
        'VariableName', 'ref_cmd', ...
        'SaveFormat', 'Structure With Time', ...
        'Position', [180, 270, 290, 300]);
end

if enable_scopes
    % Basic scopes use the demuxed state for quick inspection inside Simulink.
    add_block('simulink/Signal Routing/Demux', [mdl, '/RigidBodyDemux'], ...
        'Outputs', '[3,3,9,3]', ...
        'Position', [670, 120, 675, 190]);
    add_block('simulink/Sinks/Scope', [mdl, '/PositionScope'], ...
        'Position', [945, 110, 1075, 190]);
    add_block('simulink/Sinks/Scope', [mdl, '/BodyRateScope'], ...
        'Position', [945, 220, 1075, 300]);
end

% Reference wiring.
if enable_joystick
    add_line(mdl, 'JoystickInput/1', 'JoystickReference/1', 'autorouting', 'on');
else
    add_line(mdl, 'x_ref/1', 'ref_mux/1', 'autorouting', 'on');
    add_line(mdl, 'y_ref/1', 'ref_mux/2', 'autorouting', 'on');
    add_line(mdl, 'z_ref/1', 'ref_mux/3', 'autorouting', 'on');
    add_line(mdl, 'psi_ref/1', 'ref_mux/4', 'autorouting', 'on');
end

% Closed-loop wiring. The Memory block supplies the previous command to the
% plant, while the current plant state and reference feed the controller.
add_line(mdl, ref_source, 'Controller/2', 'autorouting', 'on');
add_line(mdl, 'SO3RigidBodyPlant/1', 'Controller/1', 'autorouting', 'on');
add_line(mdl, 'Controller/1', 'CmdMemory/1', 'autorouting', 'on');
add_line(mdl, 'CmdMemory/1', 'SO3RigidBodyPlant/1', 'autorouting', 'on');

if enable_logging
    % Logging wiring.
    add_line(mdl, 'CmdMemory/1', 'u_cmd_log/1', 'autorouting', 'on');
    add_line(mdl, 'SO3RigidBodyPlant/1', 'x_rb_log/1', 'autorouting', 'on');
    add_line(mdl, ref_source, 'ref_log/1', 'autorouting', 'on');
end

if enable_scopes
    % Scope wiring: Demux outputs are [rE, vB, R_EB, omegaB].
    add_line(mdl, 'SO3RigidBodyPlant/1', 'RigidBodyDemux/1', 'autorouting', 'on');
    add_line(mdl, 'RigidBodyDemux/1', 'PositionScope/1', 'autorouting', 'on');
    add_line(mdl, 'RigidBodyDemux/4', 'BodyRateScope/1', 'autorouting', 'on');
end

if enable_matlab_realtime_viewer
    % Realtime viewer inputs are [state, reference, command].
    add_line(mdl, 'SO3RigidBodyPlant/1', 'RealtimeViewer/1', 'autorouting', 'on');
    add_line(mdl, ref_source, 'RealtimeViewer/2', 'autorouting', 'on');
    add_line(mdl, 'CmdMemory/1', 'RealtimeViewer/3', 'autorouting', 'on');
end

if enable_6dof_animation
    add_line(mdl, 'SO3RigidBodyPlant/1', 'PoseFor6DoFAnimation/1', 'autorouting', 'on');
    add_line(mdl, 'PoseFor6DoFAnimation/1', 'Aerospace6DoFAnimation/1', 'autorouting', 'on');
    add_line(mdl, 'PoseFor6DoFAnimation/2', 'Aerospace6DoFAnimation/2', 'autorouting', 'on');
end

% Store module descriptions in the block metadata. These show in Simulink's
% block properties and document the diagram even if annotations are hidden.
if enable_joystick
    set_param([mdl, '/JoystickInput'], 'Description', ...
        'Reads raw joystick axes/buttons/POV from Simulink 3D Animation.');
    set_param([mdl, '/JoystickReference'], 'Description', ...
        'Maps calibrated raw axes: left stick height/yaw, right stick x/y position.');
else
    set_param([mdl, '/ref_mux'], 'Description', ...
        'Combines four Step references into [x_ref; y_ref; z_ref; psi_ref].');
end
set_param([mdl, '/Controller'], 'Description', ...
    'SO(3) controller. Inputs: state and reference. Output: [T_total_N; M_yaw_Nm; alpha; beta].');
set_param([mdl, '/CmdMemory'], 'Description', ...
    'One-step command memory. Breaks the controller/plant algebraic loop and starts from hover command.');
set_param([mdl, '/SO3RigidBodyPlant'], 'Description', ...
    'Continuous SO(3) plant. State: [rE(3); vB(3); vec(R_EB)(9); omegaB(3)].');
if enable_scopes
    set_param([mdl, '/RigidBodyDemux'], 'Description', ...
        'Splits the 18-state vector into rE, vB, R_EB, and omegaB for scopes.');
    set_param([mdl, '/PositionScope'], 'Description', ...
        'Displays inertial position rE = [x; y; z] in NED coordinates.');
    set_param([mdl, '/BodyRateScope'], 'Description', ...
        'Displays body angular rates omegaB = [p; q; r].');
end
if enable_logging
    set_param([mdl, '/u_cmd_log'], 'Description', ...
        'Logs physical command history as u_cmd = [T_total_N; M_yaw_Nm; alpha; beta].');
    set_param([mdl, '/x_rb_log'], 'Description', ...
        'Logs SO(3) rigid-body state history as x_rb.');
    set_param([mdl, '/ref_log'], 'Description', ...
        'Logs reference command history as ref_cmd.');
end
if enable_matlab_realtime_viewer
    set_param([mdl, '/RealtimeViewer'], 'Description', ...
        'MATLAB-graphics realtime visualization sink. It reads state, reference, and command without affecting dynamics.');
end
if enable_6dof_animation
    set_param([mdl, '/PoseFor6DoFAnimation'], 'Description', ...
        'Converts SO(3) state to NED position and ZYX Euler angles for Aerospace6DoFAnimation.');
    set_param([mdl, '/Aerospace6DoFAnimation'], 'Description', ...
        'Aerospace Blockset 6DoF Animation block. Display-only sink for realtime attitude/position animation.');
end
if enable_realtime_sync
    set_param([mdl, '/Real-Time Synchronization'], 'Description', ...
        'Paces simulation time against wall-clock time for joystick/manual-control runs.');
end

% Visible diagram notes for the modules in the screenshot.
if enable_joystick
    add_note(mdl, 'Joystick reference: left stick axis_2 -> height, left stick axis_1 -> yaw, right stick axis_4 -> x/forward, right stick axis_5 -> y/right.', [20, 250, 390, 315]);
else
add_note(mdl, 'Reference module: four Step blocks generate x/y/z/yaw commands and ref_mux packs them into a 4-vector.', [20, 310, 245, 370]);
end
add_note(mdl, 'Controller module: computes physical command [T_total_N; M_yaw_Nm; alpha; beta] from SO(3) state feedback and references.', [250, 45, 515, 105]);
add_note(mdl, 'CmdMemory: holds the previous actuator command, initializes hover, and removes the algebraic loop.', [360, 180, 555, 235]);
add_note(mdl, 'SO3RigidBodyPlant: integrates rE, vB, R_EB, and omegaB using SO(3) rigid-body equations.', [440, 210, 710, 270]);
add_note(mdl, 'RigidBodyDemux: splits the 18-state vector into rE, vB, R_EB, and omegaB for scopes and logs.', [655, 55, 910, 100]);
add_note(mdl, 'Logging module: To Workspace blocks save ref_cmd, u_cmd, and x_rb for MATLAB post-processing.', [620, 190, 905, 250]);
if enable_matlab_realtime_viewer
    add_note(mdl, 'RealtimeViewer: MATLAB graphics display-only sink. It never feeds back into the controller or plant.', [755, 370, 1045, 430]);
end
if enable_6dof_animation
    add_note(mdl, 'Aerospace6DoFAnimation: native Aerospace Blockset animation driven by SO(3) position and attitude.', [730, 375, 1155, 435]);
end
if enable_realtime_sync
    add_note(mdl, 'Real-Time Synchronization: keeps simulation time aligned with wall-clock time for joystick input.', [900, 465, 1160, 520]);
end
add_note(mdl, 'Point-mass comparison is removed. The only dynamics plant is the SO(3) rigid-body model.', [390, 405, 900, 455]);

save_system(mdl, mdl_file);
end

function add_note(mdl, text, position)
%ADD_NOTE Create a visible Simulink annotation with a consistent style.
note = Simulink.Annotation(mdl, text);
note.Position = position;
end
