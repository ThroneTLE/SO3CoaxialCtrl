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
mdl_file = fullfile(pwd, [mdl, '.slx']);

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

% Controller: state/reference -> actuator command.
add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function', [mdl, '/Controller'], ...
    'FunctionName', 'coax_tiltrotor_controller_sfunc', ...
    'Position', [210, 115, 350, 175]);

% SO(3) rigid-body plant: integrates [rE; vB; R_EB; omegaB].
add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function', [mdl, '/SO3RigidBodyPlant'], ...
    'FunctionName', 'coax_tiltrotor_rigidbody_sfunc', ...
    'Position', [460, 105, 625, 165]);

% Realtime viewer is a sink only; it does not feed back into the plant.
add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function', [mdl, '/RealtimeViewer'], ...
    'FunctionName', 'coax_tiltrotor_realtime_viewer_sfunc', ...
    'Position', [745, 300, 925, 360]);

% Command memory breaks the controller/plant algebraic loop and initializes
% the plant input at hover command.
add_block('simulink/Discrete/Memory', [mdl, '/CmdMemory'], ...
    'X0', '[p.trim.Omega_hover; p.trim.Omega_hover; 0; 0]', ...
    'Position', [390, 122, 420, 148]);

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

% Basic scopes use the demuxed state for quick inspection inside Simulink.
add_block('simulink/Signal Routing/Demux', [mdl, '/RigidBodyDemux'], ...
    'Outputs', '[3,3,9,3]', ...
    'Position', [670, 120, 675, 190]);
add_block('simulink/Sinks/Scope', [mdl, '/PositionScope'], ...
    'Position', [945, 110, 1075, 190]);
add_block('simulink/Sinks/Scope', [mdl, '/BodyRateScope'], ...
    'Position', [945, 220, 1075, 300]);

% Reference wiring.
add_line(mdl, 'x_ref/1', 'ref_mux/1', 'autorouting', 'on');
add_line(mdl, 'y_ref/1', 'ref_mux/2', 'autorouting', 'on');
add_line(mdl, 'z_ref/1', 'ref_mux/3', 'autorouting', 'on');
add_line(mdl, 'psi_ref/1', 'ref_mux/4', 'autorouting', 'on');

% Closed-loop wiring. The Memory block supplies the previous command to the
% plant, while the current plant state and reference feed the controller.
add_line(mdl, 'ref_mux/1', 'Controller/2', 'autorouting', 'on');
add_line(mdl, 'SO3RigidBodyPlant/1', 'Controller/1', 'autorouting', 'on');
add_line(mdl, 'Controller/1', 'CmdMemory/1', 'autorouting', 'on');
add_line(mdl, 'CmdMemory/1', 'SO3RigidBodyPlant/1', 'autorouting', 'on');

% Logging wiring.
add_line(mdl, 'CmdMemory/1', 'u_cmd_log/1', 'autorouting', 'on');
add_line(mdl, 'SO3RigidBodyPlant/1', 'x_rb_log/1', 'autorouting', 'on');
add_line(mdl, 'ref_mux/1', 'ref_log/1', 'autorouting', 'on');

% Scope wiring: Demux outputs are [rE, vB, R_EB, omegaB].
add_line(mdl, 'SO3RigidBodyPlant/1', 'RigidBodyDemux/1', 'autorouting', 'on');
add_line(mdl, 'RigidBodyDemux/1', 'PositionScope/1', 'autorouting', 'on');
add_line(mdl, 'RigidBodyDemux/4', 'BodyRateScope/1', 'autorouting', 'on');

% Realtime viewer inputs are [state, reference, command].
add_line(mdl, 'SO3RigidBodyPlant/1', 'RealtimeViewer/1', 'autorouting', 'on');
add_line(mdl, 'ref_mux/1', 'RealtimeViewer/2', 'autorouting', 'on');
add_line(mdl, 'CmdMemory/1', 'RealtimeViewer/3', 'autorouting', 'on');

% Store module descriptions in the block metadata. These show in Simulink's
% block properties and document the diagram even if annotations are hidden.
set_param([mdl, '/ref_mux'], 'Description', ...
    'Combines four Step references into [x_ref; y_ref; z_ref; psi_ref].');
set_param([mdl, '/Controller'], 'Description', ...
    'SO(3) controller. Inputs: state and reference. Output: [Omega_u; Omega_l; alpha; beta].');
set_param([mdl, '/CmdMemory'], 'Description', ...
    'One-step command memory. Breaks the controller/plant algebraic loop and starts from hover command.');
set_param([mdl, '/SO3RigidBodyPlant'], 'Description', ...
    'Continuous SO(3) plant. State: [rE(3); vB(3); vec(R_EB)(9); omegaB(3)].');
set_param([mdl, '/RigidBodyDemux'], 'Description', ...
    'Splits the 18-state vector into rE, vB, R_EB, and omegaB for scopes.');
set_param([mdl, '/PositionScope'], 'Description', ...
    'Displays inertial position rE = [x; y; z] in NED coordinates.');
set_param([mdl, '/BodyRateScope'], 'Description', ...
    'Displays body angular rates omegaB = [p; q; r].');
set_param([mdl, '/u_cmd_log'], 'Description', ...
    'Logs actuator command history as u_cmd.');
set_param([mdl, '/x_rb_log'], 'Description', ...
    'Logs SO(3) rigid-body state history as x_rb.');
set_param([mdl, '/ref_log'], 'Description', ...
    'Logs reference command history as ref_cmd.');
set_param([mdl, '/RealtimeViewer'], 'Description', ...
    'Realtime visualization sink. It reads state, reference, and command without affecting dynamics.');

% Visible diagram notes for the modules in the screenshot.
add_note(mdl, 'Reference module: four Step blocks generate x/y/z/yaw commands and ref_mux packs them into a 4-vector.', [20, 310, 245, 370]);
add_note(mdl, 'Controller module: computes [Omega_u; Omega_l; alpha; beta] from SO(3) state feedback and reference tracking errors.', [250, 45, 515, 105]);
add_note(mdl, 'CmdMemory: holds the previous actuator command, initializes hover, and removes the algebraic loop.', [360, 180, 555, 235]);
add_note(mdl, 'SO3RigidBodyPlant: integrates rE, vB, R_EB, and omegaB using SO(3) rigid-body equations.', [440, 210, 710, 270]);
add_note(mdl, 'RigidBodyDemux: splits the 18-state vector into rE, vB, R_EB, and omegaB for scopes and logs.', [655, 55, 910, 100]);
add_note(mdl, 'Logging module: To Workspace blocks save ref_cmd, u_cmd, and x_rb for MATLAB post-processing.', [620, 190, 905, 250]);
add_note(mdl, 'RealtimeViewer: display-only sink. It never feeds back into the controller or plant.', [755, 370, 1045, 430]);
add_note(mdl, 'Point-mass comparison is removed. The only dynamics plant is the SO(3) rigid-body model.', [390, 405, 900, 455]);

save_system(mdl, mdl_file);
end

function add_note(mdl, text, position)
%ADD_NOTE Create a visible Simulink annotation with a consistent style.
note = Simulink.Annotation(mdl, text);
note.Position = position;
end
