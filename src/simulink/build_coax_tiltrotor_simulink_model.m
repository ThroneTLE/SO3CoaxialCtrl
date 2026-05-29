function mdl = build_coax_tiltrotor_simulink_model(p)
%BUILD_COAX_TILTROTOR_SIMULINK_MODEL Minimal so(3) coaxial tiltrotor Simulink model.
%
% Blocks:
%   Controller     MATLAB Function (coder.extrinsic -> coax_tiltrotor_controller_simple)
%   PlantRHS       MATLAB Function (inline physics, dx/dt)
%   Integrator     Continuous integration of 18-state vector
%   CmdMemory      Breaks algebraic loop
%
% Zero S-Functions. Only dependency: init_coax_tiltrotor_params.m + controller_simple.m.

if nargin < 1 || isempty(p)
    p = init_coax_tiltrotor_params();
else
    assignin('base', 'p', p);
end

mdl = p.model_name;
project_root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
mdl_file = fullfile(project_root, [mdl, '.slx']);

% Rebuild from scratch.
if bdIsLoaded(mdl), bdclose(mdl); end
if exist(mdl_file, 'file'), delete(mdl_file); end

new_system(mdl);
open_system(mdl);

set_param(mdl, ...
    'Solver', 'ode4', ...
    'FixedStep', num2str(p.sim.fixed_step, '%.15g'), ...
    'StopTime', num2str(p.sim.stop_time, '%.15g'), ...
    'SaveTime', 'on', ...
    'SignalLogging', 'off', ...
    'PreLoadFcn', [ ...
        'addpath(genpath(''' project_root '''));' ...
        'init_coax_tiltrotor_params;' ...
    ]);

% ---- Block Layout (left to right) ----
% ref_steps(35) -> ref_mux(100) -> Clock(220) -> Controller(370) -> CmdMux(570) -> CmdMemory(620) -> PlantRHS(710) -> Integrator(810) -> [back to controller + scopes]
cPos  = [330,  40, 480, 230];  % Controller (tall for 6 inputs)
memPos = [620, 112, 650, 148];
rhsPos = [710, 100, 870, 160];
intPos = [920, 110, 990, 160];

% ======================================================================
% Reference steps -> Mux -> ref_cmd (4x1)
% ======================================================================
add_block('simulink/Sources/Step', [mdl '/x_ref'],     'Time','p.demo.t_x','Before','0','After','p.demo.x_ref','Position',[35, 50,65,80]);
add_block('simulink/Sources/Step', [mdl '/y_ref'],     'Time','p.demo.t_y','Before','0','After','p.demo.y_ref','Position',[35,110,65,140]);
add_block('simulink/Sources/Step', [mdl '/z_ref'],     'Time','p.demo.t_z','Before','0','After','p.demo.z_ref','Position',[35,170,65,200]);
add_block('simulink/Sources/Step', [mdl '/psi_ref'],   'Time','p.demo.t_psi','Before','0','After','p.demo.psi_ref','Position',[35,230,65,260]);
add_block('simulink/Signal Routing/Vector Concatenate', [mdl '/ref_mux'], 'NumInputs','4','Position',[100,83,105,237]);

% ======================================================================
% Clock -> simulation time for controller
% ======================================================================
add_block('simulink/Sources/Clock', [mdl '/Clock'], 'Position', [240,35,260,55]);

% ======================================================================
% Controller: MATLAB Function block (code embedded from source file)
% ======================================================================
add_block('simulink/User-Defined Functions/MATLAB Function', [mdl '/Controller'], 'Position', cPos);

ctrl_file = fullfile(project_root, 'src', 'control', 'coax_tiltrotor_controller_simple.m');
if exist(ctrl_file, 'file')
    ctrl_src = fileread(ctrl_file);
else
    error('build:missingController', 'Controller source not found: %s', ctrl_file);
end

rt = sfroot;
m = rt.find('-isa','Simulink.BlockDiagram','Name',mdl);
c = m.find('-isa','Stateflow.EMChart','Path',[mdl '/Controller']);
c.Script = ctrl_src;

% ======================================================================
% CmdMux: combines 4 scalar outputs -> [T; M_yaw; alpha; beta] (4x1)
% ======================================================================
add_block('simulink/Signal Routing/Vector Concatenate', [mdl '/CmdMux'], ...
    'NumInputs','4','Position',[546, cPos(2)+30, 551, cPos(4)-30]);

% ======================================================================
% CmdMemory: breaks algebraic loop, initializes at hover
% ======================================================================
add_block('simulink/Discrete/Memory', [mdl '/CmdMemory'], ...
    'X0','[p.trim.T_hover; p.trim.M_yaw_hover; 0; 0]', 'Position', memPos);

% ======================================================================
% PlantRHS: MATLAB Function block (inline physics, no external files)
% ======================================================================
add_block('simulink/User-Defined Functions/MATLAB Function', [mdl '/PlantRHS'], 'Position', rhsPos);

rhs_code = ['function dx = plant_rhs(x_rb, u_cmd)' newline ...
    'coder.extrinsic(''evalin'');' newline ...
    'dx = zeros(18,1);' newline ...
    'p = evalin(''base'',''p'');' newline ...
    'rE = x_rb(1:3); vB = x_rb(4:6); R = reshape(x_rb(7:15),3,3); wB = x_rb(16:18);' newline ...
    'R = 0.5 * R * (3*eye(3) - R''*R);' newline ...                                                                  % so3_project
    'T_N = min(max(u_cmd(1),p.limits.total_thrust(1)),p.limits.total_thrust(2));' newline ...                         % clamp thrust
    'alpha = min(max(u_cmd(3),-p.limits.tilt),p.limits.tilt);' newline ...
    'beta  = min(max(u_cmd(4),-p.limits.tilt),p.limits.tilt);' newline ...
    'sa=sin(alpha); ca=cos(alpha); sb=sin(beta); cb=cos(beta);' newline ...                                           % tilt_axis
    'nB = [sa*cb; -sb; ca*cb]; nB = nB/max(norm(nB),eps);' newline ...
    'FT_B = -T_N * nB; Fg_B = R'' * (p.m*p.g*[0;0;1]); F_B = FT_B + Fg_B;' newline ...                               % forces
    'rh = [0;0;-p.h]; M_B = cross(rh,FT_B) + u_cmd(2)*nB;' newline ...                                                % moments
    'drE = R*vB;' newline ...
    'dvB = F_B/p.m - cross(wB,vB);' newline ...
    'wx=wB(1);wy=wB(2);wz=wB(3); w_hat=[0 -wz wy; wz 0 -wx; -wy wx 0];' newline ...                                   % hat
    'dR = R * w_hat;' newline ...
    'dwB = p.I \ (M_B - cross(wB, p.I*wB));' newline ...
    'dx = [drE; dvB; dR(:); dwB];' newline];

c2 = m.find('-isa','Stateflow.EMChart','Path',[mdl '/PlantRHS']);
c2.Script = rhs_code;

% ======================================================================
% Integrator: integrates dx(18) -> x_rb(18)
% ======================================================================
add_block('simulink/Continuous/Integrator', [mdl '/Integrator'], ...
    'InitialCondition', 'p.ic_rigidbody', 'Position', intPos);

% ======================================================================
% Logging (simple, no extra dependency)
% ======================================================================
add_block('simulink/Sinks/To Workspace', [mdl '/u_cmd_log'], 'VariableName','u_cmd','SaveFormat','Structure With Time','Position',[740,50,850,80]);
add_block('simulink/Sinks/To Workspace', [mdl '/x_rb_log'], 'VariableName','x_rb','SaveFormat','Structure With Time','Position',[740,110,850,140]);
add_block('simulink/Sinks/To Workspace', [mdl '/ref_log'],  'VariableName','ref_cmd','SaveFormat','Structure With Time','Position',[180,270,290,300]);
add_block('simulink/Sinks/To Workspace', [mdl '/est_dbg_log'],'VariableName','est_dbg','SaveFormat','Structure With Time','Position',[740,170,850,200]);

% ======================================================================
% Scopes
% ======================================================================
add_block('simulink/Signal Routing/Demux', [mdl '/RigidBodyDemux'], 'Outputs','[3,3,9,3]','Position',[970,120,975,190]);
add_block('simulink/Sinks/Scope', [mdl '/PositionScope'], 'Position',[1040,110,1170,190]);
add_block('simulink/Sinks/Scope', [mdl '/BodyRateScope'],  'Position',[1040,220,1170,300]);

% ======================================================================
% Wiring
% ======================================================================
add_line(mdl,'x_ref/1','ref_mux/1'); add_line(mdl,'y_ref/1','ref_mux/2');
add_line(mdl,'z_ref/1','ref_mux/3'); add_line(mdl,'psi_ref/1','ref_mux/4');

add_line(mdl,'ref_mux/1','Controller/3');      % ref_cmd -> Controller input 3
add_line(mdl,'Clock/1','Controller/1');         % t -> Controller input 1
add_line(mdl,'Integrator/1','Controller/2');    % x_rb -> Controller input 2

add_line(mdl,'Controller/1','CmdMux/1');        % T_total_N
add_line(mdl,'Controller/2','CmdMux/2');        % M_yaw_Nm
add_line(mdl,'Controller/3','CmdMux/3');        % alpha
add_line(mdl,'Controller/4','CmdMux/4');        % beta

add_line(mdl,'CmdMux/1','CmdMemory/1');
add_line(mdl,'CmdMemory/1','PlantRHS/2');       % u_cmd -> PlantRHS input 2
add_line(mdl,'CmdMemory/1','u_cmd_log/1');

add_line(mdl,'PlantRHS/1','Integrator/1');      % dx -> Integrator
add_line(mdl,'Integrator/1','PlantRHS/1');      % x_rb -> PlantRHS input 1
add_line(mdl,'Integrator/1','x_rb_log/1');

add_line(mdl,'ref_mux/1','ref_log/1');
add_line(mdl,'Controller/5','est_dbg_log/1');

add_line(mdl,'Integrator/1','RigidBodyDemux/1');
add_line(mdl,'RigidBodyDemux/1','PositionScope/1');
add_line(mdl,'RigidBodyDemux/4','BodyRateScope/1');

save_system(mdl, mdl_file);
end
