function fix_estimator_symbols()
%FIX_ESTIMATOR_SYMBOLS Repair Estimator/Motor MATLAB Function symbols.
%
% Run this after editing the Estimator function body if Simulink resets
% sizes/scopes in the symbol pane:
%
%   fix_estimator_symbols
%
% The Estimator function header is intentionally kept signal-only:
%
%   estimator(t, x_rb, M_roll_cmd, M_pitch_cmd, alpha_rad, beta_rad, T_cmd)
%
% Physical/calibration values are Stateflow parameters, not input ports.

p = init_coax_tiltrotor_params();
model = p.model_name;
load_system(model);

rt = sfroot;
chart = find_estimator_chart(rt, model);

ensure_data(chart, 't', 'Input', '1', 1);
ensure_data(chart, 'x_rb', 'Input', '[18 1]', 2);
ensure_data(chart, 'M_roll_cmd', 'Input', '1', 3);
ensure_data(chart, 'M_pitch_cmd', 'Input', '1', 4);
ensure_data(chart, 'alpha_rad', 'Input', '1', 5);
ensure_data(chart, 'beta_rad', 'Input', '1', 6);
ensure_data(chart, 'T_cmd', 'Input', '1', 7);
ensure_data(chart, 'est_out', 'Output', '[7 1]', 1);
set_param([model '/MATLAB Function'], 'SystemSampleTime', 'fixed_step');

params = {
    'h', '1'
    'T_hover', '1'
    'est_inertia_forgetting', '1'
    'est_inertia_lo', '1'
    'est_inertia_hi', '1'
    'est_min_accel', '1'
    'est_max_dt', '1'
    };

for k = 1:size(params, 1)
    ensure_data(chart, params{k, 1}, 'Parameter', params{k, 2}, []);
end

% Controller receives est_out through the feedback Memory block. Keep its
% est input width consistent with the estimator's seven-element output.
controller = find_chart(rt, model, 'Controller');
ensure_data(controller, 'est', 'Input', '[7 1]', 4);

if ~isempty(find_system(model, 'SearchDepth', 1, 'Name', 'EstimatorMemory'))
    set_param([model '/EstimatorMemory'], ...
        'InitialCondition', '[1;1;1;0;0;1.0e-2;3.0e-2]');
end

fix_motor_symbols(rt, model);

set_param(model, 'SimulationCommand', 'update');
save_system(model);

fprintf('Estimator symbols fixed and model saved: %s\n', model);
print_symbols(chart);
check_estimator_code(chart);
end

function chart = find_estimator_chart(rt, model)
chart = find_chart(rt, model, 'MATLAB Function');
end

function fix_motor_symbols(rt, model)
motor = find_chart(rt, model, 'MATLAB Function1');

ensure_data(motor, 't', 'Input', '1', 1);
ensure_data(motor, 'throttle_pct', 'Input', '1', 2);
ensure_data(motor, 'T_actual_N', 'Output', '1', 1);

ensure_data(motor, 'motor_pct', 'Parameter', '[21 1]', []);
ensure_data(motor, 'motor_thrust_N', 'Parameter', '[21 1]', []);
ensure_data(motor, 'motor_tau_s', 'Parameter', '1', []);
ensure_data(motor, 'motor_init_thrust_N', 'Parameter', '1', []);

set_param([model '/MATLAB Function1'], 'SystemSampleTime', 'fixed_step');
end

function chart = find_chart(rt, model, name)
charts = rt.find('-isa', 'Stateflow.EMChart');
paths = string({charts.Path});
target = string(model) + "/" + string(name);
idx = find(paths == target, 1);
if isempty(idx)
    error('fixEstimatorSymbols:MissingChart', 'Cannot find chart "%s".', target);
end
chart = charts(idx);
end

function d = ensure_data(chart, name, scope, size_value, port)
d = chart.find('-isa', 'Stateflow.Data', 'Name', name);
if isempty(d)
    d = Stateflow.Data(chart);
    d.Name = name;
elseif numel(d) > 1
    for k = 2:numel(d)
        d(k).delete();
    end
    d = d(1);
end

d.Scope = scope;
d.Props.Array.Size = size_value;

if ~isempty(port)
    try
        d.Port = port;
    catch
        % Some Stateflow versions keep Port read-only until the next update.
    end
end
end

function print_symbols(chart)
data = chart.find('-isa', 'Stateflow.Data');
fprintf('\nEstimator symbols:\n');
for k = 1:numel(data)
    port_text = '-';
    try
        port_value = data(k).Port;
        if ~ismissing(string(port_value))
            port_text = char(string(port_value));
        end
    catch
        port_text = '-';
    end
    fprintf('  %-28s scope=%-10s size=%-8s port=%s\n', ...
        data(k).Name, data(k).Scope, data(k).Props.Array.Size, port_text);
end
end

function check_estimator_code(chart)
script = string(chart.Script);
required_patterns = [
    "M_roll_actual"
    "M_pitch_actual"
    "state.Ixx_hat = state.Ixx_hat +"
    "state.Iyy_hat = state.Iyy_hat +"
    "state.prev_t = t"
    "est_out(7) = state.Iyy_hat"
    ];

missing = strings(0, 1);
for k = 1:numel(required_patterns)
    if ~contains(script, required_patterns(k))
        missing(end + 1, 1) = required_patterns(k); %#ok<AGROW>
    end
end

if isempty(missing)
    fprintf('\nEstimator code check: OK\n');
else
    fprintf('\nEstimator code check: INCOMPLETE\n');
    fprintf('Missing expected code markers:\n');
    for k = 1:numel(missing)
        fprintf('  - %s\n', missing(k));
    end
    fprintf('The symbol table is fixed, but the estimator body will not identify inertia until these blocks are added.\n');
end
end
