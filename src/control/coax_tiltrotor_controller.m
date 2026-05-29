function cmd = coax_tiltrotor_controller(u)
%COAX_TILTROTOR_CONTROLLER Compatibility wrapper for the modular controller.
%
% Input:
%   u - [x_rb(18); ref_cmd(4)] or [time; x_rb(18); ref_cmd(4)].
%
% Output:
%   cmd - physical actuator command [T_total_N; M_yaw_Nm; alpha_rad; beta_rad].
%
% The Simulink S-Function still calls this legacy entry point. The real
% control law lives in coax_tiltrotor_controller_core, which accepts explicit
% parameters and is directly unit-testable.

p = evalin('base', 'p');
u = u(:);

if numel(u) < 22
    cmd = [p.trim.T_hover; 0; 0; 0];
    return;
end

if numel(u) >= 23
    x_rb = u(2:19);
    ref_cmd = u(20:23);
else
    x_rb = u(1:18);
    ref_cmd = u(19:22);
end

est = estimator_state('get');
[cmd, est_next] = coax_tiltrotor_controller_core(x_rb, ref_cmd, p, est);
estimator_state('set', est_next);
end

function est = estimator_state(action, value)
%ESTIMATOR_STATE Read/write adaptive state for Simulink callbacks.
%
% MATLAB gives each local function its own persistent variables. Keeping the
% getter and setter in this one function ensures both operations touch the
% same estimator state between controller calls.
persistent controller_estimator
if isempty(controller_estimator)
    controller_estimator = coax_tiltrotor_default_estimator();
end
switch action
    case 'get'
        est = controller_estimator;
    case 'set'
        controller_estimator = value;
        est = controller_estimator;
    otherwise
        error('coax_tiltrotor:controller:badEstimatorAction', ...
            'Unknown estimator state action: %s', action);
end
end
