function data = coax_tiltrotor_extract_logs(sim_out)
%COAX_TILTROTOR_EXTRACT_LOGS Convert Simulink logging structs into data.
%
% Simulink To Workspace blocks store "Structure With Time" outputs. This
% helper normalizes those arrays and derives display-friendly quantities from
% the SO(3) state without changing the simulated state itself.

% Fetch logged variables by the names configured in the builder script.
x_rb = sim_out.get('x_rb');
u_cmd = sim_out.get('u_cmd');
ref_cmd = sim_out.get('ref_cmd');
est_dbg = [];
try
    est_dbg = sim_out.get('est_dbg');
catch
    % Older models may not have estimator logging.
end

% Convert possible singleton dimensions into [samples x signal_width].
data.t = x_rb.time(:);
data.rb = normalize_values(x_rb.signals.values, 18);
data.cmd = normalize_values(u_cmd.signals.values, 4);
data.ref = normalize_values(ref_cmd.signals.values, 4);
if ~isempty(est_dbg)
    data.est_dbg = normalize_values(est_dbg.signals.values, 13);
else
    data.est_dbg = zeros(numel(data.t), 13);
end

% Split the packed state and preallocate derived arrays.
n = size(data.rb, 1);
data.pos = data.rb(:, 1:3);
data.vel_B = data.rb(:, 4:6);
data.R_EB = zeros(3, 3, n);
data.euler = zeros(n, 3);
data.vel = zeros(n, 3);

% Project each logged rotation matrix for display and compute derived values:
%   euler: roll/pitch/yaw display only
%   vel  : earth-frame velocity R_EB*vB for speed plots
for k = 1:n
    R = coax_tiltrotor_so3_project(reshape(data.rb(k, 7:15), 3, 3));
    data.R_EB(:, :, k) = R;
    data.euler(k, :) = coax_tiltrotor_rotm_to_zyx(R).';
    data.vel(k, :) = (R * data.vel_B(k, :).').';
end

% Common aliases used by plot/dashboard/viewer code. The first two command
% channels are physical quantities, not rotor speeds.
data.rates = data.rb(:, 16:18);
data.T_total_N = data.cmd(:, 1);
data.M_yaw_Nm = data.cmd(:, 2);
data.tilt = data.cmd(:, 3:4);

% Convert NED z-down to altitude-up for graphics.
data.xyz_plot = [data.pos(:, 1), data.pos(:, 2), -data.pos(:, 3)];
data.ref_xyz_plot = [data.ref(:, 1), data.ref(:, 2), -data.ref(:, 3)];

data.altitude = -data.pos(:, 3);
data.ref_altitude = -data.ref(:, 3);
data.speed = vecnorm(data.vel, 2, 2);
end

function values = normalize_values(values, width)
%NORMALIZE_VALUES Return logged data as [samples x width].
values = squeeze(values);
if isvector(values)
    values = values(:).';
end
if size(values, 2) ~= width && size(values, 1) == width
    values = values.';
end
end
