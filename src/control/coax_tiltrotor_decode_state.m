function state = coax_tiltrotor_decode_state(x_rb)
%COAX_TILTROTOR_DECODE_STATE Decode the 18-state SO(3) rigid-body vector.
%
% Input:
%   x_rb - [rE(3); vB(3); reshape(R_EB,9,1); omegaB(3)].
%
% Output:
%   state - struct with position, body/earth velocity, rotation matrix,
%           angular rate, and display Euler angles.

x_rb = x_rb(:);
if numel(x_rb) ~= 18
    error('coax_tiltrotor_decode_state:BadStateSize', ...
        'x_rb must have 18 elements.');
end

state.rE = x_rb(1:3);
state.vB = x_rb(4:6);
state.R_EB = coax_tiltrotor_so3_project(reshape(x_rb(7:15), 3, 3));
state.omegaB = x_rb(16:18);
state.vE = state.R_EB * state.vB;
state.euler = coax_tiltrotor_rotm_to_zyx(state.R_EB);
state.roll_rad = state.euler(1);
state.pitch_rad = state.euler(2);
state.yaw_rad = state.euler(3);
end
