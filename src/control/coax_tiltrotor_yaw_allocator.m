function yaw = coax_tiltrotor_yaw_allocator(state, ref_cmd, p)
%COAX_TILTROTOR_YAW_ALLOCATOR Compute a conservative yaw moment command.
%
% Inputs:
%   state   - decoded SO(3) state.
%   ref_cmd - [x_ref; y_ref; z_ref; psi_ref].
%   p       - parameter struct with yaw and rate gains.
%
% Output:
%   yaw - struct containing yaw error, yaw-rate command, and M_yaw_Nm.
%
% With only a six-axis IMU, long-term yaw is weak. This allocator keeps the
% previous yaw loop semantics but treats the result as a physical yaw moment
% request instead of immediately converting it to differential rotor speed.

psi_err = coax_tiltrotor_wrap_to_pi(ref_cmd(4) - state.yaw_rad);
r_cmd = coax_tiltrotor_clamp(p.ctrl.yaw.kp * psi_err, ...
    -p.limits.yaw_rate, p.limits.yaw_rate);

yaw.psi_err_rad = psi_err;
yaw.r_cmd_rad_s = r_cmd;
yaw.M_yaw_Nm = p.ctrl.rate.kp(3) * (r_cmd - state.omegaB(3));
end
