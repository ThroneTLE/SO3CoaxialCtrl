function moments = coax_tiltrotor_attitude_damping(state, p)
%COAX_TILTROTOR_ATTITUDE_DAMPING Compute roll and pitch damping moments.
%
% Inputs:
%   state - decoded SO(3) state.
%   p     - parameter struct containing attitude and rate gains.
%
% Output:
%   moments - struct with desired roll and pitch moments in N*m.
%
% These are modest stabilizing terms. They are not intended to be a full
% model-following attitude controller in v1; the outer loop still commands the
% main thrust direction.

moments.roll_Nm = -p.ctrl.att.kp(1) * state.roll_rad ...
                  -p.ctrl.rate.kp(1) * state.omegaB(1);
moments.pitch_Nm = -p.ctrl.att.kp(2) * state.pitch_rad ...
                   -p.ctrl.rate.kp(2) * state.omegaB(2);
end
