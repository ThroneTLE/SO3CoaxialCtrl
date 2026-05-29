function outer = coax_tiltrotor_outer_loop(state, ref_cmd, p)
%COAX_TILTROTOR_OUTER_LOOP Convert position reference into desired thrust.
%
% Inputs:
%   state   - decoded rigid-body state from coax_tiltrotor_decode_state.
%   ref_cmd - [x_ref; y_ref; z_ref; psi_ref] in NED coordinates.
%   p       - parameter struct.
%
% Output:
%   outer - struct with desired acceleration, thrust vector, and total thrust.
%
% NED uses positive z downward. The force requested from the rotor system is
% m*(a_cmd - g*e3), and the actual thrust force acts along -nB.

ref_cmd = ref_cmd(:);
e_pos = ref_cmd(1:3) - state.rE;
acc_cmd_E = p.ctrl.pos.kp(:) .* e_pos - p.ctrl.pos.kd(:) .* state.vE;

acc_limit_xy = p.ctrl.acc_limit.xy;
acc_limit_z = p.ctrl.acc_limit.z;
acc_cmd_E(1:2) = coax_tiltrotor_clamp(acc_cmd_E(1:2), -acc_limit_xy, acc_limit_xy);
acc_cmd_E(3) = coax_tiltrotor_clamp(acc_cmd_E(3), -acc_limit_z, acc_limit_z);

e3 = [0; 0; 1];
FT_des_E = p.m * (acc_cmd_E - p.g * e3);
FT_des_B = state.R_EB.' * FT_des_E;
T_des_N = norm(FT_des_B);

if T_des_N < 1.0e-6
    n_des_B = e3;
else
    n_des_B = -FT_des_B / T_des_N;
end
n_des_B = n_des_B / max(norm(n_des_B), eps);

outer.e_pos = e_pos;
outer.acc_cmd_E = acc_cmd_E;
outer.FT_des_E = FT_des_E;
outer.FT_des_B = FT_des_B;
outer.T_total_N = coax_tiltrotor_clamp(T_des_N, p.limits.total_thrust(1), p.limits.total_thrust(2));
outer.n_des_B = n_des_B;
outer.alpha_ff_rad = atan2(n_des_B(1), n_des_B(3));
outer.beta_ff_rad = asin(coax_tiltrotor_clamp(-n_des_B(2), -1.0, 1.0));
end
