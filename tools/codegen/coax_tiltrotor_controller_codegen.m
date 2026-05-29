function cmd = coax_tiltrotor_controller_codegen(x_rb, ref_cmd)
%#codegen
% x_rb:   18x1 single, [rE; vB; reshape(R_EB,9,1); omegaB]
% ref_cmd: 4x1 single, [x_ref; y_ref; z_ref; psi_ref]
% cmd:     4x1 single, [Omega_u; Omega_l; alpha; beta]

p = coax_tiltrotor_params_codegen();
cmd = coax_tiltrotor_controller_core(x_rb, ref_cmd, p);
end
