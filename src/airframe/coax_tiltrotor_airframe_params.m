function airframe = coax_tiltrotor_airframe_params()
%COAX_TILTROTOR_AIRFRAME_PARAMS Return measured first-cut airframe constants.
%
% Output:
%   airframe - struct with mass, inertia, center-of-gravity, and lever-arm
%              values derived from the H743 identification notes.
%
% Coordinates:
%   The physical measurements use the circuit-board center as the origin with
%   z positive upward. The simulation dynamics are written about the center of
%   gravity and use NED/FRD signs, so the lever arm is stored as a positive
%   magnitude and p.rh_B later becomes [0;0;-lever].

airframe.mass_kg = 0.7546;
airframe.cg_z_m = -0.0946;
airframe.imu_z_m = 0.0;
airframe.thrust_point_z_m = -0.2955;
airframe.thrust_lever_arm_m = 0.201;
airframe.I_CG = diag([1.812e-2, 1.812e-2, 0.00035]);
airframe.gravity_m_s2 = 9.81;
airframe.max_total_force_N = 13.375052;
airframe.hover_thrust_percent = 56.079367;
end
