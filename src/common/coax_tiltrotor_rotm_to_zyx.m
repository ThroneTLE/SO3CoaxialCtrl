function eul = coax_tiltrotor_rotm_to_zyx(R)
%COAX_TILTROTOR_ROTM_TO_ZYX Convert R_EB to display roll, pitch, yaw.
%
% Input:
%   R - rotation matrix mapping body-frame vectors into earth-frame vectors.
%
% Output:
%   eul - [roll; pitch; yaw] using the ZYX convention, in radians.
%
% These Euler angles are for feedback/readability only. The plant state stays
% on SO(3) and does not integrate Euler angles.

R = coax_tiltrotor_so3_project(R);
theta = -asin(coax_tiltrotor_clamp(R(3, 1), -1, 1));
phi = atan2(R(3, 2), R(3, 3));
psi = atan2(R(2, 1), R(1, 1));
eul = [phi; theta; psi];
end
