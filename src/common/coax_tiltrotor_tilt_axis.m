function nB = coax_tiltrotor_tilt_axis(alpha_rad, beta_rad)
%COAX_TILTROTOR_TILT_AXIS Compute the coaxial rotor disk normal in body axes.
%
% Inputs:
%   alpha_rad - first tilt angle about body y_B, pitch axis, radians.
%   beta_rad  - second tilt angle about the inner x' axis, roll axis, radians.
%
% Output:
%   nB - 3x1 unit vector Ry(alpha)*Rx(beta)*[0;0;1].
%
% The plant applies thrust along -nB. For small angles,
% nB ~= [alpha; -beta; 1], so thrust produces roll and pitch moments through
% the vertical lever arm below the center of gravity.

sa = sin(alpha_rad);
ca = cos(alpha_rad);
sb = sin(beta_rad);
cb = cos(beta_rad);
nB = [sa * cb; -sb; ca * cb];
nB = nB / max(norm(nB), eps);
end
