function a = coax_tiltrotor_wrap_to_pi(a)
%COAX_TILTROTOR_WRAP_TO_PI Wrap angles to the interval [-pi, pi).
%
% Input:
%   a - scalar or array of angles in radians.
%
% Output:
%   a - wrapped angles in radians.

a = mod(a + pi, 2 * pi) - pi;
end
