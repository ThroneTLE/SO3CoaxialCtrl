function R = coax_tiltrotor_so3_project(R)
%COAX_TILTROTOR_SO3_PROJECT Pull a rotation matrix back toward SO(3).
%
% Input:
%   R - 3x3 matrix close to a valid rotation matrix.
%
% Output:
%   R - corrected matrix after one Newton orthogonalization step.
%
% The simulation integrates R_dot = R*[omega]_x directly. Numerical drift can
% make R'*R differ from I, so this lightweight correction keeps the state near
% the rotation group without introducing Euler-angle singularities.

I3 = eye(3);
R = 0.5 * R * (3 * I3 - R.' * R);
end
