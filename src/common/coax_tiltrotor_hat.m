function S = coax_tiltrotor_hat(w)
%COAX_TILTROTOR_HAT Convert an angular-rate vector to a cross-product matrix.
%
% Input:
%   w - 3x1 vector [p; q; r].
%
% Output:
%   S - skew-symmetric matrix satisfying S*a = cross(w,a).

w = w(:);
S = [
     0,   -w(3),  w(2);
     w(3), 0,    -w(1);
    -w(2), w(1),  0
];
end
