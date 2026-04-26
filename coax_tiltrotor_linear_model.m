function lin = coax_tiltrotor_linear_model(p)
%COAX_TILTROTOR_LINEAR_MODEL Hover small-signal model for SO(3) analysis.
%
% The nonlinear plant stores attitude as R_EB. Around hover, the usual
% infinitesimal roll/pitch/yaw coordinates are convenient for small-signal
% inspection, so this file returns a 12-state linear model:
%   [x y z u v w phi theta psi p q r]'

if nargin < 1
    p = evalin('base', 'p');
end

% Hover constants and inertias used by the linearized coefficients.
T0 = p.trim.T_hover;
Omega0 = p.trim.Omega_hover;
Ix = p.I(1, 1);
Iy = p.I(2, 2);
Iz = p.I(3, 3);

A = zeros(12, 12);
B = zeros(12, 4);

% States: [x y z u v w phi theta psi p q r]'
% Inputs: [dT dalpha dbeta dDeltaQ]'
% Kinematics: position integrates velocity; small roll/pitch map to lateral
% acceleration through gravity.
A(1, 4) = 1;
A(2, 5) = 1;
A(3, 6) = 1;
A(4, 8) = -p.g;
A(5, 7) = p.g;
A(7, 10) = 1;
A(8, 11) = 1;
A(9, 12) = 1;

% Control channels:
%   dT      -> vertical acceleration
%   dalpha  -> x-force and pitch moment
%   dbeta   -> y-force and roll moment
%   dDeltaQ -> yaw moment
B(4, 2) = -T0 / p.m;
B(5, 3) = T0 / p.m;
B(6, 1) = -1 / p.m;
B(10, 3) = p.h * T0 / Ix;
B(11, 2) = p.h * T0 / Iy;
B(12, 4) = 1 / Iz;

C = eye(12);
D = zeros(12, 4);

lin.A = A;
lin.B = B;
lin.C = C;
lin.D = D;
lin.sys = ss(A, B, C, D);
lin.eigs = eig(A);

% Allocation from actuator perturbations to generalized force/moment near
% hover: [dT; dMphi; dMtheta; dMpsi] <- [dOmega_u; dOmega_l; dalpha; dbeta].
lin.alloc_hover = [
    2 * p.kT * Omega0,  2 * p.kT * Omega0,       0,          0;
                    0,                  0,       0,     p.h*T0;
                    0,                  0,  p.h*T0,          0;
   -2 * p.kQ * Omega0,  2 * p.kQ * Omega0,       0,          0
];
end
