function motor = coax_tiltrotor_motor_table()
%COAX_TILTROTOR_MOTOR_TABLE Return the measured Hammerstein motor table.
%
% Output:
%   motor - struct containing throttle percent, PWM, thrust, and first-order
%           lag constants. The thrust table is treated as total coaxial thrust.
%
% The table comes from the H743 identification notes: a static nonlinear map
% plus one global lag. The first Simulink controller uses the static table for
% physical scaling and keeps the lag available for actuator-model experiments.

motor.points = 21;
motor.pwm_us = [
    1100, 1142, 1184, 1226, 1268, 1310, 1352, 1394, ...
    1436, 1478, 1520, 1562, 1604, 1646, 1688, 1730, ...
    1772, 1814, 1856, 1898, 1940
].';
motor.throttle_pct = (0:5:100).';
motor.thrust_g = [
    -0.048, 19.510, 51.971, 98.257, 154.719, 218.567, ...
    289.319, 378.271, 457.081, 545.305, 647.957, 732.914, ...
    833.371, 919.348, 1003.343, 1079.143, 1156.662, ...
    1226.329, 1297.967, 1349.614, 1363.410
].';
motor.thrust_table_pct = motor.throttle_pct;
motor.thrust_table_N = motor.thrust_g * 9.80665e-3;
motor.tau_s = 0.176624;
motor.enable_lag = true;
end
