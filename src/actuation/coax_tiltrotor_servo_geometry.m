function servo = coax_tiltrotor_servo_geometry()
%COAX_TILTROTOR_SERVO_GEOMETRY Return servo pulse and sign conventions.
%
% Output:
%   servo - struct with centers, physical pulse limits, signs, and conversion
%           factors for alpha and beta tilt commands.
%
% The H743 firmware uses alpha for the pitch/front-back servo and beta for the
% roll/left-right servo. The signs are kept explicit because they need bench
% validation before closed-loop flight.

servo.alpha_center_us = 1441;
servo.beta_center_us = 1877;
servo.physical_min_us = 500;
servo.physical_max_us = 2500;
servo.limit_min_us = 833;
servo.limit_max_us = 2167;
servo.travel_deg = 270.0;
servo.limit_rad = deg2rad(10.0);
servo.us_per_rad = (servo.physical_max_us - servo.physical_min_us) / deg2rad(servo.travel_deg);
servo.alpha_sign = 1.0;
servo.beta_sign = -1.0;
end
