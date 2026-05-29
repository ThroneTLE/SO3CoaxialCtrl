function y = coax_tiltrotor_clamp(x, lo, hi)
%COAX_TILTROTOR_CLAMP Saturate values elementwise into an interval.
%
% Inputs:
%   x  - scalar or array to limit.
%   lo - lower bound, scalar or array compatible with x.
%   hi - upper bound, scalar or array compatible with x.
%
% Output:
%   y  - x clipped so every element is inside [lo, hi].

y = min(max(x, lo), hi);
end
