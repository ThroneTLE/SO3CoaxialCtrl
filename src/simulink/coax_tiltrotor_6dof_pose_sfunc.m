function coax_tiltrotor_6dof_pose_sfunc(block)
%COAX_TILTROTOR_6DOF_POSE_SFUNC Convert SO(3) state to 6DoF Animation inputs.
%
% Input:
%   x_rb = [rE(3); vB(3); vec(R_EB)(9); omegaB(3)]
% Outputs:
%   position = [x; y; z] in NED coordinates
%   euler    = [phi; theta; psi] in ZYX convention, radians

setup(block);
end

function setup(block)
block.NumInputPorts = 1;
block.NumOutputPorts = 2;

block.SetPreCompInpPortInfoToDynamic;
block.SetPreCompOutPortInfoToDynamic;

block.InputPort(1).Dimensions = 18;
block.InputPort(1).DatatypeID = 0;
block.InputPort(1).Complexity = 'Real';
block.InputPort(1).DirectFeedthrough = true;

block.OutputPort(1).Dimensions = 3;
block.OutputPort(1).DatatypeID = 0;
block.OutputPort(1).Complexity = 'Real';

block.OutputPort(2).Dimensions = 3;
block.OutputPort(2).DatatypeID = 0;
block.OutputPort(2).Complexity = 'Real';

block.SampleTimes = [0 0];
block.SimStateCompliance = 'DefaultSimState';

block.RegBlockMethod('Outputs', @Outputs);
end

function Outputs(block)
x = block.InputPort(1).Data(:);

if numel(x) < 18
    block.OutputPort(1).Data = zeros(3, 1);
    block.OutputPort(2).Data = zeros(3, 1);
    return;
end

R_EB = coax_tiltrotor_so3_project(reshape(x(7:15), 3, 3));
p = evalin('base', 'p');

if isfield(p, 'viewer') && isfield(p.viewer, 'animation_body_to_shape')
    R_EB = R_EB * p.viewer.animation_body_to_shape;
end

block.OutputPort(1).Data = x(1:3);
block.OutputPort(2).Data = coax_tiltrotor_rotm_to_zyx(R_EB);
end
