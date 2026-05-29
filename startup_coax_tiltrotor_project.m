function startup_coax_tiltrotor_project()
%STARTUP_COAX_TILTROTOR_PROJECT Add project source folders to the MATLAB path.
%
% Run this once after opening MATLAB in this folder. The run_* scripts also
% call it automatically, but using it explicitly keeps Simulink models opened
% from the file browser able to find their MATLAB S-Functions.

root_dir = fileparts(mfilename('fullpath'));

addpath(root_dir);
addpath(genpath(fullfile(root_dir, 'src')));

fprintf('Coax tiltrotor project paths added from:\n  %s\n', root_dir);
end
