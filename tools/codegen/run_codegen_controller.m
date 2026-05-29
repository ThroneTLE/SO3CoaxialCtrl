script_dir = fileparts(mfilename('fullpath'));
project_root = fullfile(script_dir, '..', '..');

if exist('startup_coax_tiltrotor_project', 'file') ~= 2
    addpath(project_root);
end
startup_coax_tiltrotor_project();
addpath(script_dir);

out_dir = fullfile(script_dir, 'generated');
if ~exist(out_dir, 'dir')
    mkdir(out_dir);
end

old_dir = pwd;
cleanup = onCleanup(@() cd(old_dir));
cd(out_dir);

cfg = coder.config('lib');
cfg.TargetLang = 'C';
cfg.GenerateReport = true;
cfg.GenCodeOnly = true;

codegen -config cfg coax_tiltrotor_controller_codegen ...
    -args {zeros(18, 1, 'single'), zeros(4, 1, 'single')}
