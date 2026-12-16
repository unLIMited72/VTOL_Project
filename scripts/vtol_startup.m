function vtol_startup(startSimulation)
if nargin<1, startSimulation=false; end
root=fileparts(fileparts(mfilename('fullpath')));
setenv('ROS_DOMAIN_ID','25');
setenv('ROS_LOCALHOST_ONLY','0');
setenv('RMW_IMPLEMENTATION','rmw_fastrtps_cpp');
model=fullfile(root,'simulink','main.slx');
if bdIsLoaded('main')
    assert(strcmp(get_param('main','FileName'),model), ...
        'Another main model is loaded. Close it normally before loading this workspace.');
end
try
    p=currentProject;
catch
    p=[];
end
if ~isempty(p)
    assert(strcmp(p.RootFolder,fullfile(root,'simulink')), ...
        'Another project is open. Close it normally first.');
else
    restoredefaultpath;
    Simulink.fileGenControl('set','CacheFolder',fullfile(root,'.runtime','matlab_cache'), ...
        'CodeGenFolder',fullfile(root,'.runtime','matlab_codegen'),'createDir',true);
    openProject(fullfile(root,'simulink','VTOL_controller_v7.prj'));
end
addpath(fullfile(root,'simulink'),fullfile(root,'simulink','data'));
Simulink.fileGenControl('set','CacheFolder',fullfile(root,'.runtime','matlab_cache'), ...
    'CodeGenFolder',fullfile(root,'.runtime','matlab_codegen'),'createDir',true);
cd(fullfile(root,'simulink'));
load_system(model);
assert(strcmp(get_param('main','FileName'),model));
assert(strcmp(which('param.sldd'),fullfile(root,'simulink','data','param.sldd')));
open_system('main');
fprintf('READY: %s\nPress Run in Simulink to start. No automatic flight commands are sent.\n',model);
if startSimulation
    error('Automatic simulation start is not qualified; use the Simulink Run button.');
end
end
