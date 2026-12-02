function initialize_model(model)
root=fileparts(get_param(model,'FileName'));
addpath(root,fullfile(root,'matlab'));
cache_folder=fullfile(tempdir,'Turksat_control_system');
Simulink.fileGenControl('set','CacheFolder',cache_folder, ...
    'CodeGenFolder',fullfile(cache_folder,'codegen'),'createDir',true);
p=prepare_parameters();
dirty_before=get_param(model,'Dirty');
assignin(get_param(model,'ModelWorkspace'),'p',p);
set_param(model,'Dirty',dirty_before);
evalin('base','clear control_q control_w control_h control_motor control_speed control_orbit control_request control_integral control_results control_analysis');
end
