function r=run_simulation(p,show_figures,folder)
project_root=fileparts(fileparts(mfilename('fullpath')));addpath(project_root,fullfile(project_root,'matlab'));
if nargin<1,p=[];end
if nargin<2,show_figures=true;end
p=prepare_parameters(p);root=project_root;
if nargin<3,folder=lower(p.controller);end
cache_folder=fullfile(tempdir,'Turksat_control_system');
Simulink.fileGenControl('set','CacheFolder',cache_folder, ...
    'CodeGenFolder',fullfile(cache_folder,'codegen'),'createDir',true);
model='Turksat_control_system';
if ~bdIsLoaded(model),load_system(fullfile(root,[model '.slx']));end
in=Simulink.SimulationInput(model);
in=in.setVariable('p',p,'Workspace',model);
in=in.setModelParameter('InitFcn','','StopFcn','','ReturnWorkspaceOutputs','on', ...
    'StopTime',num2str(p.stop_time,17),'MaxStep',num2str(p.max_step,17));
in=in.setBlockParameter(Simulink.ID.getFullName([model ':58']),'Value',num2str(p.pid_enabled));
in=in.setBlockParameter(Simulink.ID.getFullName([model ':186']),'Value',num2str(p.earth.mu,17));
in=in.setBlockParameter(Simulink.ID.getFullName([model ':187']),'Value',mat2str(p.q0,17));
in=in.setBlockParameter(Simulink.ID.getFullName([model ':188']),'Value',mat2str(p.w0,17));
out=sim(in);
r=analyze_control(out,p,show_figures,folder);
end
