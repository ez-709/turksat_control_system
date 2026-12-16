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
in=in.setModelParameter('InitFcn','','StopFcn','','ReturnWorkspaceOutputs','on', ...
    'StopTime',num2str(p.stop_time,17),'MaxStep',num2str(p.max_step,17));
% Передаём настройки только на время данного прогона.
settings=p;
settings.initial.quaternion=p.q0;
settings.initial.body_rate=p.w0;
settings.controller=double(p.pid_enabled);
settings.orbit.mode=find(strcmp(p.orbit.mode,{'GEO','altitude','semimajor'}));
if ~isfield(settings.initial,'motor'),settings.initial.motor=zeros(3,1);end
if ~isfield(settings.initial,'integral'),settings.initial.integral=zeros(3,1);end
blocks=find_system(model,'BlockType','Constant');
for k=1:numel(blocks)
    tag=get_param(blocks{k},'Tag');
    if isempty(tag),continue;end
    fields=strsplit(tag,'.');
    value=getfield(settings,fields{:});
    parent=get_param(blocks{k},'Parent');
    axisIndex=find(strcmp(get_param(parent,'Name'),{'Ротор X','Ротор Y','Ротор Z'}));
    if ~isempty(axisIndex) && ~isscalar(value)
        value=value(axisIndex);
    end
    in=in.setBlockParameter(blocks{k},'Value',mat2str(value,17));
end
out=sim(in);
r=analyze_control(out,p,show_figures,folder);
end
