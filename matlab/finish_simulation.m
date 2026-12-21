function finish_simulation(model)
p=prepare_parameters();
ts=evalin('base','control_q');
if ts.Time(end)<p.stop_time-1e-6,warning('Control:Stopped','Simulation stopped before final time.');return;end
names={'q','w','h','motor','speed','orbit','request','integral','active','thruster','disturbance'};
out=struct;
for k=1:numel(names),out.(['control_' names{k}])=evalin('base',['control_' names{k}]);end
r=analyze_control(out,p,true,lower(p.controller));
assignin('base','control_results',r);
analysis=linear_analysis(p,true);
assignin('base','control_analysis',analysis);
end
