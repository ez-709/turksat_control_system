function results=compare_controllers(p,show_figures)
project_root=fileparts(fileparts(mfilename('fullpath')));addpath(project_root,fullfile(project_root,'matlab'));
if nargin<1,p=prepare_parameters();end
if nargin<2,show_figures=true;end
p.controller='PID';results.PID=run_simulation(p,false,'pid');
p.controller='LQR';results.LQR=run_simulation(p,false,'lqr');
root=project_root;dest=fullfile(root,'results');
T=struct2table([results.PID.metrics;results.LQR.metrics]);writetable(T,fullfile(dest,'comparison.csv'));
save(fullfile(dest,'comparison.mat'),'results');
vis='off';if show_figures,vis='on';end
old=findall(groot,'Type','figure','Tag','TurksatComparison');delete(old);
f=figure('Name','Turksat_control_system — ПИД и LQR','Tag','TurksatComparison','Visible',vis,'Color','w','Position',[100 70 1100 800]);
tiledlayout(f,2,2);
nexttile;semilogy(results.PID.time,max(results.PID.error_deg,1e-9),results.LQR.time,max(results.LQR.error_deg,1e-9));
grid on;ylabel('Ошибка ориентации, град');legend('ПИД','LQR');
nexttile;plot(results.PID.time,vecnorm(results.PID.motor,2,2),results.LQR.time,vecnorm(results.LQR.motor,2,2));grid on;ylabel('Норма момента, Н·м');
nexttile;plot(results.PID.time,max(abs(results.PID.speed),[],2)*60/(2*pi),results.LQR.time,max(abs(results.LQR.speed),[],2)*60/(2*pi));grid on;ylabel('Максимум скорости роторов, об/мин');xlabel('Время, с');
nexttile;plot(results.PID.time,results.PID.rotor_energy,results.LQR.time,results.LQR.rotor_energy);grid on;ylabel('Кинетическая энергия роторов, Дж');xlabel('Время, с');
axes_list=findall(f,'Type','axes');
for j=1:numel(axes_list)
    set(axes_list(j),'Color','w','XColor','k','YColor','k','GridColor',[.65 .65 .65]);
    axes_list(j).Toolbar.Visible='off';
end
set(findall(f,'Type','text'),'Color','k');set(findall(f,'Type','legend'),'Color','w','TextColor','k');
exportgraphics(f,fullfile(dest,'comparison.png'),'Resolution',150);savefig(f,fullfile(dest,'comparison.fig'));
if ~show_figures,close(f);end
results.local=linear_analysis(p,show_figures);
disp(T(:,{'controller','tail_rms_error_deg','torque_squared_integral','positive_motor_work'}));
end
