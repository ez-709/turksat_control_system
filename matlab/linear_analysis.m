function analysis=linear_analysis(p,show_figures)
if nargin<1,p=prepare_parameters();end
if nargin<2,show_figures=true;end
w=p.tuning.wn;z=p.tuning.zeta;b=p.tuning.integral_pole;t=p.wheels.motor_time(1);
if any(p.wheels.motor_time~=t)
    warning('Постоянные времени различаются. Частотный анализ показан для оси X.');
end
d=2*z*w+b;k=w^2+2*z*w*b;i=b*w^2;c=1+t/p.tuning.antiwindup_time;
Lpid=tf([d k i],[t c 0 0 0]);Llqr=tf([2*p.lqr.zeta*p.lqr.wn p.lqr.wn^2],[t 1 0 0]);
analysis.PID.poles=pole(feedback(Lpid,1));analysis.LQR.poles=pole(feedback(Llqr,1));
analysis.PID.margins=allmargin(Lpid);analysis.LQR.margins=allmargin(Llqr);
analysis.PID.lower_gain_boundary=c^2*i/(c*d*k-t*k^2);
analysis.LQR.lower_gain_boundary=0;
analysis.PID.upper_gain_boundary=Inf;analysis.LQR.upper_gain_boundary=Inf;
assert(all(real(analysis.PID.poles)<0) && all(real(analysis.LQR.poles)<0));
root=fileparts(fileparts(mfilename('fullpath')));dest=fullfile(root,'results');
save(fullfile(dest,'linear_analysis.mat'),'analysis','Lpid','Llqr');
freq=logspace(-5,1,1200);a=squeeze(freqresp(Lpid,freq));bresp=squeeze(freqresp(Llqr,freq));
vis='off';if show_figures,vis='on';end
old=findall(groot,'Type','figure','Tag','TurksatLinear');delete(old);
f=figure('Name','Локальный анализ ПИД и LQR','Tag','TurksatLinear','Visible',vis,'Color','w','Position',[80 80 1000 750]);
tiledlayout(f,2,1);
nexttile;semilogx(freq,20*log10(abs(a)),freq,20*log10(abs(bresp)));grid on;
ylabel('Амплитуда, дБ');legend('ПИД','LQR');
title('Локальные каналы');
phase_pid=rad2deg(unwrap(angle(a)));phase_lqr=rad2deg(unwrap(angle(bresp)));
if phase_pid(1)>0,phase_pid=phase_pid-360;end
nexttile;semilogx(freq,phase_pid,freq,phase_lqr);grid on;
ylabel('Фаза, град');xlabel('Частота, рад/с');
axes_list=findall(f,'Type','axes');
for j=1:numel(axes_list)
    set(axes_list(j),'Color','w','XColor','k','YColor','k','GridColor',[.65 .65 .65]);
    axes_list(j).Toolbar.Visible='off';
end
set(findall(f,'Type','text'),'Color','k');set(findall(f,'Type','legend'),'Color','w','TextColor','k');
exportgraphics(f,fullfile(dest,'bode_comparison.png'),'Resolution',150);savefig(f,fullfile(dest,'bode_comparison.fig'));
if ~show_figures,close(f);end
for name={'PID','LQR'}
    item=analysis.(name{1});
    fprintf('%s closed-loop poles, 1/s:\n',name{1});disp(item.poles);
    fprintf('Phase margin: %.4f deg; frequency: %.7f rad/s\n',item.margins.PhaseMargin,item.margins.PMFrequency);
    fprintf('Stable gain scale: (%.7g, Inf)\n',item.lower_gain_boundary);
end
end
