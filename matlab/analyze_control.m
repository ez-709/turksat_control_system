function r=analyze_control(out,p,show_figures,folder)
root=fileparts(fileparts(mfilename('fullpath')));
dest=fullfile(root,'results',folder);if ~isfolder(dest),mkdir(dest);end
names={'q','w','h','motor','speed','orbit','request','integral','active','thruster','disturbance'};
for k=1:numel(names)
    ts=out.(['control_' names{k}]);data=squeeze(ts.Data);
    if size(data,1)~=numel(ts.Time),data=data';end
    if numel(ts.Time)==1 && numel(out.control_q.Time)>1
        data=repmat(data(:)',numel(out.control_q.Time),1);
    end
    r.(names{k})=data;
end
t=out.control_q.Time;
r.time=t;
N=numel(t);
attitude_error=zeros(N,1);
pointing=zeros(N,1);
momentum_eci=zeros(N,3);
external_eci=zeros(N,3);
relative_rate=zeros(N,3);
ecef=zeros(N,3);
for k=1:N
    q=r.q(k,:)';
    R=quat_matrix(q);
    ref=orbital_reference(r.orbit(k,:)',p);
    qe=quat_product([ref(1);-ref(2:4)],q/norm(q));
    attitude_error(k)=2*atan2(norm(qe(2:4)),abs(qe(1)));
    target=quat_matrix(ref(1:4));pointing(k)=acos(max(-1,min(1,dot(R(:,1),target(:,1)))));
    momentum_eci(k,:)=(R*(p.assembly.J_body*r.w(k,:)'+r.h(k,:)'))';
    external_eci(k,:)=(R*(r.thruster(k,:)+r.disturbance(k,:))')';
    relative_rate(k,:)=r.w(k,:)-(R'*ref(5:7))';
    a=-p.earth.rotation*t(k);C=[cos(a) -sin(a) 0;sin(a) cos(a) 0;0 0 1];
    ecef(k,:)=(C*r.orbit(k,1:3)')';
end
r.error_deg=rad2deg(attitude_error);
r.pointing_deg=rad2deg(pointing);
r.relative_rate=relative_rate;
r.inertial_momentum=momentum_eci;
r.ecef=ecef;
r.external_impulse=cumtrapz(t,external_eci);
balance=momentum_eci-momentum_eci(1,:)-r.external_impulse;

% control_motor хранит момент ротора после вычета трения.
rotor_torque=r.motor;
motor_torque=rotor_torque+r.speed.*p.wheels.friction(:)';
r.metrics.controller=p.controller;
r.metrics.final_error_deg=r.error_deg(end);
r.metrics.final_relative_rate=norm(relative_rate(end,:));
tail=t>max(0,t(end)-1000);
r.metrics.tail_rms_error_deg=sqrt(mean(r.error_deg(tail).^2));
r.metrics.integrated_angle_error=trapz(t,attitude_error);
r.metrics.torque_squared_integral=trapz(t,sum(rotor_torque.^2,2));
r.metrics.max_motor_torque=max(abs(motor_torque),[],1);
r.metrics.max_wheel_speed=max(abs(r.speed),[],1);
r.metrics.max_wheel_momentum=max(abs(r.h),[],1);
r.metrics.quaternion_norm_error=max(abs(vecnorm(r.q,2,2)-1));
r.metrics.angular_momentum_balance_error=max(vecnorm(balance,2,2));
radius=vecnorm(r.orbit(:,1:3),2,2);
specific_energy=0.5*sum(r.orbit(:,4:6).^2,2)-p.earth.mu./radius;
r.metrics.orbit_relative_energy_drift=max(abs(specific_energy/specific_energy(1)-1));
r.metrics.geo_ecef_drift_m=max(vecnorm(ecef-ecef(1,:),2,2));
absolute_speed=r.speed+r.w;
r.rotor_energy=0.5*p.wheels.J_rotor*sum(absolute_speed.^2,2);
r.metrics.positive_motor_work=trapz(t,sum(max(0,motor_torque.*r.speed),2));
save(fullfile(dest,'trajectory.mat'),'r','p');
T=array2table([t r.q r.w r.speed r.motor r.error_deg r.pointing_deg r.orbit], ...
    'VariableNames',{'time_s','q0','qx','qy','qz','wx','wy','wz','wheel_x','wheel_y','wheel_z', ...
    'net_mx','net_my','net_mz','error_deg','pointing_deg','rx','ry','rz','vx','vy','vz'});
T.unloading=r.active;
T.thruster_Nm=r.thruster;
T.disturbance_Nm=r.disturbance;
writetable(T,fullfile(dest,'signals.csv'));
fid=fopen(fullfile(dest,'metrics.json'),'w');fprintf(fid,'%s',jsonencode(r.metrics,PrettyPrint=true));fclose(fid);
vis='off';if show_figures,vis='on';end
old=findall(groot,'Type','figure','Tag',['Turksat_' folder]);delete(old);
f=figure('Name',['Turksat_control_system — ' p.controller],'Tag',['Turksat_' folder], ...
    'Visible',vis,'Color','w','Position',[70 60 1150 900]);
tiledlayout(f,3,2,'TileSpacing','compact');
nexttile;semilogy(t,max(r.error_deg,1e-9));grid on;ylabel('Ошибка ориентации, град');
nexttile;plot(t,relative_rate);grid on;ylabel('Относительная скорость, рад/с');legend('X','Y','Z');
nexttile;plot(t,-rotor_torque);grid on;ylabel('Реакция на корпус, Н·м');
nexttile;plot(t,r.speed*60/(2*pi));grid on;ylabel('Скорость роторов, об/мин');
if any(r.active(:)) || any(r.disturbance(:))
    nexttile;plot(t,r.thruster);grid on;ylabel('Момент ДУ, Н·м');xlabel('Время, с');
    nexttile;plot(t,r.h);yline([-7.24 7.24],'--r');yline([-1.81 1.81],':k');
else
    nexttile([1 2]);plot(t,r.h);
end
grid on;ylabel('Кинетический момент роторов, Н·м·с');xlabel('Время, с');
axes_list=findall(f,'Type','axes');
for j=1:numel(axes_list)
    set(axes_list(j),'Color','w','XColor','k','YColor','k','GridColor',[.65 .65 .65]);
    axes_list(j).Toolbar.Visible='off';
end
set(findall(f,'Type','text'),'Color','k');set(findall(f,'Type','legend'),'Color','w','TextColor','k');
exportgraphics(f,fullfile(dest,'response.png'),'Resolution',150);savefig(f,fullfile(dest,'response.fig'));
if ~show_figures,close(f);end
disp(r.metrics);
end
