function p=prepare_parameters(p)
if nargin==0 || isempty(p)
    model='Turksat_control_system';
    if ~bdIsLoaded(model)
        root=fileparts(fileparts(mfilename('fullpath')));
        load_system(fullfile(root,[model '.slx']));
    end
    p=read_constants(model);
    p.stop_time=str2double(get_param(model,'StopTime'));
    p.max_step=str2double(get_param(model,'MaxStep'));
    p.initial.attitude_frame='orbital';
    p.initial.rate_frame='orbital';
    p.initial.rpy=deg2rad([5;-4;3]);
    p.initial.angular_rate=zeros(3,1);
end
if ~isfield(p.wheels,'taper')
    p.wheels.taper=0.05;
end
assert(all(p.wheels.taper(:)>0 & p.wheels.taper(:)<=1),'Зона снижения момента должна быть в (0, 1].');
assert(isfinite(p.earth.mu) && p.earth.mu>0,'Параметр μ должен быть положительным.');
p.initial.rpy=p.initial.rpy(:);
p.initial.angular_rate=p.initial.angular_rate(:);
p.initial.wheel_speed=p.initial.wheel_speed(:);
p.target.rpy_offset=p.target.rpy_offset(:);
assert(all([numel(p.initial.rpy) numel(p.initial.angular_rate) ...
    numel(p.initial.wheel_speed) numel(p.target.rpy_offset)]==3), ...
    'Control vectors must have three components.');
assert(isequal(size(p.wheels.position_sat),[3 3]) && all(isfinite(p.wheels.position_sat),'all'));
assert(p.sat.mass>0 && isequal(size(p.sat.J),[3 3]));
assert(all(isfinite(p.sat.J),'all') && norm(p.sat.J-p.sat.J','fro')<1e-10);
assert(all(eig(p.sat.J)>0),'Satellite inertia must be positive definite.');
assert(p.wheels.mass>p.wheels.rotor_mass && p.wheels.rotor_mass>0);
assert(all([p.wheels.radius;p.wheels.thickness;p.wheels.max_speed(:); ...
    p.wheels.max_torque(:);p.wheels.motor_time(:)]>0));
e=p.orbit.eccentricity;assert(e>=0 && e<1);
switch p.orbit.mode
    case 'GEO'
        assert(e==0 && p.orbit.inclination==0,'GEO requires circular equatorial orbit.');
        a=(p.earth.mu/p.earth.rotation^2)^(1/3);
    case 'altitude'
        a=p.earth.radius+p.orbit.altitude;
    case 'semimajor'
        a=p.orbit.semimajor;
    otherwise
        error('Control:OrbitMode','Invalid orbit mode.');
end
assert(a*(1-e)>p.earth.radius,'Perigee must be above Earth.');
p.orbit.a=a;p.orbit.height=a-p.earth.radius;p.orbit.period=2*pi*sqrt(a^3/p.earth.mu);
nu=p.orbit.true_anomaly;sl=a*(1-e^2);
Rz=@(x)[cos(x) -sin(x) 0;sin(x) cos(x) 0;0 0 1];
Rx=@(x)[1 0 0;0 cos(x) -sin(x);0 sin(x) cos(x)];
C=Rz(p.orbit.raan)*Rx(p.orbit.inclination)*Rz(p.orbit.perigee);
r=C*(sl/(1+e*cos(nu))*[cos(nu);sin(nu);0]);
v=C*(sqrt(p.earth.mu/sl)*[-sin(nu);e+cos(nu);0]);
p.orbit.initial_state=[r;v];
mr=p.wheels.rotor_mass;rh=p.wheels.radius;th=p.wheels.thickness;
p.wheels.J_rotor=mr*rh^2/2;
It=mr*(3*rh^2+th^2)/12;
Ihousing=(p.wheels.mass-mr)*p.wheels.housing_side^2/6;
J=p.sat.J;totalmass=p.sat.mass+3*p.wheels.mass;
com=p.wheels.mass*sum(p.wheels.position_sat,2)/totalmass;
for k=1:3
    axis=zeros(3,1);axis(k)=1;d=p.wheels.position_sat(:,k);
    J=J+(It+Ihousing)*eye(3)+(p.wheels.J_rotor-It)*(axis*axis') ...
        +p.wheels.mass*(dot(d,d)*eye(3)-d*d');
end
J=J-totalmass*(dot(com,com)*eye(3)-com*com');
p.assembly.mass=totalmass;p.assembly.com=com;p.assembly.J_locked=J;
p.wheels.position_ssk=p.wheels.position_sat-com;
p.assembly.J_body=J-p.wheels.J_rotor*eye(3);
assert(all(eig(p.assembly.J_body)>0));
initial_config=p;initial_config.target.rpy_offset=zeros(3,1);
ref=orbital_reference([r;v],initial_config);
qe=rpy_quaternion(p.initial.rpy);
switch p.initial.attitude_frame
    case 'orbital',p.q0=quat_product(ref(1:4),qe);
    case 'inertial',p.q0=qe;
    otherwise,error('Control:InitialFrame','Invalid initial attitude frame.');
end
if isfield(p.initial,'quaternion')
    p.q0=p.initial.quaternion(:);
    assert(numel(p.q0)==4 && isreal(p.q0) && abs(norm(p.q0)-1)<1e-6, ...
        'В блоке q₀ нужен единичный кватернион из четырёх чисел.');
end
R=quat_matrix(p.q0);
switch p.initial.rate_frame
    case 'orbital',p.w0=R'*ref(5:7)+p.initial.angular_rate;
    case 'inertial',p.w0=p.initial.angular_rate;
    otherwise,error('Control:InitialRate','Invalid initial rate frame.');
end
if isfield(p.initial,'body_rate')
    p.w0=p.initial.body_rate(:);
    assert(numel(p.w0)==3 && isreal(p.w0) && all(isfinite(p.w0)), ...
        'В блоке ω₀ нужны три компоненты скорости в рад/с.');
end
p.h0=p.wheels.J_rotor*(p.initial.wheel_speed+p.w0);
J=p.assembly.J_body;wn=p.tuning.wn;z=p.tuning.zeta;b=p.tuning.integral_pole;
assert(wn>0 && z>0 && b>0 && p.tuning.antiwindup_time>0);
p.Kp=(wn^2+2*z*wn*b)*J;p.Kd=(2*z*wn+b)*J;p.Ki=b*wn^2*J;
p.Kaw=-(p.Ki\eye(3))/p.tuning.antiwindup_time;
A=[zeros(3) eye(3);zeros(3,6)];B=[zeros(3);J\eye(3)];
if ~isfield(p,'lqr')
    p.lqr.wn=wn;
    p.lqr.zeta=z;
end
wL=p.lqr.wn;
zL=p.lqr.zeta;
p.LQR_Q=blkdiag(wL^4*(J'*J),(4*zL^2-2)*wL^2*(J'*J));
p.LQR_R=eye(3);
assert(all(eig(p.LQR_Q)>=0),'LQR tuning requires zeta >= sqrt(0.5).');
if exist('lqr','file')~=2,error('Control:Toolbox','Control System Toolbox is required for LQR design.');end
[p.Klqr,~,p.lqr_poles]=lqr(A,B,p.LQR_Q,p.LQR_R);
p.pid_poles=roots([1 2*z*wn+b wn^2+2*z*wn*b b*wn^2]);
assert(any(strcmp(p.controller,{'PID','LQR'})));
p.pid_enabled=strcmp(p.controller,'PID');
assert(numel(p.initial.angular_rate)==3 && numel(p.initial.rpy)==3);
assert(all(abs(p.initial.wheel_speed)<p.wheels.max_speed(:)));
assert(p.max_step>0 && p.stop_time>0);
end

function p=read_constants(model)
% Метки блоков совпадают с полями структуры для анализа.
blocks=find_system(model,'BlockType','Constant');
p=struct();
for k=1:numel(blocks)
    tag=get_param(blocks{k},'Tag');
    if isempty(tag),continue;end
    fields=strsplit(tag,'.');
    value=str2num(get_param(blocks{k},'Value'),'Evaluation','restricted');
    assert(~isempty(value) && all(isfinite(value),'all'),'Проверьте блок %s.',blocks{k});
    parent=get_param(blocks{k},'Parent');
    axisIndex=find(strcmp(get_param(parent,'Name'),{'Ротор X','Ротор Y','Ротор Z'}));
    if isempty(axisIndex)
        p=setfield(p,fields{:},value);
    else
        p.(fields{1}).(fields{2})(axisIndex,1)=value;
    end
end
controllers={'LQR','PID'};
orbits={'GEO','altitude','semimajor'};
p.controller=controllers{p.controller+1};
p.orbit.mode=orbits{p.orbit.mode};
end
