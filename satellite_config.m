function p = satellite_config()
project_root=fileparts(mfilename('fullpath'));
addpath(fullfile(project_root,'matlab'));

%% Условия прогона
p.controller='PID'; % PID или LQR.
p.initial.attitude_frame='orbital'; % ОСК или ИСК: orbital или inertial.
p.initial.rpy=deg2rad([5;-4;3]);
p.initial.rate_frame='orbital';
p.initial.angular_rate=[0;0;0]; % Относительно rate_frame, компоненты в ССК, рад/с.
p.initial.wheel_speed=[0;0;0]; % Относительно корпуса, рад/с.
p.target.rpy_offset=deg2rad([0;0;0]);
p.stop_time=12000;
p.max_step=20;

%% Спутник
p.sat.mass=1082.41663;
p.sat.J=[4885.02 -7.67 70.17;-7.67 1217.68 112.48;70.17 112.48 5548.51];

%% Земля и орбита
p.earth.mu=3.986004418e14;
p.earth.radius=6378137;
p.earth.rotation=7.292115e-5;
p.orbit.mode='GEO'; % GEO, altitude или semimajor.
p.orbit.altitude=35786e3;
p.orbit.semimajor=42164e3;
p.orbit.eccentricity=0;
p.orbit.inclination=deg2rad(0);
p.orbit.raan=deg2rad(0);
p.orbit.perigee=deg2rad(0);
p.orbit.true_anomaly=deg2rad(35);

%% Настройка регуляторов
p.tuning.wn=0.01;
p.tuning.zeta=1;
p.tuning.integral_pole=0.002;
p.tuning.antiwindup_time=20;

%% Три маховика, расчётные допущения
p.wheels.mass=5;
p.wheels.rotor_mass=2;
p.wheels.radius=0.12;
p.wheels.thickness=0.04;
p.wheels.housing_side=0.28;
% Столбцы: центры узлов X, Y, Z относительно центра масс спутника, м.
p.wheels.position_sat=[0.35 0 0;0 0.35 0;0 0 0.35];
p.wheels.max_speed=6000*2*pi/60;
p.wheels.max_torque=0.2;
p.wheels.motor_time=0.1;
p.wheels.friction=1e-7;

p=prepare_parameters(p);
end
