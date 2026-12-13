%% Swing-up physical parameters

SU_Jpivot = J1 + m1*l1^2;
SU_mgl = m1*g*l1;
SU_coupling = m1*L0*l1;
SU_Etarget = 2*SU_mgl;

%% PFL swing-up controller tuning

SU_kE = 16500;      % Energy to acceleration gain
SU_Kp = 125;         % Arm position correction
SU_Kd = 7;          % Arm velocity correction

SU_AccelLimit = 135; % Angular acceleration [rad/s^2]
SU_Vlimit = 8;      % Requested voltage limit [V]

%% Parameter vector

SU_params = [I0, SU_Jpivot, SU_mgl, ...
             SU_coupling, B0, B1, ...
             Rm, Kt, Ke, ...
             SU_kE, SU_Kp, SU_Kd, ...
             SU_AccelLimit, SU_Vlimit, V_max];


%% Swing-up initial conditions

SU_theta0_initial = 0;
SU_theta1_initial = pi - 0.05;

%% Swing-up sampling time
SU_Ts = 0.005;

%% Initial conditions
SU_theta0_initial = 0;
SU_theta1_initial = pi - 0.05;

%% Initial quantized pendulum angle
SU_resolution1 = 2*pi/4000;

SU_theta1_quantized = ...
    round(SU_theta1_initial/SU_resolution1)*SU_resolution1;
