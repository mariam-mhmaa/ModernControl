
%% Swing-up physical parameters

SU_Jpivot = J1 + m1*l1^2;
SU_Etarget = 2*m1*g*l1;

%% Initial controller tuning

SU_Ks = 300;       % Energy gain [V/J]
SU_Kp = 1;         % Arm position gain
SU_Kd = 0.025;       % Arm velocity gain
SU_Vlimit = 4;     % Requested voltage limit [V]
SU_sign = -1;      % Initial direction convention

%% Parameter vector for Simulink

SU_params = [SU_Jpivot, m1*g*l1, SU_Etarget, ...
             SU_Ks, SU_Kp, SU_Kd, ...
             SU_Vlimit, V_max, SU_sign];

%% Swing-up initial conditions

SU_theta0_initial = 0;
SU_theta1_initial = pi - 0.05;
