
%% 1. Initial LQR Weighting Matrices

% Acceptable state deviations for initial tuning
theta0_max = deg2rad(30);
theta0_dot_max = 3;

theta1_max = deg2rad(10);
theta1_dot_max = 2;

% Motor supply voltage
V_max = 12;

% Bryson's rule for initial LQR weights
Q = diag([1/theta0_max^2, ...
          1/theta0_dot_max^2, ...
          1/theta1_max^2, ...
          1/theta1_dot_max^2]);

R = 1/V_max^2;
%% Manual LQR Tuning

% Save Bryson's original weights
Q_bryson = Q;
R_bryson = R;

% Trial 02: increase motor voltage penalty

Q = Q_bryson;
Q(4,4) = 9 * Q_bryson(4,4);
Q(2,2) = 3 * Q_bryson(2,2);
Q(1,1) = 2 * Q_bryson(2,2);
R = 30 * R_bryson;

% Trial 03: increase the pendulum angle weight
%{
Q = Q_bryson;
Q(3,3) = 1.5 * Q_bryson(3,3);
R = 4 * R_bryson;
%}

% Trial 04: intermediate voltage penalty
%{
Q = Q_bryson;
R = 2 * R_bryson;
%}

% Trial 05: intermediate voltage penalty
%{
Q = Q_bryson;
R = 3 * R_bryson;
%} 

% Trial 06: reduce pendulum-angle weight
%{
Q = Q_bryson;
Q(3,3) = 0.8 * Q_bryson(3,3);

R = 3 * R_bryson;
%} 





%% 2. LQR Gain and Closed-Loop Stability

% Calculate the LQR gain and closed-loop poles
[K_lqr, S_lqr, P_lqr] = lqr(A_voltage, B_voltage, Q, R);

% Closed-loop state matrix
A_closed = A_voltage - B_voltage*K_lqr;
