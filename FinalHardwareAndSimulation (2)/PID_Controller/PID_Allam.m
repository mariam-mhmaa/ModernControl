%[text] Initialising Pendulum Model
% Load physical parameters and matrices
run('PID_Controller/SystemParameters.mlx'); %[output:6c2e60ba]

% Mechanical plant (torque input)
sys_torque = ss(A,B,C,D);

% Motor model (inductance neglected)
Km = Kt/Rm;

% Convert torque-input model to voltage-input model
A_v = A - B*Km*Ke*[0 1 0 0];
B_v = B*Km;
C_v = C;
D_v = D;

% Create voltage-input plant
sys_voltage = ss(A_v,B_v,C_v,D_v);

% Display results
disp('Voltage-input state-space model:'); %[output:58adf99b]
sys_voltage %[output:1d547944]

disp('Open-loop eigenvalues:'); %[output:2d95db5e]
disp(eig(A_v)); %[output:32d41935]

disp('Controllability rank:'); %[output:370b8ebf]
disp(rank(ctrb(A_v,B_v))); %[output:4327056a]
%[text] Extract Voltage to Pendulum Transfer Function
% Voltage to pendulum angle
G_pendulum = minreal(tf(sys_voltage(2,1)));

% Voltage to arm angle
G_arm = minreal(tf(sys_voltage(1,1)));

disp('Voltage-to-pendulum transfer function:'); %[output:31964285]
G_pendulum %[output:7b11754e]

disp('Voltage-to-arm transfer function:'); %[output:7adb49df]
G_arm %[output:2ce3a127]

% Display poles and zeros of pendulum plant
disp('Pendulum plant poles:'); %[output:8597c95f]
disp(pole(G_pendulum)); %[output:633c3ba4]

disp('Pendulum plant zeros:'); %[output:38434c76]
disp(zero(G_pendulum)); %[output:00c39dda]

%[text] Analyzing single loop PID feasibility
% Extract numerator and denominator
[num,den] = tfdata(G_pendulum,'v');

disp('Pendulum numerator coefficients:'); %[output:645d0816]
disp(num); %[output:467fa9d4]

disp('Pendulum denominator coefficients:'); %[output:7bc5feff]
disp(den); %[output:3242b296]

% Symbolic PID characteristic polynomial
syms s Kp Ki Kd real

Gp = poly2sym(num,s)/poly2sym(den,s);

% Ideal PID controller
Cpid = Kp + Ki/s + Kd*s;

% Closed-loop characteristic expression
char_expr = ...
    simplify(1 + Cpid*Gp);

[num_char,~] = numden(char_expr);

disp('PID characteristic polynomial:'); %[output:7e503f40]
disp(collect(expand(num_char),s)); %[output:8cb694f6]
%[text] PID Stability Conditions
% Define symbolic PID gains
syms Kp Ki Kd real

% Characteristic polynomial coefficients
a2 = 13.78 - 29.47*Kd;
a1 = -221.5 - 29.47*Kp;
a0 = -2138 - 29.47*Ki;

disp('Routh-Hurwitz stability conditions:'); %[output:798ca140]

disp('Condition 1: a2 > 0'); %[output:46252461]
disp(solve(a2 > 0, Kd)); %[output:3fec83fc]

disp('Condition 2: a1 > 0'); %[output:79e8d14e]
disp(solve(a1 > 0, Kp)); %[output:0be06e12]

disp('Condition 3: a0 > 0'); %[output:09938c4d]
disp(solve(a0 > 0, Ki)); %[output:774bc8d9]

disp('Condition 4: a2*a1 > a0'); %[output:603c78f5]
disp(expand(a2*a1-a0)); %[output:179d967f]
%[text] Full System PID Stability Analysis
% Symbolic PID gains
syms Kp Ki Kd s real

% Pendulum angle selector
Cp = [0 0 1 0];

% Pendulum velocity selector
Cdp = [0 0 0 1];

% Integral state:
% z_dot = theta1
%
% Control law:
% V = -Kp*theta1 - Kd*theta1_dot - Ki*z

% Augmented closed-loop matrix
Acl_PID = [
    sym(A_v) - sym(B_v)*(Kp*Cp + Kd*Cdp), ...
    -sym(B_v)*Ki;
    sym(Cp), 0
    ];

% Full-system characteristic polynomial
char_full = simplify(det(s*eye(5) - Acl_PID));

disp('Full-system PID characteristic polynomial:'); %[output:97cea0cd]
disp(collect(expand(char_full),s)); %[output:639f0ea8]

% Check whether a zero eigenvalue is unavoidable
disp('Characteristic polynomial evaluated at s = 0:'); %[output:28a57a19]
disp(simplify(subs(char_full,s,0))); %[output:0aa937d0]
%[text] Augmented PID Controller Structure
% Symbolic controller gains
syms Kp1 Ki1 Kd1 Kp0 s real

% State selectors
C_arm = [1 0 0 0];
C_pend = [0 0 1 0];
C_pend_dot = [0 0 0 1];

% Controller:
% V = -Kp0*theta0 - Kp1*theta1 ...
%     -Kd1*theta1_dot - Ki1*z
%
% z_dot = theta1

K_feedback = Kp0*C_arm + Kp1*C_pend ...
    + Kd1*C_pend_dot;

% Augmented closed-loop matrix
Acl_aug = [
    sym(A_v) - sym(B_v)*K_feedback, -sym(B_v)*Ki1;
    sym(C_pend), 0
    ];

% Characteristic polynomial
char_aug = simplify(det(s*eye(5)-Acl_aug));

disp('Augmented PID characteristic polynomial:'); %[output:7e95c4f9]
disp(collect(expand(char_aug),s)); %[output:84e5b48a]

% Check constant term
disp('Characteristic polynomial evaluated at s = 0:'); %[output:7b42cb3c]
disp(simplify(subs(char_aug,s,0))); %[output:7cc63476]
%[text] `Arm PID + Pendulum PD Architecture`
% Symbolic controller gains
syms Kp0 Ki0 Kd0 Kp1 Kd1 s real

% State selectors
C_arm = [1 0 0 0];
C_arm_dot = [0 1 0 0];
C_pend = [0 0 1 0];
C_pend_dot = [0 0 0 1];

% Controller:
% V = -Kp0*theta0 - Kd0*theta0_dot - Ki0*z ...
%     -Kp1*theta1 - Kd1*theta1_dot
%
% z_dot = theta0

K_feedback = Kp0*C_arm + Kd0*C_arm_dot ...
    + Kp1*C_pend + Kd1*C_pend_dot;

% Augmented closed-loop matrix
Acl_new = [
    sym(A_v) - sym(B_v)*K_feedback, -sym(B_v)*Ki0;
    sym(C_arm), 0
    ];

% Characteristic polynomial
char_new = simplify(det(s*eye(5)-Acl_new));

% Check the constant coefficient
constant_term = simplify(subs(char_new,s,0));

disp('New characteristic polynomial at s = 0:'); %[output:083d4379]
disp(vpa(constant_term,6)); %[output:206f22ab]
%[text] Augmented System Controlability

%% STEP 8 - Augmented System Controllability

% Arm angle selector
C_arm = [1 0 0 0];

% Open-loop augmented system
A_aug = [A_v, zeros(4,1);
    C_arm, 0];

B_aug = [B_v;
    0];

% Controllability matrix
Co_aug = ctrb(A_aug,B_aug);

% Calculate rank
rank_aug = rank(Co_aug);

fprintf('Augmented system controllability rank = %d\n', ... %[output:group:82dea148] %[output:0caac402]
    rank_aug); %[output:group:82dea148] %[output:0caac402]

fprintf('Number of augmented states = %d\n', ... %[output:group:75af0351] %[output:4a37b132]
    size(A_aug,1)); %[output:group:75af0351] %[output:4a37b132]

if rank_aug == size(A_aug,1) %[output:group:0307e8cd]
    disp('Augmented system is fully controllable'); %[output:19667a29]
else
    disp('Augmented system is NOT fully controllable');
end %[output:group:0307e8cd]
%[text] Initial PID Gain Testing

%% STEP 9 - Initial PD Gain Testing

% State vector:
% x = [theta0; theta0_dot; theta1; theta1_dot]

% Initial trial gains
Kp0 = -30;    % Arm proportional gain
Kd0 = -4;     % Arm derivative gain
Kp1 = -90;    % Pendulum proportional gain
Kd1 = -6;     % Pendulum derivative gain

% Combined PD feedback
K_PD = [Kp0 Kd0 Kp1 Kd1];

% Closed-loop state matrix
Acl_PD = A_v - B_v*K_PD;

% Calculate closed-loop eigenvalues
poles_PD = eig(Acl_PD);

disp('Initial PD closed-loop eigenvalues:'); %[output:77e145c0]
disp(poles_PD); %[output:2b299bc2]

% Check stability
if all(real(poles_PD) < 0) %[output:group:56710468]
    disp('PD controller is stable'); %[output:55b4fc92]
else
    disp('PD controller is unstable');
end %[output:group:56710468]
%[text] PD Closed Loop Simulation
% Initial condition: pendulum displaced by 5 degrees
x0_PD = [0; 0; deg2rad(5); 0];

% Simulation time
t_PD = (0:0.001:5)';

% Closed-loop model
% C = eye(4) to output all four states
sys_PD = ss(Acl_PD, zeros(4,1), eye(4), zeros(4,1));

% Simulate initial-condition response
[x_PD,t_PD] = initial(sys_PD,x0_PD,t_PD);

% Extract arm and pendulum angles
theta0_PD = rad2deg(x_PD(:,1));
theta1_PD = rad2deg(x_PD(:,3));

% Calculate motor voltage
V_PD = -x_PD*K_PD';

% Plot results
figure; %[output:876778c1]

subplot(3,1,1); %[output:876778c1]
plot(t_PD,theta1_PD,'LineWidth',1.5); %[output:876778c1]
grid on; %[output:876778c1]
ylabel('Pendulum (deg)'); %[output:876778c1]
title('PD Closed-Loop Response'); %[output:876778c1]

subplot(3,1,2); %[output:876778c1]
plot(t_PD,theta0_PD,'LineWidth',1.5); %[output:876778c1]
grid on; %[output:876778c1]
ylabel('Arm (deg)'); %[output:876778c1]

subplot(3,1,3); %[output:876778c1]
plot(t_PD,V_PD,'LineWidth',1.5); %[output:876778c1]
grid on; %[output:876778c1]
xlabel('Time (s)'); %[output:876778c1]
ylabel('Motor Voltage (V)'); %[output:876778c1]

% Display important results
fprintf('Initial pendulum angle = %.3f deg\n',theta1_PD(1)); %[output:7eacede9]
fprintf('Maximum arm angle = %.3f deg\n',max(abs(theta0_PD))); %[output:7e512c8a]
fprintf('Maximum voltage = %.3f V\n',max(abs(V_PD))); %[output:564933fd]

%[text] PD Performance Evaluation

%% STEP 11 - PD Performance Evaluation

% Settling tolerance bands
tol_pend = 0.5;  % degrees
tol_arm = 1.0;   % degrees

% Absolute angle errors
err_pend = abs(theta1_PD);
err_arm = abs(theta0_PD);

% Find last sample outside the tolerance band
last_pend = find(err_pend > tol_pend,1,'last');
last_arm = find(err_arm > tol_arm,1,'last');

% Settling time calculation
if isempty(last_pend)
    Ts_pend = 0;
elseif last_pend == length(t_PD)
    Ts_pend = NaN;
else
    Ts_pend = t_PD(last_pend+1);
end

if isempty(last_arm)
    Ts_arm = 0;
elseif last_arm == length(t_PD)
    Ts_arm = NaN;
else
    Ts_arm = t_PD(last_arm+1);
end

% Peak values
peak_pend = max(abs(theta1_PD));
peak_arm = max(abs(theta0_PD));
peak_voltage = max(abs(V_PD));

% RMS voltage
rms_voltage = sqrt(mean(V_PD.^2));

% Display results
fprintf('\nPD PERFORMANCE RESULTS\n'); %[output:6973d684]
fprintf('Pendulum settling time = %.3f s\n',Ts_pend); %[output:0d494a4c]
fprintf('Arm settling time = %.3f s\n',Ts_arm); %[output:8f716c0e]
fprintf('Peak pendulum angle = %.3f deg\n',peak_pend); %[output:1967b62c]
fprintf('Peak arm angle = %.3f deg\n',peak_arm); %[output:4110596f]
fprintf('Peak motor voltage = %.3f V\n',peak_voltage); %[output:8824c605]
fprintf('RMS motor voltage = %.3f V\n',rms_voltage); %[output:97e85bbc]
%[text] Define PD Optimisation Objective
% Initial PD gains from Step 9
K0 = [-30 -4 -90 -6];

% Optimization weights
w_pend = 10;      % Pendulum angle importance
w_arm = 1;        % Arm angle importance
w_voltage = 0.01; % Motor voltage penalty

% Initial condition
x0_opt = [0; 0; deg2rad(5); 0];

% Simulation time
t_opt = (0:0.001:5)';

% Cost function
cost_function = @(K) pd_cost( ...
    K,A_v,B_v,x0_opt,t_opt, ...
    w_pend,w_arm,w_voltage);

% Display initial cost
J_initial = cost_function(K0);

fprintf('Initial PD cost = %.6f\n',J_initial); %[output:38c6cb00]
%[text] Optimize PD Gains

%% STEP 13 - Optimize PD Gains

% Optimization settings
options = optimset( ...
    'Display','iter', ...
    'MaxIter',500, ...
    'MaxFunEvals',2000, ...
    'TolX',1e-6, ...
    'TolFun',1e-8);

% Run optimization starting from our stable PD gains
[K_opt,J_opt,exitflag] = fminsearch( ... %[output:group:5e6404d3] %[output:2fab97fa]
    cost_function,K0,options); %[output:group:5e6404d3] %[output:2fab97fa]

% Display results
disp('Optimized PD gains:'); %[output:9b6e165d]
disp(K_opt); %[output:316004b0]

fprintf('Initial cost = %.6f\n',J_initial); %[output:5513eb23]
fprintf('Optimized cost = %.6f\n',J_opt); %[output:397e8b28]
fprintf('Optimization exit flag = %d\n',exitflag); %[output:9c7db9bd]

% Verify closed-loop eigenvalues
Acl_opt = A_v - B_v*K_opt;
poles_opt = eig(Acl_opt);

disp('Optimized closed-loop eigenvalues:'); %[output:6878f77d]
disp(poles_opt); %[output:1fc19afd]

if all(real(poles_opt) < 0) %[output:group:202e3e10]
    disp('Optimized controller is stable'); %[output:234b967f]
else
    disp('Optimized controller is unstable');
end %[output:group:202e3e10]
%[text] Compare Initial and Optimised PD

%% STEP 14 - Compare Initial and Optimized PD

% Initial condition
x0_test = [0; 0; deg2rad(5); 0];
t_test = (0:0.001:5)';

% Initial PD controller
Acl_initial = A_v - B_v*K0;
sys_initial = ss(Acl_initial,zeros(4,1), ...
    eye(4),zeros(4,1));

[x_initial,~] = initial(sys_initial,x0_test,t_test);

% Optimized PD controller
Acl_optimized = A_v - B_v*K_opt;
sys_optimized = ss(Acl_optimized,zeros(4,1), ...
    eye(4),zeros(4,1));

[x_optimized,~] = initial(sys_optimized,x0_test,t_test);

% Calculate angles in degrees
pend_initial = rad2deg(x_initial(:,3));
pend_opt = rad2deg(x_optimized(:,3));

arm_initial = rad2deg(x_initial(:,1));
arm_opt = rad2deg(x_optimized(:,1));

% Calculate motor voltage
V_initial = -x_initial*K0';
V_optimized = -x_optimized*K_opt';

% Compare plots
figure; %[output:27ddd3b7]

subplot(3,1,1); %[output:27ddd3b7]
plot(t_test,pend_initial,'--','LineWidth',1.5); %[output:27ddd3b7]
hold on; %[output:27ddd3b7]
plot(t_test,pend_opt,'LineWidth',1.5); %[output:27ddd3b7]
grid on; %[output:27ddd3b7]
ylabel('Pendulum (deg)'); %[output:27ddd3b7]
title('Initial vs Optimized PD'); %[output:27ddd3b7]
legend('Initial','Optimized'); %[output:27ddd3b7]

subplot(3,1,2); %[output:27ddd3b7]
plot(t_test,arm_initial,'--','LineWidth',1.5); %[output:27ddd3b7]
hold on; %[output:27ddd3b7]
plot(t_test,arm_opt,'LineWidth',1.5); %[output:27ddd3b7]
grid on; %[output:27ddd3b7]
ylabel('Arm (deg)'); %[output:27ddd3b7]
legend('Initial','Optimized'); %[output:27ddd3b7]

subplot(3,1,3); %[output:27ddd3b7]
plot(t_test,V_initial,'--','LineWidth',1.5); %[output:27ddd3b7]
hold on; %[output:27ddd3b7]
plot(t_test,V_optimized,'LineWidth',1.5); %[output:27ddd3b7]
grid on; %[output:27ddd3b7]
xlabel('Time (s)'); %[output:27ddd3b7]
ylabel('Motor Voltage (V)'); %[output:27ddd3b7]
legend('Initial','Optimized'); %[output:27ddd3b7]

% Display peak measurements
fprintf('\nINITIAL VS OPTIMIZED PD\n'); %[output:978aab63]
fprintf('Initial peak arm angle = %.3f deg\n', ... %[output:group:8f4aa35e] %[output:82b3db4d]
    max(abs(arm_initial))); %[output:group:8f4aa35e] %[output:82b3db4d]
fprintf('Optimized peak arm angle = %.3f deg\n', ... %[output:group:1f4fbc04] %[output:61149e9b]
    max(abs(arm_opt))); %[output:group:1f4fbc04] %[output:61149e9b]

fprintf('Initial peak voltage = %.3f V\n', ... %[output:group:4833303c] %[output:9cf701e8]
    max(abs(V_initial))); %[output:group:4833303c] %[output:9cf701e8]
fprintf('Optimized peak voltage = %.3f V\n', ... %[output:group:5518f19a] %[output:5df7d8c4]
    max(abs(V_optimized))); %[output:group:5518f19a] %[output:5df7d8c4]

fprintf('Initial RMS voltage = %.3f V\n', ... %[output:group:461cb4e5] %[output:15d00226]
    sqrt(mean(V_initial.^2))); %[output:group:461cb4e5] %[output:15d00226]
fprintf('Optimized RMS voltage = %.3f V\n', ... %[output:group:7c155519] %[output:99f1c228]
    sqrt(mean(V_optimized.^2))); %[output:group:7c155519] %[output:99f1c228]
%[text] Compare Settling Times
% Evaluation tolerance bands (degrees)
tol_pend = 0.5;
tol_arm = 1.0;

% Initial controller settling times
idx = find(abs(pend_initial) > tol_pend,1,'last');
if isempty(idx)
    Ts_pend_initial = 0;
elseif idx == length(t_test)
    Ts_pend_initial = NaN;
else
    Ts_pend_initial = t_test(idx+1);
end

idx = find(abs(arm_initial) > tol_arm,1,'last');
if isempty(idx)
    Ts_arm_initial = 0;
elseif idx == length(t_test)
    Ts_arm_initial = NaN;
else
    Ts_arm_initial = t_test(idx+1);
end

% Optimized controller settling times
idx = find(abs(pend_opt) > tol_pend,1,'last');
if isempty(idx)
    Ts_pend_opt = 0;
elseif idx == length(t_test)
    Ts_pend_opt = NaN;
else
    Ts_pend_opt = t_test(idx+1);
end

idx = find(abs(arm_opt) > tol_arm,1,'last');
if isempty(idx)
    Ts_arm_opt = 0;
elseif idx == length(t_test)
    Ts_arm_opt = NaN;
else
    Ts_arm_opt = t_test(idx+1);
end

% Print comparison
fprintf('\nSETTLING TIME COMPARISON\n'); %[output:1e478642]
fprintf('Initial pendulum: %.3f s\n',Ts_pend_initial); %[output:3a20b0c8]
fprintf('Optimized pendulum: %.3f s\n',Ts_pend_opt); %[output:78c8e311]
fprintf('Initial arm: %.3f s\n',Ts_arm_initial); %[output:3b6dabbe]
fprintf('Optimized arm: %.3f s\n',Ts_arm_opt); %[output:80c0252e]
%[text] Adding Arm Integral Action
% Start from optimized PD gains
K_PD_final = K_opt;

% Small initial integral gain (trial value)
Ki0_trial = -0.1;

% Augmented system:
% xa = [theta0; theta0_dot; theta1; theta1_dot; z]
% z_dot = theta0

C_arm_int = [1 0 0 0];

% Augmented closed-loop matrix
Acl_PID_trial = [
    A_v - B_v*K_PD_final, -B_v*Ki0_trial;
    C_arm_int, 0
    ];

% Calculate closed-loop eigenvalues
poles_PID_trial = eig(Acl_PID_trial);

disp('PID trial closed-loop eigenvalues:'); %[output:8a9e5347]
disp(poles_PID_trial); %[output:3d68c2d9]

% Stability check
if all(real(poles_PID_trial) < 0) %[output:group:333bab95]
    disp('Augmented PID trial is stable'); %[output:44dbd527]
else
    disp('Augmented PID trial is unstable');
end %[output:group:333bab95]
%[text] Investigating Integral Gain
% Candidate integral gains
Ki_values = [-0.1 -0.5 -1 -2 -5 -10];

% Store results
results = zeros(length(Ki_values),3);

for i = 1:length(Ki_values)

    Ki_test = Ki_values(i);

    % Augmented closed-loop matrix
    Acl_test = [
        A_v - B_v*K_opt, -B_v*Ki_test;
        C_arm_int, 0
        ];

    % Closed-loop eigenvalues
    poles_test = eig(Acl_test);

    % Largest real part (closest to instability)
    max_real = max(real(poles_test));

    % Stability check
    stable = all(real(poles_test) < 0);

    % Store results
    results(i,:) = [Ki_test max_real stable];

end

% Display table
results_table = array2table(results, ...
    'VariableNames', ...
    {'Ki','LargestRealPole','Stable'});

disp(results_table); %[output:84f74e42]
%[text] Compare Integral Gain Responses

%% STEP 18 - Compare Integral Gain Responses

% Integral gains to compare
Ki_test_values = [-0.5 -2 -5 -10];

% Initial condition (5 physical states)
x0_PID = [0; 0; deg2rad(5); 0; 0];

% Simulation time
t_PID = (0:0.001:5)';

figure; %[output:621a2e69]

for i = 1:length(Ki_test_values)

    Ki = Ki_test_values(i);

    % Augmented closed-loop model
    Acl_PID = [
        A_v - B_v*K_opt, -B_v*Ki;
        C_arm_int, 0
        ];

    % Output all five states
    sys_PID = ss(Acl_PID,zeros(5,1), ...
        eye(5),zeros(5,1));

    % Simulate response
    [x_PID,~] = initial(sys_PID,x0_PID,t_PID);

    % Extract angles
    theta0_PID = rad2deg(x_PID(:,1));
    theta1_PID = rad2deg(x_PID(:,3));

    % Calculate commanded motor voltage
    V_PID = -x_PID(:,1:4)*K_opt' ...
        -Ki*x_PID(:,5);

    % Plot pendulum response
    subplot(3,1,1); %[output:621a2e69]
    plot(t_PID,theta1_PID,'LineWidth',1.3);
    hold on;
    grid on;
    ylabel('Pendulum (deg)');
    title('Effect of Arm Integral Gain');

    % Plot arm response
    subplot(3,1,2);
    plot(t_PID,theta0_PID,'LineWidth',1.3);
    hold on;
    grid on;
    ylabel('Arm (deg)');

    % Plot voltage response
    subplot(3,1,3);
    plot(t_PID,V_PID,'LineWidth',1.3);
    hold on;
    grid on;
    ylabel('Motor Voltage (V)');
    xlabel('Time (s)');

end

% Add legends
labels = string(Ki_test_values);

for k = 1:3 %[output:group:0f868143]
    subplot(3,1,k); %[output:621a2e69]
    legend("Ki = " + labels,'Location','best');
end %[output:group:0f868143]
%[text] Integral Gain Performance Comparison

%% STEP 19 - Integral Gain Performance Comparison

Ki_candidates = [-0.5 -2 -5 -10];

% Simulation settings
t_eval = (0:0.001:5)';
x0_eval = [0; 0; deg2rad(5); 0; 0];

% Settling tolerance bands
tol_pend = 0.5; % degrees
tol_arm = 1.0;  % degrees

% Results:
% Ki, PendTs, ArmTs, PeakArm, PeakV, RMSV
metrics = zeros(length(Ki_candidates),6);

for i = 1:length(Ki_candidates)

    Ki = Ki_candidates(i);

    Acl = [
        A_v - B_v*K_opt, -B_v*Ki;
        C_arm_int, 0
        ];

    sys_test = ss(Acl,zeros(5,1), ...
        eye(5),zeros(5,1));

    [x,t_out] = initial(sys_test,x0_eval,t_eval);

    pend = rad2deg(x(:,3));
    arm = rad2deg(x(:,1));

    V = -x(:,1:4)*K_opt' - Ki*x(:,5);

    % Settling time: last sample outside tolerance
    idx_p = find(abs(pend)>tol_pend,1,'last');
    idx_a = find(abs(arm)>tol_arm,1,'last');

    if isempty(idx_p)
        Ts_p = 0;
    elseif idx_p == length(t_out)
        Ts_p = NaN;
    else
        Ts_p = t_out(idx_p+1);
    end

    if isempty(idx_a)
        Ts_a = 0;
    elseif idx_a == length(t_out)
        Ts_a = NaN;
    else
        Ts_a = t_out(idx_a+1);
    end

    metrics(i,:) = [ ...
        Ki,Ts_p,Ts_a, ...
        max(abs(arm)), ...
        max(abs(V)), ...
        sqrt(mean(V.^2)) ...
        ];

end

results_PID = array2table(metrics, ...
    'VariableNames', ...
    {'Ki','PendTs','ArmTs','PeakArmDeg', ...
    'PeakVoltage','RMSVoltage'});

disp(results_PID); %[output:800b1c1c]
%[text] `PD vs PID Constant Disturbance Test`
% Selected integral gain
Ki0 = -2;

% Constant disturbance torque
tau_d = 0.001;  % N.m

% Simulation time
t_dist = (0:0.001:10)';

% Disturbance starts at t = 1 second
disturbance = tau_d * double(t_dist >= 1);

% Initial states at equilibrium
x0_PD_dist = zeros(4,1);
x0_PID_dist = zeros(5,1);

% PD controller with torque disturbance input
Acl_PD_dist = A_v - B_v*K_opt;

sys_PD_dist = ss(Acl_PD_dist,B,eye(4),zeros(4,1));

[x_PD_dist,~] = lsim( ...
    sys_PD_dist,disturbance,t_dist,x0_PD_dist);

% PID controller with integral state
Acl_PID_dist = [
    A_v - B_v*K_opt, -B_v*Ki0;
    C_arm_int, 0
    ];

B_PID_dist = [B;0];

sys_PID_dist = ss(Acl_PID_dist,B_PID_dist, ...
    eye(5),zeros(5,1));

[x_PID_dist,~] = lsim( ...
    sys_PID_dist,disturbance,t_dist,x0_PID_dist);

% Extract angles in degrees
arm_PD_dist = rad2deg(x_PD_dist(:,1));
arm_PID_dist = rad2deg(x_PID_dist(:,1));

pend_PD_dist = rad2deg(x_PD_dist(:,3));
pend_PID_dist = rad2deg(x_PID_dist(:,3));

% Controller voltages
V_PD_dist = -x_PD_dist*K_opt';

V_PID_dist = -x_PID_dist(:,1:4)*K_opt' ...
    -Ki0*x_PID_dist(:,5);

% Plot comparison
figure; %[output:9fef532a]

subplot(3,1,1); %[output:9fef532a]
plot(t_dist,arm_PD_dist,'--','LineWidth',1.5); %[output:9fef532a]
hold on; %[output:9fef532a]
plot(t_dist,arm_PID_dist,'LineWidth',1.5); %[output:9fef532a]
grid on; %[output:9fef532a]
ylabel('Arm (deg)'); %[output:9fef532a]
title('Constant Disturbance Rejection'); %[output:9fef532a]
legend('PD','PID'); %[output:9fef532a]

subplot(3,1,2); %[output:9fef532a]
plot(t_dist,pend_PD_dist,'--','LineWidth',1.5); %[output:9fef532a]
hold on; %[output:9fef532a]
plot(t_dist,pend_PID_dist,'LineWidth',1.5); %[output:9fef532a]
grid on; %[output:9fef532a]
ylabel('Pendulum (deg)'); %[output:9fef532a]
legend('PD','PID'); %[output:9fef532a]

subplot(3,1,3); %[output:9fef532a]
plot(t_dist,V_PD_dist,'--','LineWidth',1.5); %[output:9fef532a]
hold on; %[output:9fef532a]
plot(t_dist,V_PID_dist,'LineWidth',1.5); %[output:9fef532a]
grid on; %[output:9fef532a]
xlabel('Time (s)'); %[output:9fef532a]
ylabel('Voltage (V)'); %[output:9fef532a]
legend('PD','PID'); %[output:9fef532a]

% Final errors
fprintf('\nDISTURBANCE REJECTION RESULTS\n'); %[output:3b80196c]
fprintf('PD final arm angle = %.4f deg\n',arm_PD_dist(end)); %[output:45a71a01]
fprintf('PID final arm angle = %.4f deg\n',arm_PID_dist(end)); %[output:3e05b04f]

fprintf('PD final pendulum angle = %.4f deg\n',pend_PD_dist(end)); %[output:2cc9fa4d]
fprintf('PID final pendulum angle = %.4f deg\n',pend_PID_dist(end)); %[output:741711e9]

fprintf('PD peak voltage = %.3f V\n',max(abs(V_PD_dist))); %[output:9c423283]
fprintf('PID peak voltage = %.3f V\n',max(abs(V_PID_dist))); %[output:2802235a]
%[text] Kong Term Disturbance Rejection
% Extend simulation duration
t_long = (0:0.01:30)';

% Same constant disturbance starting at 1 second
dist_long = tau_d * double(t_long >= 1);

% Simulate PD
[x_PD_long,~] = lsim( ...
    sys_PD_dist,dist_long,t_long,zeros(4,1));

% Simulate PID
[x_PID_long,~] = lsim( ...
    sys_PID_dist,dist_long,t_long,zeros(5,1));

% Extract arm angles
arm_PD_long = rad2deg(x_PD_long(:,1));
arm_PID_long = rad2deg(x_PID_long(:,1));

% Plot
figure; %[output:6561e87f]
plot(t_long,arm_PD_long,'--','LineWidth',1.5); %[output:6561e87f]
hold on; %[output:6561e87f]
plot(t_long,arm_PID_long,'LineWidth',1.5); %[output:6561e87f]

grid on; %[output:6561e87f]
xlabel('Time (s)'); %[output:6561e87f]
ylabel('Arm Angle (deg)'); %[output:6561e87f]
title('Long-Term Constant Disturbance Rejection'); %[output:6561e87f]
legend('PD','PID'); %[output:6561e87f]

% Print final errors
fprintf('\nLONG-TERM DISTURBANCE RESULTS\n'); %[output:2b46cb18]
fprintf('PD arm angle at 30 s = %.5f deg\n',arm_PD_long(end)); %[output:364614e2]
fprintf('PID arm angle at 30 s = %.5f deg\n',arm_PID_long(end)); %[output:7919b1ba]
%[text] Joint PID Gain Optimisation

%% STEP 22 - Joint PID Gain Optimization

% Starting gains from previous results
K5_initial = [K_opt, -2];

% Updated cost function with 1.2 s settling-time target
cost_PID5 = @(K) pid5_cost(K,A_v,B_v,B);

% Evaluate starting cost
J5_initial = cost_PID5(K5_initial);

fprintf('\nInitial five-gain cost = %.6f\n',J5_initial); %[output:4b6eb514]

% Optimization settings
options5 = optimset( ...
    'Display','iter', ...
    'MaxIter',500, ...
    'MaxFunEvals',2000, ...
    'TolX',1e-5, ...
    'TolFun',1e-7);

% Optimize all five gains
[K5_opt,J5_opt,exitflag5] = fminsearch( ... %[output:group:07f6be32] %[output:111e8b76]
    cost_PID5,K5_initial,options5); %[output:group:07f6be32] %[output:111e8b76]

% Display optimized gains
disp('Optimized PID/PD gains:'); %[output:36803b6a]
disp(K5_opt); %[output:127318fb]

fprintf('Initial cost = %.6f\n',J5_initial); %[output:67f0a7b6]
fprintf('Optimized cost = %.6f\n',J5_opt); %[output:000292fb]
fprintf('Exit flag = %d\n',exitflag5); %[output:31a07495]

% Construct optimized closed-loop matrix
K_PD_new = K5_opt(1:4);
Ki_new = K5_opt(5);

Acl_PID_new = [
    A_v - B_v*K_PD_new, -B_v*Ki_new;
    C_arm_int, 0
    ];

% Verify stability
poles_PID_new = eig(Acl_PID_new);

disp('Optimized PID closed-loop poles:'); %[output:8889db10]
disp(poles_PID_new); %[output:6270e0b6]

if all(real(poles_PID_new)<0) %[output:group:3adfb6a8]
    disp('Optimized PID/PD is stable'); %[output:5ebe41b0]
else
    disp('Optimized PID/PD is unstable');
end %[output:group:3adfb6a8]


%[text] Final Optimised PID Validation

%% STEP 23 - Final Optimized PID Validation

% Final optimized gains
K_final = K5_opt(1:4);
Ki_final = K5_opt(5);

% Augmented closed-loop model
Acl_final = [
    A_v - B_v*K_final, -B_v*Ki_final;
    C_arm_int, 0
    ];

% State outputs
sys_final = ss(Acl_final,zeros(5,1), ...
    eye(5),zeros(5,1));

%% Test 1 - Initial pendulum displacement

t_final = (0:0.001:20)';
x0_final = [0;0;deg2rad(5);0;0];

[x_final,~] = initial(sys_final,x0_final,t_final);

% Extract angles
arm_final = rad2deg(x_final(:,1));
pend_final = rad2deg(x_final(:,3));

% Commanded motor voltage
V_final = -x_final(:,1:4)*K_final' ...
    -Ki_final*x_final(:,5);

%% Calculate performance

% Settling times (fixed tolerance bands)
tol_p = 0.5;
tol_a = 1.0;

idx_p = find(abs(pend_final)>tol_p,1,'last');
idx_a = find(abs(arm_final)>tol_a,1,'last');

if isempty(idx_p)
    Ts_p = 0;
elseif idx_p == length(t_final)
    Ts_p = NaN;
else
    Ts_p = t_final(idx_p+1);
end

if isempty(idx_a)
    Ts_a = 0;
elseif idx_a == length(t_final)
    Ts_a = NaN;
else
    Ts_a = t_final(idx_a+1);
end

fprintf('\nFINAL PID PERFORMANCE\n'); %[output:60b6a363]
fprintf('Pendulum settling time = %.3f s\n',Ts_p); %[output:44c0bd39]
fprintf('Arm settling time = %.3f s\n',Ts_a); %[output:08ee8e71]
fprintf('Peak arm angle = %.3f deg\n',max(abs(arm_final))); %[output:06c9f698]
fprintf('Peak voltage = %.3f V\n',max(abs(V_final))); %[output:6468bb0b]
fprintf('RMS voltage = %.3f V\n',sqrt(mean(V_final.^2))); %[output:482f4b45]

% Check voltage command against assumed supply limit
V_limit = 12;
fprintf('Voltage limit exceeded: %d\n', ... %[output:group:4ef48ab2] %[output:807c6a1c]
    any(abs(V_final)>V_limit)); %[output:group:4ef48ab2] %[output:807c6a1c]

%% Plot responses

figure; %[output:8e477350]

subplot(3,1,1); %[output:8e477350]
plot(t_final,pend_final,'LineWidth',1.5); %[output:8e477350]
grid on; %[output:8e477350]
ylabel('Pendulum (deg)'); %[output:8e477350]
title('Final Optimized PID - Linear Model'); %[output:8e477350]

subplot(3,1,2); %[output:8e477350]
plot(t_final,arm_final,'LineWidth',1.5); %[output:8e477350]
grid on; %[output:8e477350]
ylabel('Arm (deg)'); %[output:8e477350]

subplot(3,1,3); %[output:8e477350]
plot(t_final,V_final,'LineWidth',1.5); %[output:8e477350]
hold on; %[output:8e477350]
yline(V_limit,'r--'); %[output:8e477350]
yline(-V_limit,'r--'); %[output:8e477350]
grid on; %[output:8e477350]
ylabel('Voltage (V)'); %[output:8e477350]
xlabel('Time (s)'); %[output:8e477350]


%[appendix]{"version":"1.0"}
%---
%[metadata:view]
%   data: {"layout":"onright","rightPanelPercent":24.3}
%---
%[output:6c2e60ba]
%   data: {"dataType":"text","outputData":{"text":"DODO Pendulum Parameters Loaded Successfully.\n","truncated":false}}
%---
%[output:58adf99b]
%   data: {"dataType":"text","outputData":{"text":"Voltage-input state-space model:\n","truncated":false}}
%---
%[output:1d547944]
%   data: {"dataType":"text","outputData":{"text":"\nsys_voltage =\n \n  A = \n           x1      x2      x3      x4\n   x1       0       1       0       0\n   x2       0  -13.78  -74.35       0\n   x3       0       0       0       1\n   x4       0    12.3   221.5       0\n \n  B = \n           u1\n   x1       0\n   x2   33.02\n   x3       0\n   x4  -29.47\n \n  C = \n       x1  x2  x3  x4\n   y1   1   0   0   0\n   y2   0   0   1   0\n \n  D = \n       u1\n   y1   0\n   y2   0\n \nContinuous-time state-space model.\n<a href=\"matlab:disp(char([10 32 32 32 32 32 32 32 32 32 32 32 32 32 32 32 32 65 58 32 91 52 215 52 32 100 111 117 98 108 101 93 10 32 32 32 32 32 32 32 32 32 32 32 32 32 32 32 32 66 58 32 91 52 215 49 32 100 111 117 98 108 101 93 10 32 32 32 32 32 32 32 32 32 32 32 32 32 32 32 32 67 58 32 91 50 215 52 32 100 111 117 98 108 101 93 10 32 32 32 32 32 32 32 32 32 32 32 32 32 32 32 32 68 58 32 91 50 215 49 32 100 111 117 98 108 101 93 10 32 32 32 32 32 32 32 32 32 32 32 32 32 32 32 32 69 58 32 91 93 10 32 32 32 32 32 32 32 32 32 32 79 102 102 115 101 116 115 58 32 91 93 10 32 32 32 32 32 32 32 32 32 32 32 83 99 97 108 101 100 58 32 48 10 32 32 32 32 32 32 32 32 83 116 97 116 101 78 97 109 101 58 32 123 52 215 49 32 99 101 108 108 125 10 32 32 32 32 32 32 32 32 83 116 97 116 101 80 97 116 104 58 32 123 52 215 49 32 99 101 108 108 125 10 32 32 32 32 32 32 32 32 83 116 97 116 101 85 110 105 116 58 32 123 52 215 49 32 99 101 108 108 125 10 32 32 32 32 73 110 116 101 114 110 97 108 68 101 108 97 121 58 32 91 48 215 49 32 100 111 117 98 108 101 93 10 32 32 32 32 32 32 32 73 110 112 117 116 68 101 108 97 121 58 32 48 10 32 32 32 32 32 32 79 117 116 112 117 116 68 101 108 97 121 58 32 91 50 215 49 32 100 111 117 98 108 101 93 10 32 32 32 32 32 32 32 32 73 110 112 117 116 78 97 109 101 58 32 123 39 39 125 10 32 32 32 32 32 32 32 32 73 110 112 117 116 85 110 105 116 58 32 123 39 39 125 10 32 32 32 32 32 32 32 73 110 112 117 116 71 114 111 117 112 58 32 91 49 215 49 32 115 116 114 117 99 116 93 10 32 32 32 32 32 32 32 79 117 116 112 117 116 78 97 109 101 58 32 123 50 215 49 32 99 101 108 108 125 10 32 32 32 32 32 32 32 79 117 116 112 117 116 85 110 105 116 58 32 123 50 215 49 32 99 101 108 108 125 10 32 32 32 32 32 32 79 117 116 112 117 116 71 114 111 117 112 58 32 91 49 215 49 32 115 116 114 117 99 116 93 10 32 32 32 32 32 32 32 32 32 32 32 32 78 111 116 101 115 58 32 91 48 215 49 32 115 116 114 105 110 103 93 10 32 32 32 32 32 32 32 32 32 85 115 101 114 68 97 116 97 58 32 91 93 10 32 32 32 32 32 32 32 32 32 32 32 32 32 78 97 109 101 58 32 39 39 10 32 32 32 32 32 32 32 32 32 32 32 32 32 32 32 84 115 58 32 48 10 32 32 32 32 32 32 32 32 32 84 105 109 101 85 110 105 116 58 32 39 115 101 99 111 110 100 115 39 10 32 32 32 32 32 83 97 109 112 108 105 110 103 71 114 105 100 58 32 91 49 215 49 32 115 116 114 117 99 116 93 10]))\">Model Properties<\/a>\n","truncated":false}}
%---
%[output:2d95db5e]
%   data: {"dataType":"text","outputData":{"text":"Open-loop eigenvalues:\n","truncated":false}}
%---
%[output:32d41935]
%   data: {"dataType":"text","outputData":{"text":"         0\n  -19.5182\n   -7.9845\n   13.7200\n\n","truncated":false}}
%---
%[output:370b8ebf]
%   data: {"dataType":"text","outputData":{"text":"Controllability rank:\n","truncated":false}}
%---
%[output:4327056a]
%   data: {"dataType":"text","outputData":{"text":"     4\n\n","truncated":false}}
%---
%[output:31964285]
%   data: {"dataType":"text","outputData":{"text":"Voltage-to-pendulum transfer function:\n","truncated":false}}
%---
%[output:7b11754e]
%   data: {"dataType":"text","outputData":{"text":"\nG_pendulum =\n \n        -29.47 s + 2.004e-14\n  --------------------------------\n  s^3 + 13.78 s^2 - 221.5 s - 2138\n \nContinuous-time transfer function.\n<a href=\"matlab:disp(char([10 32 32 32 32 32 32 32 78 117 109 101 114 97 116 111 114 58 32 123 91 48 32 48 32 45 50 57 46 52 55 48 49 32 50 46 48 48 52 51 101 45 49 52 93 125 10 32 32 32 32 32 68 101 110 111 109 105 110 97 116 111 114 58 32 123 91 49 32 49 51 46 55 56 50 56 32 45 50 50 49 46 52 57 51 50 32 45 50 46 49 51 56 50 101 43 48 51 93 125 10 32 32 32 32 32 32 32 32 86 97 114 105 97 98 108 101 58 32 39 115 39 10 32 32 32 32 32 32 32 32 32 73 79 68 101 108 97 121 58 32 48 10 32 32 32 32 32 32 73 110 112 117 116 68 101 108 97 121 58 32 48 10 32 32 32 32 32 79 117 116 112 117 116 68 101 108 97 121 58 32 48 10 32 32 32 32 32 32 32 73 110 112 117 116 78 97 109 101 58 32 123 39 39 125 10 32 32 32 32 32 32 32 73 110 112 117 116 85 110 105 116 58 32 123 39 39 125 10 32 32 32 32 32 32 73 110 112 117 116 71 114 111 117 112 58 32 91 49 215 49 32 115 116 114 117 99 116 93 10 32 32 32 32 32 32 79 117 116 112 117 116 78 97 109 101 58 32 123 39 39 125 10 32 32 32 32 32 32 79 117 116 112 117 116 85 110 105 116 58 32 123 39 39 125 10 32 32 32 32 32 79 117 116 112 117 116 71 114 111 117 112 58 32 91 49 215 49 32 115 116 114 117 99 116 93 10 32 32 32 32 32 32 32 32 32 32 32 78 111 116 101 115 58 32 91 48 215 49 32 115 116 114 105 110 103 93 10 32 32 32 32 32 32 32 32 85 115 101 114 68 97 116 97 58 32 91 93 10 32 32 32 32 32 32 32 32 32 32 32 32 78 97 109 101 58 32 39 39 10 32 32 32 32 32 32 32 32 32 32 32 32 32 32 84 115 58 32 48 10 32 32 32 32 32 32 32 32 84 105 109 101 85 110 105 116 58 32 39 115 101 99 111 110 100 115 39 10 32 32 32 32 83 97 109 112 108 105 110 103 71 114 105 100 58 32 91 49 215 49 32 115 116 114 117 99 116 93 10]))\">Model Properties<\/a>\n","truncated":false}}
%---
%[output:7adb49df]
%   data: {"dataType":"text","outputData":{"text":"Voltage-to-arm transfer function:\n","truncated":false}}
%---
%[output:2ce3a127]
%   data: {"dataType":"text","outputData":{"text":"\nG_arm =\n \n            33.02 s^2 - 5122\n  ------------------------------------\n  s^4 + 13.78 s^3 - 221.5 s^2 - 2138 s\n \nContinuous-time transfer function.\n<a href=\"matlab:disp(char([10 32 32 32 32 32 32 32 78 117 109 101 114 97 116 111 114 58 32 123 91 48 32 48 32 51 51 46 48 49 56 56 32 48 32 45 53 46 49 50 50 51 101 43 48 51 93 125 10 32 32 32 32 32 68 101 110 111 109 105 110 97 116 111 114 58 32 123 91 49 32 49 51 46 55 56 50 56 32 45 50 50 49 46 52 57 51 50 32 45 50 46 49 51 56 50 101 43 48 51 32 48 93 125 10 32 32 32 32 32 32 32 32 86 97 114 105 97 98 108 101 58 32 39 115 39 10 32 32 32 32 32 32 32 32 32 73 79 68 101 108 97 121 58 32 48 10 32 32 32 32 32 32 73 110 112 117 116 68 101 108 97 121 58 32 48 10 32 32 32 32 32 79 117 116 112 117 116 68 101 108 97 121 58 32 48 10 32 32 32 32 32 32 32 73 110 112 117 116 78 97 109 101 58 32 123 39 39 125 10 32 32 32 32 32 32 32 73 110 112 117 116 85 110 105 116 58 32 123 39 39 125 10 32 32 32 32 32 32 73 110 112 117 116 71 114 111 117 112 58 32 91 49 215 49 32 115 116 114 117 99 116 93 10 32 32 32 32 32 32 79 117 116 112 117 116 78 97 109 101 58 32 123 39 39 125 10 32 32 32 32 32 32 79 117 116 112 117 116 85 110 105 116 58 32 123 39 39 125 10 32 32 32 32 32 79 117 116 112 117 116 71 114 111 117 112 58 32 91 49 215 49 32 115 116 114 117 99 116 93 10 32 32 32 32 32 32 32 32 32 32 32 78 111 116 101 115 58 32 91 48 215 49 32 115 116 114 105 110 103 93 10 32 32 32 32 32 32 32 32 85 115 101 114 68 97 116 97 58 32 91 93 10 32 32 32 32 32 32 32 32 32 32 32 32 78 97 109 101 58 32 39 39 10 32 32 32 32 32 32 32 32 32 32 32 32 32 32 84 115 58 32 48 10 32 32 32 32 32 32 32 32 84 105 109 101 85 110 105 116 58 32 39 115 101 99 111 110 100 115 39 10 32 32 32 32 83 97 109 112 108 105 110 103 71 114 105 100 58 32 91 49 215 49 32 115 116 114 117 99 116 93 10]))\">Model Properties<\/a>\n","truncated":false}}
%---
%[output:8597c95f]
%   data: {"dataType":"text","outputData":{"text":"Pendulum plant poles:\n","truncated":false}}
%---
%[output:633c3ba4]
%   data: {"dataType":"text","outputData":{"text":"   13.7200\n  -19.5182\n   -7.9845\n\n","truncated":false}}
%---
%[output:38434c76]
%   data: {"dataType":"text","outputData":{"text":"Pendulum plant zeros:\n","truncated":false}}
%---
%[output:00c39dda]
%   data: {"dataType":"text","outputData":{"text":"   6.8010e-16\n\n","truncated":false}}
%---
%[output:645d0816]
%   data: {"dataType":"text","outputData":{"text":"Pendulum numerator coefficients:\n","truncated":false}}
%---
%[output:467fa9d4]
%   data: {"dataType":"text","outputData":{"text":"         0         0  -29.4701    0.0000\n\n","truncated":false}}
%---
%[output:7bc5feff]
%   data: {"dataType":"text","outputData":{"text":"Pendulum denominator coefficients:\n","truncated":false}}
%---
%[output:3242b296]
%   data: {"dataType":"text","outputData":{"text":"   1.0e+03 *\n\n    0.0010    0.0138   -0.2215   -2.1382\n\n","truncated":false}}
%---
%[output:7e503f40]
%   data: {"dataType":"text","outputData":{"text":"PID characteristic polynomial:\n","truncated":false}}
%---
%[output:8cb694f6]
%   data: {"dataType":"symbolic","outputData":{"name":"","value":"-316912650057057350374175801344\\,s^4 +{\\left(9339462463804501280736914964480\\,\\mathrm{Kd}-4367928158300552316538754957312\\right)}\\,s^3 +{\\left(9339462463804501280736914964480\\,\\mathrm{Kp}-6351771682880707\\,\\mathrm{Kd}+70193991463802742337978341785600\\right)}\\,s^2 +{\\left(9339462463804501280736914964480\\,\\mathrm{Ki}-6351771682880707\\,\\mathrm{Kp}+677608245906113196610133350678528\\right)}\\,s-6351771682880707\\,\\mathrm{Ki}"}}
%---
%[output:798ca140]
%   data: {"dataType":"text","outputData":{"text":"Routh-Hurwitz stability conditions:\n","truncated":false}}
%---
%[output:46252461]
%   data: {"dataType":"text","outputData":{"text":"Condition 1: a2 > 0\n","truncated":false}}
%---
%[output:3fec83fc]
%   data: {"dataType":"symbolic","outputData":{"name":"","value":"-\\frac{1569}{2947}"}}
%---
%[output:79e8d14e]
%   data: {"dataType":"text","outputData":{"text":"Condition 2: a1 > 0\n","truncated":false}}
%---
%[output:0be06e12]
%   data: {"dataType":"symbolic","outputData":{"name":"","value":"-\\frac{25097}{2947}"}}
%---
%[output:09938c4d]
%   data: {"dataType":"text","outputData":{"text":"Condition 3: a0 > 0\n","truncated":false}}
%---
%[output:774bc8d9]
%   data: {"dataType":"symbolic","outputData":{"name":"","value":"-\\frac{216747}{2947}"}}
%---
%[output:603c78f5]
%   data: {"dataType":"text","outputData":{"text":"Condition 4: a2*a1 > a0\n","truncated":false}}
%---
%[output:179d967f]
%   data: {"dataType":"symbolic","outputData":{"name":"","value":"\\frac{1305521\\,\\mathrm{Kd}}{200}+\\frac{2947\\,\\mathrm{Ki}}{100}-\\frac{2030483\\,\\mathrm{Kp}}{5000}+\\frac{8684809\\,\\mathrm{Kd}\\,\\mathrm{Kp}}{10000}-\\frac{91427}{100}"}}
%---
%[output:97cea0cd]
%   data: {"dataType":"text","outputData":{"text":"Full-system PID characteristic polynomial:\n","truncated":false}}
%---
%[output:639f0ea8]
%   data: {"dataType":"symbolic","outputData":{"name":"","value":"s^5 +{\\left(\\frac{1939749764501533}{140737488355328}-\\frac{1036888626493815\\,\\mathrm{Kd}}{35184372088832}\\right)}\\,s^4 +{\\left(-\\frac{2988781728675\\,\\mathrm{Kd}}{309485009821345068724781056}-\\frac{1036888626493815\\,\\mathrm{Kp}}{35184372088832}-\\frac{3896549275672773}{17592186044416}\\right)}\\,s^3 +{\\left(-\\frac{1036888626493815\\,\\mathrm{Ki}}{35184372088832}-\\frac{2988781728675\\,\\mathrm{Kp}}{309485009821345068724781056}-\\frac{21175257684566032660343990762091}{9903520314283042199192993792}\\right)}\\,s^2 +{\\left(-\\frac{2988781728675\\,\\mathrm{Ki}}{309485009821345068724781056}\\right)}\\,s"}}
%---
%[output:28a57a19]
%   data: {"dataType":"text","outputData":{"text":"Characteristic polynomial evaluated at s = 0:\n","truncated":false}}
%---
%[output:0aa937d0]
%   data: {"dataType":"symbolic","outputData":{"name":"","value":"0"}}
%---
%[output:7e95c4f9]
%   data: {"dataType":"text","outputData":{"text":"Augmented PID characteristic polynomial:\n","truncated":false}}
%---
%[output:84e5b48a]
%   data: {"dataType":"symbolic","outputData":{"name":"","value":"s^5 +{\\left(\\frac{1939749764501533}{140737488355328}-\\frac{1036888626493815\\,{\\textrm{Kd}}_1 }{35184372088832}\\right)}\\,s^4 +{\\left(\\frac{1161745281956843\\,{\\textrm{Kp}}_0 }{35184372088832}-\\frac{2988781728675\\,{\\textrm{Kd}}_1 }{309485009821345068724781056}-\\frac{1036888626493815\\,{\\textrm{Kp}}_1 }{35184372088832}-\\frac{3896549275672773}{17592186044416}\\right)}\\,s^3 +{\\left(-\\frac{1036888626493815\\,{\\textrm{Ki}}_1 }{35184372088832}-\\frac{2988781728675\\,{\\textrm{Kp}}_1 }{309485009821345068724781056}-\\frac{21175257684566032660343990762091}{9903520314283042199192993792}\\right)}\\,s^2 +{\\left(-\\frac{2988781728675\\,{\\textrm{Ki}}_1 }{309485009821345068724781056}-\\frac{12682180021084637194474607405661\\,{\\textrm{Kp}}_0 }{2475880078570760549798248448}\\right)}\\,s"}}
%---
%[output:7b42cb3c]
%   data: {"dataType":"text","outputData":{"text":"Characteristic polynomial evaluated at s = 0:\n","truncated":false}}
%---
%[output:7cc63476]
%   data: {"dataType":"symbolic","outputData":{"name":"","value":"0"}}
%---
%[output:083d4379]
%   data: {"dataType":"text","outputData":{"text":"New characteristic polynomial at s = 0:\n","truncated":false}}
%---
%[output:206f22ab]
%   data: {"dataType":"symbolic","outputData":{"name":"","value":"-5122.29\\,{\\textrm{Ki}}_0"}}
%---
%[output:0caac402]
%   data: {"dataType":"text","outputData":{"text":"Augmented system controllability rank = 5\n","truncated":false}}
%---
%[output:4a37b132]
%   data: {"dataType":"text","outputData":{"text":"Number of augmented states = 5\n","truncated":false}}
%---
%[output:19667a29]
%   data: {"dataType":"text","outputData":{"text":"Augmented system is fully controllable\n","truncated":false}}
%---
%[output:77e145c0]
%   data: {"dataType":"text","outputData":{"text":"Initial PD closed-loop eigenvalues:\n","truncated":false}}
%---
%[output:2b299bc2]
%   data: {"dataType":"text","outputData":{"text":" -23.6157 +11.1058i\n -23.6157 -11.1058i\n  -5.6486 +13.9188i\n  -5.6486 -13.9188i\n\n","truncated":false}}
%---
%[output:55b4fc92]
%   data: {"dataType":"text","outputData":{"text":"PD controller is stable\n","truncated":false}}
%---
%[output:876778c1]
%   data: {"dataType":"image","outputData":{"dataUri":"data:image\/png;base64,iVBORw0KGgoAAAANSUhEUgAAAKEAAABgCAYAAAB15RKnAAAAAXNSR0IArs4c6QAADkBJREFUeF7tXXtQVccZ\/w7SqTotKmBGEBGHWGPSohQUq81U27STpqKYCVVIW7RmtMWRmoCCWjMaI6KIHbVmdEbHx7SCBEsVJ1anPpMKiiY+pmkCOkUUNBrxERVrhdt+i3tdDns4e86593Luubt\/3XvPnj3f\/vZ3v7OPb3+r1NTUuKZNmwaNjY3AS8nJyVBQUAA9evTgXl+xYgVs3LiRe23mzJmQm5sLTU1NMH36dJJn8+bNEBoaClr30eedPXsW0tPTueXu2LEDRo0aBTt37oT58+d3yEOfq3Udb1i+fDlMnjy5w73UVnw+L9Gy9exHvPTyNDc3E1x4zxo2bJgbK9YOHpZ4nbWb2lhVVcXFkGK8Z88eLn6RkZGwZcsWCAsL07UP65mXlwcVFRWa7VBbWwvIsYSEBDeX2HoonZFQq6HUT+NVlhKFBYglIX5Wk4SCR8unxrN\/ELVNemWw1xH84cOHw9KlSy2TUMR+vTxsQ+CfNScnhzgDLQJ2hiVeY9uB4q9uG7VT6aztjNin\/sOx7aRLQpfL5eL+5Tk\/4j9XzXo1cUTLkvmeei\/1n9Mu2Gh5XU\/bpwwaNMjV2T9P\/SrIzs6GBQsWwODBgz1tS8CV56tGNgusr+xTjHhCdKv5+flQVFRE+nUyWUPAV41s1kpf2WeIhNh\/wHc\/HVyYrZy8TyLAImCIhOpBgNZr\/MqVKxLlAEMgKirKdI0NkRC9II7e6JSN+jtagQSMW10LIQdyIejBl6YNkzf6FwJJSUlQWFgIZshoaGCihgX7iPPmzYOVK1e6Byr4yn6ltBl+HXsHXkvo519ISmtNIXDixAlYs2YNHDt2zBwJjQxMeCRUD1QoCdNG9IP1aUNNVUre5F8I0LlGr5OQzhGOHj2arDTQ7zi7jhOtNFESjontDRWz4tuhGfrWYfK9afU4\/0JZWtspAj4jIVqhnqzmLelREkaHdoczv\/+e23hKQPqDJKJzmO1TEiJs7AiZt6xHSaj2eGoSjv1WH\/jLb4Y7pyUCuCaWSWhkxYQdiCDm6kEJ\/sYjYfL6T+AfF28Deseq3CSIzD0qX8sOIq1lEhoZmKAXPH78eLspmpiYmHbRKCwJ8XWMxKNeMPMHA+Ddic+6v\/9yVASs+flzDmqOwKyKZRKOGTPGhWE7ImvBOC+IiQ5E1N\/VnlBNQtoPLD9zHaZv\/6emN6xvegjrj9TDp1fvAw5w8l4eFJit6ye1tkzCmzdvupYsWULmefQSko71fOgZ6+rquKNjLOtU3gjiCZ+Z9yEp+vrKF92PoL+lxoe3m8qhv+vZIq\/bD4Fzbw02N09opE9olIQVGVFw\/1ErTCluhMiQYMDvNH124xG8XtIWSPvm9\/vAznNfQePdx+7rmD\/im8FwuuGh\/dCWFnERME3CqVOnukRDs4y+jqty4uF379fCiUv3yGv1\/entJ69TN\/+LDFjYRAYvOe3nF2Wb2xuB3bt3kwht05PVlZWVruLi4k5D+CkE6tev2jPy+oTD360kt2f\/OAYW\/rRj3+6PRy7Dpo\/aAh7YeUV7wy6tYxGw3CccOnSoKzo6GjAcXC9GUHSKZvzWy9DaMxze\/NFA+MPBS8ReOTntXOJaJuG4ceNcN27cgJMnT2puZmLhE5mspiTE9ePi6muShM7lH6mZZRImJCS4+vbtC\/v27dOFSmSPCRqUsurv8Ch6DOkH0j6f9IS68PptBsskxD4h9u3Ky8t1QcBwb709JmhQavYquJ80y12eeh1Z90Eyg18hYJmEJSUlLlwFEZknFNljggZNeSML7v6kbWIb0w+fC4WyGcP8ClhprDgClkkYExPjGjJkiNDARGSPCY+EOH8kk3MRwGh6FCowPUVjdO2YVTzg7TFBg+bOnQv7I2YQ1DHEH0P9ZXI2Ahjej1N9ZpLH95igEUhEudnJTHP47z24t8TM\/hKsseYeE7UEByvrQaHi7THxXxil5V2FgGJk2U5tpMhApasqJp\/rPwgoost2ontM\/Kfq0lK7IEBIKKqqILLHxC4Vk3b4DwJKQUGBi93QbsV0Vh6M14e0Ura8154I8PQcRSUFaY0UI5HVncHAziHW1NRIzRp7csbjVnliXKBoRVbTV29aWhpRRaVJK4CBjTXUutfjCMgCuxwBdD6ioYBaxnI9Idv3Y1+rWqFcOD+E4pl0Y\/yFCxeIJ0R52PHjx3c5UNIA7yGwd+9eOH36NKxdu1YoCotnSYd5Qlbatb6+nuwfoZ5Qa7fdhAkTCAnRayIh2RUTfGjvv7bpVcvkXARwxQQ1afQ0zrkkTElJcbFEa2hoIPlQEBtFvdlrWuH9WVlZbhLivbiOeDtls\/t568e1wIA+3Z3bAgFeM\/SEGABz4MABWLduHailYfTg0ZyioaMeNQl5u+0oCfF1PHDgQEhZfRQeRY10Pzt56Ddg8UvherbI636KwLZt22D79u0kgAGXa0Wn\/Gh1DZFw2bJlUF1dDefOnSP3t7a2Qnx8PIlFpPtNkIQT3jsDj8OHQDdFgZYnuuyN+U91afwUa2m2BgLsRickodGBioKv4ylTpnQ404PnCXF\/8qFDh2DTpk1kszz7eqZTNJmZmZC26zbZY\/L6yAj488mrxHQZWe1cDtN4QjwXZdGiRcDjU2e1J56QnYKhmXkkxBHQrl27iOejB+Kwr2c6WU37g3sy42HCe5+QIqkag3ObInBrxp6FYuZIEc1QLh4Jy8rKYPHixbB161bo1auXkCAS1aGRJHQuSS1HVmsFtfJIiFM0OFAJCgoiiPbv3x+wP8BuFWUFkVAGJLGgmuStnJsAsX17OrclArhmp06dshZZjeH9vXv3hoMHD+ruOxYRTmdJiLIfM8uvEXkPOUJ2LkvZ0bGZwFbDa8fsst2cOXPg8OHDXOF0hBxHxHPKaqH04y\/btAmlvIcjmWhZBsTIHhP1st3s2bMhJCQENmzY4Paiarngmi8ewKgVJ+QI2ZH0a6uU1\/qEasxwPRmX5TDRDS24XIf9Qhyo0KQmIWoNUj0aOThxJhN9RkKEDyerjxw5AhcvXiRoxsbGwtixY2HhwoUdSEjV+zsjIV4rrr4KK\/bXue\/fkvECTBz2jDNby6G1skxCb+kT7s2Mg5ExvQjsVPiyOm8EDAx9uoY8t\/wibKvkH\/Zd8ds4SBrUdj+m\/L9dgupLd+HyrfZ6hXJN2h7MxuCFj\/PHm9pxZ3jLp6hSa1bIUcjIyCAIJW+7wh0hJ6xr84BTE3rB7NF9YNWxJig+e9ceqEorDCNgWiQTw\/vZw3A6e7KoSOar75RA6YLXIDExkRS35IM62PhR2\/IdXUOetPE8Ec\/kjZpzyv8NO56oeVF7MB96vRExIRDd5+twp7kF6m89hNrrD0Dv2HBFAd08hhGXN7gRaGjAfeYN5j1hVlaWSzT0RlQkUy0JwfYL6RqyPN3JOSy23CdMT0933bt3j6x86CVRkUw9ErLnmkh1Vj3U7X\/dIyTEcHzsWIokEZFMJCFuC2Bnz1E4Ez3iixEt8OHVbuRRUihJBHH757EsiJSfn+8qLS0VWrYTgYMKIvFIzUZbS6EkETT9J48lQaTExERXWFiYkDScKCRSEEkUKefksySIpBXU6hx4ZE3sjoCCSq14frFMEoGuQsDQZHVXGSmf62wENEloVIHB2TDJ2nkTAS4JjSow0BNCpSCSN5vKnmV7RBBJHU9oRoEB+5RSEMmeJPG2VR4RRFKT0IwCA649S0Ekbze3Pcv3iCCSkY1OWkfNsgoM6BWlIJI9CeMNqzwiiORJErKCSKLLgN4ARpbpewQsCSIZJSFWj4Z+0VcwTxCpsLCQhP7L5HwE0OFYEkTSiqzW2ndcV1fXjoQY5Eql4aggkpXTfZzfZM6rIRtFY0oQyYgnPH\/+PImWvnXrFkFSURRITU0lgxJWEOnVd3ZC1Z+Wk4BVmZyPgJqEhgWRjJAQvSP2+3BYjokVyGYFkSbvC5baM87nnruGlgWRjO47zs\/Ph6KiIq5aAyuItHfqABgd92wANUXgVtVrgkg8SEVP+XyltFl6wgDipOXIaiOekI2qRox5p3zSze8ohiT7hIHBRMuCSEZIaEQQaWLUV\/D2pO8ERisEeC0tCyIZIaEaa94pn9QTpsaHw5pUedh2IPDTp4JIPBKqByqUhFQGJBAaIdDr6LM+oegpn2pBpEBvoECov89IiGBSZS6q3h8XF0cUuvDME5pYkUwplh4IFPShNBzCKbr5HadoMEkSShKKIGBoj4nWsWLsRinWE6r1CFEwM7vsc2JXxax4EftkHj9AwKevY1FBJOoJ2blCFFBHBQZ1+tm3w2DLr553\/3y56SGsP9YAn3\/xgAt\/kKLAoPDu4Pq\/mlfdzYfQ2oqfAIKDFHj85DN7owIAQUEKtHCuibQvK6aEn\/H5tCwslz5fpCw2T3A3BR63tNn+tW4K\/PfJZ6PlkLozZXnSRrbuaCNCqIWjLaXhiLfLiILIkGC3NBz+NnJAd7hy5zGRipPJWQiYloYzMk+oFVnNSsuha0bdGTzRafJ3w+GFfj3h7Q\/qCdrs0WJIws+u3YdfbP20XUvQVRaUgdOSdKNCmVIg0x4ktiwNZ5SEWG11UKuahJOWlcN\/Br\/cDqHnQ5qh5I04e6AmrfAoApYFkYyQUESfkAoi7Y+Y4a6oFD\/yaJvbsjBLgkhGSCgyRYMISUEkW\/LEq0ZZEkQyQkKshZ4+oVdrKgt3JAKG5gkdiYCsVJcjIEnY5U0gDZAklBzocgQ8SkIpiNTl7elzA7wiiGS2FlIQySxy\/n2fVwSRzEIiBZHMIuff93lVEMkINFoBr6jIIKWIjSDpf3nVkVVmauCRPiFP1VW9zmzGOHmP\/RFgxwFobXJyMhQUFLQLdNarhSShHkLyuiYC1PnQY+nU30Wh+x8iawps+rpKkgAAAABJRU5ErkJggg==","height":77,"width":129}}
%---
%[output:7eacede9]
%   data: {"dataType":"text","outputData":{"text":"Initial pendulum angle = 5.000 deg\n","truncated":false}}
%---
%[output:7e512c8a]
%   data: {"dataType":"text","outputData":{"text":"Maximum arm angle = 12.098 deg\n","truncated":false}}
%---
%[output:564933fd]
%   data: {"dataType":"text","outputData":{"text":"Maximum voltage = 7.854 V\n","truncated":false}}
%---
%[output:6973d684]
%   data: {"dataType":"text","outputData":{"text":"\nPD PERFORMANCE RESULTS\n","truncated":false}}
%---
%[output:0d494a4c]
%   data: {"dataType":"text","outputData":{"text":"Pendulum settling time = 0.576 s\n","truncated":false}}
%---
%[output:8f716c0e]
%   data: {"dataType":"text","outputData":{"text":"Arm settling time = 0.578 s\n","truncated":false}}
%---
%[output:1967b62c]
%   data: {"dataType":"text","outputData":{"text":"Peak pendulum angle = 5.000 deg\n","truncated":false}}
%---
%[output:4110596f]
%   data: {"dataType":"text","outputData":{"text":"Peak arm angle = 12.098 deg\n","truncated":false}}
%---
%[output:8824c605]
%   data: {"dataType":"text","outputData":{"text":"Peak motor voltage = 7.854 V\n","truncated":false}}
%---
%[output:97e85bbc]
%   data: {"dataType":"text","outputData":{"text":"RMS motor voltage = 0.487 V\n","truncated":false}}
%---
%[output:38c6cb00]
%   data: {"dataType":"text","outputData":{"text":"Initial PD cost = 0.026248\n","truncated":false}}
%---
%[output:2fab97fa]
%   data: {"dataType":"text","outputData":{"text":" \n Iteration   Func-count         f(x)         Procedure\n     0            1        0.0262482         \n     1            5        0.0241239         initial simplex\n     2            7        0.0209702         expand\n     3            8        0.0209702         reflect\n     4           10        0.0191045         expand\n     5           12        0.0180642         expand\n     6           14        0.0155683         expand\n     7           15        0.0155683         reflect\n     8           16        0.0155683         reflect\n     9           17        0.0155683         reflect\n    10           18        0.0155683         reflect\n    11           20        0.0154996         contract outside\n    12           22         0.015455         reflect\n    13           24        0.0152974         contract inside\n    14           26        0.0151532         reflect\n    15           28        0.0151532         contract inside\n    16           30        0.0151532         contract outside\n    17           32        0.0150683         reflect\n    18           33        0.0150683         reflect\n    19           35        0.0149889         reflect\n    20           36        0.0149889         reflect\n    21           38        0.0149889         contract inside\n    22           40        0.0149083         reflect\n    23           42        0.0148853         reflect\n    24           44        0.0148853         contract outside\n    25           45        0.0148853         reflect\n    26           47        0.0146771         expand\n    27           48        0.0146771         reflect\n    28           49        0.0146771         reflect\n    29           50        0.0146771         reflect\n    30           52        0.0145768         reflect\n    31           54        0.0145768         contract inside\n    32           56        0.0145768         contract outside\n    33           58        0.0145763         reflect\n    34           59        0.0145763         reflect\n    35           60        0.0145763         reflect\n    36           61        0.0145763         reflect\n    37           63        0.0145721         contract inside\n    38           65        0.0145656         contract inside\n    39           67        0.0145653         contract inside\n    40           69        0.0145653         contract inside\n    41           71        0.0145651         contract inside\n    42           73        0.0145637         contract inside\n    43           75        0.0145627         contract inside\n    44           77        0.0145617         contract inside\n    45           78        0.0145617         reflect\n    46           80        0.0145617         contract outside\n    47           82        0.0145617         contract outside\n    48           84        0.0145617         contract inside\n    49           86        0.0145615         reflect\n    50           88        0.0145612         contract outside\n    51           90        0.0145608         reflect\n    52           91        0.0145608         reflect\n    53           93        0.0145608         contract inside\n    54           95        0.0145608         contract inside\n    55           96        0.0145608         reflect\n    56           98        0.0145608         reflect\n    57          100        0.0145603         reflect\n    58          102        0.0145603         contract inside\n    59          103        0.0145603         reflect\n    60          104        0.0145603         reflect\n    61          105        0.0145603         reflect\n    62          107        0.0145603         contract outside\n    63          109        0.0145603         contract inside\n    64          111        0.0145601         expand\n    65          112        0.0145601         reflect\n    66          113        0.0145601         reflect\n    67          114        0.0145601         reflect\n    68          116        0.0145601         contract inside\n    69          117        0.0145601         reflect\n    70          118        0.0145601         reflect\n    71          120        0.0145598         expand\n    72          122        0.0145598         contract inside\n    73          124        0.0145598         contract inside\n    74          126        0.0145598         expand\n    75          128        0.0145594         expand\n    76          129        0.0145594         reflect\n    77          131         0.014559         expand\n    78          133        0.0145585         expand\n    79          135        0.0145578         expand\n    80          137        0.0145571         expand\n    81          139        0.0145561         expand\n    82          141        0.0145538         expand\n    83          142        0.0145538         reflect\n    84          144        0.0145534         expand\n    85          146         0.014551         expand\n    86          148        0.0145507         reflect\n    87          149        0.0145507         reflect\n    88          151        0.0145507         contract inside\n    89          153        0.0145453         expand\n    90          154        0.0145453         reflect\n    91          155        0.0145453         reflect\n    92          156        0.0145453         reflect\n    93          158         0.014538         expand\n    94          159         0.014538         reflect\n    95          161        0.0145334         expand\n    96          162        0.0145334         reflect\n    97          164        0.0145217         expand\n    98          166        0.0145121         expand\n    99          167        0.0145121         reflect\n   100          169        0.0145075         expand\n   101          171         0.014496         expand\n   102          173         0.014491         reflect\n   103          174         0.014491         reflect\n   104          176         0.014491         contract inside\n   105          178          0.01449         reflect\n   106          180         0.014488         reflect\n   107          181         0.014488         reflect\n   108          183        0.0144747         expand\n   109          185        0.0144747         contract inside\n   110          186        0.0144747         reflect\n   111          187        0.0144747         reflect\n   112          189        0.0144718         reflect\n   113          191        0.0144681         reflect\n   114          193        0.0144681         contract inside\n   115          195        0.0144681         contract inside\n   116          196        0.0144681         reflect\n   117          198        0.0144681         contract inside\n   118          200        0.0144662         reflect\n   119          201        0.0144662         reflect\n   120          203        0.0144662         contract inside\n   121          205        0.0144662         contract inside\n   122          206        0.0144662         reflect\n   123          207        0.0144662         reflect\n   124          209        0.0144659         contract inside\n   125          211        0.0144659         contract outside\n   126          213        0.0144656         reflect\n   127          214        0.0144656         reflect\n   128          216        0.0144656         contract inside\n   129          218        0.0144652         reflect\n   130          219        0.0144652         reflect\n   131          221        0.0144652         contract inside\n   132          223        0.0144652         contract inside\n   133          224        0.0144652         reflect\n   134          225        0.0144652         reflect\n   135          227         0.014465         reflect\n   136          229        0.0144649         reflect\n   137          230        0.0144649         reflect\n   138          232        0.0144649         contract inside\n   139          233        0.0144649         reflect\n   140          235        0.0144649         contract inside\n   141          237        0.0144649         contract inside\n   142          239        0.0144649         reflect\n   143          240        0.0144649         reflect\n   144          241        0.0144649         reflect\n   145          243        0.0144649         contract outside\n   146          245        0.0144649         contract outside\n   147          247        0.0144649         contract inside\n   148          248        0.0144649         reflect\n   149          250        0.0144649         contract inside\n   150          252        0.0144649         contract inside\n   151          254        0.0144649         contract inside\n   152          256        0.0144649         contract inside\n   153          257        0.0144649         reflect\n   154          259        0.0144649         contract inside\n   155          261        0.0144649         contract inside\n   156          263        0.0144649         contract inside\n   157          265        0.0144649         contract inside\n   158          267        0.0144649         contract outside\n   159          269        0.0144649         reflect\n   160          271        0.0144649         contract inside\n   161          273        0.0144649         contract outside\n   162          275        0.0144649         contract inside\n   163          277        0.0144649         contract inside\n   164          279        0.0144649         contract inside\n   165          281        0.0144649         contract inside\n   166          283        0.0144649         contract outside\n   167          285        0.0144649         contract inside\n   168          287        0.0144649         contract inside\n   169          289        0.0144649         contract inside\n   170          291        0.0144649         contract outside\n   171          293        0.0144649         contract outside\n   172          295        0.0144649         contract inside\n   173          297        0.0144649         contract inside\n   174          299        0.0144649         contract outside\n   175          301        0.0144649         contract inside\n   176          302        0.0144649         reflect\n   177          304        0.0144649         reflect\n   178          306        0.0144649         contract outside\n   179          308        0.0144649         contract inside\n   180          310        0.0144649         contract outside\n   181          312        0.0144649         contract inside\n   182          314        0.0144649         contract inside\n   183          316        0.0144649         contract outside\n   184          317        0.0144649         reflect\n   185          318        0.0144649         reflect\n   186          320        0.0144649         contract inside\n   187          322        0.0144649         contract inside\n   188          323        0.0144649         reflect\n   189          325        0.0144649         contract inside\n   190          327        0.0144649         contract inside\n   191          329        0.0144649         contract inside\n   192          331        0.0144649         contract inside\n   193          333        0.0144649         contract inside\n   194          334        0.0144649         reflect\n   195          336        0.0144649         contract inside\n   196          338        0.0144649         contract inside\n   197          340        0.0144649         reflect\n   198          342        0.0144649         contract inside\n   199          344        0.0144649         contract inside\n   200          346        0.0144649         contract inside\n   201          348        0.0144649         reflect\n   202          350        0.0144649         contract inside\n   203          352        0.0144649         reflect\n   204          354        0.0144649         reflect\n   205          355        0.0144649         reflect\n   206          356        0.0144649         reflect\n   207          358        0.0144649         reflect\n   208          359        0.0144649         reflect\n   209          361        0.0144649         contract inside\n   210          363        0.0144649         reflect\n   211          365        0.0144649         reflect\n   212          367        0.0144649         reflect\n   213          369        0.0144649         contract inside\n   214          371        0.0144649         contract inside\n   215          372        0.0144649         reflect\n   216          373        0.0144649         reflect\n   217          375        0.0144649         contract inside\n   218          377        0.0144649         contract inside\n   219          379        0.0144649         contract inside\n   220          380        0.0144649         reflect\n   221          382        0.0144649         reflect\n   222          383        0.0144649         reflect\n   223          384        0.0144649         reflect\n   224          386        0.0144649         contract inside\n   225          392        0.0144649         shrink\n   226          393        0.0144649         reflect\n   227          395        0.0144649         contract inside\n   228          397        0.0144649         contract inside\n   229          403        0.0144649         shrink\n   230          405        0.0144649         contract outside\n   231          407        0.0144649         contract inside\n   232          409        0.0144649         contract inside\n   233          415        0.0144649         shrink\n   234          416        0.0144649         reflect\n   235          417        0.0144649         reflect\n   236          419        0.0144649         reflect\n   237          421        0.0144649         contract inside\n   238          427        0.0144649         shrink\n \nOptimization terminated:\n the current x satisfies the termination criteria using OPTIONS.TolX of 1.000000e-06 \n and F(X) satisfies the convergence criteria using OPTIONS.TolFun of 1.000000e-08 \n\n","truncated":false}}
%---
%[output:9b6e165d]
%   data: {"dataType":"text","outputData":{"text":"Optimized PD gains:\n","truncated":false}}
%---
%[output:316004b0]
%   data: {"dataType":"text","outputData":{"text":"   -9.9767   -3.2409  -75.5297   -5.3015\n\n","truncated":false}}
%---
%[output:5513eb23]
%   data: {"dataType":"text","outputData":{"text":"Initial cost = 0.026248\n","truncated":false}}
%---
%[output:397e8b28]
%   data: {"dataType":"text","outputData":{"text":"Optimized cost = 0.014465\n","truncated":false}}
%---
%[output:9c7db9bd]
%   data: {"dataType":"text","outputData":{"text":"Optimization exit flag = 1\n","truncated":false}}
%---
%[output:6878f77d]
%   data: {"dataType":"text","outputData":{"text":"Optimized closed-loop eigenvalues:\n","truncated":false}}
%---
%[output:1fc19afd]
%   data: {"dataType":"text","outputData":{"text":" -25.7259 +19.2089i\n -25.7259 -19.2089i\n  -5.7781 + 4.0237i\n  -5.7781 - 4.0237i\n\n","truncated":false}}
%---
%[output:234b967f]
%   data: {"dataType":"text","outputData":{"text":"Optimized controller is stable\n","truncated":false}}
%---
%[output:27ddd3b7]
%   data: {"dataType":"image","outputData":{"dataUri":"data:image\/png;base64,iVBORw0KGgoAAAANSUhEUgAAAKEAAABgCAYAAAB15RKnAAAAAXNSR0IArs4c6QAAD1lJREFUeF7tXWlsFMkVfkPQBpIsp7ycCyYsImbFJYO4dgUE+LFJQCRawhEp2GIRhDsxpzEILDDmMBFgAggjjizngjglAoRDROFGLPADiWODzBVEDPsDBYIQE31lvaHc7pqu7pkez0xX\/wHPVFdXvfrmVdWr730dCofDYbJcz58\/pzFjxtCzZ89o8+bN1LhxY\/E3rk2bNlGjRo3o1atXNHv2bLp69aqyzNKlS2nDhg3ivsGDB9PMmTNp0qRJkXpu375No0aNsj5e\/L1jxw7q2bMncR38t13hO3fuUG5uLj1+\/Fg8p7i4mOrWrRtp4+HDh6vdJpezfinXZ\/e8JUuW0PDhw4ntdP369WrFOnfuHLGVkx0qKipE+zMyMiL37N69m+bMmUP8LCd7cx2wgfVCHa1bt7a1NdsBfVCNxbhx42jWrFnV6mU7ZWdnR2xuZy\/ui+1AE1HITxBeuHAh0jEMyvLly2nGjBlVwCwPEDrbt29fcQ93XAeEqJDL8aDJHZafgc9lgKgMw4MuA7h58+biB9euXTtxG4MQ\/8cgTZ8+XfwQrPU72SERIMSPRm4HOwb+weJvazvHjh0rnIZfIGR72oLQzcCoGqiqI50+l0HIM0Q69S9RfQm1adMmrOMZ+Jefl5dH+fn5EW+QqIYm43MMCOMzKq48IdYARUVFVFJSItaFQb8MCOODAFcgxJoB6ysz9cTH+KaWSgu4AqF1l6Oaxh8+fGjsGzALtGzZ0nOPXYEQXhC7P95RWf9GKwDAN3\/8mH5382N6+qa254aZG1PLAj169BDRDy9gdLUxsZoFa0TE\/pYtWxbZqGDK\/qikF5X\/7Euq88u81LKkaa0nC1y8eJFWrVpFZ8+e9QZCuzihbkvsNioMwg\/75VDGxM26VZlyKWwBji\/6DkIO3vbu3VucFvDfCDjK0XQGYe2MTGr1l3+lsGlN03UtkDAQokHWUwS7oy8GIcr\/9JtqJ4K6\/TLlUsgCCQUh7CLvkO2OyAwIUwg9cWpqzCB0c2Iib0TQfuumBJ8xCP\/9pjY1X3CaMC3bXf+89z31adsgTmYw1STCAqqdb8wgdLMxgRc8d+5clRBNZmamWCPyhQa9W\/I5rfnRl4Rdk7nSxwKqMEzMIOzTp09YZoZEMxnigrh4I2L9mz3hkwX9Ke92MxE3atGiRfqMQoB7Ei0MEzMIKyoqwgsXLhRxHqcLoJM9Hzzj\/fv3q+2OGYRet+xO7TDfJ94CDLSvOz6gph+8tW3AB39+4C1O6GZNqAvCa\/mDaPn9DM\/By8Sb2DzRyQK+gjAnJyesS83SnY63TB5Cxyt+EggQgkmjQ2+TA\/sgsTIbSf6\/ipnEobGRI0cKtnlNXAzC48ePV\/N2Bw8eFCxwrzNf6Pz58+GdO3dGpWdzp63Tr9Uz8ppwwu+H0\/dvf+C5UTVhZK\/P1AWhXL9bSlwygdAOaDGvCbOyssKtWrUSOR1OHEHdEA3nKnj9ZXgFRE3cJ4MQIQzk3eAUiXNrmHnOwJs7d65IcUBOB1hIBQUFVFpaGuFoynFYpr9zvcngCX0BYf\/+\/cNIaLp06ZJIDnK6dILVQQchbAimEYCGvBNEH3DZTcHydIzEL5mvycufKVOmCHCnLQizs7PDyPI6evSoE\/5ss9esOSZysoz1V9Nl0XnHZ6DAtwW9HMvp1qVbH8rp1IkA+9qRWZH22XlCPl+Xv9MBoXUm4uVP2oMQa0L84vbv3+848Drrn2ggbPSn047PQIHnK\/s7ltOtS7c+lNOpc2T3po4gZI\/lFoSYieDx5Aw\/\/MjTHoS7du0K4xREJ06os6COBsKJO285ggsFZE+jukG3Lt36UE6nzs8+aUgAIl92ntArCE+cOFHlRCownjAzMzPcvn17rY2JTo5JNBBqITDFCvkFQuyIITiAkEwyeUJsYK1nyGDTYx\/gdSPqit6vk2OCBmH3h2Mer41KJRx6ASH6x4oW8u6YP+edM5LPjx07RvPnz6fCwsKk2Jioxgbnygj1eblcgVAnxwSN2LdvnwBiEEDoxeipeA\/PcCo+ALyjl\/wS2EKZY2LVY7HTgrHLMUGlsQYvU3GQ0r3Nfo5pyM2xndXQqo2Knw1O98FO1v75Oabax3a6OSbGEyYrjGJrl+8g1FVV0MkxMSCMbbCT9W5fQVhcXByWE9pjMYJVgs1sTGKxZnLdqwKhnUajXe5RtN6E3DCro1UkxxAPHDhAixYtCtTu2LqR05XMixbi0YGhzgGCTj0ow4ACc95KGVOBMB7PD6mY1Sr6kIrAIHMN4QFzcnICA0IMEBMVWEDTTiLFDgw6R6G6IIq1nBcQou+6VEBV+2w9obz2k0MzKioXU4344J5BaBddj9VQyXb\/69evBfNlyJAh1LVr10jz5M+zsrJEmQ4dOtCePXvo6dOnIlNx4MCB4vOTJ09SkyZNxOyxa9cuUVfDhg1p7dq11LFjRyorKxPfg3y8fv16unXrljihGD9+vEivQDlQxHAvbC5fOI5Fu65du0ZTp04VXw0YMECkZNSpU4e4nWgDPsfSDPXKfcE9fCpiHdMjR44IyejVq1drsbDsxq9anFDWIS4vLxeNZdesyraD0ZhqBEDyiUmyAca0xz8L4MQEp2TRtMCVnnDo0KFhGWiPHj0SZcHowNGS\/J2K3i+fbeJe\/EqxOO2+dwQh\/\/jdDD32jH8mMjX7aQF4QnhcUP\/XrFkjSL12QutKEDKVyyp8abc+UCU6MQgxHbNK\/N+zq+rQhJZ956cdTN01aIGtW7fStm3bxB4A07ZuyI+bLILVdjfZgXDx4sV0+fJlunHjhrj\/3bt3Yu0ALiIDVAXCugP\/QA1Hr6xBU5lH+2UBOdEJIHS7UQlhOh4xYkQVFQU01g6EyE8+deqUWChjFyhPzxyimTBhAo3\/ppxOvPhKSIAcqv05\/eLJX0X\/jUCSXzCo2Xo5fHPo0CGaN28e2eEpWguFJ7RLI7QDIXZAYMjA84GKbp2eOVi9tHd9yv7ft\/SsWU\/6onYRXXnw88p15qf9qdmCUzVrMfP0uFtA5pDqxkflRiipXHYg3Lt3Ly1YsIC2bNlC9evXVwoivV31a6r13\/\/Qj7N\/RQMeV76x6dCTyn9brTWahXFHQYIqTLggkh0IEaLBrqdWrVqi29CZwXpATtAxgkgJQkQNPAZhGEQ9rGC8cuVKbMxq0PsbNGggAqZOecc6pFaA0Agi1QBCfH4kCyJt376dmjZ9n2ODx8q7Yy\/EVtdnx\/Kx3bRp0+j06dPVhNONIJLPiKiB6n2VAXGjT2g9tps8eTLVq1dPHCWxF5U9oWHR1ABafHpkNCpXrDQv7RwTnCcjlREXJ7TguA7rQmxU+AoaCHUJCOkiiOSLDIgbT4hg9ZkzZ+jevXsCc23btqV+\/fqJw3MDQv2XTrqlP6W9IJIf+oRBWhMGTRBp3\/C21OSH1UUyL164QN3L7njKuNOejuHpdEUygw5C2CpdBZF8UWoFvV+X8aArkrl18hA6ZiOSqSM4hAE0gkiVi5tklAGx84SPHj4UxAXPnnDKlClhXeqNrkimShpOR3AIxjeCSIcja+xACCKNGjUq\/PLlS3Hy4XTFKpKpIziENhhBpGLB50xGT+jL7hggvHv3rvY7R4xIZtWfqhctGpVmtazKFShBpKKiojDyHnSO7Zw8Jb43gkjvFVVV+oSwkxFEeo+mULdu3cKNGzfWkobTASHKGEEkXUulTjlfBZFUpNZYzBPrMU4szzb3+mMBP8c0BKVW+d108eiCnw2OR\/tMHe4t4OeYugpW6zbdzwbrtsGUi68F\/BxTJQjdKjDIXfazwfE1ralN1wJ+jqktCN0qMMjSF\/wSGXTOULl0hzj5y\/kqiGRl0XhRYMCa0ggi3aHc3Fwho4FLN+HHCCIRVfOEXhQYcPZsBJEq39xkBJHce3VX2XY6CgzwikYQiSJCQyD+GkGk6MCMKwjBvDaCSO49QTrcEZMgkopZrdKigcGY+mX3AkB8DxaN6lUD6WBw04eqFuBMPM+CSCpmtSrvGHp4MggzMzOFnh6k4WRBJLMzDg5U5Z2zJ0EkN57w5s2bNHr0aHrx4oWwcCgUomHDholNiSyI9JvC3XTh6yXUqlGd4IxEgHtqBaFrQSQ3IIR3xLoPYRxcskC2LIg0\/GhtwY42IAwGMmMWRHKTbeeUJcaCSJ8N+i2Nn\/gV9e70STBGIeC99E0Qyc6uckBaJRmCMh+V9KJa+f8Q0nDmSh8LJFwQyc50Om\/5NIJI6QM6a098E0RyMx0bQaT0BZhTz3wVRHIDQmtD7d7yGTQZEKfBS5fvk0YQyQ6ERUVFVFJSYgSR0gVtin4kjSASB6RxPsx0L2vOctA8oRFEiv391q6Y1azMxer9nTp1EgpdyJHly4DQ2SU6hbqsNaS9IJKbNaFu8nvQtWgwOzC5l3mFDDwomOGNV9evX6fOnTtTQUEBlZaWRpY0cgQC9YAexq9tw0GBnci9M+xjL5EU0zG6oXqtmJwoFWRPyGCBrdJVEMkXBQY3nlBXEEnlCY0gUuUmTqXAYD0ASEYZkJSXhjOCSNFBiLU1Nn+HDyevIJIv0nBuPSGoWzz9WlW6MA1hOv5b3he07UnDaolORhApOghlLZpkFUTyRRrOLQgBNCupVdY3lA+zg8ApNIJI79+F7HW8XYVodPQJjSCSEURyuxd3BUKdEA0aYASR3A5D8pf3VRDJzXTMYZo5c+YIq8mkVtmMfmbrJ\/9wpWcL\/RxTV55Q17x+Nli3DaZcfC3g55gaEMZ3rNK2NgPCtB3a1OlYyoCQc0zYtF637KkzNMFpaUIFkbya1QgiGUEkp1cVq7AVtzWhEUQygkgypc+NM4sLCJnvBgUGWRApCNOxiusnfw7KFs6Eu3TpQps2bRLycQhvsXIFzopB21q3bh2VlZWJ3G6I2YO1np2dTStXrhTfr1ixQogMgAZmpYiBGLFx48YIhYxBsGPHDkH\/kk+yBg8eLFg+AI2sRYnPy8vLxYmYlTKmmo6tzCo34OOycQUh891UDX62NtdLG5Pqnjqf9qUP++VE2hSNoGrV6sEAA4Rg0cycOVO8rBxgy8vLo\/z8\/Cq8QXwOvUO8Uxo\/bNQFsIJfiIvvx\/+tKRb4zPpqWy7PdDNmxMvJawA3dIQYuDqxX+s+QAa47sAlFITfDQvptitpywGAGRMrgWAdbCcqFs8UuI9lUwYNGqQEIQMHmofykanq\/Sj8fGsCmtVbwUmAET9\/\/nwqLCwUnheeLxqD286xWFM8VCkfToP5fy9UFOYimCATAAAAAElFTkSuQmCC","height":77,"width":129}}
%---
%[output:978aab63]
%   data: {"dataType":"text","outputData":{"text":"\nINITIAL VS OPTIMIZED PD\n","truncated":false}}
%---
%[output:82b3db4d]
%   data: {"dataType":"text","outputData":{"text":"Initial peak arm angle = 12.098 deg\n","truncated":false}}
%---
%[output:61149e9b]
%   data: {"dataType":"text","outputData":{"text":"Optimized peak arm angle = 10.243 deg\n","truncated":false}}
%---
%[output:9cf701e8]
%   data: {"dataType":"text","outputData":{"text":"Initial peak voltage = 7.854 V\n","truncated":false}}
%---
%[output:5df7d8c4]
%   data: {"dataType":"text","outputData":{"text":"Optimized peak voltage = 6.591 V\n","truncated":false}}
%---
%[output:15d00226]
%   data: {"dataType":"text","outputData":{"text":"Initial RMS voltage = 0.487 V\n","truncated":false}}
%---
%[output:99f1c228]
%   data: {"dataType":"text","outputData":{"text":"Optimized RMS voltage = 0.337 V\n","truncated":false}}
%---
%[output:1e478642]
%   data: {"dataType":"text","outputData":{"text":"\nSETTLING TIME COMPARISON\n","truncated":false}}
%---
%[output:3a20b0c8]
%   data: {"dataType":"text","outputData":{"text":"Initial pendulum: 0.576 s\n","truncated":false}}
%---
%[output:78c8e311]
%   data: {"dataType":"text","outputData":{"text":"Optimized pendulum: 0.226 s\n","truncated":false}}
%---
%[output:3b6dabbe]
%   data: {"dataType":"text","outputData":{"text":"Initial arm: 0.578 s\n","truncated":false}}
%---
%[output:80c0252e]
%   data: {"dataType":"text","outputData":{"text":"Optimized arm: 0.496 s\n","truncated":false}}
%---
%[output:8a9e5347]
%   data: {"dataType":"text","outputData":{"text":"PID trial closed-loop eigenvalues:\n","truncated":false}}
%---
%[output:3d68c2d9]
%   data: {"dataType":"text","outputData":{"text":" -25.7282 +19.2115i\n -25.7282 -19.2115i\n  -5.7707 + 4.0154i\n  -5.7707 - 4.0154i\n  -0.0101 + 0.0000i\n\n","truncated":false}}
%---
%[output:44dbd527]
%   data: {"dataType":"text","outputData":{"text":"Augmented PID trial is stable\n","truncated":false}}
%---
%[output:84f74e42]
%   data: {"dataType":"text","outputData":{"text":"     <strong>Ki<\/strong>     <strong>LargestRealPole<\/strong>    <strong>Stable<\/strong>\n    <strong>____<\/strong>    <strong>_______________<\/strong>    <strong>______<\/strong>\n\n    -0.1       -0.010052         1   \n    -0.5       -0.050843         1   \n      -1        -0.10321         1   \n      -2        -0.21293         1   \n      -5        -0.59282         1   \n     -10         -1.5545         1   \n\n","truncated":false}}
%---
%[output:621a2e69]
%   data: {"dataType":"image","outputData":{"dataUri":"data:image\/png;base64,iVBORw0KGgoAAAANSUhEUgAAAKEAAABgCAYAAAB15RKnAAAAAXNSR0IArs4c6QAAElJJREFUeF7tXQuMVcUZ\/i8FBYoI2BUKyCvF2hI1siU8DKUkGIINllQJgrwMsFrAxZaVl7jIBpWHEEGWpwSEAmsIKKwtWSFo0SK2You20S4ojyy0si6PhAJG5Tbf0P8yO\/ece2fmnnvO3T3nJJt9zTl3Ht\/5Z\/5\/vv+b2Pz58+PTp0+nBQsW0OrVq2nLli3Uq1cvunz5Ms2YMYMOHTpE69evp65du9LZs2dp3LhxdPjwYZKvtm3bijLt27cX95SXlyf+vX\/\/fvH36Mr9Hjh48CCNGDEiUVHGgooNp5a89tprNHPmTNdGPvbYYwScOZWLmYAQn6ACkQEIkOJi8DIQIxDmPvi4hgzCpUuX0pQpU4iBowNCJ2zgb3fffTetW7eOWrVq5YiPF154gWLxeDyejW7iBkUgzEbvZueZQY1ZrHPnznEVrV40MagGeVH3sD4jqDGLLGFYEefQ7joHwiNHjtC0adNo4cKFwmlRr6AaFBSmeK2MxTccO3mN1KFDBxo\/fjwtWbKEFi9enFgfZVpXN0fC9rlBjZmVJXTynOWGV1VVEb7gaYVlTaiCkH9\/+OGHadiwYba4cL0Pz587dy7NmTNHgBoAggMhOwGmH8oghFdsGtEwLS\/XzQqE3GA8SLWEAN\/G\/LNU1rSALsbOhBKEWGMjVNWnT58EADFzPP\/8855aQnkgnSyxLQhN70P5nj170qJFi4zBi3uNHRN+A4cPHy7ePBWEAOi+XzWlb0dV0IYdK0MHwieeeIJ27txJCF1haubLDYTqlMrlOUanC4h0yyOd53BdEDZp166dzi2iDGLJCOvYznrGlhDBRlzdu3d3XBMyCD\/rXUrvfbwnqWInJ3bWblwuF2w7921qmNcpUUU1fsoxtnQg9KKNvDySLa\/NcxmEmzdvpjZt2mg\/4tVXX6WNGzf6A8IPP\/yQHn\/8cRGwRnixZcuWhArceeediQozCGM\/+yOt\/XRNUsW+GBrTblwuF+yw4pgjCOGUTJgwQewsyevBTKdj2WLKITUGoGp5bfqOP+Ott94ymlZh+bFbknVLiMY+8MAD1L9\/f5o1axZ98sknNGbMGLrvvvvEtMwXg\/BSp0raUj0tqWKX\/\/mOTf\/k3D1Nuv2iVp3UNZk6PWZjOvbKAspjZ+NMZupVa0\/HbvvGaAD2jfv16yfawiD89\/f+QX9oPNv67cg51KWpkJNjgKVLWVmZ8Fhramo8dUy8BiCPXSAgtN0xwZuN2FeXLl1oxYoV1KRJkwiE48YJZ4TjhAyUkydP0uzZs2n58uWeecfo\/0cffZROnz5d6\/UwdWjkm20tmu19\/NnallA1BFgfjh07lgoKCqiwsDBpOmZLaBNzqmtWsL7Ul2O7+\/btM1oTAgs2FjQBwnvvvTfOVC3dzuQ3HOXnz5+fsILqdPxVv3L64IMPdB8blcuBHkC8D0bFV++4pqYmjsg74jw616ZNm6i4uFgULSkpoVGjRtW6TV0TIoBpEnPSqUNUJjs9AIMBHPjuHZusCeERjx49mgYOHChCEE57x2F1TLIDC3+faru2s70vMR2PHTs2jpCLEwlB7QKsAY8ePUq7du0S+5UIzXTq1KnW3mgEQn+B4+Wn2YLJ9r4ECGEJ1YZg20bddEcIYtCgQVRdXV2reF5eHu3evTvBDEGFdg65SBcbnAl9iIbDNtli0WAgmPWsMtzlQVI9aTf+KINpXfFaan9be2rUpDFdOntefI\/FYnT1W6JYgzhRLEbx767\/fOL4MXrppaW0avcaI4cmAcLCwsI4Qggy+4LzANSGqZYP5Y4fP15rjxQN2fzrL8TzwxwnzDaLBv2L\/j9w4IBwDpH348aiwZhs3bo1yYlUjQ+DcNilNXRT\/FZjIzv6UCs7EA4YMEBYQkyxHOvjT2eyAjstcGD27t1Lp06dEkXuuusu6tGjBz399NOJCqMhqx88SM3it4YWhH6xaGSjkIpF42QsnBDGICydvEyAqWHjG+jify5Q4xZNiGJEV78manADaC\/4akB09ar4+fiJk7Rl8+9pUfkSOxDm5+fHeUpNBX3etoOnu2HDBpHQhG28Zs2a0euvv14LhMsK59EtVSNCCUK\/WDQcJgObSc6OdCIx8JTNg+QW0LZd29nel5iO33\/\/\/TgqKQPJDYzqGwVH5fz588LUyzsmBcOfpH5fFzqCcHDp34zNfC7eUDr8J9ShVeNE1fxm0aiWz20bT\/07AFNUVJRI45X71hZMtvclQFhWVhbHukInTihvyuMBbtt2qUDY6ndv5yKmjOv099m9HUHoF4sGW4DgcupYQrlxqfacGUy+75h07Ngxfscdd4ikd84NTTUicvIypubJkycnhWiwhfPLK\/McLeGCimPGA56LN0wfWJsXGQSLRndN6ARCBq+TJUQuTOvWrbW7vaKiIjM+IYdoVBJmuvUh6Ou41G077D8+9dRT1Hh\/T\/rTjcsiFk2WWDS63jFejqlTpwr6HWLBsHapvGhZgUEbhf+n92NZZnMJAoMcR+KwDB4mszRUeRAnAHIFAMTt27dnRPm2aUyQ9zh5p9lk0XBbneKEKvCcxjdVhqTNViu8adtkp6Qck1RvigmLN9PFapCACutnBzVmMWzbPfLII\/Tss88muGluLjzeOvDX1CnYadCCalBYAeRFu4MaM2EJ0YD7779fpOypAWtunBuzOt0WkG3egRedGj3DrAcCA+G6deviUNBSk6bVYCg3R\/aOnfaYuVxQDTLr9qi0k3fst+EQ0nDqFCvLu8lTsxonVKlccmQedPZ58+aFxjuuD3C2MRxOM2Qq4+TUTzGVWc2eVH5+PoHYIOdMyBvmmLblOJXs0FRWVtIzzzxDn3\/+eQTCOoROGxBmmsqK7knKMWFyAkCGlM7mzZsTkqFxcWonKwvIv8s\/w5Ii9xY7MX6b9qDGPKyCSLoMnVTj4pjoxOu+Ro0a0XPPPUcPPfRQAoQyiZX3kpGTIGuvgPgKbzvMIMw2lStXBJHefPNNIQOybNkyV6c2nWFIeMdyQczpSGoHhV+ejt34hAxCbAUhYIkdk2\/e7Uwf3VAWSkvoF5VLHrNcEERCjsrgwYO1Qnhy3WNDhgwRwumcK6uGZFQQ4v\/qdCyDEP9PtXdc3xUY\/KJyqdbFS0Ek0x0TOUHq5ZdfThKDSmsJmcqlhmjcFAVkJjVbRvAKeTru2LEjTZ08grqfdiYw1HctGj7ZoC4LIpmu42WHBlu2pjqJMRMQsv7MuXPnBLiRdzB06FDxoQxIgDCVJazvqlx+UbnYaJhspaazSDbeMZ6pglAnlSBpOnZSE3Xz9rDug+nHJceDOEQzceJEWvXkKmp77sFQMqt5+RJGQSSkiCA0Z6pOKyyhuh50e2PSxYQ4WA0uIa4wJzqh\/WETREKbTSiBjDMjLZpUDBt+oJptFxYtGqQ5wApCv\/Gee+4R3XHlyhWxTMGOFBwWaDkiKaxFixbpZsa0\/8faHFGIL7\/8slZZMOT589M+RClgqzNuO40nQMgEBoDlxIkTiRRCJyKDeiSUE3kBFYJcMASRIi0aUxgEXx5aNFhmmXADMxZEAr2\/YcOGQt6tb9++wst1U\/1UqVxO1C4ZhJiOTd394IchvDXgUIvvcsG9evWKY3rAUQRYG+pMuTxMTrEpFYSm7n54IRB8y3la9V0QCapc8s6IKQjVYxEiEAYPJtsa2K7tbO9LrAmrqqriyJjDovr2229PEvzmghyPwtTNOcpQYOjdu3eSDAivCcPkHdsOfC7dZwsm2\/uSHBP+QyouGEvDXbhwQRS\/+eabRaqfk3p\/pFl9\/VjeuiaIZLqE8gSEuqd8puITyiEaWMJY9z\/T2n8tCiWBAWvrbLNoOA6ZDUEk30Foct5xKj6hCsIfrzgi4limDcql6cmkLvIOk18sGt3kd1NBJNMx88QSunW2Gv3WlYaDJXQDYX1RYBje44eOMiB+sWiyKYjkuzQcvGOW\/5CnEGbGyDFDXRBCn7Cq5zahmae+VfVdi8YvFk02BZF8ByFEMuU8YjVXRFbs0p2OwaKZNGkSlZaWJoFw0tZPTWa5nC0LLRonVS6\/WDTZFESqeGMbtbutA8UaNLimQyi+Yte\/U0z8ek2okMSBkjNnzbJeesUAQtnapQKhurZw06wGCLFTEtY1IYDoB4tGd00ov8luqbwow2s70\/1+2z3nRIimoqIivnLlSpF3jEs+GJC9YZaNS5fyiftZEInPLzFd5Oas6UtTMb+PFdP1juuEIJIqnM55xgAgqNrqQTs6ye+RIFIvAdlIEEnPpIgcE1MSos6jM3XbdT4jKuNtDwQ1ZjEotarHRXjRtKAa5EXdw\/qMoMbMMeVTdwcl1WAF1aCwAsiLdgc1ZrFLly7FwSFE7ggTGJxSQE0bGVSDTOsZlb\/eA0GNmaD3q5oyptlS3IxIEKluQ9oGhJ4IIgGEcvwvHZ+QK4rulqdtNb4YNkGksGrRpEt+03kthSWUAbRnzx7XPBNW7HrxxRcFC1tm1UCLBBem8kgQKfssmmxq0ZjEdoEd25kzEaxm79hJgFtFsRsbQz0bI+yCSH6xaOTx8VKLxmTHxBNBJF0qV6pDWOStIGRpbcw\/S2VNC+hi7Iz1fqKOGc+lMgwCv1g0atu91KKx6Vdk6VkLIqkgdFsTMtBw4PbatWsFQ4bXhEgPZQ8bDQCV653OxXT0zMdJIKzvMiB+sWhkoKQyECaA4vU+FHjbtGmjfSsO08EXEqSsBJHUk9\/TgZCPpa2pqaGRI0dSt27dCGtEnACKw\/2gRQMQ3lJ0mBasnJMEwvouiOQXiyabWjSZZNtZCSI5HbrtJOUgv23MNQRgwUWEU7Jjxw5xCjyD8EfTq2nG8glJIKzv0nBh1qKBQwMQmjoqRjIgsvIWfgYwISe8atUqgk41\/gZBpL+ObE1uINS28XWsoN8sGq+mYLmbbeKEuJ\/vsxZE0nVM+MMgH4yDFXHM7JQpU6h\/\/\/5CmRMXe9jj\/\/sG5S+\/QL+ZPiZ0jom825RNFo18VJgMJLeDkHTeaQaT7Smf+AwrQSSn6TjV3jGS3V955RXRplQpn5\/1LqX3Pt4TGhDqDHKul2EQ+i4DYmIJIXwD1SlMPfF4nFq2bCmUppzyjt0ck1wfiDDXj0GYiWNiIqSUCFbrghBTCxwSTL84tpRVWyGwzrknPGXDOw7bmrA+gDfTNaHJTovcX9qOidvZdngY2Nf9+vUTz0VDAMJGfY\/Ryo9+G03HdQidgYFQXRPqHgmFhfH48eOpS5cuQlaO9QwZhN\/99CNaf6IkAmEEwrQ9EHPLO07Htsb6EB5yQUEB4QgJvhiElzpV0pbqaREI0w5B7hTI1Dv2bDpOR+VCl3HoAT+rZx8zCCNBpOwLIqlhmkwZ8TnjHacD4aZNm6i4uFi8viUlJTRq1Khar3IEwmsHE\/khiOQFjUoevMC8Y5PpmKXhQGJAfrJ61KzsmITZEvpF5dIVOtKd8OuEY4I1ILiC2J7BnrGbAkMqkcxvvjqo2yc5Xa7RD67lFvMVBJVLTqdAPTLZLWEDAvUM07WdLXiN44To5EGDBlF1dXWtzs\/Ly6Pdu3cLUOpYwrO7Ouc0uHQr12LAu9SgafskEPpF5VL3jgGEoqKiJLEC3fbIILTdtjMFrzEIcYOuKtfOIRfpYoMzjofpnN\/b16RfcrZs8z5bHUHoN5WLO8gLQgNbNN9VuSorK+Ndu3bVGmxdEK4ZeoC+\/12bUJ\/o5IcgkjxoqYSOtAZXYsOMyFtIN129Vfc2Ua7qVBVN\/8vPjc4\/SVhCDlbrsB90pOHAJyspWkQ37u8ZahCig7N5rJiJ0JEumuRMSt17uBzo\/eAR2lxi206ON0EmThVB4gfrSMOJt6KqirZv305Q87JdJ9g0Jsh7nPiE2aRyoa2646bbLwxCmwOQQFywIS+gbkl7x6nihDrScNzgTD0m3Y6LynnXA0GNWZIlRJNSufo60nCypxUWS+gdFIJ7UmAg5DXh4MGDk7bgMumOoBqUSZ3Dfm9QY2Z03rHJIAXVIJM6RmVr90BQY6bNJ9QZsEgQSaeXcreMDQg9E0TyoltkhwaZd5EgUvZZNDxuTqJEMjh0l1o2IPRMEMkLEMoxxEgQyR8WjRymwfapmhAPMQLwQtX4rtt424DQCyaPJ9OxumUUdhD6xaLh\/WLk\/Gzbto0WL14s9vBtA9k2IFTPO7QxaJ6CEGqv2DvFhZzk8vLy0AWrgxBEUqdEp9+daHcqYGxAqDJ5dKd++bMjENq8ug73qAt0dRvUi7WTW1XVZ6sbDrqKXaYg5BmQD2NSf9ft2v8B4HvxX4ZPWjgAAAAASUVORK5CYII=","height":77,"width":129}}
%---
%[output:800b1c1c]
%   data: {"dataType":"text","outputData":{"text":"     <strong>Ki<\/strong>     <strong>PendTs<\/strong>    <strong>ArmTs<\/strong>    <strong>PeakArmDeg<\/strong>    <strong>PeakVoltage<\/strong>    <strong>RMSVoltage<\/strong>\n    <strong>____<\/strong>    <strong>______<\/strong>    <strong>_____<\/strong>    <strong>__________<\/strong>    <strong>___________<\/strong>    <strong>__________<\/strong>\n\n    -0.5    0.227     0.489      10.246        6.5912        0.33742  \n      -2    0.229     0.472      10.255        6.5912        0.33762  \n      -5    0.233     1.316      10.273        6.5912        0.33806  \n     -10    0.239     1.498      10.303        6.5912        0.33895  \n\n","truncated":false}}
%---
%[output:9fef532a]
%   data: {"dataType":"image","outputData":{"dataUri":"data:image\/png;base64,iVBORw0KGgoAAAANSUhEUgAAAKEAAABgCAYAAAB15RKnAAAAAXNSR0IArs4c6QAAEjNJREFUeF7tXXtwlcUVPzdcIAkqSRTIixhUoNXhFXSQFAULlHSKip1RJK0EFB8DLQ5EeagZkyIhIFD5IzwcHioiOG2Hhzo4QtGhjjyECmMtNrxiCEkglqR1YgJJcztnL3uz2XyP3f0e9yb32xkGuN\/u2f3O\/r59nD3nt76HH344MHz4cDh58iT5w6dnn30WFi5cCKdPn4aZM2dCVVUVybJ+\/XpYt26dYZn3338fFi9eDMuWLYOpU6eScocPH4bc3FzQk\/vee+\/Bvffe264ZVE6Hxl3\/gcq\/cuUKPPXUU+TXTZs2QVlZGalLK9F6aHswT2pqKnmnjRs3wgcffNChGD7fsmUL3Hzzze3qSUpKInl5HbECHnzwQSgpKYE9e\/YQnfCJysbfUc8jR44k+ePi4oB\/L\/xt0aJFmm3E9xo2bJjhc16\/WOfy5cthw4YNwOuf\/o4yUaeYUMc8Vnjd1NbWEl2lp6ebtsVXXFwcOHr0KJSWlpKGsMqnisOXbmxsbCcMO\/7WW28NdTI2cuXKlfDCCy+EQLBv3z5TEGrJpYClHaUHQvriAwcOJFn5zkJwaAGD\/ShoGapU7IRBgwa1U3RBQQGcOHECjh8\/LgRCBBB+2EuWLCHtMtMj5qEfa1ZWlikI8b14vaEMFkBmz\/mPQA+ErH7owMHrjO0H+oyCEPvGrC2+Q4cOBbABiHL6ReuNON7vngbMNKAFQrMyvilTpgQef\/zx0HRpVsB77mlATwPsjEWnb5GBzbdjx44AP\/0ZqZmtiJ3WvK7xNECndH5pYKYZXyAQCJhlos9xfbVgwQJYsWIF+Yn+m67JROV4+TwNsBqQAiGOgl988UVo14bIz8zM7DCVV1ZWelqOMg3gLlg1+QYMGBAQnb8RdJjQZIOJ\/z\/+hgB88cUX4ciRI8Jt2j\/yfCjvhOMDhMt5GSNHA6NGjYLXX3+dmGRkE9mYIKi0bEe8MH7kw5GxvLw8BErMj3a36sIHpNox7MamUP6K3K3g75MpVT4SMn\/33Xfw7bffwvjx48Hv90dCk1xrA5qu1qxZAwcPHlQDoYyJRhSEfVeNVlaAb8U55bLhLHj16lVA21hycnLUgfDtt9+Gd955xz0Qmk3HOBJWFf4cRl0\/9fhfTHfo1tpM8MH+mwKmW\/eeEGi5Cs2XzkNLbTnE3TcdEp\/ZEE48KdWNBtlLly6RkSDaRsLdu3cTY7vySChjJ+SnX62NCT0Gk21QzdpZ8OOnm8hUnLG2bY2ohIgwFGpqaoLq6mro379\/lwVha0M9NJ06CI3\/PAhXzx0PabnlcjlUXqyEjNLz6tOxyHoQaxQx0aiC8MfKMqiZN5i82G1\/ErYahQFu2lV2BhAGrjVCw7E90PSPA3Ctqoy8CAIIZyA7Uo8\/XlADoYydEBvKGqsfeeQRWLVqVbv2q4IQhZx71Edk+Tc0QkZSrB16Ibt1N1JLSwsZCVNSUlwbCa9d+AZ+\/PtH0Fx5Kgio2nJotglQWjpLT2vb+fr7BjePPl8M1PRMhWU79sPqD790B4RYMbWMa52YqIIQFVgxO2iesWskVDEXuQHYzlqHnhlGtc+pHtoZq\/HwuaioiGy3tRI9nE5ISCCPc3JyOhiqrTSIjoQ3LTkGt\/xkpOW+om1B+1VaWppledEsAO2+emYYK31ORlOcjukUy7tG8UpHENbV1RG\/O\/Rny87O1gXhgQMHpIfmqrkDgzvkMb+BPnPestznx44dI65mspskyxV3QQEUaFr9alXP5MRE1hGB+ocZgXD69OmQl5cn1R1XDu2CxJ3zg2sNG+yF6CM4f\/58D4RSvaCdmYJw27ZtxBbKJst2QtmNCVYuAkI0Xt59991Sr998uRxq839KyqRubZQqq5UZFffkk09GBQh5R1OqDz1HVPpcy5NdT5c4q3zyyScdZjjLdkI9EPIeyVpeu0YjoeoUSNeFaCu0enxnda1i+StwUQAFIXsESweLadOmhbzF2ee0j9Ej3sxMZ6RLq3qW8qKhOhUZCVVBiDtkXBfeOG4G9JmzxVI3WlWOpcpdLqwFQmwCPVCYOHEiCVng\/QR4zyi9ZkcMCNkhH90Q0ftm+\/btJBiHJqsdX737DWh8dx4RZ9VUY7UtLuPIUnVaIGR\/o3EzPAhxNCwuLib2XiMv6IgAITv6PfTQQ8RdC+1wo0eP7uBFY2VHatVe+O+35kHD0V1kND35Qyzkl6V0WBMOf+2QUIefeMXcEUNUFlYoIg\/zicicdk8yLJzU5vamtybkIxEjEoQy\/oR8z2kN5XaMPnRKjs\/6FSQv\/tAQMPW7lsOVbYs08+iBMGn+p0IgvLLa3CVNVBZWKCIP84nIXDgpUxOEem55etM19pdIoFtEjIRavWYEQhU7YVsdAaiY1oP8N2N70AOHJjzrrHvzaWj85jNtICWmQ\/zwSXDLM+tBz341Z3vwmMsslU4L7tSNkqgslCEiD\/OJyBxzRyLgaEiTHsjMnsuuCR2xE6qYaMhXfT3QnI\/Uo1\/MpEmTAG2FqqnflscA6q6f+yZlACSkAJzr6K1dc80PgTt+Bq2\/LoZWzu+h7vvLUWMnVAGhyu549erV0K9fv1C3NrcC7N+\/H7Zu3Qp\/+0z+gAIFWdodowDKEkBbZed5Lev2z4K5yp8MryYtgq96DjXEeMKuIBuD6k5d9QMKRzlREPLMCbJ2Qv7d6qcEWRnIwCSwfNHSjS4I9eyEdIOiBUAWiG55rxh1uNF5ZziA0pnrNDuHR2delfgSMhLKbEwoAPHsmAY7RbJi7dgkRfL7udk2J3UpNR3jLgoJkfgp2E1lyNTlpOJk2tEV8jqpS2EQ6tmhRMNFw9ERTiouHO8Tzjqd1KUwCMOpANW6nVScaps6azkndWkrCFW5SJzqGCcV51SbI1Wuli61At3YGVN0lpTamBgpiLW8IzmliBXeaYVHEwhFXLny8\/PhpZdeAuQOYgcM2g\/U7UurX3hd6oV4sKwcWgwdUiYaWYCwFbIuRGYuQrL1yOSPRhAauXLxIERdUiuHmeWD6hKZZpE0VCvEg7dVijpH2DId865dZ86cIV8aMpZOnjxZBje25kVbJTpToEFW1YZla4McFFZfX08A9dxzz8GIESNCNSGtM777mDFjYOnSpTBnzhxCYoW\/Y8L8NCGlCzo8YCA75mET1SVSCvfq1Qv69u3bro+xDjYkGEdb\/v96ry8NQi1+Qnbkw8bIEiKxjeNPSQ5cuQGKz\/dxsPs80XZoACPxEODI+EvdwnBkZEdfW0CoF\/xOybHRgxcTjj6qEW6Ux+b0iNkw8Ku1RN75e2ZDr\/ufsENXjslAQqRTp07BhAkTXIs7duxlJAXTkykM6VACocyJiR4\/IfoX0ug7Sqaucl5bfeRjaFz5yxAVSM2yySS4G1NayZfQ83a5mBVJXVrK3hkYGCy9oEFhul5EEOIoiCSqjk3HRvyEdLtuBYRVhQ9A0zefQexd4yC1MOjzR3\/Df0cyT40HwlxyPQaCkO7ApTYmZ8+ehcTERFP2fiNqOGqimT17Ntz+5i+kPzqMNW78fBspd\/X3e2Fg9oSQjNriHGj8+q\/SMr0C7moAuWgwJBQTbpKETTQy07EZPyG1Hem5YImqRC\/mOLDgNlERXr4waABBGB8fH7oDRthYXVJSQphaRZIIXTC7PhCJO26+fB5q8+9sV70dMcdUoFsuZUiIVFNT06VJMvXMXI7FHWuB0gl+QjawidZpNcqOBaAVc5HIhxlNeVwhRDJTqAw\/oWiMCcaMVD0fvBaMJj6uxKxdes9pjImquUi13q5YjpphIiLGxOwyHTodC3PR1FVCYNn97frNDh4aFOhx0dj3OdB+dYyLxgxY9FX4Q3L24kCaR35N2MY\/gzLQDNN3tVg0nJmKsS3RwkVjpgurz2m\/OsJFU1ZWFhC5pYk\/H9Y78JZ1GuDXhKyN0C7FqRjOrdbtdnkRLxqtK2JlA520dCnb57xufHl5eYHevXub3tKkt1Fhb3jCPCoNoiRIWN4DoRp8OzUhUmZmZgA9Ivbu3UuM1aIGRlSVHcHv\/MYkfvwzcMusUrWe4EpZJW+0pREuCXGLEMmRjQnaCdn76bRuadLSo1nwu\/DGBABYI7Sv6ARA3E22dF00bUzcIkRyZGOiAkKj2GPZjQmireqJNlYvOw3VehsTEcIhbJcIgZGoLFF5mE9EZrgIkRzZmCAI8cWNLk1khyWz4Hera0K7DNVG61MRwiEsL8IoICpLVB7mE5HZpQiR8NJt9pJEvetjUTlmLuB2bEzcAKEI4RC+iwiBkagsUXmYT0RmuAiRHNkdi5poUDkiwe90JJRxqW8tvi90qxAegtuVqEt6NJloZKjhVAiRtPrVqp7bXSGBnc8y+WtxHvOEOrynhAoh0rYhF6BfjxaCPSfuO\/ZA2MaiZjchEh0w8FwZWXtVknSMiUglCES3vFeM2uMRIon0llgeRwmRVPkJxZoe3lwqm6Twtjhya3dSl46MhJGiSicVFynv6FY7nNSlB0K3erGT1xNRIBT1uIkEnTupuEh4Pzfb4KQupUZCM6dWjxDJTVi4W5ejhEgyGxO9uOOpU6cS7xlKguQRIrkLEKxNxJWrSxAimcUdozLQWOoRIoUPhF2eEEkv5HPu3Lnt7j\/2CJHcB2HUECKZgRC5aDAs8Nq8\/tK9gPeR\/PZr+XLSFXkFHNGAa4RIetMxHQlVCJF67i6A3mf2k9iSqulqxz6OaFVSqEeItAaUCZFkNyZaHjdWCJHq\/rIU6na8EtE8MyJ49LhocgkIlQmRRG1\/6C4\/Y8YMaGhoIP2C\/DV49fyQIUNC9+rKEiLhrZz\/+egND4QiSI\/QPCyLqxIhkqgrF93x+v1+2LlzJ1HH0KFDQ1fNsoRIyH0s6rny349L4ftNvyPy7PQldLu\/vJEwl\/S5EiESOrWyEXNGTq18x2rZDZFOFpMoCJFtq\/oPQQYuD4Rufzr21McaspUJkah9D\/+2K9pOFIQ\/HNgMteuCFyE6AUK3XMqQEKm6uhpSUlK6LFOrHiGS1SM9n0qgE2uh17tqVpSLBu8trn1tIgGhXRw09PtGliyPEMme0Q6loBkGnZ55MFoNrVUCoUi0nXDI59nDENiQSzRlFwcNVTsN+fQIkawDkToIOxbyKTMdi0bb4XZdiJ\/wX5+HRkI7wz3xnTwuGuvgoxIc5aIJd7Qdy0WTsfY8MdXYlayuVexqR1eQY6RLq3r2oYlm1qxZUFFREVyXZWTAxo0bCfs6n9hoO1zwUyIlNq9sgzwQ2gNRES+aiCVEQhAifdrFixeJNtLS0mDz5s0EhCLRdoMHDya2IeSxoVMg3mMiujvGMpQQyRsJ1QHZqQmRVOyE1DCNKqN3VvBrB1EQmo2EzTVnoeHwn6G1oR58\/u4QE3cTxNyQCDG9EiEmvjf4useCr0cs+GL8AN26AfhiwBeDf\/vgyLGvYPrzi6U+CHUYhLekW4RIjgS\/y9KA4MsWFRUBOivg9GwVhFojIXt3iZWuPflDLOSXpUQtCFlgDho0iLDq88HxoneN0GXWu0MuQPL1GHG+b5C4QOUOQWkTDZ6SYMrKyjJcE4raCVlquJTCT6G68IF271blTzbFYeqNfs08Jyu+1wShCOEQCvQIkdrUGjEgxK8GHRZefvllEtxutDERthNqcFZDYjr4Fh80BZ9ZBj1qOBHCIZTtESJ1BGHY7YQ4\/Y4dOxbwDmO9a0StUsMRzupX9gEkpZthzPS5np1QhHAIhXuESB1B6Ag1nKidUM8EgM1keY9VCJFYT+zWp9+F2DvHmgJMJINVoh6ROiIlj97GhLZP63nEECKJunLxytYbCVUIkdjFrkeIpAZrURBGLCGSnlOrUdSc0a3eHiGSGpAiuZRHiKTYO7KnN4rVREUxJ3UpxcDQ2bTtpOI6my6sttdJXXogtNo7UVLeA6FiRzupOMUmddpiTurS1pHQI0TqtBgzbXjEECIZtdQjRDLtR0cziLhydQlCJCMtsgFSHiGSo3jTFC7iysWDEAXR+2vMrgdhY4sLCgogISGBtCMnJweQlQ0T3wZR5whbpmO9G0Czs7NDDXS\/W9QuewxHO+2oU8SVywiE2AYj2y8Lwri4OEhNTW1HgqVV3kge+862ghDdu\/BcGZNM\/LIdnaAlQ28xXVs606kqXZN7w7g8iLtrXKg+kbvtzEBoNIPxuuQHHgrC4uJiQgWCTs7YJrZOPeVEJQjZq21dQ43NFSU++iokPlbYAYT8sRy9l4YHhFZ8ebhA+H8yGYbvwVJgowAAAABJRU5ErkJggg==","height":77,"width":129}}
%---
%[output:3b80196c]
%   data: {"dataType":"text","outputData":{"text":"\nDISTURBANCE REJECTION RESULTS\n","truncated":false}}
%---
%[output:45a71a01]
%   data: {"dataType":"text","outputData":{"text":"PD final arm angle = -2.1221 deg\n","truncated":false}}
%---
%[output:3e05b04f]
%   data: {"dataType":"text","outputData":{"text":"PID final arm angle = -0.3530 deg\n","truncated":false}}
%---
%[output:2cc9fa4d]
%   data: {"dataType":"text","outputData":{"text":"PD final pendulum angle = -0.0000 deg\n","truncated":false}}
%---
%[output:741711e9]
%   data: {"dataType":"text","outputData":{"text":"PID final pendulum angle = -0.0001 deg\n","truncated":false}}
%---
%[output:9c423283]
%   data: {"dataType":"text","outputData":{"text":"PD peak voltage = 0.500 V\n","truncated":false}}
%---
%[output:2802235a]
%   data: {"dataType":"text","outputData":{"text":"PID peak voltage = 0.500 V\n","truncated":false}}
%---
%[output:6561e87f]
%   data: {"dataType":"image","outputData":{"dataUri":"data:image\/png;base64,iVBORw0KGgoAAAANSUhEUgAAAKEAAABgCAYAAAB15RKnAAAAAXNSR0IArs4c6QAAEnBJREFUeF7tXX9sV9UVP1+ohTKaWbryo\/ywqJAYM9kqm865iD86MZvyj4BlRlaQEcSZCQjoIEDS8aOAhkCHREoFisjcJIqLkUREMxlEaCCZIwPFgtjyu1IcFKntcm5zvju933vfu+\/H973Xft9NjPT77rv33HM\/95xzzz33vERbW1sbxCXmQIgcSMQgDJH7cdeCA1oQbtu2DZ5\/\/nlR6bXXXoPjx4\/Dnj17YOnSpZCTkxOzL+aAbxxQgnDZsmVQX18Ps2fPhqeffhrmzJkDI0aMgLlz50JhYaH4Oy4xB\/ziQAoIL1y4AJMnTxZAGz58ePLfd955J+zduxcQoFVVVdCnTx8tDUePHoWysjIBZCpLliyB8ePH+0V3p2gHebVu3boUWnEhV1dXw7Bhw8Qz4tftt98eiqYhrRfWHPkOQq7GZe4\/\/PDDoTAZF8+HH37ouwS3a1cHQuILmjm4uN2CENu\/5557RBteSuRAiINBotD+4+qYpOJjjz2mlWhcAhKDqT1uX3plmhOGE4OnTp3qKwhN2iUQcl4g7fS720V55coVYRrt2LFD2Ote+Rk6CIcOHdqGzOjbt69QszNmzID3338fDh06BLL3JpFIgBXjrAaDjC8qKuoAYFlto91Jqp7MApw0NA1mzZqVVO+c8SrVT89lqUxqENu0MhcIJOvXr4e33npLTDYWArKuXVKvtEh0ICQQHThwQKhlooerY5SyEyZMSK43on3QoEFJANJDnJMnn3wSpk2bBrwNzkPk6\/nz58W4sU5ubq4AML47cuRIWLBgAcyfPx8OHjyYMl55PPQ3ny8uzceMGSPowaIzPchUw\/4TCEJkLhaV\/aKSOjrbQcd0VRsyk6kOEZ2fny\/sUVwMcqHBE1O57ckHXltbm9zh0++rVq2C8vLylHY5s6zUKHkKSLKrGG0HQi4NsT0cK4EDvQ84Zg5APulr1qyBioqKJFDwmVMQcn7h3KNw4OPh\/Ka51plZtDBVwoAvEhzXyZMnUxY\/1knahLKK4C\/IhKhUmxMVwevytogG\/G3KlClJEFL\/NFAkXCdBZMDaqU0V3TIvsE1Sfya8cAJCbK+4uFgJQp0JoaJZZVfqJCGCUGUucclGQoL\/xnlLz0kzcrxQ23Ibr7zyihB0NC4ahwAhEvvQQw\/B2bNnobW1Fbp166ZUxaieUSVPnDhRiG9enIBQZg7ttImRBQUFsHz5cnjuuecETbSTlNWYTjVxX6YOhJxeGgcxj0DIJb5satiBW5Z2st3G+5BBiLTJWoAD0isIkb\/cw6Eyo2iOOP9xTLIGk0HI2+bzTBKcTBBuuqRIQmQ8lpqaGvH\/rKwsQTCWcePGwbFjx5JIdiJ1uE3oBITYBzFMBiENxApQMljkvtHxLhv5KrPCTxDKIJLVMR0GEK1kkqjsQnmHzUHAF7VsE6oWKl90MgjJtKE6Okmos0kdgXDevHnC3kAjd+3atQJnBIINGzYIe0olCbGebnfMVw8yjRzf2I+dOjYBIV8MMuiob3lTQX\/ziZYloUplyZNgtevW2chEoyxFrPyEsnSW25ZNFVyg1I9sQ8v9yPVQM3FVqtJKJmOQF7ylOuaqwwsIsR1TP6HpxsQKhLgxURnw+I5sl+BvKEmeffZZoeZVxQ0IqV3ufJZtQmVnjEbZnnv77beVGwXd5gnBTO40k42cDoQqOnHRPfLIIyk7cqprtZCsbFLel6\/qmBo2PTExddFYqWO7vmSVhkBDxzV5AlCSocMXwUxSzUQdq9rV2X3y5MrGvmpToVqkXDLz5zpvAapAlD60kLmLRqWOZRcNV8+cz7gYKisrATWjlZtJZXap5lwbwGDHBN3qjn+POeCUA3Eol1OOxfV950AMQt9ZGjfolANJP+GiRYuE788qOoY3jvoe38ETiLjEHPDCgaQkVLkqVA3T7lc+E3RLBHra49L5OYAHB26LNqhVd47sJOaMu2tU7yEA0V2yb98+GJHbDCuHN4hxzDwyAA5d6ul2TPF7IXDgjjvuEKdcbsCYNpsQt+Lou8LDdiz0b35cQztwJD7\/4mcw5N25ou7VMeVw8eb7Q2Ble5d4leHw4cPwwAMPiBOjqJSo0oVCBM2yjz76KFogpJhE8kepQrkIhEg8grBh4b1ivvPGLoC8cQtDm\/vm5mZoaGiAwYMHRwqEUaWLz2OkJCGCDgvdR5H\/xmcxCJ2tsxiEzvglood5ECtKxrq6ug7RzQjCvit\/ltJy3pR1kHvfJIc9+lc9qpNtS1drK7ReaYLvvj4FLedOwHf438XT0Hb5a2i7ehlaGo5CG1hfM285U+eKkSe\/OglDKr+Iljr2AsLE\/dMBHpzpihl+vHT16lURQta\/f\/\/0q+P6f0PbgTcBvvq0nfTGrwAaO6fHIPulL6MHQlN1vGnTJhFifmbGLdBytg5y7v4N5E1d7weeRDSv09LS0gKnTp3yBsK2Nrj4zovw7Yl\/CVC1RQBY1xUU6VmRSEBWvxsBBWWiW3eA7lmQyMqGRHYvSGT3BOjRCwYX3QSJHvh3L4CsHpDIzgG4rid8vO8TqHhpFWx6b6+\/IPR6+V1Wv3YbEzRoTzw1VIAwd9RvoWB6+90LL4W7gLy0E7\/bzgGdGyYtGxM\/Lr87cdHQ1t5vEHIX0MCBA2MseeCAlRvGdxD6cfmdxmrnrJaJTxcI3fqvPMxZl3vVCmiRBqHdTMjE1y+8F5o\/3Q09bx0FhQs\/sHvd9rlX5th2kEEVAgUh8tXt5XencxKD0CnH9PXlIFuqqbrGwFsxvTwfOAiRSFVQq5NzYxP2xiA04ZJZHW5GUYQ3XagqLS1NySuErVKU84oVK2yzOIQCQrOhe6sVg9Ab\/\/jbKhDic\/JKlJSUdEhuxe12k5R\/MQhdzlUm2YQqEFptMomlKA0XL14MK1eutIwlTTsIdfaEau51N\/Ld4EQe2NnKMri0+1XIKiiCIX\/+wk2THd7RMe5H5f80avvgvNQjRflF07bwPZP2sJ5Jm6U\/6Q9zHhyaJEc3h2RC6SRlZEBoNCNpqBQWCPvMMNt5X3ixParHqpi2hW2YtIf1TNqc82CREoQYMKLK0qUDIc6BSc7JtEtCO0an63lYIJy+9bDRkCpLb7GtZ9oWNmTSHtYzafPum\/MApSEVHcjsnsshd7oBd3oQqo7scLDpBuH20TkiSjsTnNVuQBjZ3bGpfWiadFKVXIhWmwzC4xv\/CN+9s1g8vvEN91+2uLhjJZzfNEtcEYhB2M5t3bxG1k+IIvr111\/vkLmJBoGZWikthFUSdap\/\/fXXCyaMHj06JcOrDMKLu6rh\/Nr2OEI3IMTghzOVZeLUBUsmgdDWbvBYIVB1bCXWuRF75MgRYdBu375dOTxsp7GxUeR\/waxXd911lxaEu3btEiFAl94sh8Y3Fon2hmy95oxtjSehfsG9IgpHlLxBcGbSGyK9RyaoY2fMcl6bQEhzxVvYv3+\/Jz5bJk6Xd1lOQEhEktfeCoRPPPGEyPQF+\/8GbX9pT1aUqDhmzimM13t5QjIYNPHoUoCfjhMZTzH9cQxCc1babUy2bNki4ix52bhxI2BMqFs+K2\/b2alj\/BQE7arsLr+bgJCCWtFHeKlqmhhf4eYrRpy7dqYOzpaXJAHYr3wPdL\/hx+JdXDSTJk1yzRwjAjKkEknCnTt3pgSuYl5vTDfsKwhpAuW0azwh+erVq5MZVOVMS9zYNQEhEX\/l093JG3forEantV2hyBusN3DpJ9DjppHJVzLpxMSOT16fB2oTeiVWfj+dIDy3\/iloeq89kWfB9Fchd9TEDt3HIPRvNmMQKnjZevW\/UPd4b\/Ek57YSGDB\/Z0qtTAKhSSjXzJkz4YUXXhBfklJ9ocDK7RY4CK0+B+D07DhdkvDY2IQAndU5cyaCkB\/byaFcMgiRf3QvnOrq3G6BgtCOGP8EfOqJCbcJByz8AHJuHaXsjgOwcNEHWtsx00GIzOOhXFYgxLr8XpD8YaBAQWh3\/JNOEKKPD++ZYNGBkG9E7BzaOsZhtE5nL71HTeywSE1CuexAyCWnyj2n87l6XewpLhorQvyeOJl4OxC2Xm6CuonfF2QM3XYNEt2skxXpmEOS1O\/xBNmenK\/HJJSr04AQGWka3uOV6SqQEEBUktDEDuQ06UBI0tYr\/WG+j54AnjTKToPhczsQ2p2WBSYJ7QIYnG5MrCbKCQhJDTsJePWqJsIEmdO+\/QBhZGxCp4P3Ut8KhC3PvAvDfzG6vfm2Vjg2rrv4p50daCIJvdAc1Xe9gtBuQxroxsSOyZ9\/\/jnk5eUZ57Z2KwkxDQimA8HiVA1Tn7Ek\/D\/3VepYzsYbKT+hDBz+LTZTdSyrddV3kq0k4TeProLbxj8jjvHQdeNEDWciCO2Eh9fnoUlC+RNhpoGssoNaJ+pVA6NUIL1HlUHf6RuSUrDwT3ug53D7i0eZqo69gszu\/UBBqNqYmILPaiCquwxWIERVfO1snQhQdSMFaZcfxxPawcvseSAg5FJP\/pAfkknHO2Ykp9YyBSHPR0MR0k42IypJiFE9bnIpux1rV3wP0+yl1UVjtbNS5Zp2ymR+NQBjEWWbjUfrXlj3O\/hmN8tNmDfI9R1kZBzGuWFas7h45wDmJ9y8eXNKQ75FVutiAr2CkOxBpJx\/WZKry2RkNQDUH6+DAZX3JQeaeHw1wG2\/cs1BzLh6+vRpR+9juuCmpibhBYjSJyTCpqtfv34pUdXI2LREVsthPnY2oQ7AVgDkIMQsAfgNXix4dJf9YkkSNK1LjqYAqK75e\/CHv35mBKwbenwDq8YOs637+783wpeNzcl6mDJYBUCT9tJJn44uIjwM+vBzs8i\/2sW\/dmX2WH5MRwaXHRj5TNs5P7GuLp1vzQ+\/hP7ZLVBdnwdbGtpv6\/Hy7ZCfw+Vis+z+2Sc+hl61G2xB2PTLZdDa6we29bLO\/Qd6\/6P9A0G6EiZ9JuNNF33nXh5ryz9VBeMvOqk+UW\/VI6UcllWw\/A4C0U1yc1ejjV9KGwdw4+d282cMQifU686fTR3dTvqK63Z+DqQFhJ2fLfEIguRADMIguR33peRADMIYGKFzQAlCPy866UbI3UCmSXnSyS1V5jBu2wZtz9oFgIRFGw9mwfmQPSZu6NKG91slO\/IKBlU6kaqqKl\/Cw9zQpsscxh31Xp32TugyCQAJizber+okzA1djnLROGGknfsGn+N5dJB3WmSarDKHyUeZpml1\/eKR3A4\/e0eeTZ48WfAPLySFSZsKlE7pCvyik26VqxImpWtCqV2rzGFyqLtV6Hu66cT2OQjRrzp79myoqKgQF9nDok21UN3QpbQJ03nRSSX5dJlcg5hc7EN1QV+WLnJkclC0YT+y2osCbWTC8GBlt3QFvjGJQegMvqrzd7eT7axns9r8ZAwlNP8chenC1arjdKnHKKljYrNOErpRLWZTZ1ZLFwASJVPB6muupmZCaBuToqIikbk1zI2JFQjlVRy08W8VABI2bXwJcdMNf+d3m015FvjGBAmNmotGl7TJjbvBTMbZ17ILAAmLNt6vaqG4oUtrE5p8asqelfoaUXJW60DoxvHqhSd8144uGEx3zAt3mIdFm+yslm9RuqFLq45lBhAzgj458GNS4zaizYH47Dja85MR1IViE2YEZ+NBGnMglN2xMXVxxYzggPYTEiYfYu7sHLKKFqKxLV++HGpqapJHZEGNGT0IW7duTbmhKPdv6gYJim43\/cQbE8a1ICNlrCbL9KSB2sBz5bq6Os8JCtwAyI93HG9M\/MzK5ccA\/GwjKiB0CiqnoPWTZ360ZQRCN1m5\/CAu6DZUIORHT\/n5+SKECj8wifGP9fX14tt91dXVUFtbK7I9YJF9Z5THhcZDX2NXjU+VDUP2zfE0LV1BGlqC0G1WrqDB41d\/piDE\/igIVw6IlSNe5E+06VKi0BhUEUwyXbq8PlgvzOBgt\/NgZBM6ufTulpAovGcKQvzcLuXUkUHDT1\/ok7ylpaUi+NQKaFyi8U2hSRIBfNc0WCAKfJZpSIIw3Vm5ojh4mSZTEPIP1liBsKSkRKhv1emT7uTJKnsZ0qtSxfi7XbrgKPNfgDDdWbmizABOm98gLC4uhrKyMlixYkUHSWjFDxUIqT63DWUwdnoQkjhHhqGxjYVuwEVlxxgEkP0GIUlCrr7txmEFQhmMPOazS6hjWSLwpNqxTdh+n4N2x6bqmL4LzT\/Li3y2CtOSnc8qm1AFuHReybBbOF6fpy0rl1fCwnjfb0lImxfZy6BKIi9LOb6ZUeX2ke9qd2aNZeQnRAY5zcoVBoi6Sp+xs7qrzGQnHofTExCnoI0aa4wlYdQI7+r0ZFIAw\/8Abf\/ewudar4cAAAAASUVORK5CYII=","height":77,"width":129}}
%---
%[output:2b46cb18]
%   data: {"dataType":"text","outputData":{"text":"\nLONG-TERM DISTURBANCE RESULTS\n","truncated":false}}
%---
%[output:364614e2]
%   data: {"dataType":"text","outputData":{"text":"PD arm angle at 30 s = -2.12210 deg\n","truncated":false}}
%---
%[output:7919b1ba]
%   data: {"dataType":"text","outputData":{"text":"PID arm angle at 30 s = -0.00499 deg\n","truncated":false}}
%---
%[output:4b6eb514]
%   data: {"dataType":"text","outputData":{"text":"\nInitial five-gain cost = 6.587187\n","truncated":false}}
%---
%[output:111e8b76]
%   data: {"dataType":"text","outputData":{"text":" \n Iteration   Func-count         f(x)         Procedure\n     0            1          6.58719         \n     1            6          6.32076         initial simplex\n     2            8          2.72183         expand\n     3            9          2.72183         reflect\n     4           10          2.72183         reflect\n     5           12          2.07904         expand\n     6           14          1.40225         expand\n     7           15          1.40225         reflect\n     8           17           0.1494         expand\n     9           19         0.122789         reflect\n    10           21         0.122789         contract inside\n    11           22         0.122789         reflect\n    12           24         0.122789         contract inside\n    13           25         0.122789         reflect\n    14           27         0.122789         contract inside\n    15           29         0.122789         contract inside\n    16           31         0.122789         contract inside\n    17           33        0.0700606         contract inside\n    18           34        0.0700606         reflect\n    19           36        0.0677866         reflect\n    20           38        0.0677866         contract inside\n    21           40        0.0646604         reflect\n    22           42        0.0646604         contract inside\n    23           44        0.0643852         reflect\n    24           45        0.0643852         reflect\n    25           47        0.0643852         contract inside\n    26           49        0.0643852         contract inside\n    27           51        0.0643852         contract inside\n    28           52        0.0643852         reflect\n    29           54        0.0643189         reflect\n    30           56         0.062239         contract inside\n    31           58         0.062239         contract inside\n    32           60         0.062239         contract inside\n    33           61         0.062239         reflect\n    34           63        0.0615637         contract inside\n    35           64        0.0615637         reflect\n    36           66        0.0615637         contract inside\n    37           68        0.0615637         contract inside\n    38           70        0.0607244         expand\n    39           71        0.0607244         reflect\n    40           73        0.0607244         contract inside\n    41           75        0.0607244         contract inside\n    42           76        0.0607244         reflect\n    43           77        0.0607244         reflect\n    44           79        0.0588649         expand\n    45           80        0.0588649         reflect\n    46           82        0.0588649         contract inside\n    47           84        0.0588649         contract inside\n    48           85        0.0588649         reflect\n    49           86        0.0588649         reflect\n    50           88        0.0576751         expand\n    51           89        0.0576751         reflect\n    52           91        0.0568894         expand\n    53           92        0.0568894         reflect\n    54           94        0.0553427         expand\n    55           95        0.0553427         reflect\n    56           97        0.0553427         contract inside\n    57           99        0.0553427         contract inside\n    58          101        0.0553427         contract outside\n    59          102        0.0553427         reflect\n    60          103        0.0553427         reflect\n    61          104        0.0553427         reflect\n    62          111        0.0553427         shrink\n    63          112        0.0553427         reflect\n    64          114        0.0553427         contract outside\n    65          116        0.0552583         reflect\n    66          118        0.0552583         contract inside\n    67          120        0.0548991         expand\n    68          122        0.0548991         contract inside\n    69          123        0.0548991         reflect\n    70          125        0.0548299         reflect\n    71          127        0.0548299         contract inside\n    72          129        0.0547447         reflect\n    73          131        0.0547447         contract inside\n    74          133        0.0543159         expand\n    75          134        0.0543159         reflect\n    76          135        0.0543159         reflect\n    77          137        0.0543159         contract inside\n    78          139        0.0542163         reflect\n    79          141        0.0541122         reflect\n    80          143        0.0541122         contract inside\n    81          145        0.0540962         reflect\n    82          147        0.0540962         contract inside\n    83          149        0.0540962         contract inside\n    84          151        0.0540962         contract inside\n    85          153        0.0540962         contract inside\n    86          155        0.0540941         reflect\n    87          157        0.0540941         contract inside\n    88          159        0.0540941         contract inside\n    89          161        0.0540941         contract inside\n    90          163        0.0540941         contract inside\n    91          165        0.0540941         contract inside\n    92          167        0.0540941         contract inside\n    93          169        0.0540941         contract inside\n    94          171        0.0540941         contract inside\n    95          173        0.0540941         contract inside\n    96          175        0.0540941         contract inside\n    97          177        0.0540941         contract inside\n    98          179        0.0540898         reflect\n    99          181        0.0540898         contract inside\n   100          183        0.0540898         contract inside\n   101          185        0.0540898         contract inside\n   102          187        0.0540898         contract inside\n   103          189        0.0540734         expand\n   104          190        0.0540734         reflect\n   105          192        0.0540433         expand\n   106          193        0.0540433         reflect\n   107          195        0.0540135         expand\n   108          196        0.0540135         reflect\n   109          198        0.0539688         expand\n   110          200          0.05391         expand\n   111          202          0.05391         contract inside\n   112          203          0.05391         reflect\n   113          205          0.05391         contract inside\n   114          206          0.05391         reflect\n   115          208        0.0538014         expand\n   116          209        0.0538014         reflect\n   117          211        0.0536841         expand\n   118          212        0.0536841         reflect\n   119          214        0.0535378         expand\n   120          216        0.0533212         expand\n   121          218        0.0533212         contract inside\n   122          220        0.0533212         contract inside\n   123          221        0.0533212         reflect\n   124          222        0.0533212         reflect\n   125          224        0.0530382         expand\n   126          226        0.0526867         expand\n   127          227        0.0526867         reflect\n   128          229        0.0526409         reflect\n   129          231        0.0520008         expand\n   130          233        0.0513551         expand\n   131          234        0.0513551         reflect\n   132          236        0.0506235         expand\n   133          237        0.0506235         reflect\n   134          239        0.0488036         expand\n   135          240        0.0488036         reflect\n   136          242        0.0488027         reflect\n   137          244        0.0467674         expand\n   138          245        0.0467674         reflect\n   139          247        0.0461225         reflect\n   140          249        0.0447196         expand\n   141          251        0.0447196         contract inside\n   142          253        0.0445812         reflect\n   143          255        0.0445812         contract inside\n   144          257        0.0444732         reflect\n   145          259        0.0440269         reflect\n   146          261        0.0440269         contract inside\n   147          263        0.0440269         contract inside\n   148          265        0.0440269         contract inside\n   149          267        0.0438875         reflect\n   150          269        0.0438875         contract inside\n   151          270        0.0438875         reflect\n   152          272        0.0437036         reflect\n   153          274        0.0437036         contract inside\n   154          276        0.0431126         expand\n   155          278        0.0431126         contract inside\n   156          279        0.0431126         reflect\n   157          280        0.0431126         reflect\n   158          282        0.0431126         contract inside\n   159          284        0.0426745         expand\n   160          285        0.0426745         reflect\n   161          287        0.0426745         contract inside\n   162          289        0.0426745         contract inside\n   163          291        0.0426745         contract inside\n   164          292        0.0426745         reflect\n   165          294        0.0426014         reflect\n   166          296        0.0426014         contract inside\n   167          298        0.0414864         expand\n   168          299        0.0414864         reflect\n   169          300        0.0414864         reflect\n   170          302        0.0414864         contract inside\n   171          304        0.0413972         reflect\n   172          306        0.0412864         reflect\n   173          308        0.0412864         contract inside\n   174          310        0.0412864         contract inside\n   175          311        0.0412864         reflect\n   176          313        0.0412787         reflect\n   177          315        0.0412128         reflect\n   178          317        0.0412128         contract inside\n   179          319        0.0411278         expand\n   180          321        0.0411275         reflect\n   181          323        0.0411061         reflect\n   182          325        0.0410732         reflect\n   183          327        0.0410229         reflect\n   184          329        0.0410035         reflect\n   185          331        0.0410035         contract inside\n   186          333        0.0409692         expand\n   187          334        0.0409692         reflect\n   188          336        0.0409692         contract inside\n   189          338        0.0409581         reflect\n   190          340        0.0409581         contract inside\n   191          342        0.0409541         reflect\n   192          344        0.0409541         contract inside\n   193          346        0.0409541         contract inside\n   194          348        0.0409541         contract inside\n   195          350        0.0409541         contract inside\n   196          352        0.0409541         contract inside\n   197          354        0.0409541         contract inside\n   198          356        0.0409541         contract inside\n   199          357        0.0409541         reflect\n   200          359        0.0409537         reflect\n   201          361        0.0409537         contract inside\n   202          363        0.0409537         contract inside\n   203          365        0.0409527         reflect\n   204          367        0.0409527         contract inside\n   205          369        0.0409481         expand\n   206          370        0.0409481         reflect\n   207          372        0.0409481         contract inside\n   208          373        0.0409481         reflect\n   209          375        0.0409442         expand\n   210          376        0.0409442         reflect\n   211          378        0.0409374         expand\n   212          379        0.0409374         reflect\n   213          380        0.0409374         reflect\n   214          382        0.0409362         expand\n   215          384        0.0409261         expand\n   216          385        0.0409261         reflect\n   217          386        0.0409261         reflect\n   218          387        0.0409261         reflect\n   219          388        0.0409261         reflect\n   220          390         0.040919         expand\n   221          391         0.040919         reflect\n   222          393        0.0409112         expand\n   223          394        0.0409112         reflect\n   224          396         0.040892         expand\n   225          397         0.040892         reflect\n   226          399         0.040877         expand\n   227          400         0.040877         reflect\n   228          402        0.0408491         expand\n   229          404        0.0408113         expand\n   230          405        0.0408113         reflect\n   231          407        0.0407853         expand\n   232          408        0.0407853         reflect\n   233          410        0.0407036         expand\n   234          411        0.0407036         reflect\n   235          412        0.0407036         reflect\n   236          414        0.0406937         reflect\n   237          416        0.0406937         contract inside\n   238          418        0.0406937         contract inside\n   239          420         0.040677         reflect\n   240          422         0.040677         contract inside\n   241          424        0.0406399         expand\n   242          426        0.0406399         contract inside\n   243          428        0.0406399         contract inside\n   244          429        0.0406399         reflect\n   245          431        0.0406399         contract inside\n   246          433        0.0406399         contract inside\n   247          434        0.0406399         reflect\n   248          436        0.0406399         contract inside\n   249          438        0.0406399         contract inside\n   250          439        0.0406399         reflect\n   251          440        0.0406399         reflect\n   252          441        0.0406399         reflect\n   253          443        0.0406399         contract inside\n   254          445        0.0406399         contract inside\n   255          447        0.0406399         contract inside\n   256          449        0.0406399         contract inside\n   257          451         0.040637         reflect\n   258          453         0.040637         contract inside\n   259          454         0.040637         reflect\n   260          456        0.0406345         reflect\n   261          457        0.0406345         reflect\n   262          459        0.0406345         contract inside\n   263          461        0.0406345         contract inside\n   264          463        0.0406345         contract inside\n   265          465        0.0406335         reflect\n   266          467        0.0406335         contract inside\n   267          469        0.0406335         contract inside\n   268          470        0.0406335         reflect\n   269          472        0.0406335         contract inside\n   270          473        0.0406335         reflect\n   271          475        0.0406335         contract inside\n   272          477        0.0406335         contract inside\n   273          478        0.0406335         reflect\n   274          480        0.0406326         reflect\n   275          482        0.0406326         contract inside\n   276          483        0.0406326         reflect\n   277          485        0.0406309         expand\n   278          486        0.0406309         reflect\n   279          488        0.0406309         contract inside\n   280          489        0.0406309         reflect\n   281          491        0.0406309         contract inside\n   282          493        0.0406304         reflect\n   283          494        0.0406304         reflect\n   284          496        0.0406298         expand\n   285          498        0.0406262         expand\n   286          499        0.0406262         reflect\n   287          500        0.0406262         reflect\n   288          501        0.0406262         reflect\n   289          502        0.0406262         reflect\n   290          504        0.0406242         expand\n   291          506        0.0406186         expand\n   292          507        0.0406186         reflect\n   293          509        0.0406146         expand\n   294          511        0.0406092         expand\n   295          513        0.0406035         expand\n   296          515        0.0406003         reflect\n   297          517        0.0405897         expand\n   298          519        0.0405706         expand\n   299          520        0.0405706         reflect\n   300          522         0.040552         expand\n   301          524        0.0405259         expand\n   302          525        0.0405259         reflect\n   303          527        0.0405018         expand\n   304          529        0.0404429         expand\n   305          530        0.0404429         reflect\n   306          531        0.0404429         reflect\n   307          533        0.0404024         reflect\n   308          534        0.0404024         reflect\n   309          536        0.0404024         contract inside\n   310          538        0.0403518         expand\n   311          539        0.0403518         reflect\n   312          541        0.0402773         expand\n   313          543        0.0402773         contract inside\n   314          544        0.0402773         reflect\n   315          546         0.040219         expand\n   316          548        0.0402143         reflect\n   317          549        0.0402143         reflect\n   318          551        0.0401642         reflect\n   319          553        0.0401642         contract inside\n   320          554        0.0401642         reflect\n   321          556        0.0401213         reflect\n   322          557        0.0401213         reflect\n   323          559        0.0401213         contract inside\n   324          560        0.0401213         reflect\n   325          562        0.0401213         contract inside\n   326          564        0.0401213         contract inside\n   327          566         0.040119         reflect\n   328          568        0.0400907         expand\n   329          570        0.0400907         contract inside\n   330          572        0.0400525         expand\n   331          574        0.0400525         contract inside\n   332          575        0.0400525         reflect\n   333          576        0.0400525         reflect\n   334          578        0.0400429         reflect\n   335          580        0.0400429         contract inside\n   336          582        0.0400429         contract inside\n   337          584        0.0400429         contract inside\n   338          585        0.0400429         reflect\n   339          587        0.0400422         reflect\n   340          589        0.0400422         contract inside\n   341          591        0.0400277         expand\n   342          593        0.0400187         reflect\n   343          595        0.0400187         contract inside\n   344          597        0.0399905         expand\n   345          598        0.0399905         reflect\n   346          600        0.0399905         contract inside\n   347          601        0.0399905         reflect\n   348          602        0.0399905         reflect\n   349          604        0.0399905         contract inside\n   350          606        0.0399553         expand\n   351          608        0.0399553         contract inside\n   352          610        0.0399553         contract inside\n   353          612        0.0399553         contract inside\n   354          614        0.0399553         contract outside\n   355          615        0.0399553         reflect\n   356          616        0.0399553         reflect\n   357          618        0.0399553         contract inside\n   358          620        0.0399427         expand\n   359          622        0.0399427         contract inside\n   360          624        0.0399427         contract inside\n   361          625        0.0399427         reflect\n   362          627        0.0399427         contract inside\n   363          629        0.0399427         contract inside\n   364          631        0.0399427         contract inside\n   365          632        0.0399427         reflect\n   366          633        0.0399427         reflect\n   367          635         0.039939         expand\n   368          637         0.039939         contract outside\n   369          638         0.039939         reflect\n   370          640        0.0399319         reflect\n   371          642        0.0399296         reflect\n   372          644        0.0399286         reflect\n   373          646        0.0399286         contract inside\n   374          648        0.0399286         contract inside\n   375          650        0.0399206         expand\n   376          652        0.0399206         contract inside\n   377          654        0.0399206         contract inside\n   378          656        0.0399206         contract inside\n   379          657        0.0399206         reflect\n   380          659        0.0399206         contract inside\n   381          660        0.0399206         reflect\n   382          662        0.0399145         expand\n   383          664        0.0399145         contract inside\n   384          665        0.0399145         reflect\n   385          666        0.0399145         reflect\n   386          668        0.0399145         contract inside\n   387          670        0.0399096         expand\n   388          672        0.0399088         reflect\n   389          674        0.0398971         expand\n   390          676        0.0398971         contract inside\n   391          677        0.0398971         reflect\n   392          678        0.0398971         reflect\n   393          680        0.0398945         reflect\n   394          682        0.0398945         contract inside\n   395          684        0.0398859         expand\n   396          685        0.0398859         reflect\n   397          687        0.0398859         contract inside\n   398          689        0.0398859         contract inside\n   399          691        0.0398859         contract inside\n   400          692        0.0398859         reflect\n   401          694        0.0398859         contract inside\n   402          696        0.0398859         contract inside\n   403          698        0.0398827         reflect\n   404          700        0.0398827         contract inside\n   405          702        0.0398827         contract inside\n   406          703        0.0398827         reflect\n   407          705        0.0398826         reflect\n   408          707        0.0398815         reflect\n   409          709        0.0398815         contract inside\n   410          710        0.0398815         reflect\n   411          712        0.0398815         contract inside\n   412          714        0.0398815         contract inside\n   413          716        0.0398796         reflect\n   414          718        0.0398796         contract inside\n   415          720        0.0398796         contract inside\n   416          722        0.0398795         reflect\n   417          723        0.0398795         reflect\n   418          725        0.0398795         contract inside\n   419          726        0.0398795         reflect\n   420          728        0.0398788         expand\n   421          730        0.0398788         contract inside\n   422          732        0.0398774         expand\n   423          734        0.0398774         contract inside\n   424          736        0.0398774         contract inside\n   425          737        0.0398774         reflect\n   426          738        0.0398774         reflect\n   427          740        0.0398757         expand\n   428          741        0.0398757         reflect\n   429          743        0.0398757         contract inside\n   430          745        0.0398736         expand\n   431          747        0.0398735         reflect\n   432          749        0.0398735         contract inside\n   433          750        0.0398735         reflect\n   434          752        0.0398701         expand\n   435          754        0.0398701         contract inside\n   436          756        0.0398671         expand\n   437          758        0.0398671         contract inside\n   438          760        0.0398671         contract inside\n   439          761        0.0398671         reflect\n   440          762        0.0398671         reflect\n   441          764        0.0398663         reflect\n   442          766        0.0398663         contract inside\n   443          768        0.0398663         contract inside\n   444          770        0.0398663         contract inside\n   445          772         0.039864         expand\n   446          773         0.039864         reflect\n   447          775         0.039864         contract inside\n   448          777         0.039864         contract inside\n   449          779         0.039864         contract inside\n   450          780         0.039864         reflect\n   451          782        0.0398621         expand\n   452          783        0.0398621         reflect\n   453          785        0.0398596         expand\n   454          787        0.0398596         contract inside\n   455          788        0.0398596         reflect\n   456          789        0.0398596         reflect\n   457          791        0.0398595         reflect\n   458          792        0.0398595         reflect\n   459          794        0.0398595         contract inside\n   460          796        0.0398595         contract outside\n   461          798        0.0398595         contract inside\n   462          800         0.039858         expand\n   463          802         0.039858         contract inside\n   464          803         0.039858         reflect\n   465          805         0.039858         contract inside\n   466          806         0.039858         reflect\n   467          808         0.039858         contract inside\n   468          810         0.039857         expand\n   469          812        0.0398559         expand\n   470          814        0.0398558         reflect\n   471          816        0.0398534         expand\n   472          817        0.0398534         reflect\n   473          819        0.0398527         expand\n   474          821        0.0398527         contract inside\n   475          823        0.0398493         expand\n   476          825        0.0398459         expand\n   477          827        0.0398459         contract inside\n   478          828        0.0398459         reflect\n   479          829        0.0398459         reflect\n   480          831        0.0398435         expand\n   481          833        0.0398435         contract inside\n   482          835        0.0398431         reflect\n   483          836        0.0398431         reflect\n   484          838        0.0398407         reflect\n   485          840        0.0398407         contract inside\n   486          841        0.0398407         reflect\n   487          843        0.0398407         contract inside\n   488          844        0.0398407         reflect\n   489          846        0.0398407         contract inside\n   490          848        0.0398407         contract inside\n   491          850        0.0398398         reflect\n   492          852        0.0398398         contract inside\n   493          854        0.0398398         contract inside\n   494          856        0.0398398         contract inside\n   495          858        0.0398398         contract inside\n   496          860        0.0398395         reflect\n   497          861        0.0398395         reflect\n   498          863        0.0398395         contract inside\n   499          865        0.0398395         contract inside\n   500          867        0.0398389         expand\n \nExiting: Maximum number of iterations has been exceeded\n         - increase MaxIter option.\n         Current function value: 0.039839 \n\n","truncated":false}}
%---
%[output:36803b6a]
%   data: {"dataType":"text","outputData":{"text":"Optimized PID\/PD gains:\n","truncated":false}}
%---
%[output:127318fb]
%   data: {"dataType":"text","outputData":{"text":"  -10.7987   -1.5037  -71.3774   -2.7185   -5.6003\n\n","truncated":false}}
%---
%[output:67f0a7b6]
%   data: {"dataType":"text","outputData":{"text":"Initial cost = 6.587187\n","truncated":false}}
%---
%[output:000292fb]
%   data: {"dataType":"text","outputData":{"text":"Optimized cost = 0.039839\n","truncated":false}}
%---
%[output:31a07495]
%   data: {"dataType":"text","outputData":{"text":"Exit flag = 0\n","truncated":false}}
%---
%[output:8889db10]
%   data: {"dataType":"text","outputData":{"text":"Optimized PID closed-loop poles:\n","truncated":false}}
%---
%[output:6270e0b6]
%   data: {"dataType":"text","outputData":{"text":" -20.7732 +30.6923i\n -20.7732 -30.6923i\n  -1.0796 + 6.1075i\n  -1.0796 - 6.1075i\n  -0.5429 + 0.0000i\n\n","truncated":false}}
%---
%[output:5ebe41b0]
%   data: {"dataType":"text","outputData":{"text":"Optimized PID\/PD is stable\n","truncated":false}}
%---
%[output:60b6a363]
%   data: {"dataType":"text","outputData":{"text":"\nFINAL PID PERFORMANCE\n","truncated":false}}
%---
%[output:44c0bd39]
%   data: {"dataType":"text","outputData":{"text":"Pendulum settling time = 1.191 s\n","truncated":false}}
%---
%[output:08ee8e71]
%   data: {"dataType":"text","outputData":{"text":"Arm settling time = 1.846 s\n","truncated":false}}
%---
%[output:06c9f698]
%   data: {"dataType":"text","outputData":{"text":"Peak arm angle = 10.291 deg\n","truncated":false}}
%---
%[output:6468bb0b]
%   data: {"dataType":"text","outputData":{"text":"Peak voltage = 6.229 V\n","truncated":false}}
%---
%[output:482f4b45]
%   data: {"dataType":"text","outputData":{"text":"RMS voltage = 0.185 V\n","truncated":false}}
%---
%[output:807c6a1c]
%   data: {"dataType":"text","outputData":{"text":"Voltage limit exceeded: 0\n","truncated":false}}
%---
%[output:8e477350]
%   data: {"dataType":"image","outputData":{"dataUri":"data:image\/png;base64,iVBORw0KGgoAAAANSUhEUgAAAKEAAABgCAYAAAB15RKnAAAAAXNSR0IArs4c6QAAD9BJREFUeF7tXX1wVcUVPw+RCqR8ByISDCCmVgU0QSJYMWNQqZCBzlAC0xFCKDB8ZBxBCMHO1E4NAcQZLDBSCCKISseiAi31Cxi0AS1IKdMiHynfpBETKKAkSnid377uzb7Nve\/du\/e9l9z3dv9J3r27e\/ec\/d2zu2fP\/q7P7\/f76f\/p2LFjlJ+fT+fPn+eXgv4uXLiQxo4dy64tWrSIVq1aZZrvjTfeoKysrKA8I0eOpLlz59LMmTNZmbKyMqqurmbPS05OZr87depEmzZtovnz5xN\/1rVr16ioqIj2799Pr776KnXu3JkKCgoa1WHWZtRx++230\/jx4xu1E+0pLS0l1I\/6Dh482ChP\/\/79jXaJN7meMjIyWB2tW7c21QOXZerUqTRv3jxDNtPMRIbMVvfDXQ\/VJ5BlyZIl9Oyzzxq6g755Gd5nuCn2QW5uLtP\/1q1bGz0eZe68805L\/clyi\/gRK\/OJIMQN3uniQ7t3784A0LdvX6Msb\/yaNWvovffeMxopCrN3714DAGZKiAUI8dKI7YAAHIAcPDU1NUGKXL58Oa1evTqos6IJQjP9hgOc2f1ogBD6M8NEqH5+8cUXac6cOYb+PvzwwyDDIre9EQjtCm\/2Btktq\/NpDQRZwl69evmthp1QqtIg1ECKlAa0JYyUJnU9yhpQBiEm51hoLF68OGiuqNwSXTBhNaAEQnnFKi5YoMmzZ88mrEITVfAePXooi64EQqw2MSdEki0hANjvpWPU7oN51OLbr5Ubpgt6SwODBg1iLiAVMPqcLkzgznj++edp3LhxDIgyCAHQn\/7hGq3IrqfUjrd4S5MuWnvq1Cn68ssv6dFHH6WWLVu6qMl7ReHDXbZsGe3evVsNhLKfMJwK4MhEuv\/++03nhByEM1P+SfljngxXXdzcr6urowsXLlBKSkrCgfC1116j9evXxwaE+\/bto2nTphGsITZaOnbsSGjAvffea4CJg\/DdX9xKD\/w4LW5AFk4QzJOrqqqYJUg0S4jNCuxyRd0SQsnYwsnOzqbi4mI6dOgQTZgwgYYNG2bMD9FRHIR\/f+5B6tkpcYbj2tpaqqyspNTU1IQDId+RijoI5a0t0TJgS2\/o0KHskgahBmG4UUO+73hhwiuAn3Dy5MnUu3dvWrlypbGJz0G4r2igtoROe8Oj+TFNQ5BI1C2hrB88eOLEiTRlyhQqLCxsNCec3ruKCp4c5FG1Om+2Xpi4WJgMGTLEL0fIhOoCHuaDhQn2nN98882gUCa9MNELE6evsK+6utoPvx\/8POEShmCE6CCmDwmhWAjbEXdMxDnhV1e+o8eW7afhd3ehjQUNK+hwz\/Hifb0wcTEcO3FWb9iwgQWyDh8+nBYsWMBWxWlpaUagq7wwGfDbPQaeal7K9iK2bLdZg9AFCCdOnOiHy0Xe\/zXT\/ujRo+nq1au0ZcsWNgTzrTtEDfPELWF6t7Z0pOob+kHLFlR3\/Qa7LQKx0zM72bW1T91NowZ0td3ZzTWjBqELEO7Zs8ePeV2oMHUGoJoaZgGxKyAmhOZv376dheaLlpDnmfLQrfT7TyvZz68W\/4T97Tr3k6A64E\/89YjeNGn9v5orxnS7bGjgH8\/0Vdu2Kyws9J8+fdr0LIX8XMwdP\/roIzp37hy71a9fPxo4cCAbmmVLyH\/vn5VGUzb\/h\/afq6Xu7VrS+cvX2S38Pzy9LZX97b82xNNZvKABZRDm5OSwg058iLUSlu+Y3HbbbbRu3Tp27gA7KElJSfTOO+9YgvB8yYMB0BU3zA9h+fbOuc8oM6bsMJ25WEtD+nSgpaN7BTXhm7p6atOqBfl8vmbdD3rbzsW2XUZGhp8PqeF6Ge6ZkydPspNjSPATXrp0KchNw+eEuA9QbZ3RADbMAwFAbOnFW9JzQpdzQiwwRGtmBRAxmhp5Qu2Y4H68r4hFPWkQugDhW2+95S8vL7flJ4TSubMa\/2NoxjlifhYZ10RLyBci8Wb1zORJZBC63rZLS0vzp6enE86R8hVuONDw8H7kk1fVIgj\/NCZxomjq6+tp8+bN9PDDD1O3bt3CqTCu7r\/\/\/vvRiSeU2Rj4YedQAIRmeXg\/\/u\/wboApQaf41wDC++HqU0mOzphwAIIxQHRQyw8GEPVhJ5Xu8G4ZBPOqnC+BxI5CubCAAedLOMe2d1WpW94UGvDZ3bazCmpVYW9oCkH1M5uvBnx2t+2arwi6ZV7XAAMhhllOzcYF4vM\/HO0EzRtPoovGiurL60rR7Y+tBnylpaV+eZ4nUoGJFGCys1qmARGpycRysRUptk8zC2cTpy7xNl2Rp2WhaPbsyu6TI6tFAkgENmAVzC0hrCAc23xhInYAZ2WART169CgL85Kta2zhEf2n8ZdOHhHEEDezcLfotyw6T+DGafDgwWyDwsxboiJ7IxcNj5BBvCAYTEUQygq1eqDVUB4d1cS+Vm4NOnTowB7+xBNPGLtG\/B7XG17qkpISWrp0qe3NgNhLpP5E0TBx1lunslv6CWVlopny0MMDGnDQCZSy\/A05fvw4yws63REjRqhL2ExLImjj8uXL1LVr10ZyIsADlhGHwRF1Lv9upiIpN2vbtm2Myvnll19mvmFximaXuc3ST6gCQixi4LAEIRKSJkVS7lvPFcSOyYwZM9gUjFt9YGj27NmMLCFU5L5v1KhRfnHI5dKbgfCFF16gXbt2UUVFBcuGE3cDBgxg+86whAAhEgiRkFYN8yUMKRIIkQ4fPkw5OTkJx8Dw2WefsQAY8NEogdDKRWMGwrVr1zLuGZClA9l8eOYM7xiOwZbPQZhIVCCJHEXDaUAAQlhBztRmezh2AkKE9sO8Au3t27cPGv85IEUQls99gH6U0tZzQ4tKgzUIx7PofICQD792F2VsOM7LywuKCUQnmFlCIB7fweAraNE1wV0006dPp7HbA\/x84wam0Ipxd6n0qefKaBAGglo3btzI+g5TPLvuKbZjIu6IhOp9cbcE+WRnJPebXRpVxqrBYaZ4DOU301Eig1AMam3Tpo3xTRjbzmonJJlyFI1ZVI0Y1IrOwmm7REiai8YFF40TEAJMojV8+umnaefOnUGUwTIIcaouEXgK9Wk7F6ftEN4Pz\/\/HH38c1qMv7x3PmjWL2rVrR6+88orl4Xcz1oXPiwbRHV3bxJWBTOTh2DVJpl1WLrzp3A\/Iw7jhmuHnkDmiZEvIQThyxQH6a8UlA3jxdhJPg9DFaTsnw7HsrO7Tpw898sgjIRkYuK+Qc88YznCBIOlMTS2NXHmAcvsl029y7\/CkhdQgjBEIrfaOzQiROJI4Yyvnn8H88HRNLY25rwtz31ytq6fevyo3gIf7KIM0etUhw3ri+vYZ\/Sn5h61o4+dV9PaBrxhrAxI+VTGgRxJdqbtBFRe+bTIQA4i33JI4JwxFRWPX5IuSEUrnTBwddHICQnxI50abLpSf2Z5mZHWkzOUnWZv3zUwz\/sfKOeN3gevpya3oyIXvDNcO56xpMkTpBzvWgDIXjRN+Qqu9Y5mLZlz+VLoy9DkGQlg8DLd7T11lq2SsljkvzeBeSVR+ouF6\/Q0\/pT63N8gqbp12DyUn3Uzgq+FzStQD6zfsrk60+9glRj0nWsUWPh+Bugb1yYlT2jR8apxYXpXko0BBP\/mp\/vp1+v76dWYJ+XXTOlEEzRL\/BioJJN4WG7\/RbkNCf0COxhIH6g6Z12XZc+fOEmJPv1iYG31LaLV3LDMwgET7oWfKaNu\/yXDPYAjO7Z9M6ybcQ7krD9CnxxsWKZ\/MGUh3d08y+mzFrjOUl5lCnZNuVsFGk5TRc8IYzQlD7R3znufL9bV\/\/Av9bEOAQo4nM3dNvBAkaRDGCISh9o5lEL7+7gc0Yt0ZSxDCMsaTE1uD0AUIQZJp9zB7uL1jII5bwnVv\/5lGvR5gaOUpngmSEhmErgmRAMJwtB4cRHb3jjEnfPzxx2lT658bAMRqeesE9W\/iNslEz8FDNSGSi71jq3hCK0IksV\/MghZxzgDhXvAbXX5sEVshIyV9sohaVh910K06q5c04IoQyQqEdhRgFbSoCZHsaC++8rgiRLIKapVVZOfMaXypVUsTKw34wNQq+vlCPVhkZkA++fR9rBqtnxNfGnC0bRdfomtpmosGNAibS08kcDsiCkJNiBRAkiZEKqCDBw82OoNk9Z5ZgtApNZwmRBpr6FiFFMgLhtDO4lRFdlMQqlDDiQ\/XhEgNRFJ2z956AYRmbYwKIZIKNZzIwICVNgiRykpKHBMifX3TTZZ90aW+XqmfolHn8StXLAmRrlRUUOnChVQ0fz71SkujEydPBv02EyJUG5FfRfZoyG1WZ0QIkeTwfhVqOM7KxQmRsGPyyy1bHINmcojvf6ypqnJcHwp4oc5QbYQMKrLHWm5XhEhWZ0xUWbmgNOwdF2Zns\/1jJ+lIq1aW2dO\/C0RdO02xqhMvL4ii8jMzHRMihWoj5FWRPVZyo334mA7\/oI4SIZJVZLUKCDkhEkAIcpzMzEynmPFsfn3ueD7rcyVCJKeWECjhB5vklRBIIUGIBBCCl0T14ypeRGIih3Lx8D1lQiQnIJQ\/NWvGWQ1CpIIFL1H55tUahF58mxTaLB5+VyJEcgJCrJzxeVkcakHq2bOnwVWI3yIhkurJKwUdNIsi2hIGRr+IEiKZzQkBwkmTJhnUcGBfwOEnkQqWMzAkEkEm3gINQvUpmKNtu1CfkODmSIMw1fHquFmYcheNcM1F44QGJNQnJDQIa6myspJSUzUIneLZkSV0wsDA6T6cNkjn964GVNcBUQOhd1WpW66qgZiB0MpPKA\/HIEzfUdhPVR7PldPOahckmU7mhKH8hCIItbM6QByfKClqCxOzcKxwfkIo3W2DvNpx2kUTYRdNqHhCO35CbQm1JXRiTBotTFTiCc1YufTesZNu8HZet6NfxD41q+eE2k+oangi8qlZmS4Yw\/GOHTt0AIO3DZzt1rsmRHISwGDXWQ0Qjs\/JoQlPPWVbEGSMVUg6b5RK2LxVOzkh0ughQyglRIS4mUK8HN4PeXhAq7IlRFArKpLZFKyCWsP5CTkhkg7vt\/\/+xUt4P\/+0iH3JAzkdDcd2\/ISoFEBse+KE07bQkZut6YHTv\/\/ecX0o4IU6Q7URMqjIHmu5XREiORmO5S86iZ+aV0KILqQ14NQSQmMiW6v4qVmtTa0BVQ04CmBQfYgupzUQSgMahBofTa6BiIJQEyIF+lMTIkWIEMnp66EJkTQhEjATMUIkpwCUH64JkTQhUlZWFtklg4rIcGxFGQZGBrtUxCrAb6oyGG4vXrxI+PRGUVERiXLKXzQw+8JBU7U7Gs8VD7\/BPyy67ezKHlEQghAJbwC3jGBkiEcQ8s6UXz5cl99+AHb27NlUXFwcdDQ2GoCIdZ187puXl8f6WVV2DUIXPZfIIOSyQ338i2CqIPwfGHgLs5ddEREAAAAASUVORK5CYII=","height":77,"width":129}}
%---
