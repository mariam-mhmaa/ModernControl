%[text] Initialising Pendulum Model
% Load physical parameters and matrices
run('DODO/SystemParameters.mlx'); %[output:77ab3a89]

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
disp('Voltage-input state-space model:'); %[output:1347c274]
sys_voltage %[output:17f12fae]

disp('Open-loop eigenvalues:'); %[output:91c2b9de]
disp(eig(A_v)); %[output:2f77b158]

disp('Controllability rank:'); %[output:6eee610a]
disp(rank(ctrb(A_v,B_v))); %[output:063527a2]
%[text] Extract Voltage to Pendulum Transfer Function
% Voltage to pendulum angle
G_pendulum = minreal(tf(sys_voltage(2,1)));

% Voltage to arm angle
G_arm = minreal(tf(sys_voltage(1,1)));

disp('Voltage-to-pendulum transfer function:'); %[output:13d34d61]
G_pendulum %[output:1484e980]

disp('Voltage-to-arm transfer function:'); %[output:06549551]
G_arm %[output:5a68788c]

% Display poles and zeros of pendulum plant
disp('Pendulum plant poles:'); %[output:1a1dfdd8]
disp(pole(G_pendulum)); %[output:252dfc12]

disp('Pendulum plant zeros:'); %[output:02d990dc]
disp(zero(G_pendulum)); %[output:3f893ac4]

%[text] Analyzing single loop PID feasibility
% Extract numerator and denominator
[num,den] = tfdata(G_pendulum,'v');

disp('Pendulum numerator coefficients:'); %[output:0085bae8]
disp(num); %[output:26af57db]

disp('Pendulum denominator coefficients:'); %[output:34c11bc9]
disp(den); %[output:021bcb64]

% Symbolic PID characteristic polynomial
syms s Kp Ki Kd real

Gp = poly2sym(num,s)/poly2sym(den,s);

% Ideal PID controller
Cpid = Kp + Ki/s + Kd*s;

% Closed-loop characteristic expression
char_expr = ...
    simplify(1 + Cpid*Gp);

[num_char,~] = numden(char_expr);

disp('PID characteristic polynomial:'); %[output:24b5c851]
disp(collect(expand(num_char),s)); %[output:6a133f85]
%[text] PID Stability Conditions
% Define symbolic PID gains
syms Kp Ki Kd real

% Characteristic polynomial coefficients
a2 = 13.78 - 29.47*Kd;
a1 = -221.5 - 29.47*Kp;
a0 = -2138 - 29.47*Ki;

disp('Routh-Hurwitz stability conditions:'); %[output:84df3ed8]

disp('Condition 1: a2 > 0'); %[output:5088202d]
disp(solve(a2 > 0, Kd)); %[output:9d633a1a]

disp('Condition 2: a1 > 0'); %[output:8b538b20]
disp(solve(a1 > 0, Kp)); %[output:2390b194]

disp('Condition 3: a0 > 0'); %[output:9e250d64]
disp(solve(a0 > 0, Ki)); %[output:6ef56fc2]

disp('Condition 4: a2*a1 > a0'); %[output:748cd8de]
disp(expand(a2*a1-a0)); %[output:7b7679f3]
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

disp('Full-system PID characteristic polynomial:'); %[output:3ccc53ac]
disp(collect(expand(char_full),s)); %[output:7bd0ce5b]

% Check whether a zero eigenvalue is unavoidable
disp('Characteristic polynomial evaluated at s = 0:'); %[output:1af8ee74]
disp(simplify(subs(char_full,s,0))); %[output:1bb9f0f9]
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

disp('Augmented PID characteristic polynomial:'); %[output:25de90b8]
disp(collect(expand(char_aug),s)); %[output:4e765f2b]

% Check constant term
disp('Characteristic polynomial evaluated at s = 0:'); %[output:70ac77fd]
disp(simplify(subs(char_aug,s,0))); %[output:9f557625]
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

disp('New characteristic polynomial at s = 0:'); %[output:86ce010a]
disp(vpa(constant_term,6)); %[output:300ecb83]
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

fprintf('Augmented system controllability rank = %d\n', ... %[output:group:28157a51] %[output:996a016a]
    rank_aug); %[output:group:28157a51] %[output:996a016a]

fprintf('Number of augmented states = %d\n', ... %[output:group:94973cad] %[output:93b15c6b]
    size(A_aug,1)); %[output:group:94973cad] %[output:93b15c6b]

if rank_aug == size(A_aug,1) %[output:group:9ab8244e]
    disp('Augmented system is fully controllable'); %[output:5f7c9fcc]
else
    disp('Augmented system is NOT fully controllable');
end %[output:group:9ab8244e]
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

disp('Initial PD closed-loop eigenvalues:'); %[output:67073d26]
disp(poles_PD); %[output:7b994f81]

% Check stability
if all(real(poles_PD) < 0) %[output:group:7ab37ad9]
    disp('PD controller is stable'); %[output:373dd871]
else
    disp('PD controller is unstable');
end %[output:group:7ab37ad9]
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
figure; %[output:9a0e833a]

subplot(3,1,1); %[output:9a0e833a]
plot(t_PD,theta1_PD,'LineWidth',1.5); %[output:9a0e833a]
grid on; %[output:9a0e833a]
ylabel('Pendulum (deg)'); %[output:9a0e833a]
title('PD Closed-Loop Response'); %[output:9a0e833a]

subplot(3,1,2); %[output:9a0e833a]
plot(t_PD,theta0_PD,'LineWidth',1.5); %[output:9a0e833a]
grid on; %[output:9a0e833a]
ylabel('Arm (deg)'); %[output:9a0e833a]

subplot(3,1,3); %[output:9a0e833a]
plot(t_PD,V_PD,'LineWidth',1.5); %[output:9a0e833a]
grid on; %[output:9a0e833a]
xlabel('Time (s)'); %[output:9a0e833a]
ylabel('Motor Voltage (V)'); %[output:9a0e833a]

% Display important results
fprintf('Initial pendulum angle = %.3f deg\n',theta1_PD(1)); %[output:04f07f83]
fprintf('Maximum arm angle = %.3f deg\n',max(abs(theta0_PD))); %[output:8307faff]
fprintf('Maximum voltage = %.3f V\n',max(abs(V_PD))); %[output:3b1182d3]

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
fprintf('\nPD PERFORMANCE RESULTS\n'); %[output:7ea78582]
fprintf('Pendulum settling time = %.3f s\n',Ts_pend); %[output:0262a962]
fprintf('Arm settling time = %.3f s\n',Ts_arm); %[output:25e85893]
fprintf('Peak pendulum angle = %.3f deg\n',peak_pend); %[output:6764812f]
fprintf('Peak arm angle = %.3f deg\n',peak_arm); %[output:7b0dc480]
fprintf('Peak motor voltage = %.3f V\n',peak_voltage); %[output:906dd269]
fprintf('RMS motor voltage = %.3f V\n',rms_voltage); %[output:3f1d847e]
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

fprintf('Initial PD cost = %.6f\n',J_initial); %[output:8aa93488]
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
[K_opt,J_opt,exitflag] = fminsearch( ... %[output:group:67965700] %[output:959c138b]
    cost_function,K0,options); %[output:group:67965700] %[output:959c138b]

% Display results
disp('Optimized PD gains:'); %[output:3319de09]
disp(K_opt); %[output:462d8079]

fprintf('Initial cost = %.6f\n',J_initial); %[output:77ddc56e]
fprintf('Optimized cost = %.6f\n',J_opt); %[output:7691a5d6]
fprintf('Optimization exit flag = %d\n',exitflag); %[output:120ad922]

% Verify closed-loop eigenvalues
Acl_opt = A_v - B_v*K_opt;
poles_opt = eig(Acl_opt);

disp('Optimized closed-loop eigenvalues:'); %[output:359e2825]
disp(poles_opt); %[output:4dd87964]

if all(real(poles_opt) < 0) %[output:group:8e7cf572]
    disp('Optimized controller is stable'); %[output:194bb3ca]
else
    disp('Optimized controller is unstable');
end %[output:group:8e7cf572]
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
figure; %[output:3e637fa1]

subplot(3,1,1); %[output:3e637fa1]
plot(t_test,pend_initial,'--','LineWidth',1.5); %[output:3e637fa1]
hold on; %[output:3e637fa1]
plot(t_test,pend_opt,'LineWidth',1.5); %[output:3e637fa1]
grid on; %[output:3e637fa1]
ylabel('Pendulum (deg)'); %[output:3e637fa1]
title('Initial vs Optimized PD'); %[output:3e637fa1]
legend('Initial','Optimized'); %[output:3e637fa1]

subplot(3,1,2); %[output:3e637fa1]
plot(t_test,arm_initial,'--','LineWidth',1.5); %[output:3e637fa1]
hold on; %[output:3e637fa1]
plot(t_test,arm_opt,'LineWidth',1.5); %[output:3e637fa1]
grid on; %[output:3e637fa1]
ylabel('Arm (deg)'); %[output:3e637fa1]
legend('Initial','Optimized'); %[output:3e637fa1]

subplot(3,1,3); %[output:3e637fa1]
plot(t_test,V_initial,'--','LineWidth',1.5); %[output:3e637fa1]
hold on; %[output:3e637fa1]
plot(t_test,V_optimized,'LineWidth',1.5); %[output:3e637fa1]
grid on; %[output:3e637fa1]
xlabel('Time (s)'); %[output:3e637fa1]
ylabel('Motor Voltage (V)'); %[output:3e637fa1]
legend('Initial','Optimized'); %[output:3e637fa1]

% Display peak measurements
fprintf('\nINITIAL VS OPTIMIZED PD\n'); %[output:922d686f]
fprintf('Initial peak arm angle = %.3f deg\n', ... %[output:group:6a9e4707] %[output:4503c243]
    max(abs(arm_initial))); %[output:group:6a9e4707] %[output:4503c243]
fprintf('Optimized peak arm angle = %.3f deg\n', ... %[output:group:26581ffe] %[output:4882d387]
    max(abs(arm_opt))); %[output:group:26581ffe] %[output:4882d387]

fprintf('Initial peak voltage = %.3f V\n', ... %[output:group:4390297a] %[output:98cf49b6]
    max(abs(V_initial))); %[output:group:4390297a] %[output:98cf49b6]
fprintf('Optimized peak voltage = %.3f V\n', ... %[output:group:47b433dc] %[output:06815949]
    max(abs(V_optimized))); %[output:group:47b433dc] %[output:06815949]

fprintf('Initial RMS voltage = %.3f V\n', ... %[output:group:4f058a01] %[output:74683732]
    sqrt(mean(V_initial.^2))); %[output:group:4f058a01] %[output:74683732]
fprintf('Optimized RMS voltage = %.3f V\n', ... %[output:group:7f2f0278] %[output:77d34491]
    sqrt(mean(V_optimized.^2))); %[output:group:7f2f0278] %[output:77d34491]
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
fprintf('\nSETTLING TIME COMPARISON\n'); %[output:576e233f]
fprintf('Initial pendulum: %.3f s\n',Ts_pend_initial); %[output:92532418]
fprintf('Optimized pendulum: %.3f s\n',Ts_pend_opt); %[output:853c39df]
fprintf('Initial arm: %.3f s\n',Ts_arm_initial); %[output:4a844939]
fprintf('Optimized arm: %.3f s\n',Ts_arm_opt); %[output:3981c95b]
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

disp('PID trial closed-loop eigenvalues:'); %[output:59d65b4f]
disp(poles_PID_trial); %[output:3cca2660]

% Stability check
if all(real(poles_PID_trial) < 0) %[output:group:3fcced97]
    disp('Augmented PID trial is stable'); %[output:90256198]
else
    disp('Augmented PID trial is unstable');
end %[output:group:3fcced97]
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

disp(results_table); %[output:4ebe7f08]
%[text] Compare Integral Gain Responses

%% STEP 18 - Compare Integral Gain Responses

% Integral gains to compare
Ki_test_values = [-0.5 -2 -5 -10];

% Initial condition (5 physical states)
x0_PID = [0; 0; deg2rad(5); 0; 0];

% Simulation time
t_PID = (0:0.001:5)';

figure; %[output:2caf1510]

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
    subplot(3,1,1); %[output:2caf1510]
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

for k = 1:3 %[output:group:9c9ba4da]
    subplot(3,1,k); %[output:2caf1510]
    legend("Ki = " + labels,'Location','best');
end %[output:group:9c9ba4da]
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

disp(results_PID); %[output:1f037155]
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
figure; %[output:646d833c]

subplot(3,1,1); %[output:646d833c]
plot(t_dist,arm_PD_dist,'--','LineWidth',1.5); %[output:646d833c]
hold on; %[output:646d833c]
plot(t_dist,arm_PID_dist,'LineWidth',1.5); %[output:646d833c]
grid on; %[output:646d833c]
ylabel('Arm (deg)'); %[output:646d833c]
title('Constant Disturbance Rejection'); %[output:646d833c]
legend('PD','PID'); %[output:646d833c]

subplot(3,1,2); %[output:646d833c]
plot(t_dist,pend_PD_dist,'--','LineWidth',1.5); %[output:646d833c]
hold on; %[output:646d833c]
plot(t_dist,pend_PID_dist,'LineWidth',1.5); %[output:646d833c]
grid on; %[output:646d833c]
ylabel('Pendulum (deg)'); %[output:646d833c]
legend('PD','PID'); %[output:646d833c]

subplot(3,1,3); %[output:646d833c]
plot(t_dist,V_PD_dist,'--','LineWidth',1.5); %[output:646d833c]
hold on; %[output:646d833c]
plot(t_dist,V_PID_dist,'LineWidth',1.5); %[output:646d833c]
grid on; %[output:646d833c]
xlabel('Time (s)'); %[output:646d833c]
ylabel('Voltage (V)'); %[output:646d833c]
legend('PD','PID'); %[output:646d833c]

% Final errors
fprintf('\nDISTURBANCE REJECTION RESULTS\n'); %[output:45c99321]
fprintf('PD final arm angle = %.4f deg\n',arm_PD_dist(end)); %[output:2999e48c]
fprintf('PID final arm angle = %.4f deg\n',arm_PID_dist(end)); %[output:72c3983f]

fprintf('PD final pendulum angle = %.4f deg\n',pend_PD_dist(end)); %[output:8bd217ca]
fprintf('PID final pendulum angle = %.4f deg\n',pend_PID_dist(end)); %[output:13f2908c]

fprintf('PD peak voltage = %.3f V\n',max(abs(V_PD_dist))); %[output:1da7f6f8]
fprintf('PID peak voltage = %.3f V\n',max(abs(V_PID_dist))); %[output:91369479]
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
figure; %[output:1680fea2]
plot(t_long,arm_PD_long,'--','LineWidth',1.5); %[output:1680fea2]
hold on; %[output:1680fea2]
plot(t_long,arm_PID_long,'LineWidth',1.5); %[output:1680fea2]

grid on; %[output:1680fea2]
xlabel('Time (s)'); %[output:1680fea2]
ylabel('Arm Angle (deg)'); %[output:1680fea2]
title('Long-Term Constant Disturbance Rejection'); %[output:1680fea2]
legend('PD','PID'); %[output:1680fea2]

% Print final errors
fprintf('\nLONG-TERM DISTURBANCE RESULTS\n'); %[output:6c187960]
fprintf('PD arm angle at 30 s = %.5f deg\n',arm_PD_long(end)); %[output:7acd5aa2]
fprintf('PID arm angle at 30 s = %.5f deg\n',arm_PID_long(end)); %[output:9e4ee1bf]
%[text] Joint PID Gain Optimisation

%% STEP 22 - Joint PID Gain Optimization

% Starting gains from previous results
K5_initial = [K_opt, -2];

% Updated cost function with 1.2 s settling-time target
cost_PID5 = @(K) pid5_cost(K,A_v,B_v,B);

% Evaluate starting cost
J5_initial = cost_PID5(K5_initial);

fprintf('\nInitial five-gain cost = %.6f\n',J5_initial); %[output:43d69068]

% Optimization settings
options5 = optimset( ...
    'Display','iter', ...
    'MaxIter',500, ...
    'MaxFunEvals',2000, ...
    'TolX',1e-5, ...
    'TolFun',1e-7);

% Optimize all five gains
[K5_opt,J5_opt,exitflag5] = fminsearch( ... %[output:group:6616ff40] %[output:82eb347a]
    cost_PID5,K5_initial,options5); %[output:group:6616ff40] %[output:82eb347a]

% Display optimized gains
disp('Optimized PID/PD gains:'); %[output:852ca1f2]
disp(K5_opt); %[output:4bff9bbd]

fprintf('Initial cost = %.6f\n',J5_initial); %[output:0fd6c025]
fprintf('Optimized cost = %.6f\n',J5_opt); %[output:18b38148]
fprintf('Exit flag = %d\n',exitflag5); %[output:806ac247]

% Construct optimized closed-loop matrix
K_PD_new = K5_opt(1:4);
Ki_new = K5_opt(5);

Acl_PID_new = [
    A_v - B_v*K_PD_new, -B_v*Ki_new;
    C_arm_int, 0
    ];

% Verify stability
poles_PID_new = eig(Acl_PID_new);

disp('Optimized PID closed-loop poles:'); %[output:3cce0d56]
disp(poles_PID_new); %[output:836d1216]

if all(real(poles_PID_new)<0) %[output:group:599538ca]
    disp('Optimized PID/PD is stable'); %[output:3aa08a5b]
else
    disp('Optimized PID/PD is unstable');
end %[output:group:599538ca]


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

fprintf('\nFINAL PID PERFORMANCE\n'); %[output:58719600]
fprintf('Pendulum settling time = %.3f s\n',Ts_p); %[output:758dd0d9]
fprintf('Arm settling time = %.3f s\n',Ts_a); %[output:5be64135]
fprintf('Peak arm angle = %.3f deg\n',max(abs(arm_final))); %[output:5316b45f]
fprintf('Peak voltage = %.3f V\n',max(abs(V_final))); %[output:2a9ce404]
fprintf('RMS voltage = %.3f V\n',sqrt(mean(V_final.^2))); %[output:4333444d]

% Check voltage command against assumed supply limit
V_limit = 12;
fprintf('Voltage limit exceeded: %d\n', ... %[output:group:8fa3b33c] %[output:53a083d8]
    any(abs(V_final)>V_limit)); %[output:group:8fa3b33c] %[output:53a083d8]

%% Plot responses

figure; %[output:91e24d30]

subplot(3,1,1); %[output:91e24d30]
plot(t_final,pend_final,'LineWidth',1.5); %[output:91e24d30]
grid on; %[output:91e24d30]
ylabel('Pendulum (deg)'); %[output:91e24d30]
title('Final Optimized PID - Linear Model'); %[output:91e24d30]

subplot(3,1,2); %[output:91e24d30]
plot(t_final,arm_final,'LineWidth',1.5); %[output:91e24d30]
grid on; %[output:91e24d30]
ylabel('Arm (deg)'); %[output:91e24d30]

subplot(3,1,3); %[output:91e24d30]
plot(t_final,V_final,'LineWidth',1.5); %[output:91e24d30]
hold on; %[output:91e24d30]
yline(V_limit,'r--'); %[output:91e24d30]
yline(-V_limit,'r--'); %[output:91e24d30]
grid on; %[output:91e24d30]
ylabel('Voltage (V)'); %[output:91e24d30]
xlabel('Time (s)'); %[output:91e24d30]


%[appendix]{"version":"1.0"}
%---
%[metadata:view]
%   data: {"layout":"onright","rightPanelPercent":63.2}
%---
%[output:77ab3a89]
%   data: {"dataType":"text","outputData":{"text":"DODO Pendulum Parameters Loaded Successfully.\n","truncated":false}}
%---
%[output:1347c274]
%   data: {"dataType":"text","outputData":{"text":"Voltage-input state-space model:\n","truncated":false}}
%---
%[output:17f12fae]
%   data: {"dataType":"text","outputData":{"text":"\nsys_voltage =\n \n  A = \n           x1      x2      x3      x4\n   x1       0       1       0       0\n   x2       0  -13.78  -74.35       0\n   x3       0       0       0       1\n   x4       0    12.3   221.5       0\n \n  B = \n           u1\n   x1       0\n   x2   33.02\n   x3       0\n   x4  -29.47\n \n  C = \n       x1  x2  x3  x4\n   y1   1   0   0   0\n   y2   0   0   1   0\n \n  D = \n       u1\n   y1   0\n   y2   0\n \nContinuous-time state-space model.\n<a href=\"matlab:disp(char([10 32 32 32 32 32 32 32 32 32 32 32 32 32 32 32 32 65 58 32 91 52 215 52 32 100 111 117 98 108 101 93 10 32 32 32 32 32 32 32 32 32 32 32 32 32 32 32 32 66 58 32 91 52 215 49 32 100 111 117 98 108 101 93 10 32 32 32 32 32 32 32 32 32 32 32 32 32 32 32 32 67 58 32 91 50 215 52 32 100 111 117 98 108 101 93 10 32 32 32 32 32 32 32 32 32 32 32 32 32 32 32 32 68 58 32 91 50 215 49 32 100 111 117 98 108 101 93 10 32 32 32 32 32 32 32 32 32 32 32 32 32 32 32 32 69 58 32 91 93 10 32 32 32 32 32 32 32 32 32 32 79 102 102 115 101 116 115 58 32 91 93 10 32 32 32 32 32 32 32 32 32 32 32 83 99 97 108 101 100 58 32 48 10 32 32 32 32 32 32 32 32 83 116 97 116 101 78 97 109 101 58 32 123 52 215 49 32 99 101 108 108 125 10 32 32 32 32 32 32 32 32 83 116 97 116 101 80 97 116 104 58 32 123 52 215 49 32 99 101 108 108 125 10 32 32 32 32 32 32 32 32 83 116 97 116 101 85 110 105 116 58 32 123 52 215 49 32 99 101 108 108 125 10 32 32 32 32 73 110 116 101 114 110 97 108 68 101 108 97 121 58 32 91 48 215 49 32 100 111 117 98 108 101 93 10 32 32 32 32 32 32 32 73 110 112 117 116 68 101 108 97 121 58 32 48 10 32 32 32 32 32 32 79 117 116 112 117 116 68 101 108 97 121 58 32 91 50 215 49 32 100 111 117 98 108 101 93 10 32 32 32 32 32 32 32 32 73 110 112 117 116 78 97 109 101 58 32 123 39 39 125 10 32 32 32 32 32 32 32 32 73 110 112 117 116 85 110 105 116 58 32 123 39 39 125 10 32 32 32 32 32 32 32 73 110 112 117 116 71 114 111 117 112 58 32 91 49 215 49 32 115 116 114 117 99 116 93 10 32 32 32 32 32 32 32 79 117 116 112 117 116 78 97 109 101 58 32 123 50 215 49 32 99 101 108 108 125 10 32 32 32 32 32 32 32 79 117 116 112 117 116 85 110 105 116 58 32 123 50 215 49 32 99 101 108 108 125 10 32 32 32 32 32 32 79 117 116 112 117 116 71 114 111 117 112 58 32 91 49 215 49 32 115 116 114 117 99 116 93 10 32 32 32 32 32 32 32 32 32 32 32 32 78 111 116 101 115 58 32 91 48 215 49 32 115 116 114 105 110 103 93 10 32 32 32 32 32 32 32 32 32 85 115 101 114 68 97 116 97 58 32 91 93 10 32 32 32 32 32 32 32 32 32 32 32 32 32 78 97 109 101 58 32 39 39 10 32 32 32 32 32 32 32 32 32 32 32 32 32 32 32 84 115 58 32 48 10 32 32 32 32 32 32 32 32 32 84 105 109 101 85 110 105 116 58 32 39 115 101 99 111 110 100 115 39 10 32 32 32 32 32 83 97 109 112 108 105 110 103 71 114 105 100 58 32 91 49 215 49 32 115 116 114 117 99 116 93 10]))\">Model Properties<\/a>\n","truncated":false}}
%---
%[output:91c2b9de]
%   data: {"dataType":"text","outputData":{"text":"Open-loop eigenvalues:\n","truncated":false}}
%---
%[output:2f77b158]
%   data: {"dataType":"text","outputData":{"text":"         0\n  -19.5182\n   -7.9845\n   13.7200\n\n","truncated":false}}
%---
%[output:6eee610a]
%   data: {"dataType":"text","outputData":{"text":"Controllability rank:\n","truncated":false}}
%---
%[output:063527a2]
%   data: {"dataType":"text","outputData":{"text":"     4\n\n","truncated":false}}
%---
%[output:13d34d61]
%   data: {"dataType":"text","outputData":{"text":"Voltage-to-pendulum transfer function:\n","truncated":false}}
%---
%[output:1484e980]
%   data: {"dataType":"text","outputData":{"text":"\nG_pendulum =\n \n        -29.47 s + 2.004e-14\n  --------------------------------\n  s^3 + 13.78 s^2 - 221.5 s - 2138\n \nContinuous-time transfer function.\n<a href=\"matlab:disp(char([10 32 32 32 32 32 32 32 78 117 109 101 114 97 116 111 114 58 32 123 91 48 32 48 32 45 50 57 46 52 55 48 49 32 50 46 48 48 52 51 101 45 49 52 93 125 10 32 32 32 32 32 68 101 110 111 109 105 110 97 116 111 114 58 32 123 91 49 32 49 51 46 55 56 50 56 32 45 50 50 49 46 52 57 51 50 32 45 50 46 49 51 56 50 101 43 48 51 93 125 10 32 32 32 32 32 32 32 32 86 97 114 105 97 98 108 101 58 32 39 115 39 10 32 32 32 32 32 32 32 32 32 73 79 68 101 108 97 121 58 32 48 10 32 32 32 32 32 32 73 110 112 117 116 68 101 108 97 121 58 32 48 10 32 32 32 32 32 79 117 116 112 117 116 68 101 108 97 121 58 32 48 10 32 32 32 32 32 32 32 73 110 112 117 116 78 97 109 101 58 32 123 39 39 125 10 32 32 32 32 32 32 32 73 110 112 117 116 85 110 105 116 58 32 123 39 39 125 10 32 32 32 32 32 32 73 110 112 117 116 71 114 111 117 112 58 32 91 49 215 49 32 115 116 114 117 99 116 93 10 32 32 32 32 32 32 79 117 116 112 117 116 78 97 109 101 58 32 123 39 39 125 10 32 32 32 32 32 32 79 117 116 112 117 116 85 110 105 116 58 32 123 39 39 125 10 32 32 32 32 32 79 117 116 112 117 116 71 114 111 117 112 58 32 91 49 215 49 32 115 116 114 117 99 116 93 10 32 32 32 32 32 32 32 32 32 32 32 78 111 116 101 115 58 32 91 48 215 49 32 115 116 114 105 110 103 93 10 32 32 32 32 32 32 32 32 85 115 101 114 68 97 116 97 58 32 91 93 10 32 32 32 32 32 32 32 32 32 32 32 32 78 97 109 101 58 32 39 39 10 32 32 32 32 32 32 32 32 32 32 32 32 32 32 84 115 58 32 48 10 32 32 32 32 32 32 32 32 84 105 109 101 85 110 105 116 58 32 39 115 101 99 111 110 100 115 39 10 32 32 32 32 83 97 109 112 108 105 110 103 71 114 105 100 58 32 91 49 215 49 32 115 116 114 117 99 116 93 10]))\">Model Properties<\/a>\n","truncated":false}}
%---
%[output:06549551]
%   data: {"dataType":"text","outputData":{"text":"Voltage-to-arm transfer function:\n","truncated":false}}
%---
%[output:5a68788c]
%   data: {"dataType":"text","outputData":{"text":"\nG_arm =\n \n            33.02 s^2 - 5122\n  ------------------------------------\n  s^4 + 13.78 s^3 - 221.5 s^2 - 2138 s\n \nContinuous-time transfer function.\n<a href=\"matlab:disp(char([10 32 32 32 32 32 32 32 78 117 109 101 114 97 116 111 114 58 32 123 91 48 32 48 32 51 51 46 48 49 56 56 32 48 32 45 53 46 49 50 50 51 101 43 48 51 93 125 10 32 32 32 32 32 68 101 110 111 109 105 110 97 116 111 114 58 32 123 91 49 32 49 51 46 55 56 50 56 32 45 50 50 49 46 52 57 51 50 32 45 50 46 49 51 56 50 101 43 48 51 32 48 93 125 10 32 32 32 32 32 32 32 32 86 97 114 105 97 98 108 101 58 32 39 115 39 10 32 32 32 32 32 32 32 32 32 73 79 68 101 108 97 121 58 32 48 10 32 32 32 32 32 32 73 110 112 117 116 68 101 108 97 121 58 32 48 10 32 32 32 32 32 79 117 116 112 117 116 68 101 108 97 121 58 32 48 10 32 32 32 32 32 32 32 73 110 112 117 116 78 97 109 101 58 32 123 39 39 125 10 32 32 32 32 32 32 32 73 110 112 117 116 85 110 105 116 58 32 123 39 39 125 10 32 32 32 32 32 32 73 110 112 117 116 71 114 111 117 112 58 32 91 49 215 49 32 115 116 114 117 99 116 93 10 32 32 32 32 32 32 79 117 116 112 117 116 78 97 109 101 58 32 123 39 39 125 10 32 32 32 32 32 32 79 117 116 112 117 116 85 110 105 116 58 32 123 39 39 125 10 32 32 32 32 32 79 117 116 112 117 116 71 114 111 117 112 58 32 91 49 215 49 32 115 116 114 117 99 116 93 10 32 32 32 32 32 32 32 32 32 32 32 78 111 116 101 115 58 32 91 48 215 49 32 115 116 114 105 110 103 93 10 32 32 32 32 32 32 32 32 85 115 101 114 68 97 116 97 58 32 91 93 10 32 32 32 32 32 32 32 32 32 32 32 32 78 97 109 101 58 32 39 39 10 32 32 32 32 32 32 32 32 32 32 32 32 32 32 84 115 58 32 48 10 32 32 32 32 32 32 32 32 84 105 109 101 85 110 105 116 58 32 39 115 101 99 111 110 100 115 39 10 32 32 32 32 83 97 109 112 108 105 110 103 71 114 105 100 58 32 91 49 215 49 32 115 116 114 117 99 116 93 10]))\">Model Properties<\/a>\n","truncated":false}}
%---
%[output:1a1dfdd8]
%   data: {"dataType":"text","outputData":{"text":"Pendulum plant poles:\n","truncated":false}}
%---
%[output:252dfc12]
%   data: {"dataType":"text","outputData":{"text":"   13.7200\n  -19.5182\n   -7.9845\n\n","truncated":false}}
%---
%[output:02d990dc]
%   data: {"dataType":"text","outputData":{"text":"Pendulum plant zeros:\n","truncated":false}}
%---
%[output:3f893ac4]
%   data: {"dataType":"text","outputData":{"text":"   6.8010e-16\n\n","truncated":false}}
%---
%[output:0085bae8]
%   data: {"dataType":"text","outputData":{"text":"Pendulum numerator coefficients:\n","truncated":false}}
%---
%[output:26af57db]
%   data: {"dataType":"text","outputData":{"text":"         0         0  -29.4701    0.0000\n\n","truncated":false}}
%---
%[output:34c11bc9]
%   data: {"dataType":"text","outputData":{"text":"Pendulum denominator coefficients:\n","truncated":false}}
%---
%[output:021bcb64]
%   data: {"dataType":"text","outputData":{"text":"   1.0e+03 *\n\n    0.0010    0.0138   -0.2215   -2.1382\n\n","truncated":false}}
%---
%[output:24b5c851]
%   data: {"dataType":"text","outputData":{"text":"PID characteristic polynomial:\n","truncated":false}}
%---
%[output:6a133f85]
%   data: {"dataType":"symbolic","outputData":{"name":"","value":"-316912650057057350374175801344\\,s^4 +{\\left(9339462463804501280736914964480\\,\\mathrm{Kd}-4367928158300552316538754957312\\right)}\\,s^3 +{\\left(9339462463804501280736914964480\\,\\mathrm{Kp}-6351771682880707\\,\\mathrm{Kd}+70193991463802742337978341785600\\right)}\\,s^2 +{\\left(9339462463804501280736914964480\\,\\mathrm{Ki}-6351771682880707\\,\\mathrm{Kp}+677608245906113196610133350678528\\right)}\\,s-6351771682880707\\,\\mathrm{Ki}"}}
%---
%[output:84df3ed8]
%   data: {"dataType":"text","outputData":{"text":"Routh-Hurwitz stability conditions:\n","truncated":false}}
%---
%[output:5088202d]
%   data: {"dataType":"text","outputData":{"text":"Condition 1: a2 > 0\n","truncated":false}}
%---
%[output:9d633a1a]
%   data: {"dataType":"symbolic","outputData":{"name":"","value":"-\\frac{1569}{2947}"}}
%---
%[output:8b538b20]
%   data: {"dataType":"text","outputData":{"text":"Condition 2: a1 > 0\n","truncated":false}}
%---
%[output:2390b194]
%   data: {"dataType":"symbolic","outputData":{"name":"","value":"-\\frac{25097}{2947}"}}
%---
%[output:9e250d64]
%   data: {"dataType":"text","outputData":{"text":"Condition 3: a0 > 0\n","truncated":false}}
%---
%[output:6ef56fc2]
%   data: {"dataType":"symbolic","outputData":{"name":"","value":"-\\frac{216747}{2947}"}}
%---
%[output:748cd8de]
%   data: {"dataType":"text","outputData":{"text":"Condition 4: a2*a1 > a0\n","truncated":false}}
%---
%[output:7b7679f3]
%   data: {"dataType":"symbolic","outputData":{"name":"","value":"\\frac{1305521\\,\\mathrm{Kd}}{200}+\\frac{2947\\,\\mathrm{Ki}}{100}-\\frac{2030483\\,\\mathrm{Kp}}{5000}+\\frac{8684809\\,\\mathrm{Kd}\\,\\mathrm{Kp}}{10000}-\\frac{91427}{100}"}}
%---
%[output:3ccc53ac]
%   data: {"dataType":"text","outputData":{"text":"Full-system PID characteristic polynomial:\n","truncated":false}}
%---
%[output:7bd0ce5b]
%   data: {"dataType":"symbolic","outputData":{"name":"","value":"s^5 +{\\left(\\frac{1939749764501533}{140737488355328}-\\frac{1036888626493815\\,\\mathrm{Kd}}{35184372088832}\\right)}\\,s^4 +{\\left(-\\frac{2988781728675\\,\\mathrm{Kd}}{309485009821345068724781056}-\\frac{1036888626493815\\,\\mathrm{Kp}}{35184372088832}-\\frac{3896549275672773}{17592186044416}\\right)}\\,s^3 +{\\left(-\\frac{1036888626493815\\,\\mathrm{Ki}}{35184372088832}-\\frac{2988781728675\\,\\mathrm{Kp}}{309485009821345068724781056}-\\frac{21175257684566032660343990762091}{9903520314283042199192993792}\\right)}\\,s^2 +{\\left(-\\frac{2988781728675\\,\\mathrm{Ki}}{309485009821345068724781056}\\right)}\\,s"}}
%---
%[output:1af8ee74]
%   data: {"dataType":"text","outputData":{"text":"Characteristic polynomial evaluated at s = 0:\n","truncated":false}}
%---
%[output:1bb9f0f9]
%   data: {"dataType":"symbolic","outputData":{"name":"","value":"0"}}
%---
%[output:25de90b8]
%   data: {"dataType":"text","outputData":{"text":"Augmented PID characteristic polynomial:\n","truncated":false}}
%---
%[output:4e765f2b]
%   data: {"dataType":"symbolic","outputData":{"name":"","value":"s^5 +{\\left(\\frac{1939749764501533}{140737488355328}-\\frac{1036888626493815\\,{\\textrm{Kd}}_1 }{35184372088832}\\right)}\\,s^4 +{\\left(\\frac{1161745281956843\\,{\\textrm{Kp}}_0 }{35184372088832}-\\frac{2988781728675\\,{\\textrm{Kd}}_1 }{309485009821345068724781056}-\\frac{1036888626493815\\,{\\textrm{Kp}}_1 }{35184372088832}-\\frac{3896549275672773}{17592186044416}\\right)}\\,s^3 +{\\left(-\\frac{1036888626493815\\,{\\textrm{Ki}}_1 }{35184372088832}-\\frac{2988781728675\\,{\\textrm{Kp}}_1 }{309485009821345068724781056}-\\frac{21175257684566032660343990762091}{9903520314283042199192993792}\\right)}\\,s^2 +{\\left(-\\frac{2988781728675\\,{\\textrm{Ki}}_1 }{309485009821345068724781056}-\\frac{12682180021084637194474607405661\\,{\\textrm{Kp}}_0 }{2475880078570760549798248448}\\right)}\\,s"}}
%---
%[output:70ac77fd]
%   data: {"dataType":"text","outputData":{"text":"Characteristic polynomial evaluated at s = 0:\n","truncated":false}}
%---
%[output:9f557625]
%   data: {"dataType":"symbolic","outputData":{"name":"","value":"0"}}
%---
%[output:86ce010a]
%   data: {"dataType":"text","outputData":{"text":"New characteristic polynomial at s = 0:\n","truncated":false}}
%---
%[output:300ecb83]
%   data: {"dataType":"symbolic","outputData":{"name":"","value":"-5122.29\\,{\\textrm{Ki}}_0"}}
%---
%[output:996a016a]
%   data: {"dataType":"text","outputData":{"text":"Augmented system controllability rank = 5\n","truncated":false}}
%---
%[output:93b15c6b]
%   data: {"dataType":"text","outputData":{"text":"Number of augmented states = 5\n","truncated":false}}
%---
%[output:5f7c9fcc]
%   data: {"dataType":"text","outputData":{"text":"Augmented system is fully controllable\n","truncated":false}}
%---
%[output:67073d26]
%   data: {"dataType":"text","outputData":{"text":"Initial PD closed-loop eigenvalues:\n","truncated":false}}
%---
%[output:7b994f81]
%   data: {"dataType":"text","outputData":{"text":" -23.6157 +11.1058i\n -23.6157 -11.1058i\n  -5.6486 +13.9188i\n  -5.6486 -13.9188i\n\n","truncated":false}}
%---
%[output:373dd871]
%   data: {"dataType":"text","outputData":{"text":"PD controller is stable\n","truncated":false}}
%---
%[output:9a0e833a]
%   data: {"dataType":"image","outputData":{"dataUri":"data:image\/png;base64,iVBORw0KGgoAAAANSUhEUgAAAiIAAAFICAYAAABtM5WLAAAAAXNSR0IArs4c6QAAIABJREFUeF7tnQ14VdWZ718wWKJWMaDFEDQWgx8dRaSVFL3DaD+cxxpqvW2T0GmZFKbU6jjTUpLAeMswVQiBOJfhYovPZAK2D6Cdq9V07IdtrbGmUutH2rltBZkGCAEGBYqWAAZyn3fjiuvs7H32Wnu\/+5x9dv77eXwk57zr3Wv\/3ves8z\/rc8TAwMAA4QIBEAABEAABEACBPBAYASGSB+q4JQiAAAiAAAiAgEMAQgSJAAIgAAIgAAIgkDcCECJ5Q48bgwAIgAAIgAAIQIggB0AABEAABEAABPJGAEIkb+hxYxAAARAAARAAAQgR5AAIgAAIgAAIgEDeCECI5A09bgwCIAACIAACIAAhghwAARAAARAAARDIG4GCEyIPPfQQLVq0yBPY8uXLqbq6Om8wcePCIHDgwAGaO3cudXV1DalwVVUVNTU1UXFxMW3bto3q6uqot7d3iN38+fOpoaEh8IGfe+45mj17dobdxo0bqbKy0nlN1YX\/3draSiUlJYE+4zJQny2\/z1GS6urFIFtc2R7tQ1yZA78gEI1AQQgRvYHJ1piohrS0tJTa2tqooqIiGh2UTiWBoC8sJUZ6enp8hQiD0UWLF6gVK1bQunXrPBkqIZOkL\/e0CxEOhC4CU5nceCgQKEACiRci3FAvXbqUlixZYvxrUZVZvXp1AYYEVY6bgN+Xv+oB4fuzkOWLe0SmTZs22EvCr+k9JX5fbKonxC2KlThRr48dO9bpnUGPSPSoZxN1SmSZ9mRFrw08gAAImBJIvBAxfRDYgYApAb8vrL6+PmpsbKT29nbnlzOLBC8hwvdRQsPvi00JDrdQUfeora11hmf86uIegnTfx2vYyH0vt49s73PvztVXX01f\/\/rXfYcwbHpvgurPDLPZ6Pf6m7\/5G7rzzjud8E6ZMsV3CCtb\/VS89F4s97CZu7fV\/b4uKm3q5+4Z0++j4shi9+Mf\/zjNmzfPeU63gM1WF7bXczeIk+nnBHYgkCsCECK5Io37JIZA1B4RvVfE3Vuifym88MILgUOEXnXxG9IJGjLSv7z85lIpMRJmrpWpEAmqP8+\/CbLhL1a\/eTx+YiRb\/dT9lKDzmrvDsVMiwe99dW+2DaofP6cStu7kV\/XINg9JxZvnMrnnGeliw+8+2URbYj6MqAgIFNpZM0Fj+yqi6H5FbmcjEJRH7i98L7GhvkDOO++8Ib\/Qlf\/9+\/dbC5HXX399cF6KEg16fYN6avi5ve6v\/\/L+2te+Rv\/0T\/\/k9PyoL16TeVgmQsRr2Mqv\/jwJ2O8ZJ0+ePPhFb1rHoLgqoVZWVpbR8+XVM7V161bny9+vLfHi5X7toosucnzoAtFv+E9noUSQEhJBdfHq7Qma74MWAgSSRKDgekT4A7Z58+aMxl81ADU1NTRr1iynkeEPv8mqhiQFA3XJDYFsX1j6F4\/+5a1W0qgaxiVE\/L509DkOd91115Bf2qarffjLbeXKlbRw4ULnUfSVOvqX10c+8pGMX\/z8eeI5V\/fcc8+QcnrU\/Ias9PrPnDnT80tet+HhGK+5M9nmemSLq84nm5177o6+skrPjaAhNbYtLy93Vvi5h3xU7wy\/fs011zjCUxe0bt9evS96XbL1buFHWW7aFNwlGoGCEiLqA8oCQy1\/VI\/PDSB\/wLlh5cac\/\/3oo49Go4PSqSRg8ss+aPjF61eoDkv\/stGXlAfNETERIkpgu+cF8P31HhOvZcfDQYjoAss9OZhX0pkIEbXizm0bNMlYF0o2QkTvdfPLT7+6vPjii75bGkCIpLIJS91DQYikLqR4oCACUYWIe6jBLYr5\/n6rZtxLzN2rZkyGZrzu59Wb4Dc0pAsY02EPfcjH3ZOi845zaMar3vq9\/eKqxIga6tDnVNgs59XFpd5jpBi662czNGMiRPyErrpP0HLyoM8F3geBfBEoKCHCkIKGZvjXJ9t0dnY6Xcm4QMBNwFaIePUssM+ghj\/sPiJBEzn9Ji+qHhEWKn7d9eoXcpTJql4bwfG9le+g+ud6sqouHIMmq6qYPv744569DNmGblSeeQkedw66J6tmEyJPPvlk1rroc17c97ERWmgpQCBfBApOiOi\/NnVo+mqANWvWBE4SzBdw3Df\/BCSEiOkunWF3Vg1a\/uq12sJdpyAf+vs2y3eDhIj6waDvgOw1RGC6fJeHor761a86O9xGXb6rizV3bNzCMlvs9BwKqp\/p8l01D8krP4PyyG+Yzqv3LP+fQNQABDIJFKQQiRpErw8txlKjUkV5EJAjYCoW5e5o5ynp9bN7GliDQH4JDEshwo3IggULaPHixdgGPr\/5h7uDgCeBpH\/RJ71+SCsQKCQCBSlE9C5dHpLZsWOHMyfEvcTSLxDcrb1s2TJqaWkx3ja+kIKKuoJAoRNI+hd90utX6PFH\/YcXgYITIjzeymPF9fX1zrbPPD7L48Y2e4foS32znXbKh57hAgEQAAEQAIEkEeAJymm6CkqI6PuIqJ0X1Z4ipuKCg+eeJOc1AY5FyIIlK+j5p\/4jTfHGs4AACIAACBQ4genTpzsbE6ZFkAxLIaJ6VdRQjvtvzlEWNjc\/3EcfmXCcvnzdOQWetvmv\/pYtW5zl1PzhmTBhQv4rlIIagKl8EMEUTOUJyHpUOdrR0QEhIovW3JvaI0QfmlG9I7zFu76LpalXnjPC\/pqbmwcnryohct2kMdR+x1RTV7DzIaCWH6bpw5PvYIOpfATAFEzlCch6TGOOFlSPiAqn15p6030dvFLCa\/KqEiJsf+C+G2QzaRh6S+OHJ99hBFP5CIApmMoTkPWYxhwtSCESJaxqD5EZM2Y4vSfqb\/cheboQefnuD9KFJaOj3HbYl03jhyffQQVT+QiAKZjKE5D1mMYcHXZChFPCvaGZ11bdECKyH57u7m5av3493X333VRUVCTrfJh6A1P5wIMpmMoTkPUIISLL08hbtpMy3Q6ybf9sdDPNSBcij39pKl1\/yRhbF7DXCBw9epT27NlDEydOhBARygwwFQKJPJUHCaaxMYUQiQ2tueNsh96ppbzm3vwtIUQkKL7jA1+asjzZG5iCqTwBeY\/IU1mmECKyPK296fuIuA9zstlHxOTGuhBZU3MZfebaC0yKwcaHABoj+dQAUzCVJyDvEXkqyxRCRJantbdcC5Fb1u+ik2eMozkfLKV\/\/tSl1vVFAfSIxJkDaODl6YIpmMoTkPUIISLLM5S3bEMzYfcR8aoIB1sJkdoPjKe1tZeHqi8KnSKABl4+E8AUTOUJyHtEnsoyhRCR5Rnam9c+Inz4nXu4JvQN3t5Z9dZVP6bjF15H2NQsCkkIkej0vD2ggZcnC6ZgKk9A1iOEiCzPRHvjYH9ixRN07OIbnD1EeC8RXOEJoIEPz86vJJiCqTwBeY\/IU1mmECKyPBPtjYP9yca1dOSazzv1xO6q0cKFxigaP6\/SYAqm8gTkPSJPZZlCiMjyNPLGE1SXLl1KS5YsoZKSEqsyfMha2IuD\/em7ltKb19c7LqR2V9154Cit+OEfaNPze4dVTwsao7CZ6F8OTMFUnoC8R+SpLFMIEVmext70Tc2yzQXhiayLFi0i3q69ra1t8AA74xtphnEJkavv+QWxGNGv4dDbgsYoTBZmLwOmYCpPQN4j8lSWKYSILM9Q3lasWEHr1q3zLBvl4Du3Q7cQkdhd9dZvvEwd2w46t\/rJl6fRh\/75hcHbpl2MoDEKle5ZC4EpmMoTkPeIPJVlCiEiyzPR3uIQIiVfecp55tWfvow+W3lqgzT1WtonxKIxkk93MAVTeQLyHpGnskwhRGR5JtqbCvahW1udekbtEala+xI9u\/2QMy+EfanTfHmYhodr+PrtP86g8We\/K9FcwlYOjVFYcv7lwBRM5QnIe0SeyjKFEJHlmWhv0kJE9Xy0fu599Imrz894dn3IRmpSbNLgojGSjwiYgqk8AXmPyFNZphAisjwT7c0tRDbOvZL+8n3jQtVZ7\/Xwmguiv79p3pV00xXh7hOqcjkqhMZIHjSYgqk8AXmPyFNZphAisjwT7U0F+\/BHVzjnzXx2+gW0uvqyUHXWh2X8Nkb75Lou+ukrBxz\/aewVQWMUKnWyFgJTMJUnIO8ReSrLFEJElmcob9u2baO6ujrq7e0dUn7KlCnU2tpqvN9Itgq4hUiU82bUsMz\/nT+FbrjUey8UvVfk9ftuoBGh6CS3EBoj+diAKZjKE5D3iDyVZQohIsvT2ltfXx81NjY6+4Q0NDRYl7cpoII9pmY1dR89K\/R5M7rACOrpUD0nXM+0LedFY2STfWa2YGrGycYKTG1omdmCqRknUysIEVNSMdmpjc1YhEgecOdVXRXsK29\/gJ7Zc1roXVDVkIvJ8lwb0RIT4tjcojGSRwumYCpPQN4j8lSWKYSILE9rb6pHpLa2NmdC5Mb6Nnpk60mnrmF6KVQvh+kJvmrnVVN7a4h5KoDGSB48mIKpPAF5j8hTWaYQIrI8Q3njIPDuqlJzQfwqoYJ9e8vDtPyZN0ILETU\/xGYfElUmjPAJBTUHhdAYyUMGUzCVJyDvEXkqyxRCRJZnKG+5nqy6vO1xuv2x\/U5dg+Z4uB8oaNmuHwAlRKJMkA0FN8ZCaIzk4YIpmMoTkPeIPJVlCiEiy9PamxqamTFjBlVXV1uXtymggh1FiPzot69Tzb\/+2np+yff\/8zX6zL\/9JnQvjM1z5soWjZE8aTAFU3kC8h6Rp7JMIURkeVp7y8dk1ShCxHZ+iA5E9Yr8S\/Vl9FfTT51LU8gXGiP56IEpmMoTkPeIPJVlCiEiy9PaWz4mq377uz+iW9bvcupqM89DH5Z5sO7P6JYrz7N63tu++TL9bOupk3rTMFcEjZFV+I2MwdQIk5URmFrhMjIGUyNMxkYQIsao4jPkOSLLli2jlpaWSBuXPfTQQ7Ro0SKnosuXLx8y1KOCLSFEbOeWcJ0yNjhruYFGFPgOZ2iM5D8TYAqm8gTkPSJPZZlCiMjytPamhma6uro8y5rurMpipr6+npqbmx0\/6t8VFRWDfvVgX3XfNuf1tbWXE08gNbkk9gRJ0wZnaIxMssbOBkzteJlYg6kJJTsbMLXjFWQNIRJEqEDe596Qzs5OampqouLiYmc5cHl5eUaviJcQabipnBpuutjoKZt\/1E1NP\/iD9URV3XnYVTdGFfQweuvESfrtnj8571w2\/kzad\/i4U3+JC42RBMVMH2AKpvIE5D0iT2WZQojI8sybNxYefKlt4t1\/83t6sHmOCIsCm+W0USaq6mDi6hXh57lj0+\/o2e2HjOPAoqTqqvPo67MuMS6jDNEYWSMLLACmgYisDcDUGllgATANRGRlACFihSu5xu4eEO4h6e7uzji\/RgV748aN9MUfDzhC5FNTxznDMybX+fXPOGbfmnM53fS+cSZFPG34vu9vet55r+2zl9HHLCe9up2yv9se+I3zPF5X6dlF1Hu436q+LFAmnjuappSdRTMvOYfeO66YRrgmtXBj9NabB+gAnUO\/3Pkn6jl0nLpf73Pus+vgO3Xxq5dVhd42lurN0e9tW7846qDXp7+\/n4qKisLgQRkfAmAqnxpgKsu0p6fH2deqrKxM1nGevI0YGBgYyNO9rW8rNUfERohwJd+8vp76x11K0yaMpgduM5sjMm1Nt\/N8bM\/lolwN399PP3711JDJC39bHsoVi4v5j+7NEBksOu6+cSxNPGcU8b+zXScHiL746F56Ybe3gAlVKRQCARAAARAIReDXX6mAEAlFLqZCLFAWLFhAixcvJn3Cqd\/tbIZmVq5cSQ\/+1zmDB98999WpgU\/Bv5orV73k2D3yhSupsvyswDJBBqWLf+GYsGD4VeMHgswz3l\/xwz\/Q6qf3Dr7Gv9If\/vzlIvM\/+k8O0N3f20nb9x9xejaCegz0HgLuReGrfGwxnffuUXTlBWfQtIln0dG3uEdmhG\/9+B7ungZ+bcKYd9HxEwN05PgJevPYCdp96DidXjSSDhzppxMnB+hPx0\/SyBFEJ04S9b11gkadNpJYhZ95+kgqGjmCThs5gliXF59+mvPayYEBGl00ko6+dZLOKS6i0aNGOn7Y9o99\/TTurFHEi5mYAXcAHTzSTyVnjnKe6a0TA0QDA3Sor5\/GnDGK\/0nHT5ykN45yXcix43tx2TeOniAWeiVnFDn14Xtw\/c9812k06rQRji+uN782prjI6W3i+TxvHT9OO\/fsp4oLL6BRo4oc\/386dsJhd+4Zp4Sleo2rM+7MUU49j\/ez\/346a3SR8yxv9Z90fL7Br51e5NyTy418+7Vzi089k3qNy455+7W3uK5H+536j3372Z17Hj9BJ0++89qp5zx1z1F8zxPv3FP5V69l+D9x0nlurre6p3qmU\/dUPE75f\/fbzzRAAw5n55neFXxP5sYxPnrsKO3b\/xqdcfZYGnla0alncphlPpOKk\/NM7N+JUzKfievPOZQRpxw+05GjR4mOHqbx73kPDYw4zRWnU\/luG6d8P1P23JN\/pj37D9LBQ3+kc941gn71q1\/R+ge\/Rc9+byOEiNU3YQ6MeShl06ZNgxNQs93SPRQTNFm1pfNPtOG5XselyZ4eW\/cdocoVWyJNVPWqv9rkbOFHy2nRX5pNmlVl2J\/JCcBxhQrjxPJkwRRM5QnIe0SeyjLFHBFZnqLebA7Ds12+u\/3ImfSJb75sLERmrX2Jfr79kPgXP28Xz9vG8\/WTL7+fpk58ty9DfZIrG22edxV99IqxosxtnKExsqFlZgumZpxsrMDUhpaZLZiacTK1ghAxJZUHO+7V6O3tNeoR4eqZbmjW0dFB3UfPoln3nxpqMdmc7Op7fuEMUVw3aQy13xE8lGODSxcYV1xwJm2ce9XgMAXfs\/mHf6CNz2cOw\/COsHFPmgx6BjRGQYTs3wdTe2ZBJcA0iJD9+2BqzyxbCQgRWZ7W3rJNVi0tLaW2tjajOSImN9aDbSNE9L0\/bLaEN6mTsnH3dniVZeHx3duvduZfJOFCYyQfBTAFU3kC8h6Rp7JMIURkeSbam4QQMek9CQuBJ8ldtPjUEmH9YgGy7jNX0PSLzwnrOpZyaIzksYIpmMoTkPeIPJVlCiEiyzPR3vRgnzxjHPFwC19BvRwSW7ubgtFXj3itJDH1kws7NEbylMEUTOUJyHtEnsoyhRCR5WnkLWjvEN2J6VkzJjd2B1utPgkSIht+0Utf\/s4r4hNVTeqcZBs0RvLRAVMwlScg7xF5KssUQkSWZ6K9hRUiUlu7JxpOiMqhMQoBLaAImIKpPAF5j8hTWaYQIrI8E+3NHWy1EubLH76I\/tfN7\/Wtu7KbOflcevSLVyf6GXNZOTRG8rTBFEzlCch7RJ7KMoUQkeVp7S1omCbOoRklMLIdfJeLFTPW0BJSAI2RfCDAFEzlCch7RJ7KMoUQkeUp5s12i3eTG7uDbTLkksuJqibPkCQbNEby0QBTMJUnIO8ReSrLFEJElqeoN5st3k1u7A72HZt+R5ue35t1EurPXz1ktfGZST3SYoPGSD6SYAqm8gTkPSJPZZlCiMjyFPVms8W7yY3dwb7nif+i+368wynqd97MN57eRf\/w2KtYMeMBGI2RSdbZ2YCpHS8TazA1oWRnA6Z2vIKsIUSCCOXxfdst3oOq6g4294Zwr0g2IWIyfBN037S+j8ZIPrJgCqbyBOQ9Ik9lmUKIyPK09pavLd7LysrIZNhF7TXy+RkTaNUnJ1s\/X5oLoDGSjy6Ygqk8AXmPyFNZphAisjwT7c0dbF2I+G1qZrrpWaIfPKbKoTGSBwumYCpPQN4j8lSWKYSILM9Ee\/MKdjahgRUz2cOJxkg+3cEUTOUJyHtEnsoyhRCR5WnkLWjvEN1JnPuI8H2yCRGToRujB06pERoj+cCCKZjKE5D3iDyVZQohIsszlLeHHnqINm\/eTK2trVRSUuL4UGKloaGBKisrQ\/l1F8rWI3LXjRfSP94yKaNI7b\/+mn7429exYsaHPhojkbTMcAKmYCpPQN4j8lSWKYSILE9rb9kER9zLd7my2XZXxYqZ7OFEY2Sd7oEFwDQQkbUBmFojCywApoGIrAwgRKxwyRvnW4ioTc2umzSG2u+YmvGAatjm25+\/km7+s3HyD1\/gHtEYyQcQTMFUnoC8R+SpLFMIEVmeobxlG5qpqamh6urqUH7dhbyC\/X9+tou+9virjqm+qRkmqgYjR2MUzMjWAkxtiQXbg2kwI1sLMLUllt0eQkSWZ2hvKhC6g40bN4rND2G\/XsHWNzV7+e4POvNB+IIQCQ4lGqNgRrYWYGpLLNgeTIMZ2VqAqS0xCBFZYgXszUuI+AmOx7r+m+o2\/D9MVM0SbzRG8h8GMAVTeQLyHpGnskzRIyLLM9HegoSIvqkZJqoGhxKNUTAjWwswtSUWbA+mwYxsLcDUlhh6RGSJxeBt27ZtVFdXR729vUO8x72PCN9QTUpdW3s51X5gvFMH9drDX7iKPnzZ2BieuvBdojGSjyGYgqk8AXmPyFNZpugRkeVp7a2vr48aGxuptLSUeM+QOC+\/YLuX8GJ+iFkU0BiZcbKxAlMbWma2YGrGycYKTG1oBdtCiAQzitUijo3L\/CrsF2y1hJfL8coZXYjoK2liBVGAztEYyQcNTMFUnoC8R+SpLFMIEVme1t5Uj0htba3oChmvivgF272VOwuTZ7cfwkTVgGiiMbJO98ACYBqIyNoATK2RBRYA00BEVgYQIla44jGW2EFVCZr29vbBSs6fPz9juMcv2O6hGB6q4etnC95PV014dzwPnQKv3d3dtH79epo3bx6VlZWl4Iny\/whgKh8DMAVTeQKyHiFEZHlaews6AM90sir7WbBgAS1evJgqKio865Et2Gpy6uxrL6CNv9zjlNf3FbF+sGFQII0fnnyHDUzlIwCmYCpPQNZjGnN0xMDAwIAspuR745U3y5Yto5aWlsGD89y1zhbse5\/4L2r58Y7BIryxGQsRXP4E0vjhyXe8wVQ+AmAKpvIEZD2mMUeHpRAxGd5RweYdW91DCTw8c8v6XYPZ9euvePeqyKZfYXvr6emh2bNnkxfPwn6y\/NUeTOXZgymYyhOQ9ahytKOjIzXD3MNSiPB5NYsWLRrMDq8hHQ72woULacuWLb5ZdOziG+hdf3hKNsvgDQRAAARAAASyEJg+fTpt2rQpNYwKUojoQoJ\/Ye\/YsYM6OzupqamJiouLA4OzYsUKZ0M0Ze\/+WzlgMcL\/4QIBEAABEACBpBDgXvo0TfovOCGiREN9fT3deeedzkoX7tHw2+jMvROr1+F4bMP+mpubfSevJiUBUQ8QAAEQAAEQSBOBghIi+oZmkydPprlz5zpCpLKy0jktl0VKa2ur7wRUv8CZTF5NU9DxLCAAAiAAAiCQFALDToioPURmzJhB1dXVlMtt45MSdNQDBEAABEAABJJCoKCECEPj+SE8H0QfmlG9IzU1NY64CLrcG5pVVVVlzC\/hnpV169Y5bryGcoL8431vArncGTftMXAPObo35Ev780s\/n3uPouXLlxu1JdL1SKu\/KD3WaWUS5rm89tJKQ64WnBDh4KmltXogpYKhf2C2bt0aergnTJKluYwu\/iDuokXafeaS+ttUiEe7e\/pKu3tJlchbtWpV7EdJpI\/m0CdS+cnvhBk6Hw6MTJ8xrdMIClKImAYtjB33hvDFc0\/wCz4MwaFlVMM+bdo02rlz5+C8Hhnv8MIE9LwFkWgE3MIkmjeU5l7sJ554gg4fPgwhEjEd+IcyL9s1XSEa8XY5K14wQkQfLjHdyt2Wot\/8ETWfxNYf7E8R2L17t\/N\/XlqtTzAGHzkCECJyLLGKTpblhg0b6MYbb6Q1a9ZAiEREq6YmQIhEBBmmuHufDw7G5s2bxZPaqweE711eXo7x4jCBc5VxDykIuIQLIsJQgkwa6MOHmHMjw5Tbz5kzZzrOwq5qlKlJOrzoP8j5idzzGwv1KRPfI+IlDuIaMoEQiTeNIUTk+SqmvISdhxNxRSeAlXTRGbIHHkZ4+umnnbzEZNXoTN15maY8TbwQ8fryimsMF0Mz0T8s2TxAiMjyhQiR5al7wxdnNLbclt577700Z84cZ5NI8IzG0690WrhCiLgirA\/FxNXzEk9KJt8rhIhcjLBSRo6ll6e0jsXHS+0d7+7l5eqd0tJSamtrww7WQoFIy+RVCBFXQmD5rtAnxMMNhIgM2zR1ycoQiebF3RMKkReNp1fptPxylydj7jHNy\/YhRDzyABuamX84bCwhRGxo+dv6\/dpMy8Q1GUp2XtwbRWGyqh2\/IGsIkSBCZu+nNU8LRoh0dXUFRiquZb2BN4YBCIAACIAACIBAKAKJFyKhngqFQAAEQAAEQAAECoIAhEhBhAmVBAEQAAEQAIF0EoAQSWdc8VQgAAIgAAIgUBAEIEQKIkyoJAiAAAiAAAikkwCESDrjiqcCARAAARAAgYIgACFSEGFCJUEABEAABEAgnQQgRNIZVzwVCIAACIAACBQEAQiRgggTKgkCIAACIAAC6SQAIZLOuOKpQAAEQAAEQKAgCECIFESYUEkQAAEQAAEQSCcBCJEsce3p6Uln1PFUIAACIAACBUugrKysYOvuVXEIEZ9wsghZuHAhbdmyxdOif9yl1D\/uMue90b9\/LFVJgYcBARAAARBILoHp06fTypUrKS2CBELEJ9f4tMjZs2c7wZ4wYUKG1c0P92X8\/fdXn6CPTj4ruVmbgJqxoFu9erUnzwRUryCrAKbyYQNTMJUnIOtR5WhHRweEiCza5HlTQsQd7J0HjtLV9\/zCqfCHLyuhH\/\/+gPPvA\/fdkLyHSFCN\/HgmqIoFVxUwlQ8ZmIKpPAFZj2nMUfSIBPSIuIVI1dqX6Nnth+jCktH0+JemDoqSl+\/+oPMaLm8Cafzw5DvWYCofATAFU3kCsh7TmKMFIUQeeughWrRokWc0ly9fTtXV1bKRJiK\/YHNvCPeKXDdpDLXfMZVKvvKUc++\/u\/FCWnLLJPF6pMVhd3fxOQzXAAAgAElEQVQ3rV+\/nu6++24qKipKy2Pl9TnAVB4\/mIKpPAFZjxAisjyzejtw4ADNnTuXurq6KJvYUCKltLSU2traqKKiIsNvX18fNTY2Um1tLVVWVg6+p4sbL\/9ewdaHZbg35PpLxpDqIWHHGJ7xD+nRo0dpz549NHHiRAgRoc8RmAqB1NyAKZjKE5D1CCEiy9PXG4uQpUuX0pIlS6ikpMTorqoMT4hUlxIh7e3ttHHjxkEhsm3bNqqvr6fm5mbHVP1bFzFBQkQNxfz81UM06\/6XHD8YnoEQMUpWISN8aQqBhBCRBwmmsTGFEIkNrbxjFht1dXU0bdo02rlzJzU0NAwKEe4N6ezspKamJiouLqYVK1ZQeXl5xhCPV7A3Pb+X7tj0O6eyqvdD7yWBEIEQkc9kMAXTXBKQvxcEsyxTCBFZnrF62717t+OfhQYP8ehChIUHX\/waX+6\/+TUVbO5JUWu1b39svzNRtfTsIqf3Q13n1z\/j\/HP1py6h2g9cEOtzFapzNEbykQNTMJUnIO8ReRqd6d69ewed8B5XvLUElu9G55ozD2quiVuI6D0g3EPCk9SUMNGFiF7RN6+vJ97IbNqE0fTAbeMH36ra0EO9h\/up6vKz6B8\/PC5nz1ZINzp27Bjt37+fxo8fjzkiQoEDUyGQmhswBVN5AtE9btiwgR588MEMRxAi0bkae9AnrWYrNH\/+\/AwhoWyjChF9QzO1kdnaT19Cn7j6vMHq\/N13ttF3XnrN+bt32Ts9JcYPOQwMeb7Ovn37nN4lrJqRCTiYynDUvYApmMoTiO6Re0RUrwg2NIvOM5QH7rHYvHkztba2Dk5eVQKjpqaGZs2a5ayM4ZUzeq8G38xPiPB7JkMzuupUS3XVihn1MJgnEhxWdM8GM7K1AFNbYsH2YBrMyNYCTG2JZbfHHBFZnkbevISEKsgB4fkdLFC2bt3q\/PvRRx\/N8OtV3j0UYzJZVV8d4xYi2d4zeshhYITGSD7IYAqm8gTkPSJPZZlCiMjyNPIWhxAJs3w3aJmuX2+J0UMOAyM0RvJBBlMwlScg7xF5KssUQkSWp7G3oKEZ3llVLcnV9xHhG\/gJGdsNzbyW7uoPoHZc\/ez0C2h19alTeXG9QwCNkXw2gCmYyhOQ94g8lWUKISLL08qbgq8XUpuUsahYs2aN586qVjfRjN3B5v1DWIzweTL60l1VRO2wqrZ+D3vftJZDYyQfWTAFU3kC8h6Rp7JMIURkeSbamzvYQUJj7c920f96\/FXnmbDV+9DQojGST3cwBVN5AvIekaeyTCFEZHkm2ps72O7D7tyVx8qZ7OFEYySf7mAKpvIE5D0iT2WZQojI8rTyps\/p4CGZHTt2ZGzTbuXMwNgdbDUZteGmcmq46eIhHrByBkLEIK1ETdDAi+J0nIEpmMoTkPUIISLL09gbL6\/t7e11Dqe78847nf0\/pkyZ4rt3iLHjLIZ6sE+eMY64R4SvbOfJKLGCM2eGgkUDL5GVmT7AFEzlCch7RJ7KMoUQkeVp5E1f9TJ58uSMc2P0fURMT+k1uql21gxvaGYrRL7452W07NYK01sNCzs0RvJhBlMwlScg7xF5KssUQkSWp5G3pAkR92Zm+kOoeSS1HxhPa2svN3q+4WKExkg+0mAKpvIE5D0iT2WZQojI8jT2pvYI0YdmVO8Ib\/HO+4hIX3qwn9lTRLx8l69swy4L\/v0VauvsdeywciYzImiMpDMU8xnkiYIpmMZBQNYnhIgsTytvXvuILF++PBYRwhXTg92xp4ju3PQ73z1E1IPoE1YhRCBErBI8hDHEXQhoAUXAFEzlCch6hBCR5Zlob3qwm599k769ZY+VEMGEVQiRuBMcX5ryhMEUTOUJyHqEEJHlmWhverBvf2w\/Pbv9EAXtmqrvJZJtLkmiHzymyqGBlwcLpmAqT0DeI\/JUlimEiCxPX29qgmpXV1fgHXkZL5++a7Nqpq+vz1n6297ePuh\/\/vz5zrJgdenBvmX9LmKRESREuCwOv\/MOGRqjwFS2NgBTa2SBBcA0EJG1AZhaI8taAEJElqext2yH3rF4qKysNPbFhix0FixYQIsXL6aKCu9ltnqwr7pvm+P\/gb+6gj55zXuy3gsrZyBErJIxgjEa+AjwfIqCKZjKE5D1CCEiy9PIm9\/puVw47D4i27Zto2XLllFLS4tvT4oK9re\/+yPiHhG+TIZb1OF4Jr0nRgBSYoQGXj6QYAqm8gTkPSJPZZlCiMjyNPIWhxAxETAq2Lyd\/M0P9zl1feQLV9L1l4zJWu+l\/\/EHWvt0j2Pz383\/w+gZh4MRGiP5KIMpmMoTkPeIPI3OdO\/evYNOenp6aPbs2cSbbZaVlUV3ngAPIwYGBgYSUI+sVcg2NBNmHxH93Bq+sdc8EyVEeFfVwx9d4dTvS+\/dR3M\/Nj1rXXsP91PVhlNCpH1OGZWeXZR0vDmp37Fjx2j\/\/v00fvx4KioCEwnoYCpBMdMHmIKpPIHoHjds2EAPPvhghiMIkehcrT147SPCvRW280P4xursmqamJiouLh7yN9uo+\/3toq\/T139X6tT3u391AV17RXnWuvOk1spVLzk2z311qrPkFxcRTxDet2+fo+AhRGQyAkxlOOpewBRM5QlE98g9IqpXZMuWLbR69Wr0iETHmiwPPGeEd21tbm4enLyqhMjtLQ\/T8mfecCpsskkZlvB6xxbds\/I5D6ZgKk9A3iPyVJYp5ojI8kyMN6\/JqyrYX1j5EPGGZtyzwZuUmVxqCe+amsvoM9deYFIk9TZojORDDKZgKk9A3iPyVJYphIgsT19vPEF16dKltGTJEuP9QVQZ7rLKdqk9RGbMmOFsD6\/+Li0t9dxHZNxn1tCrfzrDSohgCe\/QCKAxkv\/wgCmYyhOQ94g8lWUKISLLM6s3fVOzbHNB1MRTFhJtbW2++4LoN3NvaFZVVUVqvoiyU8EeU7Oauo+eZbSZmSqrlvDa9KLkEG1eboXGSB47mIKpPAF5j8hTWaYQIrI8jb3x5NJ169Z52sd18J0KNq+Y4ZUzvGyX9xExuTq2HaRbv\/GyY2oyr8TEZ6HboDGSjyCYgqk8AXmPyFNZphAisjwT7U0F+9CtrU497\/vUpfTXHzy1eibo0k\/hxeF3p2ihMQrKGvv3wdSeWVAJMA0iZP8+mNozy1YCQkSWZ6K9cbBr5t01uIeIya6q6oH0lTMQIhAicSU6Gnh5smAKpvIEZD1CiMjyTLQ3d4+IraDA4XeZ4UUDL5\/uYAqm8gTkPSJPZZlCiMjyTLS3KD0i\/GBq5Qwv3+VlvMP9QmMknwFgCqbyBOQ9Ik9lmUKIyPJMtDcO9qfvWkpvXl\/v1NO2R6Rq7Uv07PZDVqttEg0kYuXQGEUE6FEcTMFUnoC8R+SpLFMIEVmext54w7G6ujrq7e0dUsbrnBhjx1kM3ULEdvXL6p\/upKXf2+7cwbasRP2T5gONkXxEwBRM5QnIe0SeyjKFEJHlaeTNb8Mxo8IRjDjYt656ko5feL3VZmbqllg5kwkfjVGEZPQpCqZgKk9A3iPyVJYphIgsTyNvamOzhoaGUAfcGd3Ew4iDPev+l6l\/3KWhhld0IWKz4iZsfZNeDo2RfITAFEzlCch7RJ7KMoUQkeVp5E31iNTW1uZciNyyfpezmdl1k8ZQ+x1mm5npD5WrlTO8XJh3c9118Khz+49POZ+WVk0y4psrIzRG8qTBFEzlCch7RJ7KMoUQkeVp7I3B8+6qra2txmfPGDv3MeR73vxwn\/PuI1+cQn8xucTapVo5s+zWCvrin5dZlw8qoO9X4mWbpC3m0RgFRdP+fTC1ZxZUAkyDCNm\/D6b2zLKVgBCR5WnsLY7JquqMGq6E1zbxuhAJO7QS5+F3P9t6kG775qlt5Pli0XHLledRV88bzmod\/eL3+Bn4\/\/m60BjJkwdTMJUnIO8ReSrLFEJElqeRN\/dpuUaFAoxY2NTX11Nzc7Njqf5dUVExWFIXIrZLd5WTv3\/4FXrwuVMrfSRXzvz09wfokw90DQoQrp\/74t6SWfe\/RPx\/dV00tpgeu\/3qvAgSNEYSmZvpA0zBVJ6AvEfkqSxTCBFZnkbe4pisyr0hnZ2dgyfu8rBPeXk5VVdXewqRsCIirpUzau6JSU+HlyDZ8Nd\/RlVXnWfEX8oIjZEUyXf8gCmYyhOQ94g8lWUKISLL08hbHJNVWXjwxStx+HL\/za+pHpGRR15zNjPja\/z48UZ1VkYsRG574DfOn4984UrnBN+o1\/n1zzguSs8ushpuYUHy\/qbnM27\/zIJrqHjUaSI9JOyfhdEvu\/9I3\/vNAfpN75tDHpUbpNGj3xkemjLhLKo4f7QzGbjs3NHUe+iYWF345vpQlKqfqpTqKcpmw7bucqav5cI\/8xx17CBNnDiRioqKQtc1Sc8UFDfTuprauePETF\/cuouuveJih6meL+6hTZPciDsPvJ4z7nva+teFSO\/h\/iGf8SRwtH0mvXEzqX\/UOJ1+\/J3h9p6eHucctJ\/\/4BEqK5Ofexj1OypM+REDAwMDYQrmsgwPpSxbtoxaWlpEJqu6e0C4h6S7u3tQmOhCZFTvC3TmL+93Hvdzn\/sczZkzx+rRp63pduwfuG08TZsQbY7GFx7ZSy\/sPjXU0j6nzBEjtlfTz16n7\/zmjYxiE1jUzDFLaG5I+L8HfnlosC62dYA9CIAACIBANAK\/\/koFhEg0hOal1dBMV9epORHuK8zOqqZChPcRWVt7GU0895SA4B4R216RylWn5ml8auo4Wv2pd+agmBM4Zck+2Bdf35pzOX3o0vC9KywkWn6yizY9v9ezGm6Bw\/aml\/rVqJhxuRFE9FZ\/P\/X392f0iKjlxvo8FtP7wA4EQAAEhjMBCJECj77p0Mzs2bOpo6Mjkurk\/T34Cz\/qUlp1dk1UP3roWACcftoIumJpp1VEuQ4sND56xVj62xsuNCqLcWIjTFZGYGqFy8gYTI0wWRmBqRWuQGPMEQlEJG8QxxwR91CM32RVCSGi7\/URdtIrU1UTVKP4MIkOj9N9s2MXbdt3hEadNoKmXzyG3n\/R2ZHnbqAxMqFvZwOmdrxMrMHUhJKdDZja8QqyhhAJIhTD+3GsmjFdvishRCRWzqj9SCR7Q2IIVVaXaIzkiYMpmMoTkPeIPJVlCiEiy9PYm3u5rXHBLIYmG5pJCBG9NyPMfiRSPSoSzKL4QGMUhZ53WTAFU3kC8h6Rp7JMIURkeRp5i2OyqsmNJYMdZYfVNPSGMG80RiZZZ2cDpna8TKzB1ISSnQ2Y2vEKspb8bgq6V67eL4jlu7mCod9HMthqwir7t53jkauD8+JmjMZInjCYgqk8AXmPyFNZppLfTbI1C++t4IXI9u3b6dxzzxXZXyQuIaIPr9gMz8SxUiZ8qkQricYoGj+v0mAKpvIE5D0iT2WZQojI8gztTa2kaW9vpzD7iJjcWDLYYYVIrlbKmPCIaoPGKCrBoeXBFEzlCch7RJ7KMpX8bpKtWXhvBdUjok8w5UeeP39+xm6o4TEMLSkdbCUqeN+NpVWTAquapt4Qflg0RoEhtzYAU2tkgQXANBCRtQGYWiPLWkD6u0m2duG8JV6IeE1WjVOAKIzSwbadJ5Km3hAIkXAfzqBSaOCDCNm\/D6b2zIJKgGkQIbv3pb+b7O4ej3VihYje+1FaWkptbW1UUVHheUBdHGikg20zPJO23hAIkTgyFL1McVDFl6Y8VTCVZSr93SRbu3DeEilEsm1i5nVSbrhHz14qjmCrXo6gCatpWSmjE0ZjJJ+lYAqm8gTkPSJPZZnG8d0kW0N7b4kUIvwYvPtpXV0d9fb2Ok+1ceNGqqysLNgeEX4GtScIH3vffsdUz2ilsTcEPSL2H0yTEmjgTSjZ2YCpHS8TazA1oWRuAyFizkrUkntB1q1bN+izEOeIcOVNhmdUb0jvipk0etRIUY75dIbGSJ4+mIKpPAF5j8hTWaYQIrI8rb25e0niFCRxBVsJDe4R4Z4R\/Uprbwg\/Y3d3N61fv57mzZsX6TRj66RJcQEwlQ8umIKpPAFZj3F9N8nW0s5bYodmgh5DTWYthH1E9Gf5+P0v0zOvHnRe0ndZfeqVA\/Q\/13U5rwfNIQlik8T30\/jhyTdnMJWPAJiCqTwBWY9pzNGCFSKyoR3qLa5g68Mzn7n2AlpTc1nGkE0hn7CbLSZx8Yw7D5LsH0zlowOmYCpPQNZjGnMUQsQnR1SweZJsWVmZaCb9w3\/sovZXjjo+WXiwOOFr5JHXnN6QNF49PT3EpxnHwTONvEyeCUxNKNnZgKkdLxNrMDWhZG6jeHZ0dIh\/N5nXQtYSQsSHJwd74cKFtGXLFlnib3s7fuF1zr\/6x11KRa+94oiQkUded\/6PCwRAAARAAAT8CEyfPp02bdqUGkAQIllCyWKE\/8MFAiAAAiAAAkkhwL300j31+Xw2CJF80se9QQAEQAAEQGCYE4AQGeYJgMcHARAAARAAgXwSgBDJJ33cGwRAAARAAASGOQEIEY8E0HdyVVvLD\/M8EXn8vr4+amxspNraWme7flzhCeRyc7\/wtSycku5TvpcvX07V1dWF8wAJrymvQuR2tbW1lUpKShJe2+RWz+s0+jTkKoSIK+f0D8zWrVvx4RH6TCoR0t7ePnhukJDrYefGfSik+rumpgZfniGyQeXmjBkzHH5K5K1atQqCOQRPdxGVn\/w6hEg0oJyby5Yto5aWllQJOggRV17op\/viF3y0D40qrRr2adOm0c6dO6mhoQENvAzaQS+5OpVauNqJdOcWJomsZAFVinfBfuKJJ+jw4cMQIhHjxj+UedluU1MTFRcXR\/SWnOIFIUTUdu5e2CS7pdwNEBokmUTdvXu344g\/OHPnzoUQkcGa4QVCRA4qC+f6+npqbm6miooKOcfD0BOz3LBhA9144420Zs0aCJGIOcDfhZ2dnRAiETkaF9fHwrKJDSVSSktLqa2tLVLD4dUDwg18eXk5uryNI+dv6B5SEHAJF0QYShDKAn34MM4DNYWqWxBuuP2cOXOmU1fMEYkeMvdJ9FVVVakQJYnsEeEvrKVLl9KSJUuMx8FUmdWrV4eONoRIaHRGBSFEjDBZGSmmPPmXh7xwRSeg2gH+cQOm4XnyMMLTTz\/tMMRk1fAcVUl3XqYpTxMpRKKHLJwHDM2E42ZaCkLElJSZHUSIGacwVvjiDEPtnTLclt577700Z84cp5caPKPx9CudFq4QIq4I60MxmKwq++GBEJHjiZUyciy9PKV1LD5eau94dy8vV+9IDKHn6hkK4T5pmbyaSCGizw\/J9Vgtlu\/G9\/GDEJFhm6YuWRki0by4e0Ih8qLx9Cqdll\/u8mTMPaZ52X4ihYgKjT4xJ5dKGhuamX84bCwhRGxo+dv6\/dpMy8Q1GUp2XtwbReX6B5BdbQvPGkJEJmZpzdNECxEVurTCl0lNeAEBEAABEACBwiVQEEJEx6v\/GsxlL0nhhhg1BwEQAAEQAIHkEig4IaKjRHdfchMLNQMBEAABEAABEwIFJ0Tc4+M4lM4kzLABARAAARAAgWQSKAghou94yBgxKS+ZyYRagQAIgAAIgIAtgUQLEfd2tuj9sA0v7EEABEAABEAg2QQSKUT0VTLo\/Uh2AqF2IAACIAACIBCFQGKFyMGDB2nSpElRng1lQQAEQAAEQAAEEk4gsUJE6tA7v23a1am9HJ9sp\/smPH6oHgiAAAiAAAgUNIFEChEmqg\/PZJsbogSF154i+iRX3QevvKmvr6fm5mYneOrffDgTLhAAARAAARAAgdwRSKwQ0RG4J63q7\/n1ZqhlvtOmTaOdO3c6R1HzUel8uQ+00g+6yx163AkEQAAEQAAEQKAghEiYMO3evdspVlxcTHPnzs0QIiw8+GJxwpf77zD3QxkQAAEQAAEQAAF7AqkVIgqF10Fr7h4Q7iHp7u4eFCaqbE9Pjz1RlAABEAABEACBGAmUlZXF6D33riFE3h6qcQsRFiELFy6kLVu25D4quCMIgAAIgAAI+BCYPn06rVy5ktIiSIatEAkamuFzbGbPnu0Ee8KECfhARCTAgm716tXgGZGjXhxMBWG+7QpMwVSegKxHlaMdHR0QIrJo4\/PmNTTjHorxmqyqhEiagh0f5WDP4BnMyNYCTG2JBduDaTAjWwswtSWW3T6NPIdlj4jJ8t00Blv242DnDTzteJlYg6kJJTsbMLXjZWINpiaUzG3SyLNghIi+ARnvCbJjxw7q7OykpqYmZ2WM3+XVI8K2QRuapTHY5qkub8lzcNavX0933303FRUVyd9gGHoEU\/mggymYyhOQ9ZjG76aCECI8dNLb2+tsPHbnnXc6q1umTJlCjY2NxBuZqWW4kuFOY7Al+dj6Onr0KO3Zs4cmTpwIIWILz8ceTIVAam7AFEzlCch6TON3U+KFiN6jMXny5Iw9QTggLFJaW1uppKRENNppDLYoIEtnaOAtgRmYg6kBJEsTMLUEZmAOpgaQLEzS+N0EIeKTAGkMtkWui5uiMRJHSmAKpvIE5D0iT2WZpvG7KfFChEOotmTXh2ZU70hNTQ1VV1fLRpqI0hhscUgWDtEYWcAyNAVTQ1AWZmBqAcvQFEwNQRmapfG7qSCECMdHwddjFeepuWkMtmGex2KGxkgeK5iCqTwBeY\/IU1mmafxuKhghIhvKYG9pDHbwU8dngcZIni2Ygqk8AXmPyFNZpmn8boIQ8cmRNAZb9uNg5w2NkR0vE2swNaFkZwOmdrxMrMHUhJK5TRq\/mxIvRNSqma6urqyRmj9\/vugyXg52zby76Oc\/eCQ12+iap7q8JRojMJUnIO8ReQqm8gRkPUKIyPI09saTVTdv3pyxTFcJFJ6sOmvWLPE9RTjYNz\/cR49\/aSpdf8kY47rC0JsAGnj5zABTMJUnIO8ReSrLFEJElqeRN7+dUbmwvo\/I1q1bnT1FHn30USO\/QUYQIkGE7N5HY2THy8QaTE0o2dmAqR0vE2swNaFkbgMhYs5KzDLfQmRt7eVU+4HxYs8zXB2hMZKPPJiCqTwBeY\/IU1mmECKyPI29BQ3N8D4iaq8RPmpe4lI9Ig03lVPDTRdLuBzWPtAYyYcfTMFUnoC8R+SpLFMIEVmeVt689hHhw+8qKysdEbJmzRpqa2ujiooKK79+xkqIoEdEBCd2AZXBmOEFDbw8VDAFU3kCsh4hRGR5JtqbEiJ3\/MVE+vqsSxJd10KoHBp4+SiBKZjKE5D3iDyVZQohIssz0d6UEOH5IdwrgisaATRG0fh5lQZTMJUnIO8ReSrLFEJElqext23btlFdXR319vYOKTNlypTYTt\/l5bsQIsZhymqIxkiGo+4FTMFUnoC8R+SpLFMIEVmeRt76+vqcPUJmzJgxuF9IbW0tqUPvGhoanHki0pfqEblu0hhqv2OqtPth5w+NkXzIwRRM5QnIe0SeyjKFEJHlaeTNvXyX9wopLy93TtzlgGzatImampqouLjYyJ+pkRIiF5aMppfv\/qBpMdj5EEBjJJ8aYAqm8gTkPSJPZZlCiMjyNPLmFiK8Qqa7u9vZzl3f0KykpMTIn6kRhIgpKTM7NEZmnGyswNSGlpktmJpxsrECUxtawbYQIsGMYrHgXhC+3OLjySefpM7Ozlh7RPi+B+67IZbnGk5O0RjJRxtMwVSegLxH5KksUwgRWZ7G3vR5Ijwkw8Jk3bp1VFpaGmrvEOWvvb19sA7uQ\/NUjwiEiHGYshqiMZLhqHsBUzCVJyDvEXkqyxRCRJZn3rzxcM+CBQto8eLFvhug6UKE54jwXBFc4QmgMQrPzq8kmIKpPAF5j8hTWaYQIrI8jbyZnjVjM0eElwMvW7aMWlpayK8chIhReIyN0BgZozI2BFNjVMaGYGqMytgQTI1RGRlCiBhhkjWKQ4iYTHLVhcg3Pn4e8TLe8eNx+F3Y6KIxCkvOvxyYgqk8AXmPyNPoTPfu3TvopKenh2bPnk0dHR1UVlYW3XkCPIwYGBgYSEA9hlSBV8csWrQosGruuR2BBYics2l0316boulC5OwfNdDII6\/R5z73OZozZ47JLWDjInDs2DHav3+\/I+aKiorAR4AAmApARJ7KQwRTcaYbNmygBx98MMMvhIg4Zn+H2XpEwlaDJ7vyLq1q\/xH33+xXFyL\/MO3YYI8IekXCUecJwvv27XMUPIRIOIbuUmAqw1H3AqZgKk8gukfuEVG9Ilu2bCE+ZR5CJDrXRHngOSP19fXU3Nw8OHlVFyKPf2kqXX\/JmETVudAqg+5Z+YiBKZjKE5D3iDyVZYo5IrI8fb2pXpCurq7AO0qcNeM1eVUXInzoHZ85gys8ATRG4dn5lQRTMJUnIO8ReSrLFEJElmdevLn3JFF\/854kvGGaujjYt6zfRSfPGIeD7wQihcZIAKLLBZiCqTwBeY\/IU1mmECKyPPPmzb2hWVVV1ZDdWSFEZMODxkiWJ3sDUzCVJyDvEXkqyxRCRJZnor1xsGfd\/zL1j7vUmaiKE3ijhQuNUTR+XqXBFEzlCch7RJ7KMoUQkeVp5c1rOe\/y5cudU3jjuDjYt676MR2\/8DoIEQHAaIwEIGJoRh4imIJp7ARkbwAhIsvT2BuLkM2bN1Nra+vgTqhqQmtNTU0sYsQRIiu+T8cv\/gtne3fe5h1XeAIQIuHZ+ZUEUzCVJyDvEXkqyxRCRJankbc4dlY1uTEH+5ONa+nINZ93zHECrwk1fxs0RtH4eZUGUzCVJyDvEXkqyxRCRJankbd8CpFP37WU3ry+3qknDr4zCpevERqjaPwgROT5gSmY5oaA7F0gRGR5GnvL19AMhIhxiAINIUQCEVkbgKk1ssACYBqIyNoATK2RZS0AISLL08pbPiar6kIEu6tahWuIMRqjaPzw612eH5iCaW4IyN4FQkSWZ6K9cbB1IYLdVaOFC0IkGj98acrzA1MwzQ0B2btAiMjy9PWmb\/Ee5nRdiWqqYB+6tdVxhx6RaFQhRKLxw5emPOyGLgAAAA3YSURBVD8wBdPcEJC9C4SILM9Ab3wq7rp16xw73oK9ra1t8FC6wMIRDdxCBD0i0YBCiETjhy9NeX5gCqa5ISB7FwgRWZ7G3tyH4OWil0QF+\/BHVzjnzXzm2gtoTc1lxnWGYSYBCBH5jABTMJUnIO8ReSrLFEJElmcob3xSbl1dHfX29sbaS+IWInz6LveK4ApHAI1ROG7ZSoEpmMoTkPeIPJVlCiEiyzOyNw4ID9\/oO65Gdvq2AxXsK29\/gJ7Zcxp2V40IFo1RRIAexcEUTOUJyHtEnsoyhRCR5RnKm94jwg42btxIlZWVoXxlK6SC\/ecL\/o0e3z7gmGJ31fCY0RiFZ+dXEkzBVJ6AvEfkqSxTCBFZnsbe+vr6qLGxkdrb250yVVVV1NTURMXFxcY+bA1VsG9veZiWP\/MGhIgtQJc9GqOIANEjIg8QTME0JwRkbwIhIssz0Ju+aibO3g+viqhgL297nG5\/bL9jgm3eA0PmawAhEp4dekTk2YEpmOaOgOydIERkefp601fJ5KL3w1SIYC+R8AkAIRKeHb405dmBKZjmjoDsnSBEZHlmFSIHDx6kSZMm5eiOQ2+jB\/uq+7Y5BhAi4cMBIRKeHb405dmBKZjmjoDsnSBEZHkm2puXEMGmZuFDBiESnh2+NOXZgSmY5o6A7J0gRGR55tWbfoje8uXLqbq6OqM+erBvWb+Ldh44SlJ7ibCvOzb9jp7dfijjnheWjKb3jiumR754dV7ZxHFzCBF5qmAKpvIE5D0iT2WZQojI8sybN14CXF9fT83NzU4d1L8rKioG66QHmyersmi4btIYar9jaqR6X33PLxxRY3L962ffR7dNPd\/ENPE2aIzkQwSmYCpPQN4j8lSWKYSILE8jb2rpbm1trdh+Idwb0tnZObgEmFfnlJeXZ\/SK6MH+388doX\/r3O3UN+xeIiw+WISoi3s\/eM4J\/19dP\/39AfrkA11DuLANr9gp5AuNkXz0wBRM5QnIe0SeyjKFEJHlaeRNraBpaGgQEyIsPPhin3y5\/+bXVLB5wzQ+a4aHZ\/j6VeMHMsSDyUP0Hu4fFCGlZxcZiYp\/eWon3fP9HRnuWZCsuHUSfeiyEpPbGtmwQGK\/vX88Rk+9cpC2v3aUDh\/td8r2nxggGkF05umnUdHIEfSed4+iCWPeRdeWn01jzxxFpxeNdOyUj2w3DGqM3D5Ur5Eu1LzuY1qO62bry+\/ZotRDr0NU\/8x01LGDNHHiRCoqKvKMg0ldTesRNiZJ8e9VD\/czMdMXt+6ia6+42GGqrrAc42Zm8kym\/E3tbJ9J\/+xzWxjmM2B7T70tMold3P6jxun04+8M4\/f09FDNvLvo5z94hMrKyoza+aQbjRgYGDi1bWiCL3cPRtSquntA2H93d\/egMGH\/Sojwv1mI8OF3fLXPKSMWEzbXtDXdjjmXW\/eJ8cbl+UPLV9WGHs\/bsb\/7PnY+VYw7PeN9VY5f7HvrJP37b96g7Qfeoj1v9JP+ns0zwBYEQAAEQCA5BH79lQoIkVyFw33yrvu+U6ZMsT5rxkaIrFy5kiZMmEA3P9zn3Prhz19G119yrvHjly4+NRzDvwIe+cKVxiLEfQMWEC0\/2UWbnt9rfG8bQ\/evlGxlTee42NwftiAAAiAAAuYEIETMWSXS0mZopqOjw1GdJV95ynmWv\/\/QRfS1j7038LncK2Ok9iBR3Yz\/2fsmLXp025CVN+6KKYEx8dzRjoBquKncaCgl8AEtDYKGZizdwZyIwFQ+DcAUTOUJyHrEHBFZnnnz5h6KCZqsykJErXYxXcL75rETdOGiDucZX\/yHSiofG9+5OHkDaXFjNPAWsAxNwdQQlIUZmFrAMjQFU0NQhmYQIoag4jDT9\/1Q\/r32\/zC5t+3yXRYij7y0j+Z967eOe5OVM6oHJQ0rXkyYBtmgMQoiZP8+mNozCyoBpkGE7N8HU3tm2UpAiMjyNPbGImTz5s0Zc0HU3JGampohm5GZOLbZ0IyFiL78Nujwu6q1LzlDJl5LdE3qlkYbNEbyUQVTMJUnIO8ReSrLFEJElqeRt2zLdzkgPKzS2tpKJSVyS1q5Yl7BVr0c2YTIWycG6D0Lf2bcc2IEIQVGaIzkgwimYCpPQN4j8lSWKYSILE8jb0kSIibzRDAk4x1WNEZG6W5lBKZWuIyMwdQIk5URmFrhCjSGEAlEFI9BHEMzQTX1Cvay7\/+BVj15ak8Q9zwRfZUM5oUMpcv7tKxfv57mzZuXmrXvQTkU9\/tgKk8YTMFUnoCsRwgRWZ5W3iQnq5rc2CvY+jwRtxDZ+8djdMXSTk+RYnK\/tNuk8cOT75iBqXwEwBRM5QnIekxjjhbEzqqyYTTz5hdsNTyjH4D381cP0az7X3IcozfEm28aPzxmmRSfFZjKswVTMJUnIOsxjTmaeCGSpDkinE5eq2f0eSHug+xkU7BwvaXxw5PvaICpfATAFEzlCch6TGOOQoj45Ih+6J37YCE+AM+9zfnII68NOU1XNv0K2xsf1DR79mziQwTTclBTviMCpvIRAFMwlScg61HlqNr1W9Z7frwlVoh4zQnxQjR\/\/vyMw+qkMHKwFy5cSFu2bAl0yYfisRDBBQIgAAIgAAJxE5g+fTpt2rQp7tvkzH9ihYgikG1oJm5KLEb4P1wgAAIgAAIgkBQC3Kucpp7lxAuRpAQe9QABEAABEAABEJAnUDBCJNfLd+VRwyMIgAAIgAAIgICbQEEIkXxsaIZUAQEQAAEQAAEQiJ9A4oVIPpbv8vk169atc+jzKo\/Kysr4IzEM7tDX10eNjY1UW1sLphHjzSdI19XVUW9vr+MprknbEatZMMVVO9PV1eXUOezJ3gXzwDmuaJznguX4UfJ6O3eepiVXIURcaaV\/YLZu3RrboXp5zeY83FyJkPb2doi7iPzd4jzqSdQRq1PwxVVuzpgxwznJW4m8VatWQTALRFflJ7uK44BSgSoWjAvOzWXLllFLS4v4Qa\/5hJB4IcJwcjk0w70hfDU0NBB+wcukpmrYp02bRjt37nTYopdJhq3youetrOfh580tTIYfAdkn5vb7iSeeoMOHD0OIRETLP5R52W5TUxMVFxdH9Jac4gUhRJQYWbRoUQY56e5TdwOEBkkmUXfv3u044g\/O3LlzIURksGZ4gRCRg8rCub6+npqbm6miokLO8TD0xCw3bNhAN954I61ZswZCJGIOsKjr7OyEEInIMdHFvXpAuIEvLy93umxxRSOQzz1hotU82aUxlCATH334EHNuZJhy+zlz5kzHGf8bQzPRuOrzF9lTVVVVKkRJwfSIRAufWWkIETNOYa0gRMKS8y+nmPJQFw954YpOQLUDpaWlYBoBJw8jPP300w5DTFaNAPLtou68TFOeQoho+YGhmegflmweIERk+UKEyPLUveGLMxpbbkvvvfdemjNnjjO8BZ7RePqVTgvXRAoRvYs0KHxTpkwR7e7Th2IwWTWIvt37ECJ2vExEXU1NDYYN5bAOekrrWHwMqDxdupeXKyPuZWpra8PcG6FApGXyaiKFCMdInX7L\/87lXh5Yviv0CfFwAyEiwzZNXbIyRKJ5cfeEYjl0NJ5epdPyy12ejLnHNC\/bT6wQ0cOjT9CRXinjlQbY0Mz8w2FjCSFiQ8vf1u\/XZlomrslQsvPi3igKk1Xt+AVZQ4gEETJ7P615WhBCRIXIPWSDxsIseWEFAiAAAiAAAkklUFBCRIeoRAlvkIUlYUlNL9QLBEAABEAABLITKCghgh4RpDMIgAAIgAAIpItA4oWIW3zkcuJqukKNpwEBEAABEACB5BFIrBBRq2aw3Ct5SYMagQAIgAAIgIAUgUQKkXzuIyIFFn5AoBAI+K3A0eu+cuVK+va3v53zs1dM90hI64mkhZA\/qCMISBBIpBCReDD4AAEQsCeQlMPzeJniggULaPHixUabX\/EGZN3d3diS3T7kKAECeScAIZL3EKACIJAcAkkRIrbCwla4JIc4agICIAAhghwAARAYJOAlRHjoo76+3hmaGTt2LM2dO5dmzZrlLJvv7e0lNY\/rxRdfpEWLFjm+3Jur6Tsl8\/vZNib02vjOPVzrNXfMVrwg7CAAAskgACGSjDigFiCQCAKmQoQrq\/bvUTsRK3Hh3iKdBcLmzZsH7YO2UPfahdNdL6+zYLB7ZyJSCJUAAWsCECLWyFAABNJLwFSI6IftuQWAfnYL95w0NjZSbW0tVVZWDoLLJhrcIsP0bB2954ZPfMUFAiBQGAQgRAojTqglCOSEgKkQaWhoGBQW2YTIRz7yEWcop6ura0j9\/U7O9uvtmD17tuPDb0k\/zjLKSYrgJiAgTgBCRBwpHIJA4RKQFiLXXHMN1dXV0apVqzJ6RLIR8hIiyl6fK+IWJBAihZt3qPnwJgAhMrzjj6cHgQwC0kJE9YjoQzlByLMJEbcgmTFjBlVXVzsvY2gmiCzeB4FkEoAQSWZcUCsQyAsBaSHCIoGFxZo1a6itrW1wTxC+D6+4aWpqouLi4oxndW9Q5jVHxEt0YLJqXlIGNwWByAQgRCIjhAMQSA+BOIQI02Exopb28t\/u5b06QSU89AmuathFn2viPncqKXugpCcb8CQgkBsCECK54Yy7gAAIWBCw3RMEG5pZwIUpCCSMAIRIwgKC6oAACBDZCgtb4QLGIAACySEAIZKcWKAmIAACGgEceod0AIHhQQBCZHjEGU8JAiAAAiAAAokkACGSyLCgUiAAAiAAAiAwPAj8fzDc6DQLqTFXAAAAAElFTkSuQmCC","height":263,"width":437}}
%---
%[output:04f07f83]
%   data: {"dataType":"text","outputData":{"text":"Initial pendulum angle = 5.000 deg\n","truncated":false}}
%---
%[output:8307faff]
%   data: {"dataType":"text","outputData":{"text":"Maximum arm angle = 12.098 deg\n","truncated":false}}
%---
%[output:3b1182d3]
%   data: {"dataType":"text","outputData":{"text":"Maximum voltage = 7.854 V\n","truncated":false}}
%---
%[output:7ea78582]
%   data: {"dataType":"text","outputData":{"text":"\nPD PERFORMANCE RESULTS\n","truncated":false}}
%---
%[output:0262a962]
%   data: {"dataType":"text","outputData":{"text":"Pendulum settling time = 0.576 s\n","truncated":false}}
%---
%[output:25e85893]
%   data: {"dataType":"text","outputData":{"text":"Arm settling time = 0.578 s\n","truncated":false}}
%---
%[output:6764812f]
%   data: {"dataType":"text","outputData":{"text":"Peak pendulum angle = 5.000 deg\n","truncated":false}}
%---
%[output:7b0dc480]
%   data: {"dataType":"text","outputData":{"text":"Peak arm angle = 12.098 deg\n","truncated":false}}
%---
%[output:906dd269]
%   data: {"dataType":"text","outputData":{"text":"Peak motor voltage = 7.854 V\n","truncated":false}}
%---
%[output:3f1d847e]
%   data: {"dataType":"text","outputData":{"text":"RMS motor voltage = 0.487 V\n","truncated":false}}
%---
%[output:8aa93488]
%   data: {"dataType":"text","outputData":{"text":"Initial PD cost = 0.026248\n","truncated":false}}
%---
%[output:959c138b]
%   data: {"dataType":"text","outputData":{"text":" \n Iteration   Func-count         f(x)         Procedure\n     0            1        0.0262482         \n     1            5        0.0241239         initial simplex\n     2            7        0.0209702         expand\n     3            8        0.0209702         reflect\n     4           10        0.0191045         expand\n     5           12        0.0180642         expand\n     6           14        0.0155683         expand\n     7           15        0.0155683         reflect\n     8           16        0.0155683         reflect\n     9           17        0.0155683         reflect\n    10           18        0.0155683         reflect\n    11           20        0.0154996         contract outside\n    12           22         0.015455         reflect\n    13           24        0.0152974         contract inside\n    14           26        0.0151532         reflect\n    15           28        0.0151532         contract inside\n    16           30        0.0151532         contract outside\n    17           32        0.0150683         reflect\n    18           33        0.0150683         reflect\n    19           35        0.0149889         reflect\n    20           36        0.0149889         reflect\n    21           38        0.0149889         contract inside\n    22           40        0.0149083         reflect\n    23           42        0.0148853         reflect\n    24           44        0.0148853         contract outside\n    25           45        0.0148853         reflect\n    26           47        0.0146771         expand\n    27           48        0.0146771         reflect\n    28           49        0.0146771         reflect\n    29           50        0.0146771         reflect\n    30           52        0.0145768         reflect\n    31           54        0.0145768         contract inside\n    32           56        0.0145768         contract outside\n    33           58        0.0145763         reflect\n    34           59        0.0145763         reflect\n    35           60        0.0145763         reflect\n    36           61        0.0145763         reflect\n    37           63        0.0145721         contract inside\n    38           65        0.0145656         contract inside\n    39           67        0.0145653         contract inside\n    40           69        0.0145653         contract inside\n    41           71        0.0145651         contract inside\n    42           73        0.0145637         contract inside\n    43           75        0.0145627         contract inside\n    44           77        0.0145617         contract inside\n    45           78        0.0145617         reflect\n    46           80        0.0145617         contract outside\n    47           82        0.0145617         contract outside\n    48           84        0.0145617         contract inside\n    49           86        0.0145615         reflect\n    50           88        0.0145612         contract outside\n    51           90        0.0145608         reflect\n    52           91        0.0145608         reflect\n    53           93        0.0145608         contract inside\n    54           95        0.0145608         contract inside\n    55           96        0.0145608         reflect\n    56           98        0.0145608         reflect\n    57          100        0.0145603         reflect\n    58          102        0.0145603         contract inside\n    59          103        0.0145603         reflect\n    60          104        0.0145603         reflect\n    61          105        0.0145603         reflect\n    62          107        0.0145603         contract outside\n    63          109        0.0145603         contract inside\n    64          111        0.0145601         expand\n    65          112        0.0145601         reflect\n    66          113        0.0145601         reflect\n    67          114        0.0145601         reflect\n    68          116        0.0145601         contract inside\n    69          117        0.0145601         reflect\n    70          118        0.0145601         reflect\n    71          120        0.0145598         expand\n    72          122        0.0145598         contract inside\n    73          124        0.0145598         contract inside\n    74          126        0.0145598         expand\n    75          128        0.0145594         expand\n    76          129        0.0145594         reflect\n    77          131         0.014559         expand\n    78          133        0.0145585         expand\n    79          135        0.0145578         expand\n    80          137        0.0145571         expand\n    81          139        0.0145561         expand\n    82          141        0.0145538         expand\n    83          142        0.0145538         reflect\n    84          144        0.0145534         expand\n    85          146         0.014551         expand\n    86          148        0.0145507         reflect\n    87          149        0.0145507         reflect\n    88          151        0.0145507         contract inside\n    89          153        0.0145453         expand\n    90          154        0.0145453         reflect\n    91          155        0.0145453         reflect\n    92          156        0.0145453         reflect\n    93          158         0.014538         expand\n    94          159         0.014538         reflect\n    95          161        0.0145334         expand\n    96          162        0.0145334         reflect\n    97          164        0.0145217         expand\n    98          166        0.0145121         expand\n    99          167        0.0145121         reflect\n   100          169        0.0145075         expand\n   101          171         0.014496         expand\n   102          173         0.014491         reflect\n   103          174         0.014491         reflect\n   104          176         0.014491         contract inside\n   105          178          0.01449         reflect\n   106          180         0.014488         reflect\n   107          181         0.014488         reflect\n   108          183        0.0144747         expand\n   109          185        0.0144747         contract inside\n   110          186        0.0144747         reflect\n   111          187        0.0144747         reflect\n   112          189        0.0144718         reflect\n   113          191        0.0144681         reflect\n   114          193        0.0144681         contract inside\n   115          195        0.0144681         contract inside\n   116          196        0.0144681         reflect\n   117          198        0.0144681         contract inside\n   118          200        0.0144662         reflect\n   119          201        0.0144662         reflect\n   120          203        0.0144662         contract inside\n   121          205        0.0144662         contract inside\n   122          206        0.0144662         reflect\n   123          207        0.0144662         reflect\n   124          209        0.0144659         contract inside\n   125          211        0.0144659         contract outside\n   126          213        0.0144656         reflect\n   127          214        0.0144656         reflect\n   128          216        0.0144656         contract inside\n   129          218        0.0144652         reflect\n   130          219        0.0144652         reflect\n   131          221        0.0144652         contract inside\n   132          223        0.0144652         contract inside\n   133          224        0.0144652         reflect\n   134          225        0.0144652         reflect\n   135          227         0.014465         reflect\n   136          229        0.0144649         reflect\n   137          230        0.0144649         reflect\n   138          232        0.0144649         contract inside\n   139          233        0.0144649         reflect\n   140          235        0.0144649         contract inside\n   141          237        0.0144649         contract inside\n   142          239        0.0144649         reflect\n   143          240        0.0144649         reflect\n   144          241        0.0144649         reflect\n   145          243        0.0144649         contract outside\n   146          245        0.0144649         contract outside\n   147          247        0.0144649         contract inside\n   148          248        0.0144649         reflect\n   149          250        0.0144649         contract inside\n   150          252        0.0144649         contract inside\n   151          254        0.0144649         contract inside\n   152          256        0.0144649         contract inside\n   153          257        0.0144649         reflect\n   154          259        0.0144649         contract inside\n   155          261        0.0144649         contract inside\n   156          263        0.0144649         contract inside\n   157          265        0.0144649         contract inside\n   158          267        0.0144649         contract outside\n   159          269        0.0144649         reflect\n   160          271        0.0144649         contract inside\n   161          273        0.0144649         contract outside\n   162          275        0.0144649         contract inside\n   163          277        0.0144649         contract inside\n   164          279        0.0144649         contract inside\n   165          281        0.0144649         contract inside\n   166          283        0.0144649         contract outside\n   167          285        0.0144649         contract inside\n   168          287        0.0144649         contract inside\n   169          289        0.0144649         contract inside\n   170          291        0.0144649         contract outside\n   171          293        0.0144649         contract outside\n   172          295        0.0144649         contract inside\n   173          297        0.0144649         contract inside\n   174          299        0.0144649         contract outside\n   175          301        0.0144649         contract inside\n   176          302        0.0144649         reflect\n   177          304        0.0144649         reflect\n   178          306        0.0144649         contract outside\n   179          308        0.0144649         contract inside\n   180          310        0.0144649         contract outside\n   181          312        0.0144649         contract inside\n   182          314        0.0144649         contract inside\n   183          316        0.0144649         contract outside\n   184          317        0.0144649         reflect\n   185          318        0.0144649         reflect\n   186          320        0.0144649         contract inside\n   187          322        0.0144649         contract inside\n   188          323        0.0144649         reflect\n   189          325        0.0144649         contract inside\n   190          327        0.0144649         contract inside\n   191          329        0.0144649         contract inside\n   192          331        0.0144649         contract inside\n   193          333        0.0144649         contract inside\n   194          334        0.0144649         reflect\n   195          336        0.0144649         contract inside\n   196          338        0.0144649         contract inside\n   197          340        0.0144649         reflect\n   198          342        0.0144649         contract inside\n   199          344        0.0144649         contract inside\n   200          346        0.0144649         contract inside\n   201          348        0.0144649         reflect\n   202          350        0.0144649         contract inside\n   203          352        0.0144649         reflect\n   204          354        0.0144649         reflect\n   205          355        0.0144649         reflect\n   206          356        0.0144649         reflect\n   207          358        0.0144649         reflect\n   208          359        0.0144649         reflect\n   209          361        0.0144649         contract inside\n   210          363        0.0144649         reflect\n   211          365        0.0144649         reflect\n   212          367        0.0144649         reflect\n   213          369        0.0144649         contract inside\n   214          371        0.0144649         contract inside\n   215          372        0.0144649         reflect\n   216          373        0.0144649         reflect\n   217          375        0.0144649         contract inside\n   218          377        0.0144649         contract inside\n   219          379        0.0144649         contract inside\n   220          380        0.0144649         reflect\n   221          382        0.0144649         reflect\n   222          383        0.0144649         reflect\n   223          384        0.0144649         reflect\n   224          386        0.0144649         contract inside\n   225          392        0.0144649         shrink\n   226          393        0.0144649         reflect\n   227          395        0.0144649         contract inside\n   228          397        0.0144649         contract inside\n   229          403        0.0144649         shrink\n   230          405        0.0144649         contract outside\n   231          407        0.0144649         contract inside\n   232          409        0.0144649         contract inside\n   233          415        0.0144649         shrink\n   234          416        0.0144649         reflect\n   235          417        0.0144649         reflect\n   236          419        0.0144649         reflect\n   237          421        0.0144649         contract inside\n   238          427        0.0144649         shrink\n \nOptimization terminated:\n the current x satisfies the termination criteria using OPTIONS.TolX of 1.000000e-06 \n and F(X) satisfies the convergence criteria using OPTIONS.TolFun of 1.000000e-08 \n\n","truncated":false}}
%---
%[output:3319de09]
%   data: {"dataType":"text","outputData":{"text":"Optimized PD gains:\n","truncated":false}}
%---
%[output:462d8079]
%   data: {"dataType":"text","outputData":{"text":"   -9.9767   -3.2409  -75.5297   -5.3015\n\n","truncated":false}}
%---
%[output:77ddc56e]
%   data: {"dataType":"text","outputData":{"text":"Initial cost = 0.026248\n","truncated":false}}
%---
%[output:7691a5d6]
%   data: {"dataType":"text","outputData":{"text":"Optimized cost = 0.014465\n","truncated":false}}
%---
%[output:120ad922]
%   data: {"dataType":"text","outputData":{"text":"Optimization exit flag = 1\n","truncated":false}}
%---
%[output:359e2825]
%   data: {"dataType":"text","outputData":{"text":"Optimized closed-loop eigenvalues:\n","truncated":false}}
%---
%[output:4dd87964]
%   data: {"dataType":"text","outputData":{"text":" -25.7259 +19.2089i\n -25.7259 -19.2089i\n  -5.7781 + 4.0237i\n  -5.7781 - 4.0237i\n\n","truncated":false}}
%---
%[output:194bb3ca]
%   data: {"dataType":"text","outputData":{"text":"Optimized controller is stable\n","truncated":false}}
%---
%[output:3e637fa1]
%   data: {"dataType":"image","outputData":{"dataUri":"data:image\/png;base64,iVBORw0KGgoAAAANSUhEUgAAAiIAAAFJCAYAAACmb0YuAAAAAXNSR0IArs4c6QAAIABJREFUeF7tnQmYVcWZ99+GZukYBBow0CzBKCYTJ0HTXwYkZlQyjDOOkInzKctMRETFiDojyG5EDAICTUIQDaNMg6OCXxYTSJy4xAUTIhOJkM0El7Rt0yCEJWhka7q\/563bdak+nHtPnXPfe2+dc\/\/nkcfuvlXvqfq9der8by1vlbW0tLQQLhAAARAAARAAARAoAoEyCJEiUMctQQAEQAAEQAAEFAEIETQEEAABEAABEACBohGAECkaetwYBEAABEAABEAAQgRtAARAAARAAARAoGgEIESKhh43BgEQAAEQAAEQgBBBGwABEAABEAABECgaAQiRoqHHjUEABEAABEAABCBE0AZAAARAAARAAASKRiB2QuTxxx+nWbNm+QJbuHAhjR49umgwcePkE9i\/fz9NnDiR9u7dS7W1tTRo0KDASus8nHD16tVUWVl5Sh6bNN5M9957L61atYoee+wxGjp0aGA5pBIcPnyYZs6cSRs3bkybrKqqsuaRrRxROHjtSdgIYvXyyy\/TuHHjaNKkSTRjxoxTkr\/++us0YcIEamxsPOUzM0+2\/qzQfg2qMz4HgXwRiIUQ0R3L9u3bKZvY0A+1VKeYL+iwG18CkkKEhcRFF12kRESUl2cxhEi2Fyx7NcqXgVw5xE2IcHm1GMkmRKLyjO\/ThZKXKgHnhQh30PPmzaO5c+f6fpP0c5zOs3z58lL1K+qdJwJRhIi3KOaIQi7fegstRMxyjxw5khYtWkQVFRWqelG+BEhxyJOrs5q1HRGprq5uw0nnGzx4sBode+aZZ9QIr1fAaZ46nd8oWjHqjXuCQD4IOC9E8lFp2ASBqAS8QqRHjx5qqoYvHqK\/\/fbb08PxWmSYox333XcfLV68uM20Br\/Up0+fTjfffLOyo6dv\/EYfzBdWNiHi96L0E1HahubhFRgmJ12eXr16+U4xaVtcxhEjRqS5XH\/99em66RcrCxjv9I4fh3379qkpDr7nF77wBVq2bJkqkh5RMMvvx5tZ8sU+4hFV76XzaF76c68wMD\/nOug6BU3NeIWI1we\/\/OUvfYUIl6PQQjPqM4F8IJArAQiRXAkif0kRyCRE\/F5y+qWrX4T8f1shkunlaU47ZntR+U31eMWJV4RoR2Z6uepv6Zk+1\/ZNQZGJiy0HLUT81lp4G54fbxshwnZ4vYf30mLEK1LMdGGFiO2ICN9D844y3VVSDyUqG3sCsRIi5lqRbOQzdQ6x9xYqUHQC2YSIfmHokQMuLC9oNUdN+MVojgZk+hbvHYr3m8YI+sbs\/Tzo9yC4QUJE15tHAfQIj7muy7vWa9SoUelRkUwcTCGi0+h6eIWHXkDs5W2yNMvAgunOO++ku+++W41QZSrDgw8+qBYF637F9EWQEMkkoLxrRPzERhDvIH\/hcxCIC4FYCRH9LWH9+vVthoZ15zJmzBjSnRt\/c\/RbzR4Xx6CcbhLIJETMXTT6RbV169achYjfDhXvCznTOhMtDPiFy1MJegpJT\/34fdPPtmYl6MXoNyLCXjR3Cpk2br31VmshYk4HecsRxFsLEb81Lvy3TNM23Ic88MAD9NBDD5H2pd4lZbtGxE+ImKIj26hHEG83nxCUCgTCE4iVENEvARYY3u2K3DHwNyXu9Hbs2KF+fuKJJ8ITQQ4QyEIg2xoR\/cINejHajIhwEUzh4JcnaEREl6O+vj7rmgavIMm0TiTqGpF8CRH9Qg\/izULEFCHmAtBso6wSQsS7RsTbtLIJEXPNDcISoFtKMgEIkSR7F3UTJyAhRPjF6BUR3jUdejeFHsI3X5i2IyJ6BFHH3Qna1h60IyjTy9y8j76Hnh4xp2bM\/FpEBHEwF6tqQeN9edsIEe90jt8oSabRIJ03ytRMVCHiXUuCXTPijzIMOkQgVkLEZmqGvzlwR7V582bC9l2HWlpCiiItRBiL324RHtXzW0DJ6cMIEXPnjTnS4Tflo11ks3Mm09oHLTCyjTSYIxLmgtmgXTNRhUi2Ba9c3o9+9KO+rDUHFlOZfBG0RsRWiGR6PLBQNSEdB6qRlUDshAjXJtvcNouQFStWiER5RNsBAS8BKSHi3Q66ZMkSmjZtmrqdfuGaL2l+4XHwMzOaZ9DUjC57tiF+784Zm7gVNpFVzREec1uz134QB4kRkSAhwl9egqanpLbvZpqa8f49aPQKTyYIJIlALIVIrg7w60ix0yZXqsgPAicJRIkUC34gAAKlSaAkhQh3klOnTqXZs2dbnRVSmk0DtQaB6AQgRKKzQ04QKDUCsRQi5vkMPF\/+9ttvqzUhZsjpbI7kefMFCxZQTU2Nddj4UmsYqC8I5EIAQiQXesgLAqVFIHZChOe0eaGcDpjE888878zhom1jh5hbfbEavbQaPGoLAiAAAiDgFoFYCREzjsg555yj4izomCJhxIX3xMtMC\/QaGhrc8hZKAwIgAAIgUPIE+vXrlygGJSlE9KiKnsrx\/s4eZhFy7Lb+9MN93egbdd0T5XRUBgRAAARAIL4EhgwZQrzTLimCJFZChJuNjhFiTs3o0REO8R4lAiGvGWF7fCqqGcL5jJoLVEvdM\/Xn8W2xjpR8y5YtKq4LPzx9+\/Z1pFTxLgaYyvsPTMFUnoCsRd1GN23aBCEiizacNb84IrkE\/vFbvMr30ELkY99uCVdApD6FgPZZkh6eYrsZTOU9AKZgKk9A1mIS22jsRkRydamOITJs2DA1eqJ\/9y50NYXIgPv\/SOW9BuZ665LOn8SHp9gOBVN5D4ApmMoTkLWYxDZackKEm4Q3oJlfSGtTiPS563mqOPdi2dZUYtbq6upozZo1dMcdd1B5eXmJ1T4\/1QVTea5gCqbyBGQtQojI8rSylu3MCq8Bm\/DUVjdtDSOvp2YOj32Azr3iRtusSOdD4MiRI7Rr1y7q378\/hIhQCwFTIZCGGTAFU3kCshYhRGR5RrLGi1XXr1+fPo+DjZjbeocOHRrJrjcTO7tp+Zeoqmk3db38NuoxfpmI3VI1gg5e3vNgWlpM4xpOoKmpSX0J6dOnD76E+DTZsDtfIETkn\/tQFrMJjjBxRGxuagqRLhdfQ70m19pkQ5oMBPDSlG8aYFo6TFmE8KGIvGMCV7IIhN2KCyFSZP8XWoj8Ytkt9E8tr1Dncy+mqrueL3Lt4317vDTl\/QempcNUv3yw\/V3e58W0GGUrLoRIMT3Weu9sUzNR44j4VYudvfq+B2jW0YfVx9jCm5vz8dLMjZ9fbjAtHaZJfPnIey9+FqP4NUoe18nEcteMXxwRPvxOan0IO43vsfC26+nr\/X4DISLQivHSFIDoMQGmpcM0iS8fee\/Fz2IUv0bJ4zqZWAqRQkBlZ992zVX06KfeUbdDLJHcqOOlmRs\/jIjI84sT0yS+fLJ5lKfhp06dSrNnz05Hu\/ZLbwaj3LdvX\/pUdfPnTAeb6jAOY8eOFf0SG6alRvFrlDxhylSMtBAiGairxa+TrqCac3apFIglklvzhBDJjV+cXpryNS2cRVfbaRJfPhJCxLThFyE72z0gRAr3XAXdyXkhwsp43rx5NHfuXMqkbL2V1Hn4bJOol3dERFKIPPf7\/fT1n7ytirZy7F\/RgMrOUYsZm3yudvCxAehTUDCV956rTEtZiPD21pkzZxJHv161apVy+qRJk9TJ61p8zJkzR+0q2r59O3E8KQ6ceN9991FNTY16b5gnrrOd2tpadU4L28WIiPxzFNai80KEK2QGNcu2FkQ3Nt3Q9AF2YaFwev3gP1v9R7ERkfr9R2jU\/a8S\/19fMy4dSDMuPTNKEWOVx9UOPlYQPYUFU3nvucoUQmSmcjafmM5i4\/bbb1digq8FCxYowZFpambHjh3EJ6yvXr1aiRL+ma9bb70VQkT+EYpkMRZCxKwZNyKtir01zuXgO68trxD5yPTv02mf\/WIkyDrTvB+9Sct\/Uq9+veyve1LXinI1IlIKl6sdfJzZg6m891xlmkmInDff\/mTwbXekThPPdhXL3oabzm8zMmyuEdEjF\/p8MPMzGyHiHUnnL6wcyh9CJKg1FO7z2AmRQqHRD\/4jn3qHendsIomgZpVTUrFIhn+ikr5zw+BCVcWJ+7jawTsBJ2IhwDQiuCzZXGWaSYjoPsWGxP5llwQmK5Y9FknmFLWfENFTKGGFSEVFhRr52LhxY7r+PLUDIRLYHAqWAEIkA2r94D8+vD31+PMbOQc1u2btb2jD9r3qYbP5ZlKwFlCgG7nawReo+nm5DZjKY3WVaSYhMnnda9YQbEZfi2WPp6fzJUSeeeYZ2rx5s5rWYVGCERHrJlOwhBAiAULku6PPoq5vPEvlvQaqLbxRL\/1N4+8\/2YPWX\/fpqGZim8\/VDj62QIkITOW95ypTrBE5uag07IiIKUR4p8zEiRPVdl2MiMg\/P1EtQogECJGrLvlbuuHQWpUqanRVXpyq5169Q5BRHRe3fK528HHjaJYXTOW95ypTCJFgIcKtgUUGX+auGf13vaPm+uuvp6eeeoruvPNOuvvuu7FrRv4xCm0RQiRAiFz0ueH01SOrcxIiI1e+Sj9782DJTsswPFc7+NBPjEMZwFTeGa4yLTUhIu9ZNy1G8WuUPG7W\/mSpYidEeN\/4hAkTqLGx8RS2vH9cb9HKFbx29qCLxtED79+jzEWNrnrvU3+ke5+qo+\/dOJguPqcy16LFMr+rHXwsYbYWGkzlvecq0yS+fOS9Fz+LUfwaJY\/rZGIlRHQkPI4TwsFs8nlpZ3cbs5y+8\/qonIRImHKu+8Vu4gVjNivcw9gtdlpXO\/hic8nl\/mCaCz3\/vK4yTeLLR9578bMYxa9R8rhOJlZCRAc2YxEiecCdn5O0sy+94W6atvXLKkmvybVqG2++LnMtCYRIvignx66rL804E3aVaRJfPnFuJ1Jlj+LXKHmkypsvO7ESIoU8G0A7+4LbVtPXNg1X\/CXDvGdyKC9qZUHyubO60cbJ5+fL7wW362oHX3AQgjcEU0GYraZcZZrEl4+89+JnMYpfo+RxnUyshAjDZCeY4XrzBVg7+\/rFj9Pox\/9G3abH1TXUdeSUfN1S2X1732E6\/56X1c9J2mHjagefV2fm2TiYygN2lWkSXz7y3oufxSh+jZLHdTKxEyKFXqy6sHYD9f3WCKpq2i0SXdWmQeiYI18e2oeWX\/UJmyzOp3G1g3ceXJYCgqm891xlmsSXj433vP29PuwuKG+2yKxBefnzsCf5ZrOZbUlBFL9GyWNT52KmiZUQ0VMz+syBfILTzmYh0u7BL1P10W05R1e1Le\/XnnyLvv5s6nTepKwVcbWDt\/WJi+nAVN4rrjJN4ssnyHtcZ324nT7AlEfDecekjpKayYYpRHI5\/DSojDafQ4gEU4qVECnGYlUWIrtrp9HIv\/w45+iqwe44mUKPimydPZTO7FkRJquTaV3t4J2EZVkoMLUEFSKZq0xLTYhkWg9o\/p3DNfAZMuedd54K28AChQ8+HTVqVPpsGd5h+cADD9BDDz2kApf16NFDndZbXV1Ny5YtI\/586dKlarqfA57pERdzROTBBx885aBVfQq89gs3sZEjR6YFki4nn2\/Df6+vr1c7Pb2bLKL4NUqeEI9AUZLGSogUY7EqC5FXH15CNxx6WDkoanTVsN790re20Ys7DiRmVMTVDj6sX1xKD6by3nCVaaaXz96VE+QhFMFi96vmqi96+so2NcKigS8dop1f8ixE9u3bR9OnT6fFixcrwTF16lSaPXs26dN7tRDhOFS33HILjR49WgkQFgu1tbXKps7PP7NgqampIfP0XrNc5v30PXRoCXPkhgXOuHHjSIsXE28UURElTxFcGuqWsRIiXDOpuTs++GjWrFkKFqtobpSZGggferfrrtTJlVGDmoXyCpHaOZOksPCudvBh\/eJSejCV94arTDO9fN66skweQhEsevvVbP2899A6c6qeBcDAgQNpxIgRGYWIFhs8ZaNt8WhFpjNstBDhMnnzmofpsY\/WrVt3Suj4bF+go4iKKHmK4NJQt4yVENFTM6ww\/S7byKpmgzJVsDmXaDo7ihCREBJ6Ky+X0btWpGlvXZtvEKG8XoTErnbwRUAhdkswFUOZNuQq00wvn\/qbzpSHUASLVfOetx4RyXZ6ro0QMUc6bIWI37IA88usRsbvoCVLltC0adPSUzEQIsENKlZCJLg6dim4AZlKVjdec1TEfPB7d2oi\/cDbxhL5wfY9NGHtb63Pl2FhsWflBDry2xfsKpEllR7i7HDGmdTl7yfRhy+4iqisuN+cXO3gc4ZdRANgKg\/fVaZJ\/BaczXth1ojoERFzM0O2EZGwQoTLyYfpedd4mCLGrIu37BAiwc9pSQoRPceow8R7f2ds3gdfD4HaChF90F22wGSS4iPY1f4pWLTUHzhCu9r3pj90PJt+1fGT9PuOg6ihvG+bDAMqO9OTt3yGqrp2inQrVzv4SJVxJBOYyjvCVaalJkR0H5xt1wyn4cWqfPEumoaGBqs1ImGEyPz589WaE7+dmt6pGnNdyIYNG9JfdrFGJPg5LVkhwvOIegTET9nqB58XGPFCpGO39Vc0Tx89n7r9c\/A5N2dMf0mlv\/Oyj9LNFw9o44mmPXW0Z\/4IYiHS5urej7pedit1vfy2YM9lSNFy\/Cgd3FhDh3\/1jErR9IefRrYVNqO52Mybt\/yMgXTk8GHqXBFuB9A7+49YF6N\/ZWfrtElJGIVpUuqer3q4yHT7e51p8hN\/oE2bNqn+qFSubHFEzLPHVq1apZDoBaH6s61bt\/rumtGLUIOmZubMmaOmWbzLAfS6QnPXjLk0wLtrpkuXLnT55Zdn3DXz3dFn0Uc6NVm7dcvLL9NnH3o9MW0hVkJEao2IdyommxDRLeORT71DvTs2Ef2ff6Gyq5YENpjqFSmR8Z9X9Kbqvq0vyAMN1PLK94ie+cbJ\/N37UdmNjxF1L0Lncuww1T1xH3304KtELS1EB3YSHWgIrBsSgAAIFJYAC5GpO\/qUnBDJRrmQuyjz5W0tZNLvlxA36vj1dyBEQvDKe9KwwWvCTM3wwqO+fftSpx98lbq+8awKalY583+y1okXqg5d+qpK8\/Lt56t1Isf31NHe+SPSL3oePeg+83+owxknt6zlHZTQDbguZrn59\/IuldR8oJEe+8Hz9KvfvU5dm9+jLs3vUaeWY9RMZdS\/qfGUu3\/u7G5CJSpNM01NTdR0\/HjoUabSpGVXa1eZbn1rN\/37T49CiBhuTJIQCTMisrOhQU1DYUTE7pkuaCq9dSoo4h4XyjsCErRYlYdC9\/33NPrzhqWqTkGxRH76xkEadX9KiPBuF56CaZyb+j9fHzrvH6j3nOxipqDwCnAzV+feC1D1vN0CTOXRusq0FNeIyHvXPYtR\/Bolj3s1b1uiWE3NZIPJzrE9DC\/s9l0WIiwi9M6ZoFgieqEqj4S8MqlPGxEyYOUfiddL5Pt66Y0D9MX7tzkTIt7VDj7ffsinfTCVp+sqU++aNfmaw2IxCPDIBgc7C7P2B0KkGJ6yvKftGQTaXJiAZixEXvj5Nhqw7HyV3VaIDD39ID1E30xvyQ3KZ1lVlYynf\/70\/jH6zIDT22Qz45fwB2M\/25tWjv2rMKbzktbVDj4vlS2QUTCVB+0qU35h8aLJLVu2yFcaFotKYMiQISoQmu0FIWJLKk\/psi1W5dC6HKZX6oAj09l1Rz6splpeeWe4qlnQFl59Tsyabo\/TX\/86tZo7KE9YZJPXvUbrfrE7JYxad4uwCDGvbFuHw94v1\/SudvC51quY+cFUnr7LTFmM8L+4Xcz04MGD1LNnTyovL49b8fNeXv6iG2YnFIRI3l3izg2yCZFeN\/0Xdbkk8xkPPDVz5Hcv0Ko9U1SFKv56OPWZ+xPRyv3Lt7bT8zv2+9pkYbLhptQiWVculzt4VxiFLQeYhiUWnB5MgxmFTQGmYYllTw8hIsvTaWt+QmTDrnFU1bSbulx8DfWanDokKdOlA6Dx7hhv+GLJih853kzTvreDOrYvo38f\/lGnxIdZT3RGkl5P2QJTMJUnIG8R7VSWKYSILE8ra0GxQ0wjtmfN2NzYdHbzh3qqA+jmHKihL73\/I5U9286ZXXcNp8O\/fV6lk1wXYlNuV9OgM5L3DJiCqTwBeYtop7JMIURkeTptzetsXvdRfXRberolm8DQoyE9r3+ATv\/7G52uZ6EKh85InjSYgqk8AXmLaKeyTCFEZHk6bc1PiPRp2k0bd43LOtLBW3z1ybgsVnClCKAzkm8JYAqm8gTkLaKdyjKFEJHlGdpa0DRNvqZmeEUzT83wrpTsO2da6K0r22UVKqErnZAM6IzkHQmmYCpPQN4i2qksUwgRWZ5i1sKGeLe5sdfZOkhZtgWr5gJVjIa0pYzOyKbVhUsDpuF42aQGUxtK4dKAaTheQakhRIIIFfHzMCHebYrpdbaO23H5aW\/SXb+\/\/pRRj113\/x0d\/nVqi25QCHib+yctDTojeY+CKZjKE5C3iHYqyxRCRJanqLUwId5tbux19qwnXqdVLzVQpnUiejTkI9O\/T6d99os2tyipNOiM5N0NpmAqT0DeItqpLFMIEVmeotbChngPunk2Z+sFqR36DKI+X306fQZNY3lvunDdriDTJfk5OiN5t4MpmMoTkLeIdirLFEJElmdoa8UK8e4Nv2segKcrwYHLRlU9pha0XvbXPemRaz8Vun5JzoDOSN67YAqm8gTkLaKdyjKFEJHl6bS1IGfvXnQ5fbA1FdxMR089Y2Fquy6HV7\/w7G5O16\/QhUNnJE8cTMFUnoC8RbRTWaZB7ybZuxXGWllLS0tLYW4Vr7vYOlvHDDFPvd12xwXOhlovlhfQGcmTB1MwlScgbxHtVJap7btJ9q75tea8EAmKHWLiyWcckSA3mEJk\/7JLgpKX3OfojORdDqZgKk9A3iLaqSxTCBFZnpGsPf7447R+\/XpavXo1VVZWKhtarMyYMYOGDh0aya43U1hn\/+jXe+nLtb9RIyE8IoKrLQF0RvItAkzBVJ6AvEW0U1mmYd9NsnfPjzXnR0TMamcTHPnevhuEXwc8+9xZ3Wjj5PODkpfc5+iM5F0OpmAqT0DeItqpLFMIEVmeoa25LET4UDy+Fn5pEE36fL\/QdUt6BnRG8h4GUzCVJyBvEe1UlimEiCzPSNayTc2MGTOGRo8eHcmuN1NYZ2shgh0z\/vjRGYk0yzZGwBRM5QnIW0Q7lWUa9t0ke\/f8WIvV1IxGoB1hInnsscfE1oewXT9nr\/vFbuJQ73yZC1KxYya4caIzCmYUNgWYhiUWnB5MgxmFTQGmYYllTw8hIsvTaWt+zs4kOJ55bR+NfvBXWKiaxaPojOSbO5iCqTwBeYtop7JMIURkeTptLUiIYAomnPvQGYXjZZMaTG0ohUsDpuF42aQGUxtK9mkgROxZ5S3l66+\/ThMmTKDGxsZT7lGIOCJYCxLNteiMonHLlgtMwVSegLxFtFNZphAisjxDWzt8+DDNnDmTqqqqiGOG5PPK5Ozz5v9cnScz7m\/60H1jPpHPIiTKNjojeXeCKZjKE5C3iHYqyxRCRJZnaGv5CFyWqRCZnM2LVXnRKuKFhHMfOqNwvGxSg6kNpXBpwDQcL5vUYGpDyT4NhIg9q7yk1CMiY8eOFd0h41fYTM5+\/g\/76V9WbVdZEMrd3s3ojOxZ2aYEU1tS9unA1J6VbUowtSVllw5CxI5TXlNJRFDVgmbjxo3psk6aNKnNdE8mZ2OrbjT31tXV0Zo1a+i6666jfv0Q8C0axba5wFSCIpjKUwTTfDKFEMknXQvbQQfg2S5WZTtTp06l2bNn06BBg3zvnM3ZesHqk7d8hoae2dWi5EiSxIen2F4FU3kPgCmYyhOQtZjENhrLgGa5upV33ixYsIBqamrSB+d5bWZz9qj7X6WfvnEQcUNCOCKJD0+I6uclKZjKYwVTMJUnIGsxiW20JIWIzfSOdjZHbPVOJfD0zOVr3qF\/PbcDzbh0oGwrS6i1hoYGGjduHPnxTGiV814tMJVHDKZgKk9A1qJuo5s2bUrMNHdJChE+r2bWrFnp1uE3pcPOnjZtGm3ZssW\/FZW1I2pplm1hsAYCIAACIAACAQSGDBlC69atSwynWAoRU0jwN+y3336bNm\/eTIsWLaKKiopA59x7770qIJpO7\/1dG2Axwv9wgQAIgAAIgIArBHiUPkmL\/mMnRLRomD59Ot18881qpwuPaGQKdOaNxOp3OB6nYXuLFy\/OuHjVlQaIcoAACIAACIBAkgjESoiYAc3OOeccmjhxohIiQ4cOVaflskhZvXp1xgWomRxns3g1SU5HXUAABEAABEDAFQIlJ0R0DJFhw4bR6NGjqZBh411xOsoBAiAAAiAAAq4QiJUQYWi8PoTXg5hTM3p0ZMyYMUpcBF3egGYjR460Xl8SZBufgwAIgAAIgAAI2BOInRDhqumttWY1Fy5caCVCbNDwFM+qVatUUr81JTY2kOZUAoUM0Z90\/t61T97IwEmvv3T9vMESJfsT6bLG0V4uU+dxrG++yuwX1DMJbTWWQiRfTtYiR6812bFjR+R1J\/ksYxxtm6NQEHe5edB7+KP+3XZEMLe7Jy+3d7pWi7ylS5fm\/Uyr5NE8tUa6ffInUdbwlQIj2zomdT1jbISIOUphG8rd1rlmOr4PX7wIFt\/goxA8NY\/u2Kurq6m+vj69wFjGOqwwAbPdgkhuBLzCJDdryM3T6U8++SQdOnQIQiTH5sAjSxw\/xDZURY63K1j2WAgRb5wPbtjr168Xb9SZFrLqha0F80rCbrRz505VI47xYu50Slg1i1odCBE5\/NjOL8ty7dq1NHz4cFqxYoV4ny1X0nhY0mskIUQK7C+\/UYl8jVT42eUOfuDAgWLrTwqMz6nbeacUnCpcjAuDqQQZ55nTh1hzI8OU+8+LLrpIGYsaXkGmJMmwYs4McI2SstHC+RERv5dXvoZOIUTy+7BCiMjz1Uw5lg5PJ+LKnQC29OfOkC3wNMIEtAuoAAAgAElEQVSLL76o2iUWq+bO1Nsuk9ROIUSM9oGpmdwflmwWIERk+UKEyPI0reHFmRtb7kvvueceGj9+vIpWDZ658cyUOylcIUQ8HjanYvI1BZSfJum+VQgROR9hp4wcSz9LSZ2Lzy+1k9a928v1J1VVVVRbW4ujNIQckZTFqxAingZhKkxs3xV6WlrNQIjI8EzSkKwMkdyseEdCIfJy4+mXOynf3OXJ2FtM8rb92AiR7du3B3pMalsvApoFoo6UAEIkErZTMmX6tpmUhWsylMJZ8QaKwmLVcPyCUkOIBBGy+zyp7dR5IWLnHqQCARAAARAAARCIIwEIkTh6DWUGARAAARAAgYQQgBBJiCNRDRAAARAAARCIIwEIkTh6DWUGARAAARAAgYQQgBBJiCNRDRAAARAAARCIIwEIkTh6DWUGARAAARAAgYQQgBBJiCNRDRAAARAAARCIIwEIkTh6DWUGARAAARAAgYQQgBBJiCNRDRAAARAAARCIIwEIkTh6DWUGARAAARAAgYQQgBBJiCNRDRAAARAAARCIIwEIkSxea2hoiKNPUWYQAAEQAIEEE+jXr1+iagchksGdLEKmTZtGW7ZsSZTDURkQAAEQAIF4ExgyZAgtWbKEkiJIIEQytEc+LXLcuHHK2X379m2T6vI179ADX+xF\/bt3jndrLmDpWdAtX77cl2cBi5GoW4GpvDvBFEzlCcha1G1006ZNECKyaN2zpoWI19m\/3\/0XGrb4f2lAZWfadscF7hXc0RJl4ulocWNRLDCVdxOYgqk8AVmLSWyjsRgRefzxx2nWrFm+3ly4cCGNHj1a1tNElMnZI1e+Sj978yB97qxutHHy+eL3TarBJD48xfYVmMp7AEzBVJ6ArMUktlFnhcj+\/ftp4sSJtH37dsomNrRIqaqqotraWho0aFAbrx8+fJhmzpxJY8eOpaFDh6Y\/M8WNn30\/Z9fvP0Lnzf+5svH9r5xHfzuou2wLS7C1uro6WrNmDd1xxx1UXl6e4JoWrmpgKs8aTMFUnoCsRQgRWZ4ZrbEImTdvHs2dO5cqKyut7qrz8DoEfWkRsnHjRnrsscfSQuT111+n6dOn0+LFi1VS\/bMpYoKECE\/L8PQMLjsCR44coV27dlH\/\/v0hROyQBaYC00BEoROAaWhkgRnANBBRqAQQIqFwFTcxi40JEyZQdXU11dfX04wZM9JChEdDNm\/eTIsWLaKKigq69957aeDAgW2mePyc\/dM3DtKo+19VFTOFyKRv\/g99uy61ZgTixN\/v6IzknwcwLS2mcQ0n0NTUpL6E9OnTB19CfJps2J0vECLyz33eLO7cuVPZZqHBUzymEGHhwRf\/jS\/v7\/w37WweSdENZdPOMrr58R1UdXo5bZvcn+pvOjNd\/sby3lS1\/HUIkQwexUtTvqmDaekw3b17N8IJyLvbCYu8FZeXB2QTJOx\/fbEg5R2d2DXjhPvsCqHXmniFiDkCwiMkPDeshYkpRMy7vH\/hdGrq+XGq7tuZVv3hKqIDnoBn3ftR2axNdgUrsVRHjx6lvXv3Uu\/evfGtSMj3YCoE0jDjKlNeKzdlyhRsf5d3eVEt6q24jz76qOobM11r166lhx9+uM3HECIFdJ25aDXbbSdNmtRGSOi0uQoRM47Ijc+2EC9Yvfbjx+mmZy9Vt+BRkDnP\/Ikm\/zC1lbfDuV+gXjN\/WEBC8bgVr9d59913lerHYlUZn4GpDEfTiqtMeYT22muvTdS3YHnvxc+iHnl\/+umnA0dE9KgI4ogUyc88YrF+\/XpavXp1evGqFhhjxoyhUaNGqZ0xvHPGHNXg4mYSIvyZzdSMqTorpzyvCGw7ci017a2jzudeTFV3PU8PvtRAdWtm0cRDj6jPP\/btliKRcve2mEaQ9w2Ylg7TJK4LkPde\/CxG8WuUPK6TcXb7brYRDf0ZO4TXd7BA2bFjh\/r5iSeeaMPcT4h4p2JsF6uyEOnTtJs27hqn7tHnruep4tyLSS9i3bBrHFU1pebyIEbaNn28NOW7AjAtHaZJfPlk8x7321OnTqXZs2efEpLBzMebEhYsWEA1NTW0b98+358z7bzMFNpBvlVlthjFr1HyFLJOUe5VkkIk6vZdBvzepv+mvSuupvJeA2nA\/X9MM9ejJa+8M1z9rcf4Gup6+ZQoPklkHrw05d0KpqXDNIkvHwkhkkmU2IR9gBCRf36iWnReiHDFgqZmOLKq3pJrxhHhvH4jItqmjtZqG9CM8zXedQkd+e0L6WkZDV4LkQffm0vnH3wJoyKeFomXZtRHNHM+MC0dpqUsRHhdmZ56X7VqlXK6XhOoR0TmzJmjdhXxot7BgwerwIn33XefGilhUWIGsNTBL7Vdb7BL+VaFEZEgprEQIlwJ\/SCaFdJByriRrVixwjeyahCATJ9nevDfurJMZeHREB4V0RdHXOWFrGM\/25umfu+T6s8fOv8y6j37R1GLkKh8eGnKuxNMS4cphMhM5WyO\/cRi4\/bbb1f9PV9BUzN62l6vMdThGm699VbfqNvyrQpCJIhpbIRIUEWkP\/d78HmBqo4d4hUitz7+e3pkyy5VjMZJnajxjs+pn7FWJOUZvDSlWyiYyhN1l2kmIaKPnLBhYXNIZ7Hsbbjp\/DYxmMw1InrkYtiwYSropPmZjRDxTtPoNYIQIjatpjBpIEQycPZ78N9\/6THa881\/PWV9CJswo67uX3YJ6ZETvbOmMO509y4QIvK+AdPSYZpJiOgpYRsS3C8FXcWy541K7SdE9BRKWCHCQS15aoeP+tAXT+1AiAS1hsJ9HhshYs7x8ZTM22+\/3SZMuzQyvwc\/0\/oQv3uboycYFXH3m6Z0uymkPQgRedquMs0kRCave80awsqxfxWYtlj2Zlx6ZuCISFQh8swzz7R5V2BEJLAZFDxBLIQIz+k1Njaqw+luvvlmFf+DFyRlih0iQdHvwdejHD3GL6Oul98WeBuexmFBwlepixFXO\/hAJzqcAEzlneMqU6wROXmCetgREVOI8E4ZPvKDT2LHiIj88xPVovNCxNz1cs4557Q5N8aMI2KzXSsMJO+Db45w6PghNvYyLW61yZukNK528HFmDKby3nOVKYRIsBDh1sAigy9z14z+u95Rc\/3119NTTz1Fd955J919992EXTPyz1FYixAiGYhlEyLeharZoOvpnFIfFXG1gw\/7wLiUHkzlveEq01ITIvKeddNiFL9GyeNm7U+WynkhwkXVMULMqRk9OsIh3nkltfRlOrvuyIfpnkeep5W\/vSLSNIseFakct4C6fWmWdFFjYc\/VDj4W8DIUEkzlvecq0yS+fOS9Fz+LUfwaJY\/rZGIhRBiiXxwRv0BkUsC9QmTTPdfSmPef8N0xE3TPd5deQX\/Zkgo9X6prRVzt4IN85\/LnYCrvHVeZJvHlI++9+FmM4tcoeVwnExshUmiQprO\/8fIHNOT7o6n66LZTIqralqvUt\/O62sHb+s\/FdGAq7xVXmSbx5SPvvfhZjOLXKHlcJwMhksFDprO\/8oO9tPyFz6iUlV9eQt1G3R7ar8d3vU7v3HpOyY6KuNrBh3akQxnAVN4ZrjJN4stH3nvxsxjFr1HyuE7GSSGid8rwKuegi7fx6tC9QWn15\/qwI2+AG94WrC\/T2V\/73q9pxkuXqY96Ta6lLhdfY3urNulKeTuvqx18JEc6kglM5R3hKtMkvnzkvRc\/i1H8GiWP62ScFCJeaNkOvWPxwHvCw1w2R0ybzr7+oV+kF6oG7ZjREVZvvWQA3TXyrFOKpadozrjlYfrw3345TLFjndbVDj7OUMFU3nuuMk3iy8fGe3yo3YQJE1QcKb70YXdBebNFZg3Ky5\/rw\/T0oXk2eTKlyXTwKqeP4tcoeXIpfyHyOi9EgpzIwc7CjojYNDLT2Zcufok27hqn\/BEUQ8Q8\/M4vkuGur42gw796VtkqpYWrrnbwhXjI8nUPMJUn6yrTJL58grzHddaH2w0aNEgl18Et+fA7Dt2e7eU\/depUmj17Num8QffL1+dB77Bx48bRpk2biM\/UsbmS2BZKUoiwI4MEjHb2I99\/mu5atZG+tWeKlXjgEMnrfrFbpc10toMeFeHTe3mEpRQuVzv4OLMHU3nvuco0iS+fbN7T0+feYGPm33V07fPOO099GeVRE95JOWrUqPTZMlVVVfTAAw\/QQw89pAKX9ejRQ53WW11dTcuWLSP+fOnSpep9wEsB9IiL+WX1wQcfpFWrVrUprj753dzNOXLkSHU6MAskc\/qf\/15fX68igntH76P4NUoe+SdF1qLzQoSrm21qJkocEfPcGrbvt85EO3th7QZ6e80c+r\/vbyDq3i9QOPDUzBX\/+WvlpT2LP+\/rraY9ddT47ymF3\/dbO6l91zNkveqgNVc7eAdRWRcJTK1RWSd0lekrr7xCft+c966cYF03lxN2v2quCo2gr2yj1iwa+NIh2vklz0Jk37596hiQxYsXK8GhR0T06b1aiPBUzy233KLiT7EtXitYW1urbOr8\/DMLFu\/UjFku8376HixsWHCYIzcscNh3WryYftDvmeeeey7riMju3akvt3w1NDT4tgWX\/RtUtlgIEa6EqTx1pfwcG1Rh\/tw7vOc33Kfv19Tz41Rzzm61dZc+NoTKblyX9RaNh5po5NoGlWbj+H5UdXq5b\/qW2uuIXntOfVa2+C2bYsc6zdGjR2nv3r3Uu3dvKi\/3ZxLrChah8GAqD91VpvwymzJlyilD+Hp0VZ5EYS16195lEyLeQ+uGDRuWDmrJffnAgQNpxIgRGYWIFhs8ZaNtsXjIdIaNPj6Ey+TNu3nz5vQoCL8z1q1bd0ro+EyjO+Z77dFHH1V9Y6Zr7dq19PDDD7f5OMx0TmG9Gf5usREi4atmn8PbwMwGMvlr99OQH06gqqbd1Onz46nHDd\/Karh+\/xEauvRVleZ7N3yKhg78cMb0jV9unePs3o+qvvm6fYFjmJIfxnfffVepfggRGQeCqQxH04qrTPkld+21154iRHgnXhKuqnnPW4+IZDs910aImCMdtkLEb52Hd2Sd\/cCj60uWLKFp06alp2JshMjTTz8dOCKiR0W2bNlCy5cvD7WuxPU2AiGSYYV0esjsuw9T84LUFIvt1t3KKc+r9LxYdexnM6tcTqO\/0Zz+D5Op58T7XG8vkcvn6pB35Ao5kBFM5Z3gKtMkrgvI5r0wa0T0iIjOw79nGxEJK0S4nHyYnneNhylivGKWT4bX61tshEiY0Y0ktgUnhQirz3nz5tHcuXPJ9lRdnYeVok0D9zZePben85rOPnZbf\/XnoB0zOq\/eOfPloX1o+VWfyFqevSuvofdeWKvSJHkXjasdvPyrrHAWwVSetatMk\/jyCfJe0K4Zzs8vfL54kSivnbBZIxJGiMyfP1+tOTGnf3S5vSPp5hT\/hg0bSE\/b2KwRgRBpaWkJahDF+NwMapZtLYgeHmMhwQuObLZqeQOamaudvULk6QfupnYPpeJ92AqRkStfpZ+9eZA+d1Y32jj5\/EB8pRDozNUOPtA5DicAU3nnuMq0FIUIezdbHBHdj3Pfr3e16HeF\/mzr1q2+u2b0ItSgqZk5c+aoaRZvcE19zpm5dtHc9ODdNdOlSxe6\/PLLsWsmwyPr5IiIt6ysNL3bp3SafB18pxuYKUSCgpmly\/TjP9KSp+vUr5m28HrrmPQtva528PKvssJZBFN51q4yLVUhks3D2aY85FtGfixG8WuUPPkpvZzVWAgRueraW9LO\/tGd\/0adfvS1UKfu8oJVnp7ha9sdF9CAys5WN06LkTPOpAErk7WTxtUO3soxjiYCU3nHuMo0iS+fXL0HIWIfBC1X1vnODyGSgbB+8B8f3p56\/PmNUEIkqtOaj7xPdV\/uorKf9jf\/TB+Z9kRUU87lc7WDdw5UiAKBaQhYlkldZQohYunAmCWL4tcoeVzHAiFiKUQ6n3sxVd2V2g2Tz+tPD36FDj2d2iLcZfhE6vWVh\/J5u4LZdrWDLxiAPNwITOWhuspUv3x4DYRtKHB5OrAoTSBKcDIIEWkvOGxPO\/vZ6lQI9h4TllPXy24tSIl3LxpJH2z9YUqMfOE66nXjgwW5bz5v4moHn88659s2mMoTdpUpv7B40STHkMCVLAJDhgxRgdBsLwgRW1IJSOcVIrY7ZqSq\/u7if6a\/\/OIHytxpQ66gj9z+XSnTRbHjagdfFBhCNwVTIZCGGZeZshjhf3G7mOnBgwepZ8+eCGbo4zwe4QozygUhUqQnwLuFyyyG3zkxEsVkZ99y+1fp8T6pk3Jtd8xI3Fvb2HX339HhX\/9E\/Rr3A\/Jc7uAlfVZIW2AqTxtMwVSegKxFCBFZnlbWzL3iHNmuUJcSIjPvocd7paZIiiFE+L57vvmv9P5Lj6XFiDcUcqF45HofdPC5Ejw1P5iCqTwBeYtop7JMIURkeVpZ84vxb5Uxx0Ts7P9cspDuaLdBWSpm1NOjddto57STgdGKJYpyQYrOKBd6\/nnBFEzlCchbRDuVZQohIsvTylqx9oqzs1+Z\/690WcVbzkyLmCdtdqj6OPVf\/nsrhi4kQmck7wUwBVN5AvIW0U5lmUKIyPK0tsbgObrq6tWrrc+esTaeISHfc+fiK+n89g2Uy9ZdDm7G\/y48u1uuRVL5zXDw\/Hu\/r\/+WOvb7ZNq2PnCPg6htuOl862BqIoXLYgSdkTxhMAVTeQLyFtFOZZlCiMjytLaWj8Wq5hHOfmHi2dlNy79EVU276bQv3EAfuXGVdXl1Qn34HZ\/AyyfxSl0nDu2ltyeekTbHC1n12hEtRPSHrggSdEZS3j9pB0zBVJ6AvEW0U1mmECKyPK2smUc7jx492ipPUCLz1EROq09sNA\/MY2efUXOBMtVrci11ufiaILOnfD553Wu07he71agEh3qXvnbN\/wc6vP2pNmY\/MvU7dNrQf1Eh5nkkxhVBgs5I2vtEYAqm8gTkLaKdyjKFEJHlaWUtH4tVeTREH9FcUVGhpn0GDhxIptAxhUjUGCIv7NhPV3xru6qn7eF3VlA8ieonn0lNe1KH7OmLR0mabt5IV3zvvTaCZPwFVXTbFz5a8CkbdEZRPJs9D5iCqTwBeYtop7JMIURkeVpZy8diVRYefOntwN7f+TNTiETdMfPTNw7SqPtfVfcKc\/idFRifRHsfmEjvPfdfvtkby3vTrT0XUV2HAXkboclWbnRGUb2aOR+Ygqk8AXmLaKeyTCFEZHlaW+OplAULFlBNTY3IYlXvCAiPkNTV1aWFiSlEdh8rpwErU2Hee\/fubV1mnfCM6S+pH793w6fEFqxmK4QeGdlz\/wRq+sNPs5aXR034Kj9jIHX8+IV02oXjqEOfs4moTP1d2+LP\/S7+\/PDp\/ahL5\/L0x\/w3b3r+25VPvEc\/e\/MgdWhpor5NjdS55Sh1bDlGPZv3U+WJA+pfO2qm87ofo0vO+jBR8wlq2vs2tVBLaOZm2SNljlGmpqYmRKsU9heYCgPlvgTtVBRqw84G9V4KE5FVtADCxpw\/9E5PzWzfnpri8F5RIquGESJ\/t\/XM9C2vvvpqGj9+fCgXVK9ITZncMqw7XVPdNVReb2K2VXV6Oa36Um\/1f+vr0LvU8th\/EL2FcyqsmSEhCIAACDhMoOPX34EQcdg\/gUWznZq56dqrac7XFlLfvn2VTR4RCTsqMnTpq2qNxpXn96TlVw4KLFumBD\/81V66Yf0b6uPGBTILX5vqttGh9bOUTR61aNrbdp1J5MJaZNSjMdmSZhqJCTK\/s7wPDejeWSXjsZ2yMqKy8o5ELTy+0qL+z\/\/KOnRK\/VxG1NLcQk3NLVRW3oFampupmQdiOE15R2ppPkEtLfy3Mmrf0kSdKyo4g\/qbynziOJV16Jz6G\/FgTjMdP3aMTpR3pLJm\/pu6gRrxoXYd0un4bx2oiTp0qmi1xZmbU\/dsOaF+VldzE1GHznT0WBO1tJady3GM2tPhD\/5Cp532YSqjFmrfcoKa23eiTu05U6qOLUbZNLey9uV05FhTax24Bs1E7VPl0mzasa3yTqoMncrbpdI2N6Xq2XwiZUqnL++g0h053qxscTlOtGe2zEjbZ\/4nlP1O5WXUcuJEK3++Z8pW2n4L2zpBZS0tpMqhbJ1QyfhvXHdtn4vB9srap\/ymysQpFcdOKY6t5Wg6fjxdp5StZsM++6mFmo8fp6Zjh6lL1+6Kqa5ny4nWuitbLXSs6QRR+5N14nqlmel6t9rv0DnVXjTbVD1TbE37x8rYXoqZarvty1vztTJq9ZPyr7LH\/2uidh06p9qPwfEYtdri1sftmGvXLmVP+0T7KdVeVMNV5eL2nioEt5+TflL+1cxa2wYz8\/op3V6YWcfO1HTsGH3wwQfUpUsXatf6fB09zu2vtR7cfjK0PeXf9ql6Zmt7XNxjTU2BbY\/7gw5lzVnbnvLv8ROBbY\/v2b4dUceO3Edkanutz2FzEyn\/qv7Av+1pP3XslEqXqe29U19Pz\/30ZRrz39sgRIJeBlKf52ONiHcqJtNi1XHjxtGmTZtycvZXN7xBK194R+HIZcGq3pY7\/OOV9J1Jg6Xw+tph4cS7bsyLd\/7w9Y\/n9qSvXNRf\/az\/ZlMYzBPbUAqXBkzD8bJJDaY2lMKlAdNwvIJSY41IEKE8fJ6PXTO223clhIj5Uo+6YPWL92+jl944oF78LgUpC+NudEZhaNmlBVM7TmFSgWkYWnZpwdSOk20qCBFbUsLpvNttJczbBDRzRYjo0ZC7R55FN18yQKL6BbeBzkgeOZiCqTwBeYtop7JMIURkeVpZy8diVZsbSzqbpzlmXHomcYTVsNf4Nb+hjb\/aW5Qtt2HLmi09OiNJmilbYAqm8gTkLaKdyjKVfDfJliy6Ned3zUSvWm45XXG2Hg2Z\/8Wz6abWtRm51aw4udEZyXMHUzCVJyBvEe1Ulqkr7ybJWsVeiLz55pvUvXt3kfgiJlgXnL3k6Tpa+ONUDJNcFrpKNpiottAZRSWXOR+Ygqk8AXmLaKeyTF14N8nWSO2G05vFpE3nz57eSbNx40aKEkfEpmQuOFuPhlx0Tnd64sbzbIrtbBp0RvKuAVMwlScgbxHtVJapC+8m2RrFTIiYC0wZxKRJk9pEQ5WEU2xnH21qpj7TX0zEaAhXAp2RZOtM2QJTMJUnIG8R7VSWabHfTbK1SVlzfkTEb7FqPgWIhuyKs3n7b5h4HfloJBI20RlJUGxrA0zBVJ6AvEW0U1mmrrybJGvlrBAxRz+qqqqotraWBg0apE7K5UsfWCcJw7SVRGfni5WNXXRGNpTCpQHTcLxsUoOpDaVwacA0HK+g1El8NzkpRLIFMYMQCWqmbn6OzkjeL2AKpvIE5C2incoyhRCR5ZnVGkc\/nTBhAjU2Nqp0jz32GA0dOhQjIgX0geSt0BlJ0kzZAlMwlScgbxHtVJYphIgsT2trPAqyatWqdPo4rxHhNR+T171GGyefb13\/JCREZyTvRTAFU3kC8hbRTmWZQojI8gxtzTtKkk9Bkg9nS5w7ExqaIxnq6upozZo1dN111+V0iKAj1XGiGGAq7wYwBVN5ArIW8\/Fuki1heGtOrhGxqYZezBq3OCI6NsiFZ3dTB9iVypXEh6fYvgNTeQ+AKZjKE5C1mMQ2GlshIuvaU63ly9mv7\/mAhizaom6oo6XySMm6X+xS59Ek9coXz6TysqkXmNpQCpcGTMPxskkNpjaU7NMkkSeESAb\/a2fzItl+\/frZtxKLlJ9e9no61Q+v6U\/3\/vR9eumNAypeCP+exKuhoYH4NON88EwiL5s6gakNpXBpwDQcL5vUYGpDyT6N5rlp0ybxd5N9KWRTQohk4MnOnjZtGm3Zkhq9kL4O\/vPqU0x2rP8ZfeiX\/yV9K9gDARAAARBIEIEhQ4bQunXrElMjCJEsrmQxwv9wgQAIgAAIgIArBHiUXnqkvph1gxApJn3cGwRAAARAAARKnACESIk3AFQfBEAABEAABIpJAEKkmPRxbxAAARAAARAocQIQIiXeAFB9EAABEAABECgmAQgRH\/pmSHl9xk0xnZSUex8+fJhmzpxJY8eOVecG4YpOoJBRhqOXMj459UGb27dvV4VeuHAhjR49Oj4VcLykHA6B+9XVq1dTZWWl46V1t3jedpqUtgoh4mlz5gOzY8cOPDxCz6QWIRs3bkwfYChkuuTMeE+n1r+PGTMGL88IrUG3zWHDhil+WuQtXboUgjkCT28W3T757xAiuQHltrlgwQKqqalJlKCLhRDR4dz9XCj9zYVVO18zZswgfIPP7aHRuXXHXl1dTfX19YotRkRk2GorZruVtVx61rzCpPQIyNaY++8nn3ySDh06BCGSI1r+oszxQxYtWkQVFRU5WnMnu7NCxByCyiY2tEipqqqi2tpaGjRoUGS63g4IHVJklG0y7ty5U\/3OD87EiRMhRGSwtrECISIHlYXz9OnTafHixTn1J3Iliq8lZrl27VoaPnw4rVixAkIkR1fy+27z5s0QIjlytMrOImTevHk0d+5c6+EnnWf58uVW9\/BL5DcCwh38wIEDMeQdmerJjN4pBQGTMEGEqQShVmBOH+bzZG+h4sbCDPefF110kSor1ojk7jJz\/SJbGzlyZCJEibMjIrm7LLwFCJHwzMLkgBAJQ8surWbKU1085YUrdwK6H+BRVjCNzpOnEV588UXFEItVo3PUOb3tMkntFELEaB+Ymsn9YclmAUJEli9EiCxP0xpenLmx5b70nnvuofHjx6vpLfDMjWem3Enh6qQQMdeHFHqI1JyKwWJV2YcHQkSOJ3bKyLH0s5TUufj8Ujtp3bu9XH8isZavUHWIw32SsnjVSSGiG4A5H1aoBoztu\/l7\/CBEZNgmaUhWhkhuVrwjoRB5ufH0y52Ub+7yZOwtJnnbvtNCRLvIG8Ql36MkCGhm\/3CESQkhEoZW5rSZvm0mZeGaDKVwVgrdx4QrXfxTQ4jI+DCp7TQWQsR0odkJF2qURKYJwQoIgHO9WkMAAB3nSURBVAAIgAAIgICXQOyEiFkBqGw0aBAAARAAARCIN4HYCRHvsDTOgol3A0TpQQAEQAAESptALISIGWiI3YW58NJutKg9CIAACIBAcgg4LUS8UeQw+pGchoeagAAIgAAIgAATcFKImCuDMfqBhgoCIAACIAACySXgrBA5cOAAnXXWWcklj5qBAAiAAAiAAAi4OyJSjEPv0B5AAARAAARAAAQKS8DJERFGYE7PZFsbwqGYZ82aRZliimQK067z8b0WLlyI03UL2+5wNxAAARAAARBQBJwVIqZ\/vItWzc+yiQhzt40pZngL8PTp02nx4sXKlP6ZD2fCBQIgAAIgAAIgUDgCsRAiUXDoeCPV1dVUX1+vjqLmo9L58h5oZR50F+VeyAMCIAACIAACIBCNQGKFyM6dOxWRiooKmjhxYhshwsKDLxYnfHl\/j4YSuUAABEAABEAABMISSKwQ0SD8DlrzjoDwCEldXV1amOi8DQ0NYXkiPQiAAAiAAAjklUC\/fv3yar\/QxiFEWqdqvEKERci0adNoy5YthfYJ7gcCIAACIAACGQkMGTKElixZQkkRJCUrRIKmZvhAvXHjxiln9+3bF49EjgRY0C1fvhw8c+RoZgdTQZitpsAUTOUJyFrUbXTTpk0QIrJo82fNb2rGOxXjt1hVC5EkOTt\/lIMtg2cwo7ApwDQsseD0YBrMKGwKMA1LLHv6JPKMzYiIGfeDt+K+\/fbbtHnzZlq0aJFakJrp8hMiNtt3k+hs2cchnDXwDMfLJjWY2lAKlwZMw\/GySQ2mNpTs0ySRZyyECI9YNDY2qngfN998s1pUOnjwYJo5c6YKZKZ3v\/i50k+IcLqggGZJdLZ9U5dPyWtw1qxZQ3fccQeVl5fL36AELYKpvNPBFEzlCchaTOK7yXkhYgqJc845p81WXHYIi5TVq1dTZWWlqLeT6GxRQCGNHTlyhHbt2kX9+\/eHEAnJLlNyMBUCaZgBUzCVJyBrMYnvJgiRDG0kic6WfRzCWUMHH46XTWowtaEULo3LTOMaTqCpqUl9CenTpw++hPg0x7A7X5L4bnJeiOhpFF4PYk7N6NGRMWPG5OWcmCQ6O1yXLJva5Q5etqaFswam8qxdZYpwAvK+dsVi2K24SXw3xUKIcIPR8M3Gk8\/D6pLo7GI+eK528MVkkuu9wTRXgqfmd5UpwgnI+9oFi1G24ibx3RQbIVLoRpNEZxeaoXk\/Vzv4YjLJ9d5gmivB+AkRhBOQ93kxLUZ5z0TJU8w62twbQiQDpSQ626ZB5CsNXpryZMG0dJiiP5L3tQsWo\/g1Sh4X6pqtDM4LEb1rZvv27VlZTpo0Kes23rCOSKKzwzKQTI+XpiTNlC0wLR2mpdYfcb8\/depUmj17Ng0aNCijozkm1IIFC6impob27dvn+3OmHZWHDx9WISDGjh2bPpldvkVltxjFr1HyFLpeYe\/nvBDhCnHMj\/Xr17fZpqsFCi9WHTVqlFVMkTBw2Nn\/d+ZKevmRhYkJoxum\/tJp8dKUJgohIk\/UXaZJfPlk85+tEDFtmKLEJpwDhEg+nqBoNp0XIpkCknF1zTgiO3bsUDFFnnjiiWgkPLnY9mX\/7zCtHPtXNPazvUVslrIRCBF574Np6TAtZSHC21t18MpVq1Ypp+sRcC0+5syZow4p5ZFzDnbJgRPvu+8+NVLCosQMYMlBMGtra9UXTIyIyD9DUSxCiGSgBiESpTllzoOXpixPTM3I83SZKYTITOVwPtKDxcbtt9+uxARfQVMz+kuqDnzJX1j5uvXWWyFE8vMYhbbqvBDhGgVNzYwePVql4VgjfMKrxKWFyIabzqcLz+4mYbKkbUCIyLsfTEuHaSYhct78n1tD2HbHBYFpi2WP+9kBlZ3T5TOnZvTIxbBhw1TMKPMzGyHinabRh55CiAQ2h4IliIUQYRp+cUT48LuhQ4cqEbJixQqlkLMtbApDVQuRGZcOpBmXnhkmK9L6EMBLU75ZgGnpMM0kRCqnPG8NYf+ySwLTFssei6QgIaIXlYYVInwoKk\/BbNy4MV1\/ntqBEAlsDgVLEBshUjAirTeCEJEljpemLE+2BqalwzSTEJm87jVrCLzeLegqlj3+spcvIfLMM8+0OakdIyJBraDwn0OIZGCuhcj1F\/aje6\/IvH2s8C6L5x3x0pT3G5iWDlOsETm5zTbsiIgpRHinzMSJE9VIOkZE5J+fqBZjIUR4ZfSECROosbHxlHryCul8nb7Lu2Z4x4zNN4moDiiVfHhpynsaTEuHKYRIsBDh1sAigy9z14z+u95Rc\/3119NTTz1Fd955J919992IIyL\/GIW26LwQ0Xu9eaGSjhfCc4X60LsZM2bkJRgNP\/hn1FxAL\/zTOrr2mjGhwSJDWwJ4acq3CDAtHaalJkTkPeumxSh+jZLHzdqfLJXzQsQbR4S3Xg0cOFCtnmaHrFu3Tm3p4gVJkpcWIg9fUEt3TblG0nRJ2sJLU97tYFo6TJP48pH3XvwsRvFrlDyuk4mdENELjXgkxAxoZhNJL4wztBC55+MP0Or5N4bJirQ+BPDSlG8WYFo6TJP48pH3XvwsRvFrlDyuk3FeiDBAHYDGKz68q6ElYWsh0v3KudT9qrskTZekLbw05d0OpqXDNIkvH3nvxc9iFL9GyeM6mVgIEXOdCE\/JsDDhUL86VG\/Y2CHanndfOQsdfUGIyDZdvDRlebI1MC0dpkl8+ch7L34Wo\/g1Sh7XycRCiEhDtDlQSQuR0\/\/xZup57QrpIpScPbw05V0OpqXDNIkvH3nvxc9iFL9GyeM6GeeFiO2hd2HWiNic0qiFSJeLr6Fek1NnGuCKTgAvzejsMuUE09JhmsSXj433vKEb9GF3QXn9QsTryKxBeflzm3eEjR1OE\/QOGzduHG3atMn6lPcktoWSFCI2i1y1EOl87sVUdZd9GGXbxllq6fDSlPc4mJYO0yS+fIK8x3XWh9vp6Xeelud4UkE7JW1GvYPuL\/U5hEgwSWeFiHlsc7Zq2Cpk04bXtl9QNC1E9nU9m\/q0CpHevXsHE0UKXwJ4aco3DDAtHaavvPIKhf3mLE+ncBb1Oj7vKIb5d+63+QyZ8847TwW1ZIGycOHCdLwpXgPI6wgfeOABeuihh1Tgsh49eqjTequrq2nZsmXq86VLl6p1hxzwTL9PzBGRBx98UK1JNC99zpkWiPzZyJEj0wLJXIfIf6+vrye\/mFc6\/3PPPZd1RGT37t3p2zc0NCSuLTgrRDT1bGoy6mPhVdV+KlsLkd3Hyunfft1f3erqq6+m8ePHR71tSec7evQo7d27l1jMlZeXlzQLqcqDqRTJk3ZcZcovySlTppwyhL935QR5CEWw2P2quVTea2D6ztmmRvQuSh2inV\/yLET27dtH06dPp8WLFyvBMXXqVJo9e7Z6wbNg0UKEo3TfcsstKhYV22LBwgem8qXz888sWGpqasic9jfLZd5P34OFDQsO853CvmMRqcWLiVcLkUcffVT1jZmutWvX0sMPP9zm4zDTOUVwaahbOi9EQtUmYmJuXLoB6iFALUTY5J6pqaO2uaFgVCQaZP6G8O6776pOAUIkGkNvLjCV4WhacZUp90fXXnvtKULkrSvL5CEUweKA+\/9oLUS8h9Zx1G0WFXzpgJcjRozIKETMvt6MS5XpDBstRLzvCc67efPm9CgI+4gDbHpDx2ca3eHyaiHy9NNPB46I6FGRLVu20PLly0OtKymCS0Pd0kkhokdBWEkGXRJnzfipb1OIfOzbLUHFwOcBBDCNIN9EwLR0mGZaI1J\/05nyEIpgsWre85GFiDl9YyNEzJEOWyHiNzLvt3yA30dLliyhadOmpadibIRImNGNJK4XclKI5PM58MYk0b\/rITV9b1OINM37HZ3zyeAjtPNZ7rjbxktT3oNgWjpMk\/jyyea9MGtE9IiI2bdnGxEJK0S4nHyYnneNhylivKNqeiqIT\/mFEAl+TktOiDASb0Azc5GRnxDZcOUm+o+rPh9MEykyEsBLU75xgGnpMC01IaKnLbLtmuE0\/MLni3fR8CJOmzUiYYTI\/Pnz1ZoTc\/pHtzrvVI25LmTDhg3paRubNSIYEWlpwbyDT39mjojgBN7cO3y8NHNn6LUApqXDtBSFCHs3WxwRczRb72rRC0L1Z1u3bvXdNaMXoQZNzcyZM0dNs3iXCfDuHH3wKi9E5ctcJuDdNdOlSxe6\/PLLTzkpPopfo+SRf1JkLcZmRMRvPk43BlkkKWumEHn2bxbSDdNSyhtXNAJ4aUbjli0XmJYO0yS+fHL1XrYpj1xtFyp\/FL9GyVOo+kS9TyyECIuQ9evXqy1aegWzXjw0ZsyY9IrpqBD88plC5L\/OnkvzF+Lgu1z44qWZCz3\/vGBaOkyT+PLJ1XsQIvbRWHNlne\/8zguRoKh0PC9nChQpYKYQ+c\/Tx9Oi1WukTJekHbw05d0OpqXDFEJE3tcuWIzi1yh5XKhrtjJAiGSgYwqRjaddSv++5seu+9Lp8uGlKe8eMC0dpvrlw2sgOBYPrmQQiBIlFUKkSL4v1tRM88LPU++OTcRC5EvLvk8DKjsXiUD8b4uXprwPwbR0mPILixdNcjArXMkiMGTIEBUIzfaCELEllYd0xVisuuuuS2hwlyO0tdN5NOSbP4cQycGveGnmAC9DVjAtLaYsRvhf3C5upwcPHqSePXsiqrKP83iEK8woF4RI3J6AHMrLzv7fOf9El1fup8by3kRfe40uPLtbDhZLOytemvL+B1MwlScgbxHtVJYphIgsz4zWzBDvUU7XlSgmO\/vZaf9I43ofVOYaFx6AEMkBLDqjHOBhREQeHpiCacEIyN4IQkSWZ6A13hGjA9VwCHY+IVEfSheYOccE7Ow1t4yi6QP3Kks4byY3oBAiufHzyw2mYCpPQN4i2qksUwgRWZ7W1ryH4BVilISdfe+kK6jmnF2qnN7TIa0Lj4SKADoj+YYApmAqT0DeItqpLFMIEVmekayZIX\/zOUriFSJ97nqeKs69OFKZkQlCJB9tAB28PFUwBVN5ArIWIURkeeZsTYmFPAY04zMEnq3+oyonhEhu7kIHnxs\/v9xgCqbyBOQtop3KMoUQkeUZyZr3ECR9yFEkY1kyaWdrIdJrci11ufga6duUjD10RvKuBlMwlScgbxHtVJYphIgsT2tr5kmGnGnkyJHq2OeKigprG2ETamc\/8ql3VFCz0\/\/hZuo5cUVYM0jfSgCdkXxTAFMwlScgbxHtVJYphIgsz0Br5q4ZTpyv0Q+\/gniFCI+G8KgIrmgE0BlF45YtF5iCqTwBeYtop7JMIURkeWa0Zu6SKcToRzYh8r1\/+ySd\/tqPqLzXQLVzBlc0AuiMonGDEJHnBqZgWlgCsneDEJHlmVWIHDhwgM4666wC3fHU22hn\/3j5LCp\/+AaVALFEorsDQiQ6u0w5wRRM5QnIW0Q7lWUKISLL02lr2tnPffdhal7w+VRZ579GH\/v4J5wut6uFQ2ck7xkwBVN5AvIW0U5lmUKIyPJ02pqfEPn92O\/SZVdc4XS5XS0cOiN5z4ApmMoTkLeIdirLFEJElmdRrZmn+S5cuJBGjx7dpjyms4\/d1l999sI\/raNrrxmTc7k3bN9L16z9ja+dAZWd6albq+loU3OiTvtFZ5RzsznFAJiCqTwBeYtop7JMIURkeVpZ01t3x44dS0OHDrXKE5SIY5FMnz6dFi9erJLqn81zbExn89RM0946OvDp0VT91fVB5rN+PnLlq\/SzN1MH6QVd+5ddEpQkNp+jM5J3FZiCqTwBeYtop7JMIURkeVpZ0ztoZsyYISZEeDRk8+bN6VgkvE144MCBbUZFTGd3fmoRHfrxSlXeXBes1u8\/QufN\/zldc0EV\/ccXPtpm1IM\/m7zuNSVUPndWN9o4+XwrRnFIhM5I3ktgCqbyBOQtop3KMoUQkeVpbc0rHKwzZkjIwoMvFjd8eX\/nv2lnc+ySY395n\/p9a0TK2sr38j5lwoKEp2iyXU176tTH5WcMVP\/3\/q7\/pj5vaaGW5hPUtO8dKu\/Wm1pONKl\/1HyCTrz3J2p\/WjdqaW6mLXWHaMPmP9AJake\/P9iOiFqU7dOb36fTe55BZa2\/E5XRjM93o379eqeSlHGqMmr+4CC1\/3CPdLH\/9JcmqqT3qN3pvejokSP07p499JHTyqlDx07UvusZrenK6MTBXdS+sm+b6p7487vUvluflOnWkpw4uJve69SLWlpS5eKr8wd76HiX3upnLvH+D45T75b91Klnv3T5m\/Y1EJW1o\/L0PVqI\/1ZW2U+VP2WthejgLqJuVanf9D3+nPpbh3YnS9K0v7GNLcW69W88paauAzuprF07om59GH+qfId2UUtXtt9CHdun+La1lSqH\/tuxE826cFT2513U0q1PGkbLgZ107Pgx2n2kPfWtqqIPde6g6lTeIzWNqBN6y3qsqaXVVqocqf9aqN2fd1ML1721sB3LyzxlSzEzOR5raqayQ7uIulYpG7p58N9UPdN+aqF2h3ZnZJYu674GLkmqnq3MWg40ULvK\/mn7qqyHdlMHw5cm\/5Othej4vsZUndJl47pzPdtybNeuHXXokWp\/\/NLcvWM79ftkNZWXl59sQ63+5Trre3ht8d9Tfqqiju25vZzKTP+N\/aT9q+uk20aaY6utVHtJtb9sbY8\/5\/Jx2+A6mRy9fvLzr9e+rquuU7q9+Nhv9+edGdueYvruburXty+1\/HlPG5+0aXuGn7ztxe8ZPr6\/0artsZ+0f3XD8nLU9pu7Brc99pP2bzafNLc+6yl\/Zm577Cf\/\/iD1EHBZ\/3S8XD1P3GYaGhpo1leuof\/3zM+oXz\/u5+J\/lbWYvbqD9fGevOst4uDBg2n16tVUWVlpXXrvCAgLnbq6urQwYUNaiPDPH+nYRI9+6h1lf9fk56jqo6mXf07X\/nqiuq3U8tb\/Ev0pJSr45ZX6f0NOppEZBEAABEAg2QQ6fv0dCJE4uziMEFmyZAn17duXzqi5QFW5YvgN1H3C8sDqH99TR3tXXpMSFxAWgbyQAARAAARAwJ4AhIg9KydThpma2bRpk1Kdj0+5ij77zrdVfTKuE2lpofrJH1MLW20ujtbKl55e6dj\/XKr49Aji\/5e1L1fRXLNd9z1fT0\/9bl\/Gxa96eqd\/9860+upz6YwuHW2KlZc0mCeWxwqmYCpPQN4i2qksU6wRkeUZypq53VZn9Nt2a2PUOxUTtFiVhcikb\/4PzXjpMl8hcuQPm6nxjs+dcmsWEh8edhWdfulXUoIjQFjYlD2uadAZyXsOTMFUnoC8RbRTWaYQIrI8ra2xcFi\/fn2btSB67ciYMWNOiQESZDjs9l0WIt\/ftoeOL72Uqo9uS4uRfWtuoz\/\/6Bttbsdio2re8yUtOvz4ozMKapXhPwfT8MyCcoBpEKHwn4NpeGbZckCIyPK0spZt+y47hEczwi5W5RuHCWhmrkx+60q9e6Jt8c3TeXl7Ll\/b7kitK8GV2o2wa9cu6t+\/f+tuBFDJlQCY5krw1PxgCqbyBGQtQojI8rSyli8hEnTzbM6uv+lMtQ6ERz9O+5svUo9rTo6KfOeX79INj\/xOmd9w0\/l04dndgm5VEp+jg5d3M5iCqTwBeYtop7JMIURkeVpbk56asblxVGdXTnlemf\/8oO70g6+cZ3OrkkiDzkjezWAKpvIE5C2incoyjfpuki2FrDXn44jo6kouVrVBGMXZPCWjg5FhWqYtZY7TsmbNGrruuusSs\/fdph3lMw2YytMFUzCVJyBrMcq7SbYE8tZiI0Tkq57dYlhnf+Mnb9PdP3pLGcWUzKlsw\/IstL\/jeD8wlfcamIKpPAFZi0lso84LERfXiPg1Kz0lM\/zjlfSdSYNlW14CrCXx4Sm2W8BU3gNgCqbyBGQtJrGNQohkaCPmWTNB8fw\/vex1ZaXdB39SoyFB58TINst4WOPzEcaNG0d8dk8Qz3jUqPilBFN5H4ApmMoTkLWo26gOtilrvTjWnBUifmtC\/BBNmjSpzRkxUhjZ2dOmTaMtW7ZkNHnkE1+kI58YlRYhpz+dOkQPFwiAAAiAAAjki8CQIUNo3bp1+TJfcLvOChFNItvUTL5psRjhf7hAAARAAARAwBUCPKqcpJFl54WIK45HOUAABEAABEAABOQJxEaIFHr7rjxqWAQBEAABEAABEPASiIUQKUZAMzQVEAABEAABEACB\/BNwXogUa\/tu\/tHjDiAAAiAAAiAAAhAiPm2AD9JbtWqV+oS3mw4dOhQtRYDA4cOHaebMmTR27FgwzZEnnyA9YcIEamxsVJbytXssx2LGJrv+wrN9+3ZV5oULF4Y+1Ts2lS1CQXM5oLQIxXX2lt52mpS26rwQYdCFnJoxH5gdO3ZEPt3X2ZZcpIJpEbJx40aIuxx94B0l1L+PGTMGL88IbHXbHDZsmOKnRd7SpUshmCPw9GbR7ZP\/HuWkdIEiJMYEt80FCxZQTU0NVVZWJqZesRAiWozMmjWrDfh8fGvh0RC+ZsyYQfgGL9POdcdeXV1N9fX1ii1GmWTYaitmu5W1XHrWvMKk9AjI1pi\/SD755JN06NAhCJEc0fIXZY4fsmjRIqqoqMjRmjvZYyNECoHM2wGhQ5KhvnPnTmWIH5yJEydCiMhgbWMFQkQOKgvn6dOn0+LFi2nQoEFyhkvQErNcu3YtDR8+nFasWAEhkmMbYFG3efNmCJEcOTqd3W8EhDv4gQMHYshbwHPFDE4nUHxnTWAqQcY15vQh1tzIMOX+86KLLlLG+GdMzeTG1Vy\/yJZGjhyZCFGCERGjXUCI5PaQBOWGEAkiFP5zzZSnunjKC1fuBHQ\/UFVVBaY54ORphBdffFExxGLVHEC2ZvW2yyS1UyeFiPnNJMh9gwcPFlPZmJoJop3b5xAiufHz5oYIkeVpWsOLMze23Jfec889NH78eDW9BZ658cyUOylcnRQiDF2ffss\/F3ILrTkVg8Wqsg8PhIgcT+yUkWPpZympc\/H5pXbSund7uf6ER5lqa2ux9kbIEUlZvOqsEDH9ZM6L5WOnTKZvQti+K\/S0tJqBEJHhmaQhWRkiuVnxjoRC5OXG0y93Ur65y5Oxt5jkbfuxECLaVd4pm3wtKENAM\/uHI0xKCJEwtDKnzfRtMykL12QohbPiDRSVr74lXKmSkxpCRMaXSW2nsRIipiu1KOG4FFiJLdPIYQUEQAAEQAAECk0gVkKkUCMihXYC7gcCIAACIAACpUrAeSHiFR+FXLhaqo0C9QYBEAABEACBQhFwVojoXTNYZV2opoD7gAAIgAAIgEDhCTgpRIoVR6Tw+HFHEAABEAABEChtAk4KkdJ2CWoPAoUjkGkHjlmCJUuW0COPPFLws1dsYyQk9UTSwrUC3AkEiksAQqS4\/HF3EHCKgCuH5\/E2xalTp9Ls2bOtgl9xALK6ujqEZHeqNaEwIGBHAELEjhNSgUBJEHBFiIQVFmGFS0k4E5UEgZgQgBCJiaNQTBAoBAE\/IcJTH9OnT1dTMz169KCJEyfSqFGjVPyexsZG0gvKf\/nLX9KsWbNUMb3B1cwjG\/jzbBGS\/QLfedeN+S1iDyteCsET9wABEAgmACESzAgpQKBkCNgKEQaiAwnqSMRaXHhDpLNAWL9+fTp9UAh1vyic3nL5nQWD6J0l00xR0YQRgBBJmENRHRDIhYCtEBkzZgyNHj1a3corAMyzW3jkZObMmTR27FgaOnRoumjZRINXZNierWOO3PCJr7hAAATiQQBCJB5+QilBoCAEbIXIjBkz0sIimxAZMWKEmsrZvn37KeUfPHiw7\/EMmUY7xo0bp2xkii2Es4wK0kRwExAQJwAhIo4UBkEgvgSkhchnPvMZmjBhAi1durTNiEg2Qn5CRKc314p4BQmESHzbHUpe2gQgRErb\/6g9CLQhIC1E9IiIOZUThDybEPEKkmHDhqWniDA1E0QWn4OAmwQgRNz0C0oFAkUhIC1EeB0JC4sVK1ZQbW1tOiYI34d33CxatIgqKira1NUboMxvjYif6MBi1aI0GdwUBHImACGSM0IYAIHkEMiHEGE6LEb01l7+3bu91ySohYe5wFVPu5hrTbwHYLoSAyU5rQE1AYHCEIAQKQxn3AUEQCAEgbAxQRDQLARcJAUBxwhAiDjmEBQHBECAKKywCCtcwBgEQMAdAhAi7vgCJQEBEDAI4NA7NAcQKA0CECKl4WfUEgRAAARAAAScJAAh4qRbUCgQAAEQAAEQKA0C\/x\/hNX3ldo3eFgAAAABJRU5ErkJggg==","height":263,"width":437}}
%---
%[output:922d686f]
%   data: {"dataType":"text","outputData":{"text":"\nINITIAL VS OPTIMIZED PD\n","truncated":false}}
%---
%[output:4503c243]
%   data: {"dataType":"text","outputData":{"text":"Initial peak arm angle = 12.098 deg\n","truncated":false}}
%---
%[output:4882d387]
%   data: {"dataType":"text","outputData":{"text":"Optimized peak arm angle = 10.243 deg\n","truncated":false}}
%---
%[output:98cf49b6]
%   data: {"dataType":"text","outputData":{"text":"Initial peak voltage = 7.854 V\n","truncated":false}}
%---
%[output:06815949]
%   data: {"dataType":"text","outputData":{"text":"Optimized peak voltage = 6.591 V\n","truncated":false}}
%---
%[output:74683732]
%   data: {"dataType":"text","outputData":{"text":"Initial RMS voltage = 0.487 V\n","truncated":false}}
%---
%[output:77d34491]
%   data: {"dataType":"text","outputData":{"text":"Optimized RMS voltage = 0.337 V\n","truncated":false}}
%---
%[output:576e233f]
%   data: {"dataType":"text","outputData":{"text":"\nSETTLING TIME COMPARISON\n","truncated":false}}
%---
%[output:92532418]
%   data: {"dataType":"text","outputData":{"text":"Initial pendulum: 0.576 s\n","truncated":false}}
%---
%[output:853c39df]
%   data: {"dataType":"text","outputData":{"text":"Optimized pendulum: 0.226 s\n","truncated":false}}
%---
%[output:4a844939]
%   data: {"dataType":"text","outputData":{"text":"Initial arm: 0.578 s\n","truncated":false}}
%---
%[output:3981c95b]
%   data: {"dataType":"text","outputData":{"text":"Optimized arm: 0.496 s\n","truncated":false}}
%---
%[output:59d65b4f]
%   data: {"dataType":"text","outputData":{"text":"PID trial closed-loop eigenvalues:\n","truncated":false}}
%---
%[output:3cca2660]
%   data: {"dataType":"text","outputData":{"text":" -25.7282 +19.2115i\n -25.7282 -19.2115i\n  -5.7707 + 4.0154i\n  -5.7707 - 4.0154i\n  -0.0101 + 0.0000i\n\n","truncated":false}}
%---
%[output:90256198]
%   data: {"dataType":"text","outputData":{"text":"Augmented PID trial is stable\n","truncated":false}}
%---
%[output:4ebe7f08]
%   data: {"dataType":"text","outputData":{"text":"     <strong>Ki<\/strong>     <strong>LargestRealPole<\/strong>    <strong>Stable<\/strong>\n    <strong>____<\/strong>    <strong>_______________<\/strong>    <strong>______<\/strong>\n\n    -0.1       -0.010052         1   \n    -0.5       -0.050843         1   \n      -1        -0.10321         1   \n      -2        -0.21293         1   \n      -5        -0.59282         1   \n     -10         -1.5545         1   \n\n","truncated":false}}
%---
%[output:2caf1510]
%   data: {"dataType":"image","outputData":{"dataUri":"data:image\/png;base64,iVBORw0KGgoAAAANSUhEUgAAAiIAAAFJCAYAAACmb0YuAAAAAXNSR0IArs4c6QAAIABJREFUeF7tvQt8VtWZ7\/8khEu4CAYQhCTGC9ZOrbTSDkxGi+OZaTvHYmvHNiT1D5VLM63imYY7YjnMqYAgzEFwOtSmAY4IHduhlKmdUsso7SennBM9TVt7wVYhhJsIKnK\/5f95Nq6XnZ2991r7fZ\/3fffa7+\/91E\/Ju9Z+9lrfZ11+77oWdXR0dBA+IAACIAACIAACIJAHAkUQInmgjleCAAiAAAiAAAg4BCBEUBBAAARAAARAAATyRgBCJG\/o8WIQAAEQAAEQAAEIEZQBEAABEAABEACBvBGAEMkberwYBEAABEAABEAAQgRlAARAAARAAARAIG8EIETyhh4vBgEQAAEQAAEQgBBBGQABEAABEAABEMgbAeuEyHe+8x2aO3euL7DFixdTTU1N3mDixXYReOyxx2jNmjWBiX7mmWdozJgxdPToUZo8eTK1trY6cfn7gQMH0v3330\/79++nYcOGUVNTE40YMSIWAPzSy\/nw+7z66qupfKj85ioTir\/N9VblQcfOzVnxHTlyJDU2NlJZWZkRcmVj1KhRtGTJEiotLTV6DpFAIO4ErBAi7oY1rNFSIiVuHUPcC0Ghps9UiHjjsej4t3\/7N9q6dauDTrK88bvGjh3rCKB0P970hnWS7rj19fU0e\/bsdF8b+bl0hcgvfvELevHFF3Oa1qDMmQiRsB9PStia+BtCJHIRwwOWEIi9EGERsnDhQlqwYIHxLwf1zMqVKy1xA5KZDwImnQinyxvv1KlTNGfOHHrppZfERkKUTRY3ul\/XOlam+VICf8CAAY5J7uhyObKTjhBRnXquRVO6QoRFU11dnfO426\/uH1fjxo3DCIeuUCM80QRiL0QSTR+ZyysBXYftFgcqoR\/\/+MfpwIED9Otf\/zqVdtUpeqdEvB2M154aSSkvL3eEjRphYcNhnZP3F7Z6v196w+yoTpJHGa+55hqnw\/SOOKp3NTQ00E9\/+lNneop\/GLS0tDjpfeSRR5zpBZ6iUlMNu3btSnW+YYLBK0TU39\/61rdoy5YtKR7Khjff7pEob5hXzLnDOY\/84SlelV\/1bnd+vFNwyuFuRroyFCa2mD+Hu6dn3MJFvU\/lxTsiwv7mKUP+8EjWjBkzHD9EGWXJawXEy0HgPQIQIigKBUsgbGqGO9XVq1fT0qVLOwmEICEyderUTutIFFQlBPhvr9jg77gz\/cY3vkHc+ZoIkaA083u+9rWv0T\/+4z8a2eF3sy1+J4+C8JoX1am5O0a\/aQXv1JSuAAWN8AQJET97bGPPnj2d1ocpIfLyyy\/7rhtT7\/XLw+23304\/+9nPuggR9W62zSOqX\/\/611Nrg9xhauQoTIhEHTnzW0fC71QC78iRI856HrVGRAkRtXbJzS3q+hOdDxEOAtkkYJUQ8f7iDAITl2HbbDoOtjMnoBMiqkM2mZrxmzJwP8ep5REHdwehnuFf2HfffXdKqAR13H4LS911Qj2n+5XOafFbb6DS436\/+s6dbvfIi6prflMQuqmXICHiJ97UKISXs8r\/4cOHU9NK7ry5xZmy4bfmTKUlbATJb\/osjLVf2pQAdC+SDhIN3uf52SAhovKm8s5xcznNlnlthIVCJmCVEGFHcUO0adOmTsOZqsKOHz8+1aDzL5pcLrwr5EJka95NOmx3x6E6aL9fumGixm8qwMvMZI2I6uy9QtvbOZvkK2wBpdu+n8DyS6vqAAcPHpyqm26h5bebLUiIuKc+vDa86QkaRVAjCcuWLaOZM2c6uP1GerxTM36L4f2mvExEX9CIiLeseIWI9weXGvkJEiJuERZ1FMbWuot0J4uAVUJEVVAWGN5V5u75Vp6j5sq+efPmZHkLuRElYNJhJ1GI+HWsbrB+ay\/cHXSYEHFvLU1XiPiNyASNiEgLEb8FpUrE8HZZNb1mIkTcZcdP4Kj2TNkPmnpRQiNIiLhFFoSIaBMBYzkiACGSI9B4TfwISAoR3W4ONZrhNzWjRiB06ZGamgnbBho0AhEXIeIdFQqa\/lClzS2aTKZm\/ESQ32JkUyHinrLyihHlb1UmnnrqKedcm6BpFgiR+LUhSJEMAauECGdZNzXDQ8Acp7m52Vlshg8IBBEIm07hZ4IEgt+vzqD1S2E7Y1S6vJ0afx+0ViFssao65EonaMLWbninWH7yk5902l3CacvniIi7Y9ctVg3abcN5CFqs6hYifjtYgnwWtuVad45IWDr5fbqpGYyIoI2znYB1QoSBh21x40q\/atUqLNSyvWTmIP2SQoSTGzS3r05cDVtr4C3XYbsegrbvKmTpLKD0G0Fw71SJy4hI0KmxOiam23e9gsJdRlgw8GFzvOjYdBRLcfUTql4fe8uHd23Rrbfe6rtYFUIkB40FXpFVAlYKkawSgXEQAIHEEPDb4eM3XZOYDCMjIGAhAQgRC52GJIMACJgTCJoakTya3zw1iAkCIOAlYKUQcTcsaviY14TgIigUcBAAAT8C3mk4iBCUExCIDwHrhAg3KHyM8axZs+jBBx90zgrhuVbeVoezQ+JTsJASEAABEAABEDAhYJUQcZ8jcuONNzpHUqszRfzubTABEBanvb09UxN4HgRAAARAAARECfD9VEn6QIgEeJNFyPpRR+mHvebTgW6\/SZLPkRcQAAEQAAGLCYwePZr41OCkCBKrhAiXG3VGiHtqRo2O8BHvfkdJp1PeeIRl+6d706CPHaNbppdENrFv3z767ne\/Szt37oz8LB7IDwGu3Pfeey8NHz48PwmI+FYuW3xWDjdItqQ5YhZzHh1M5ZGDqSxTxXPHjh0QIrJoo1nzO0fE7wjlaFY7x1ZCpLK6D923+frIplQa0UlERpeXB2ys3KqMJalByovzXS8FU3kPgKks0yTytG5ERNalwdaUEOlf0YMeaLkp8muTWFgiQ7DoARv9ZWOa414kwFTeQ2AqyzSJPCFEAsqIEiIcPO\/QLZFLUhILS2QIFj1go792795Na9eupfnz51NJSfTpQ4vck7Okgqk8ajCVZWpjW6UjEHshEnSHh1\/Gwo7FDgLBd2vwepOlS5eSOoqb47qFCI+I8MhIlE8SC0uU\/NsW10Z\/nT59mg4cOEAVFRUQIkIFDkyFQLrMgKksUxvbKh2B2AsRbwbCLr1TW3l1mVbhYVdmQ4iYUrx8x4qbvxKQlZWVNGXKFFqxYgUtX76cysrKzA1rYqpDqsIOp\/JeEx8kVm2s3GjgxYpSyhCYgqk8AVmLNrZVOgJWCRH3OSJjxozplLd0zhFRz7AhvxGRLZ85Tv06rqJPPVFBt9RcqWPZJT18OVYhLCT0+kX9LbmLyU+QqtN0W1tbiUVJY2NjF6HDPt64caP21F0bKzc6zUhV0igymBphihQJTCPh0ka2sa3SZapghQh3lgsXLqTa2lqnEwsTIh+aVeQIkaFDh+p4psJbWlqcWzoLTYioU26rq6tTW6l5VGLRokWiIyLss6qqKucdYQKVR9B4jppHa8I+qnJv377dmi1xaOCNq6NxRDA1RmUcEUyNUQVGPHjwYCqMz7hKWt9ilRBhT4RNzUT5Bc52+MNXawetEVnzd7+gEefvpJe7b6KXe2yiCRMm0MSJE41KFf9Kb2ho6CJEHtj4O6Pn4xzpthuupNqPXhZlSghMmzaNtmzZ0uWo\/SAh4rcNm\/PtvYrdy0JNqbGI5JEx9bdb\/KhnvHeMBNlWadmwYUMkwZlPP505c4YOHz7spBeLVWU8AaYyHN1WwDRzpuvWraP169d3MpSkH7nWCRH2hF8Hpuu83B7kjpEd+\/DDDxOryyAh8lTdT+n6E+Oo7LYT9KGZRU6DbzoqwmmcNGlSFyFS1vCfmZfKPFtgEfJk7ftTqfAuKK6vr+80AiE9IuIdAQkSIt7v2SczZsygpqamTguT3WVq27Zt1oyIcP4OHTrkpBdCRKZSgKkMR7cVMM2cKY+IqFERG8880hGwUojoMqUL51\/JY8eOdX5Nh+2aWfD5b9HYMw850zK8TiTKJ2geL8kjIsxz6tSpzh1A7tGpTIWIW3jy1M\/q1audqTSTERFvg8iXI\/qNnNg474oh7yg10iwumJpxihILTKPQ0se1sa3S5arghEjYdmD3qAo7e3rNIrrr9NcpndNVk1hYggqTd4TCK+6kp2Y4HaZrRPyEiBIw7jAb\/YUGXte8RQ8H0+jMdE+AqY5QtHAb2ypdDmMvRNSi0gULFhhv\/VTP8D0cuk\/YiAiEiI7epXC\/xaLutTxHjhwRX6yq7hxasmQJBe2a4XRNnz6d5s2b50zFhO2ssrFyo4E3K59RYoFpFFpmccHUjJNpLBvbKl3eYi9E3B0ddzhha0G4c5o7d66zWNJvHYAfDBMhks4x70ksLKYjIhxPrc9oa2tzTv7k6ZRcnCPiFR\/uc0TCyoWN\/kIDr2veooeDaXRmuifAVEcoWriNbZUuh1YIEXcmvLsg3GGSF9+5p2b4HVGPeU9iYdEVJpvDbfQXGnj5EgemYCpPQNaijW2VjoB1QkSXIalw5ewpJ77vmIQQkSIbTzs2Vm50mvJlCUzBVJ6ArEUb2yodAQiRAEJeIRL1vpkkFhZdYbI53EZ\/odOUL3FgCqbyBGQt2thW6QhAiECI6MpIQYTbWLnRacoXTTAFU3kCshZtbKt0BCBENEKk5uQ3nftmvrD5Orqmuq+OZyo8iYXFOPMWRrTRX+g05QsamIKpPAFZiza2VToCECKGQiTqxXdJLCxBhclv+262b991H3LG6Ypysq5fPmz0FzpNXfMWPRxMozPTPQGmOkLRwm1sq3Q5tE6IeK91d2cw6Ip3HYSwjql+4Fq60DYg8g28SSwspkIk27fves+WCTsfxNT3NvoLDbypd83jgak5K9OYYGpKyiyejW2VLmdWCRF1NgWfB6G7TVWXcV24cvasD2+goz\/vQ7fPGEK3zxyieywVnsTCYiJEcnX7rjstYbfvmjrMRn+hgTf1rnk8MDVnZRoTTE1JmcWzsa3S5cwqISLR4eiAqHCvEPmL\/1ZGfzWv3PTx1MV8SbohUSdEcnX7rjcdQYfSGTvLdZGiTf5CAx\/Fw2ZxwdSMU5RYYBqFlj4uhIieUVZjeK9\/T\/dl3vtmxo0bR3xUeGlpaZcRjVVf+Ta1LiuLfPFdUGFp+8q16SY7Ns+VfuAOGvxAUyo9ub591w0i6ObdqLBsrNxo4KN6WR8fTPWMosYA06jEwuPb2FbpCFg1IsKZyXQ9gLfjCpruUc5+esmP6IVpZ8SEyGufK9L5JPbh\/e74oq8QydXtu42Njc69Q5JTdTZWbjTw8lUFTMFUnoCsRRvbKh0B64RINharui9QU6MiXiES9QbeoMJy6pUXdD6JfXj3q6qoZHBVlxERXrfDYiQXt+9KjYSoTNhYudFpylcVMAVTeQKyFm1sq3QErBIi0p2PghMmRFY\/sIV+ubSD3i16g\/5H+x06nqnwlpYWqqurI5vWHBhnzhMx17fvZqMcqMq9fft2Ki83XwuULjOJ59BpSlDsbANMwVSeQOYWDx48mDLS3t6euL7FKiGSjcWqQVtNVcd09YWb6a7TX3cKwdkv\/xtNnDjRqFTxTcENDQ0FK0Syeftu0KhYJmeJKH9v2LCBhg4dauTjfEc6c+YMHT582ElvSUlJvpOTiPeDqbwbwTRzpuvWraP169d3MpSkH7lWCRGpxarKm8oe\/x20WPXhhx6lQ4s\/4DxSt\/MK406KO7ZJkyYVhBDJvJrl34ISItu2bbNmRITL76FDh5z0QojIlCEwleHotgKmmTPlERE1KrJz505auXJlovoWq4QIu5N\/DS9atIiWL1\/uLFhM9xMmQtim6pi2bnietnzmuPOaKBffJXEeL13WNjxno78wjSBfssAUTOUJyFq0sa3SEbBKiHi3iXozZ3qyqsluC7ez1486CiGiK0mWh9tYudFpyhc6MAVTeQKyFm1sq3QErBIiusyYhj\/22GO0f\/\/+LtMx7uchRExpJiOejZUbnaZ82QNTMJUnIGvRxrZKR6DghEjQqIp3NMXtbJ6aeWfv2Ug38CaxsOgKk83hNvoLnaZ8iQNTMJUnIGvRxrZKR6DghIgOiAqHEDEllYx4NlZudJryZQ9MwVSegKxFG9sqHQGrhIjUGhEdFA53O5tPVm1rPhHpBt4kFpYgbn7bqtV3lZWVNGXKFFqxYkXGC4zd7\/du4TVdHxSUBxv9hU7TpCZHiwOm0XiZxAZTE0rmcWxsq3S5s0qIhHWE06dPp3nz5tGIESN0eTYKdzv7t984SS3fOg0hEkDOK0SCzmYxAm8Yif2zcePG0HU+hqacaDZWbjTwUTxsFhdMzThFiQWmUWjp49rYVulylQghojqSbHVMfLLqr77zVqT7ZpJYWExGRHhkYs6cOVRdXU01NTXOI1Jbrt3v59Nwd+\/eTXysvMTHRn+hgZfwfGcbYAqm8gRkLdrYVukIJEqI8G4YdSGaLuO6cLezX9\/YnX72+CERIXLuzV\/oXh378G69y6m49+Vj0NUIyLRp02jLli00bNiwTgIhSIgoxt4Mm5yQyr5es2ZN6lGTZ8LA2li50WnKVxUwBVN5ArIWbWyrdAQSI0RMtuTqYLjD3c6+0DaANtzzGkW5+C6osBz9wbVRkhHLuD0r7qU+H16WSpt37U59fb2REEk3c967Zpj1jBkzqKmpKe2pORsrNzrNdEtQ8HNgCqbyBGQt2thW6QhYJUTCFqvyr\/BMOiIvKD8h0r+ih3O6qsknqLC8\/fztJo\/HOk73gWN8hQjfvDt16lSaPHkyjR8\/Xmxqxj1y4rcoVeISPBsrNzpN+WoCpmAqT0DWoo1tlY6AVUJElxnJcD8hwvbnHbrF6DVJLCxBGfcuVuWpmFmzZtHSpUudEYpsTM240yJxB5GN\/kKnaVQVI0UC00i4jCKDqREm40g2tlW6zEGIBBByO7tfx1X05Ed+78SEEOkKzG\/7Li8m3bRpk7Nm58iRIyL3A6k38\/vcu6TYV5muD7KxcqOB1zVv0cPBNDoz3RNgqiMULdzGtkqXw9gLEd3ZIe4MRjlLgjvKuXPnOo8vXrw4NY2g7HmdvWjIr5wg04vvklhYTEdEOJ4apWhra6P58+fT6tWrs3aOiMS0nI3+QgOva96ih4NpdGa6J8BURyhauI1tlS6HsRciugykE+6eOuDn3dMIECLpELX\/GRsrNxp4+XIHpmAqT0DWoo1tlY5AQQoRHg1pbm5OHYbFw\/pVVVWdRkW8zuapGb5vpnZDT7r2r9+n42rlAVnaTCU4go2VG52mfIEEUzCVJyBr0ca2SkfAKiGim6YxnZph4cEfdRiW928OU87m8ynKy8tJXXz3yeVX0y3jr9RxpZaWFqqrq6MdO3Y4z+MTbwLK39u3b7fGX+g05csUmIKpPIHMLR48eDBlpL29PXF9i1VCJMid3sWLOrd7R0D8Tun0HrY19sxDNOL8nTTmkV507V3dda+g1tZWamhogBDRkopHBOXvmpPfJF6cjA8IgAAIxJnAhJfKrPnRpOOYCCGiRjBMj3iPIkSWLVtGw4cPp1eeOEmHfjqIPvr3Z+j2uR\/UcXVGVCZNmgQhoiUVjwgQIvHwA1IBAiBgRgBCxIxTTmNF2cIZZWpGTa3wXTP\/\/tBe42PekziPFzYixYeY8VQXH2rGn2zfvqvS4ndGiXsKb9y4cUYX49noL0wjyDcxYAqm8gRkLdrYVukIJGZEJMoR796pGJPFqnuaj0c65j2JhcVUiOTi9l1OC4uQ+++\/nwYPHpy6Y8h7yqrf+h+\/fNjoL3SauuYtejiYRmemewJMdYSihdvYVulyaJUQkTriPZ3tu0f\/8Br9y8eOk+kx70ksLCZCJFe37zJfvl9m3rx59Oyzz6bOKEn3sDMb\/YUGXte8RQ8H0+jMdE+AqY5QtHAb2ypdDq0SIrrMRAmPeqCZGhHhd5icrprEwqITIrm8fTdoasY7VeM9bj4oDzb6Cw18lBpvFhdMzThFiQWmUWjp49rYVulyVbBCRAfGz9lRTlcNKiy8zsT2T+Vf9nXWyqhPrm\/fdfPzCg\/vWiEIEdtLW27Tj05TnjeYyjKFEJHlaWRNd3aI24jpOSImL86WEFFixiQNcY3DIuRTT1R0ESL5uH3XbwRk0aJFqakaCJG4lqJ4pgudprxfwFSWKYSILM+0rLkvUysrK3Ns+F26lpZx10N+zlanq3In7B4R8HtXIY6IqF0zubx91ytEsEYk05Jf2M+j05T3P5jKMoUQkeUZ2VqY4IiyfdfkxX7OfvqeP1Fb8wn6WOMwuu1Tg0LNJLGwBGU417fvhk3NYNeMSelGnCAC6DTlywaYyjJNYt9i1RqRfAsRXt\/B54l8cv4FunXah0NL14+m\/y09sPkPBXGgmZ9fsn37roKPc0QOUEVFBZWUlMi2dgVqDZ2mvOPBVJYphIgsz7SshU3NjB8\/vtPFdWm94L2H\/Jytds5410j4vadx0r306AsvF4QQyYRzXJ61sXKjgZcvPWAKpvIEZC3a2FbpCFg1IqIyoxzhzhxfTqdO9dRl2iTcz9mvP\/8H2viFM1RZ3Yfu23x9oJnXl99NK5aPpx\/2mg8hYgI7BnFsrNzoNOULDpiCqTwBWYs2tlU6AlYKEV2mJML9nP3O3rPEC1b5E3aWyNZ7vkbbdt4EISLhiBzZsLFyo9OULxxgCqbyBGQt2thW6QhAiAQQCnK27iyRZ7\/\/PXq1fgQd6PYbCBFd6YtRuI2VG52mfAECUzCVJyBr0ca2SkfAOiGi7hfZv39\/l7yZniPiPZvE72K0IGerLby1G3rStX\/9vi5p2PmVe+in31uYEiI8ZVReXq7zA8LzTKC9vZ3q6uqsmkpDpylfaMAUTOUJyFqEEJHlGdma2okxbNgw56bXdD7e7Z1BNnVCxO8skdfePEWbPvCqkyy+onnmzJm0c+fOdJKJZ\/JAYPTo0bRx48Y8vDm9V6LTTI9b2FNgCqbyBGQtQojI8oxsLRsHl3EieCdOc3Nzp+vig5z906\/9hnauuegcaOY+XZTt\/OuKifTHx6anLsbjX9n8Hz5E3MC\/\/fbbNGjQoNhuNeWRK5tGr9BpytcsMAVTeQKyFiFEZHlGtqZGL2pra0V3yEQRImrB6tDhv6RJL09I5aHt6Gl6+v27nL\/nvF5Gxb0xHeN2MBr4yMVd+wCYahFFjgCmkZFpHwBTLaJIESBEIuHKTmTpE1TVKIv3DBLlbPcaj6FDhxILkTVj\/uhkrv4XNzijH\/w5ufP\/o9WfnUt9ri6mB1puyk7mLbbKI0Nr166lL37xi1aNOsQZOZjKewdMwVSeQOYWDx48mDJi43o2HQGrFqvqLsAzXayqoKgRFv57yZIlVFpamuLld1bJhAkTaOLEifSDe07QiQMX6b\/8c2+66tZutP\/YeXq5dg+9e+Qq+sKOE3Sxx1Ad94ILb21tpYaGBtqwYQOxoMMncwJgmjlDrwUwBVN5AplbXLduHa1fv76ToR07diTmR51VQiQdd3p32aiDz8JECL9HCZFly5bR8OHDnVdzB8r\/\/fyx\/fR\/\/vk4VXyqN33uyXJ6818\/SetnPuGMjkz+eVU6yUz8M8xz0qRJtG3btsRUnnw7DUzlPQCmYCpPIHOLPCKiRkV4A8TKlSut2uGnI5B4IeIHwGT3jd\/UjLLF0zNbPnPc+fMDM56jVx7\/r86\/6\/7jGJUMhhDxY66GE7GdWVclzcPB1JyVaUwwNSVlHg9MzVmZxMTUjAklC+I89thjxOeQeKdj3ElnZ4dtv73r9Nfp6gs3px7Z3+3X9FyvRyzIPZIIAiAAAiBgMwHbjhrQsbZyRIR3ucydO9fJG\/\/C3rNnT5ftt0EZD1pn4re+BNtvdcUH4SAAAiAAArkmYNtRAzo+1gkRNZoxa9YsevDBB52DzVhEzJkzhzI56EwHCuEgAAIgAAIgAALyBKwSIu4DzW688UaaPHmyI0T41l3pbb3yqGERBEAABEAABEDASwBCBGUCBEAABEAABEAgbwSsEiJMSZ2C6p6aUaMj3kPJ8kYVLwYBEAABEAABEDAiYJ0Q4Vz5HTa2ePFiqqmpMcq0LhKvQ1mzZo0TTZ07onsG4XoC2TqiX\/\/m5MXwno9TX1+f9kWQyaMTPUfeReyS7Un01CTvCUydy\/jUb7NFEsqqlUJExqX+VtwVZteuXcSipLGxkcrKyrL52sTbViJk69atEHcZett7+WPQNQUZvqZgHvfeyK1E3uOPPy56p1XBAPVkVJVP\/hptaWalgMvmokWLaPny5Ynqk6wRIu5RiqhHuUdxPb+HP7wIFr\/go5ALjqsa9lGjRlFbW1tqgbGMdVhhAu5yCyKZEfAKk8ys4WmeTn\/uuefo2LFjECIZFgf+obxx48bQM7AyfEVeHrdCiHgPIOOCvWnTJvFC7W2A0CDJlMl9+\/Y5hvguH\/dOJxnrsAIhIlsGWDjzGrSlS5fSiBEjZI0XmDVmyfek3HnnnbRq1SrxNrvAcKbWSIYdxmkjk9gLEb9RiWyNVPjZZRFUVVUltv7ExkIilWbvlIKU3UK3g6kEmRLgnj7EmhsZptx+jh071jGGae7MmbpnBtjauHHjEjE6Ensh4td5ZWukAkIk84oSZgFCRJ6vYspn6fB0Ij6ZEzC5iyrztyTfAk8jvPjii065xGLVzP3tLZdJKqcQIq7ygamZzCsLhEh2GbqtQ4RkjzU6zszYclv66KOP0sSJE53pLfDMjGfQ00nhCiHi8bB7KiZbU0DZKZLxt4oRETkfYaeMHEs\/S+q8oqTNxWeX2mXr3u3lKoSv4WhqasLaGyFHJGXxKoSIp0Bg+65QDfExAyEiwzZJQ7IyRDKz4h0JhcjLjKff00n55S5PxtxikrftWyNEWltbtR6T2taLA820qNOKACGSFrYuDwX92kzKwjUZStGseA+KwmLVaPx0sSFEdITMwpNaTmMvRMzcg1ggAAIgAAIgAAI2EoAQsdFrSDMIgAAIgAAIJIQAhEhCHIlsgAAIgAAfvqz0AAAgAElEQVQIgICNBCBEbPQa0gwCIAACIAACCSEAIZIQRyIbIAACIAACIGAjAQgRG72GNIMACIAACIBAQghAiCTEkcgGCIAACIAACNhIAELERq8hzSAAAiAAAiCQEAIQIglxJLIBAiAAAiAAAjYSSLwQCbovhu+SmDt3ruOzxYsXU01NjY3+Q5pBAARAAARAwGoCiRYiSoRs3bqVnnnmGeKr0vnDR2TPmjWLli5d6vyt\/s23ROIDAiAAAiAAAiCQOwKJFSLqPo5Ro0ZRW1sbzZ49OyVEvDdrum\/cdaNvb2\/PnSfwJhAAARAAARAwIFBeXm4Qy54oiRUi+\/btc7xQWlpKkydP7iREWHjwh8UJf7x\/83csQmbOnEk7d+709ebVF26mu05\/vVPYt\/p8xh7PI6UgAAIgAAJWEhg9ejQtW7aMkiJIEitEVOnyu\/HVOwLCIyS7d+9OCRN+lm+LrKur61RIP\/GJTxD\/x5\/f1l\/n\/P8tC\/4XjRh6iL735RnO33+25jXn\/w8ePEgvvvhioJCxsvQnPNFcuceOHUtDhw61Iqe\/\/OUvaf369c7Uoi1pjjtYMJX3EJhmzvTHP\/4x8X\/uz44dOyBEMkebGwuZChFWncOHD3cSy409\/\/f23rP07dt2U\/+KHjT551VO2DPV\/0oH932Irr2zN93TVO4ImUmTJjmqVT2fmxzjLekQ4JGvlStX0rZt26yp3KqM2ZTmdHyTy2fAVJ42mGbOlH\/Y8n\/8UW0VhEjmXCNZcO9w8T6o2\/ESJETYTtjUjBoR8XP20\/f8idqaT9Coz\/yePrHm806SLp5spyXXHnX+Pe\/QLakRlSQVlkhOsyxymL\/jmhUb0xxXlipdYCrvITCVZZpEnrGdmlECorW1NXR7rRIpw4YNo6amJvLufPETIt6pGL\/FqmHOXjTkV07JqnupN1WV35AqZVtrvk2\/fuEjVFndh26YfdiZ2oEQka2E2bJmY+Xm6cS1a9fS\/PnzqaSkJFtoCsoumMq7G0xlmdrYVukIxFKIsHhYuHAhLViwgMrKynR5cMLVMzy87v74CRGT7btBzn5n71l68iO\/d6ZlHmi5qdO7VBh\/eeeWkxAiRp6LRyQbK\/fp06fpwIEDVFFRASEiVIzAVAikywyYyjK1sa3SEYilENElOkq4nxDh53UHmgU5+0\/ff4W+U3\/BGfW4b\/P1XZLy9H\/dTm0vDaLTN7xKTx+YWRAjIn6M1XeVlZU0ZcoUWrFiBS1fvtxYWJr4mEey1qxZQ0GjYWxDbePev3+\/Y3LkyJHU2NjYJR02Vm408CalJFocMI3GyyQ2mJpQMo9jY1uly13ihYgOQFB4kLPV+pBxT\/agD97beUSEbalRkQPdfkM\/7DW\/IIWIEiHjx4\/P2om17rNgePqORUmQwNi4cSMtWbLE2cod1d\/plp9cPIcGXp4ymIKpPAFZixAisjxjbU0rRLZV0QdHXuGbh5XX\/Af98dzRghQiPOIwZ84cqq6uTokQHpVYtGiR6IiIe11P0KiXGvnybs32c5qNlRudpnwTAqZgKk9A1qKNbZWOQOxHRNyLVsMyU19f3+kcEF3GdeF+znavAfn7HX2p7H2XzhLxfl75zvfoX756xleIPPbj13Wvjn14ZVkp1X708lkbykfTpk2jLVu2OFMlakcSZyZIiPid1cLx3cfx+8Hw3h+k\/naLH\/Wcmr5RfwfZtrFyo9OUrypgCqbyBGQt2thW6QjEXoioX7WbNm3qNPTuHv6\/++67nV\/h3g5Ql\/mwcD9nH\/3Da\/QvHzvuu1DVbev84d301ZHNvkKkrOE\/M0lWLJ5lEfJk7ftTafGKRa8olB4R8Y6ABAkR7\/fs0xkzZvjurrKxcqPTlK8OYAqm8gRkLdrYVukIxF6IhA27s0PU2oBdu3Y5\/968ebMuz0bhYSMifjtmvEbXz1xG\/\/173+iyRuSBjb8zen+cI912w5W+IyJ8qeDUqVOdI\/Xd60MyFSLukROe+lm9erVzYWFtba1zf1DYiIibY1g8Gys3Ok35WgKmYCpPQNaijW2VjgCESAAhP2fv\/tm79My9rwfumHGbSmJhCSpMXrHo3h7N57pIT81wOkzXiPgJESVgbPcXOk1d8xY9HEyjM9M9AaY6QtHCk9i3xF6IsIt4h0TY1ExNTY0Tp7m52TmmW+Lj52y1Y6buu1VUdbv\/QlX17iQWFlMh4vXZkSNHxBermuyaYYE0ffp0mjdvnnPQnXsEzXs+jY3+QgMvUdM72wBTMJUnIGvRxrZKR8AKIcKZ8FvYqBYecqe0atUq37l\/HYCg8DAh8oXN19E11X1DTSexsEQRImoapK2tzTn5k6dTcnGOiFd8uM8RCTtvxEZ\/odNMt3YHPwemYCpPQNaijW2VjoA1QkSXEelwP2ero935RFVeJxL2SWJhkWYcJ3s2+gudpnwJAlMwlScga9HGtkpHAEIkgJDX2e6tuxAiumJlX7iNlRudpnw5A1MwlScga9HGtkpHwBoh4j6Snadk9uzZ46wJ0Z2YqQNgOjUTdseMn40kFpZ0WdrwnI3+QqcpX7LAFEzlCchatLGt0hGwQojwDgm+K2TWrFn04IMPOodlqRM8Jc8OccPyOntP83HacM9r2jNElI0kFhZdYbI53EZ\/odOUL3FgCqbyBGQt2thW6QjEXoi4t4beeOONzhkVLET4\/IiwXRC6jOvCvc5+\/fk\/0MYvnDHausu2k1hYdMxsDrfRX+g05UscmIKpPAFZiza2VToCECIBhLzOfq7hdfrlhnfp1gml9MllI3RcC0qI5OP2Xe8uKt2x8DqH2Vi50WnqvBo9HEyjM9M9AaY6QtHCbWyrdDmMvRDhDKgzI9xTM2p0JFs3vHqdrc4QMdm6W2gjIl4hku3bd9n+woULacGCBcTngUiMjNlYudHA65q36OFgGp2Z7gkw1RGKFm5jW6XLoRVCxN2xuzO0ePHirF0zHyREPvVEBd1Sc6WOa8GOiOTq9l23A8KuAdA66r0INlZuNPCm3jWPB6bmrExjgqkpKbN4NrZVupxZI0R0GZEO9zpbnSGCEZGupHN9+643Bd4j5dMpCzZWbjTw6Xg6\/BkwBVN5ArIWbWyrdAQKUoioUz+3bt2a4uO9MTZIiJicIeIewdmxYweVl5en3tP2lWt1Pol9eOkH7qDBDzSl0pnr23fdgEwvvNNBtbFyo9PUeTV6OJhGZ6Z7Akx1hKKF29hW6XIYSyHi7djCMsFTAY2Njc5aAdOP9xhwv+eChMi8Q7cYvSaosLz2uSKj5+Mcqd8dX\/QVIrm6fVf5W4kQiS3cNlZuNPDytQRMwVSegKxFG9sqHYFYChFvosMuvVNbeXUZdYebXEvvdna\/jqvoyY\/83vgMkbARkVOvvBAlqbGM2\/2qKioZXNVlRET5Ihe370qNhKhM2Fi50WnKVw8wBVN5ArIWbWyrdARiL0TCFiKmu1vC5Dm3sy+0DYh0mFmYENE5xMZwPx+5xaP07bvSIsRWf6HTlK8tYAqm8gRkLUKIyPI0spYNIeI+Lp4T4Te9o5zN51P03vM++veH9tKwP+9J922+3ijdLS0tVFdXR941IkYPWxbJz0fZvH3XfaOuG1UmZ4kof2\/fvr3Tmp44uwKdprx3wBRM5QlkbvHgwYMpI+3t7YnrW2I\/IsL0w6Zm0jlHRB0Zr+6p8f7t\/oXsCBX6JH30xN\/TtXd1pzGP9DIqVa2trdTQ0FAQQsQISMwjKSGyYcMGGjp0aMxTeyl5Z86cocOHDzvpLSkpsSLNcU8kmMp7CEwzZ7pu3Tpav359J0NJ+pFrhRDxCgPljUx+Abs96rf9U3VMy5Ytoz8uGUw8PfMX\/zCQ\/uKrA41KFT8\/adIkCBEjWvmPpPy9bds2a0ZEeNTp0KFDTnohRGTKEJjKcHRbAdPMmfKIiBoV2blzJ61cuTJRfYs1QiRzVwZb8Fu86p6He2HaGWprPkGmZ4i4hVOSVGs2fZBv2zbOu2IaQb7UgCmYyhOQtWhjW6UjUHBCxLvQMWgLqNvZWz5znN7Ze5ZMzxCBENEVu\/iF21i50WnKlyMwBVN5ArIWbWyrdARiKUS8d4noMsHh6hkestJ9vAeajRs3jtR6EfWs29nrRx11voYQ0ZG1N9zGyo1OU768gSmYyhOQtWhjW6UjEEshooTF5MmTiRd9hq0FUTtg+FCrpqYmGjFCfzOuDop3RANCxISY3XFsrNzoNOXLHJiCqTwBWYs2tlU6ArEVIu6E866WNWvW+OYlWxff+Y2ImJ6q6hUy7iPedQ6xMdxv+676rrKykqZMmUIrVqyg5cuXRzoBN4yFdwtvOifsuu3bWLnRacrXFjAFU3kCshZtbKt0BKwQIrpMZCNcOXvrhueJ14j0r+jhTM2YfpJYWILy7hUi6u90tlZH4btx48YuU2qmz3vj2egvdJrpejv4OTAFU3kCshZtbKt0BCBEAghBiOiKzuVwtxDhkYk5c+ZQdXU11dTUOJFMjtQ3f9ulmDwlt3v3buJj5SU+NlZudJoSnu9sA0zBVJ6ArEUb2yodAQgRjRBZ\/cAW+uXSDqqs7mN8qiqbDCos5978hc4nsQ\/v1rucintfvlFYCZFp06bRli1byHsJXZAQUYy8GTY5H8Y7XWfyTBhYGys3Ok35qgKmYCpPQNaijW2VjgCEiEaI\/NP936FXVvekW2qupE89UaHjmQoPKixHf3CtsY24RuxZcS\/1+fCyVPK8tyXX19d3GqmQHhHxbsFm1jNmzMhosbKNlRudpnwNAVMwlScga9HGtkpHAEJEI0S+POQpOvfaYEeEsBgx\/QQVlrefv93URGzjdR84xleIjBkzhqZOnUq828m9PiRTIeIeOfFblCpxCZ6NlRudpnwVAVMwlScga9HGtkpHwAohEnTJGWcu090SQYCUs+sHrnWOd799xhC6feYQHU\/tiIixAYsiehereo\/Mz8bUjBuPEiK1tbXEYiidj42VG51mOp4OfwZMwVSegKxFG9sqHYHYC5Ggk091Gcs0XDm75uQ3qV\/HVZGOd+d3J7GwBDH1277rvqjwyJEjtGjRIrHtu\/y+6dOn07x585xzY5g1rxlpbGxMe3uwjf5Cp5lpLe\/6PJiCqTwBWYs2tlU6ArEXIn6dnC5TEuHK2VNOfN8xF+WeGQgRIiUg29raaP78+bR69WoxIcJ83aNkEofZ2Vi50WlK1PTONsAUTOUJyFq0sa3SEYi9EJEYdtdB8AtnZ3+p9h9o\/MlvOsFRDjMrNCGSDt+4PWNj5UanKV+KwBRM5QnIWrSxrdIRiL0QUZ16pkPvOhDecAiRqMTsjm9j5UanKV\/mwBRM5QnIWrSxrdIRsEKI5GuxqhoRiXqqKkZEdMUufuE2Vm50mvLlCEzBVJ6ArEUb2yodgdgLEYmtmToIQVMz02sW0V2nvx75MDMIkXSI5\/cZGys3Ok35MgOmYCpPQNaijW2VjkDshUg+F6su+Py3aOyZhyBEdKUoAeE2Vm50mvIFD0zBVJ6ArEUb2yodgdgLkXwuVv2nun+lkSe+SHc+cgWNebBKx7JTeBILSxCAfNy+q9Lid0aJ+6TXcePGGV2MZ6O\/0GlGqpJGkcHUCFOkSGAaCZc2so1tlS5TsRcinIFMT+bUQQiamtnw2dfo6gs3Rz5VtdCmZvJx+64qF\/fffz8NHjw4dYaIdyqPFznzR3c5no2VGw18OjU7\/BkwBVN5ArIWbWyrdARiL0S895h4M5TNk1WVEHmg5SbiBatRPkksLCYjIrm6fZf58v0yfKjZs88+mzqjJN3Dzmz0FzrNKDXSLC6YmnGKEgtMo9DSx7WxrdLlKvZCRJeBdMP55M+5c+c6jy9evDh1Zb2yx87e\/unezp9RDzMr1BGRXN6+q\/zkHS3z+3vWrFm0dOlS5xTWoI+NlRsNfLq1P\/g5MAVTeQKyFm1sq3QEYi9EsrFGxH0XCgPy66jcQiTqYWZhQuTfH9qr80nswyv\/sm+nCwBzffuuG5BXeHiPe\/feewMhEvvildcEQojI4wdTWaYQIrI8jaxlY9cMj4Y0NzenFjHyOoKqqqpOoyJKiKRzhkiYEFk05FdG+Y5zJL6FmG8jVh\/lo3zcvosRkQNUUVFBJSUlcS4y1qQNnaa8q8BUlimEiCxPY2te4WD8YEBE7wJGvwWNSohUVveh+zZfH\/mVQYUlySMivCCUxUgub9\/1ChGsEYlcVPGAiwA6TfniAKayTCFEZHkaWcvGYlXvCAgLnd27d3faWaGEyA2zD1P159\/npHXo0KFGaeZILS0tVFdXRzt27KDy8nLj52yMmOvbd92MvEIk010z27dvt8ZfuW7g246edtBXlvVKuYC\/c\/\/NAel+J23\/nb1nnXS6F5rzd+6\/+Z39TxSnvmOmL+\/aSzf2G06Dru1NHR1EHRc7SNnq1b+ELpy9SOdPd9CJw+eJiojOneS\/L3134WwHXTjXQWfevuj8P4eVlBZf+u6di3TxfAd1XCDq1qPIic+2qYPo7b1nqaioiDr4hTn4vLP3XA7ecvkV58+fj82onfJlTgFk4WUTXiqzpq3SZT\/2a0R0GUgn3FSI8K6ZF3s+QceL3nBeM2HCBJo4caLRK1tbW6mhoaFghUi2b99VTpA+R+TYxx+ji70HGfm4ECJxJ82fd\/pcdP6\/+\/kiKjvWjXqfLqL+x7tR35PFVHq2iIo6iK58t1sXJFcc7\/qdIw7es1sIDJFHEMgGAQiRbFBN0+af\/vQnuvLKK6msrMzYgunUDI9oLFu2jIYPH+7Y5hER01ERHlGZNGlSQQgRY\/AxjqiGO99\/7zzad8UHUim9+vxB598HSi6NhhV1dNDQC4fozW4DqaTjPHWn887\/9794jE4X9aTeHaeoe8c56nfxOHWjC1TccZG6nztB3Ym\/O0Fni3pS8em3qHvHBSqh89STztKZol7U7dRbVEIXnGc4Dv+7+NwpKqJLAuDqC29QEXXQiVPDnL\/79Nrv\/P\/Z81fQ4XdupSPvfpBOnR1EJ05fKqv8cYuAJHb8\/QZe+oFg8uk3yDzuFYMPpEwWFfE\/O6hH6SmioovUvccZKi7h0YQi6tXnGJX0OEu9+h6j7r1OUXEx+6qDuvU4S336v0XdSs5RUbcLdOrd\/s6oB6ehiBUbEb175Crypj\/d7\/g5\/rjtRfku3XSYcE9inIvHz+csWxdPBL\/r7N\/+X4yI5MwTPi9Sv7a3bt1K6Zwj4p2KCVqsmsnUShLn8fLp82y\/W\/nr6Q\/upaE9stPQnDg9LCUg3j4xgvYd+Ss69PafE3U4vR2dODOMOE4+Pt7OyNtxFxVfpAFD9lG37medDq\/fwMNUNmwPUXEHXTHoUKckeztUvw42H3nM5TuLe5tPx0bp2C6+65pS4VmdcxcdkVMy8Brn3x3nOqjj\/EWi8x108exF6jh1gehChxNW1KOYLp48Tx2XtK3zKe5TQu7Ojv\/mj\/a7viXUcfw8v5q6D7506nTxFT3p4vFz5MxnsVTrUer8+\/y5s3Ty5Enq17cPFZf2uxRefGmkjS6cpyL+joqouHsvIp6eOn\/W+a6oWwkV9+xNVFxCHRfOUXGP3k54cd+BVFTS\/ZId\/q+IqNuAoVTUrfultJ89Rd36Xnnp\/VTkxL3w7pFLcfi9Rd2c9184so9KBlU4Njne+Tf3OM+XvJcf\/vf5w7t9v3PHUfHS+S7Ivl86lP0k9i1WTc24z\/5gR9XX12tPzPRrfEy370KI5LLpzu+7VOX+Xs31NKTnZSHSfegNzq9c\/t\/FU+1UXFruNKY8z9xvyNvUrV8Vvbq9g9p+PYCOnaigou696N23+tGJk5d+pUp93EJBiYQrBh+kPgOO0LAbX6F+gw7SFYMvCwK\/X8RSaTGxE9YRM0O\/D6+RKO5dSVRUTEXFPXkhBRX3upqKew6k4j7XUHHPQVTU\/QrqOPv2pY7P1dlfPNne6W+nQ\/L5Tpf2XK+70aUnCeFgKutFCBFZnkbW\/BarpitA3C80OdAMQsTIRYmIpCr3D77WQf06rqI+V75Jv\/yPv6P2337Iyd\/+P9ycdj69IqL\/kH004Kr9dNNtz1PPPscdu2GjBkGd+sXuQ4kXAfbq9d7iUf5l2PsaouIeVNzjSiouHUbFvYdRt77XUxF34sWXTgf2dtD8t7djTzuzlj+ITlPegWAqyxRCRJZnqDW3UBg2bBg1NTU5J2Oa3h2SaVIzdbZ6\/plnnknMPF6mTOP8fHt7u7PLqebkNx0hEvZRuy76V3SnAZU9aPjNf6LhN79JJf3\/jAZcV0bFPa+ii6f2d\/nFLt3Zo4GXL1FgCqbyBGQtZto3yaZGxlosp2bCDjGzRYhwxzZz5kzauXOnjKdgJesERo8eTbe9uoBYYFx5bU+6fcYQ6rjQEfmeoawn9L0XoNOUJw2mYCpPQNYihIgsz1BrvI6Db1bdv\/\/S7gAeWeDDsmwRIpxmFiP8Xy4\/\/\/epN2nXj445r+TD2LgzDfucP7KTzuz9rjNcn6+Pe+qB1w9061PpTCt0u+Im6jh\/aeqiuPTybhCVTj4Lgc9p+PHcfcZJ59EMFhrX\/VU\/Gj7q0l1C6sPnvdh05gs6TWO3G0cEU2NUxhHB1BiVUUQIESNM8pFYfKxZsyZlWGKNiC6VNjv75NHz9D\/f\/1sni9zx3rf5usi\/6jvOHaPTr6+jc4ebO6HiBZvuj3fhYbfe5VRU0ptKBo6mbv1vdkQFf04c\/SO98U63tI4j54WhFy8Q\/fCre4nFh+5AIiU2\/urhq6nvkJLIedeVjbiEo4GX9wSYgqk8AVmLNvdNQSRiOTUTlFjvKEk2BUkSnO2+12bgiJ40fuO1eeuU+eTatWvX0pQpU7SjDs9Nb6ejr52htuYTgTVYrdO44a\/70ZgHBuctX7JNTDRrUZhGs1y4scFU3vdgKss0CX2Tl4hVQsSdeLWYNZ1zREyKRVKcfeiVU9R456upLKd7iZ8Js7A4Xp48qsGjGzuWHTQSHNfd0Zeq\/9ulRaTuI7ozTZfNzyeljMbJB2Aq7w0wlWWaRJ7WChFZ13a1ljRnNz\/xBr3w6KVTQlVnPnb2ELr5c1dmFaWaRtn60F565X+\/HrojRU2p\/N23q+js8QsQHBrPJK2MZrUgGhoHU0NQEaKBaQRYBlGTyBNCJMDxSd1+e+jXp+jHXzzVJdcsAoZ9rIg+2tDHoCpcjqIuEdv\/8il64\/lezuVdYVMq\/OS7793dM7KujG5rkD34K1LiLY+sthxji7icI8FUjqWyBKayTBXPJF2oCiESUEaSvv22b8dVVHn+o1R9dqpsLXFZU4LjtZKf0++6\/4cToi4QzNpLYRgEQAAEEk6AjxrYuHFjYnIJIRLiynxsv01MyUJGQAAEQAAEskLAtqMGdBAgRHSEEA4CIAACIAACIJA1AhAiWUMLwyAAAiAAAiAAAjoCECI6QggHARAAARAAARDIGgEIkayhhWEQAAEQAAEQAAEdAQgRH0LuI+XVHTc6kAjXEzh16hTNmTOHamtrnXuD8EmfQC5PGU4\/lfY8qS7abG1tdRK9ePFiqqmpsScDMU8pH4fA7WpjYyOVlZXFPLXxTZ63nCalrEKIeMqcu8Ls2rULlUeoTioRsnXr1tQFhkKmC86M93Zq9ff48ePReaZRGlTZrK6udvgpkff4449DMKfB0\/uIKp\/8PYRIZkC5bC5atIiWL1+eKEFnvRBRR737uTedXzXu233xCz6zSqOeVg37qFGjqK2tjWbPno0GXgZtykqubqUWTnYszXmFSSwTaVGiuI1+7rnn6NixYxAiGfqNfyjz+SFLliyh0tLSDK3F53ErhYh7eCpMbCiRMmzYMGpqaqIRI0aEkvc2QGiQZArqvn37HENccSZPngwhIoO1kxUIETmoLJxnzZpFS5cu1bYZcm9NpiVmuW7dOrrzzjtp1apVECIZupn7tObmZgiRDDlm\/DiLkIULF9KCBQuMh6bUMytXrjQSIu41DNzAV1VVYcg7Y88ReacUBEzCBBGmEoRKgXv6MJs3ewsl1woz3H6OHTvWSSvWiGTuMvf6RbY2bty4RIgSK0dEMnenvwW\/qRgIETnaECJyLJUlxZQX\/\/KUFz6ZE1DtAI+kgmn6PHka4cUXX3QYYrFq+hzVk95ymaRyCiHiKh+Ymsm8soRZgBCR5QsRIsvTbQ0dZ2ZsuS199NFHaeLEic70FnhmxjPo6aRwtU6IuNeHZGP41D0CgsWqspUHQkSOJ3bKyLH0s5TUufjsUrts3bu9XIWYrtfLVTptf09SFq9aJ0RUwXHPlUkWbmzfzV7VhBCRYZukIVkZIplZ8Y6EQuRlxtPv6aT8cpcnY24xydv2rRUiyn3eA14kRklwoJl55YgSE0IkCq3guEG\/NpOycE2GUjQr2WhHoqUg2bEhRGT8m9Ryar0QcbvX3UBLjpLIFCFYAQEQAAEQAAEQ8BJIlBBxZw4KHIUdBEAABEAABOJPIFFCxDtkjXti4l8AkUIQAAEQAIHCJmC9EHEfQsSuxDx5YRdo5B4EQAAEQMAuAtYKEe8Jcxj9sKvgIbUgAAIgAAIgwASsEyLuVcMY\/UAhBgEQAAEQAAG7CVgpRN566y26\/vrr7SaP1IMACIAACIAACNg5IpKtS+9QHkAABEAABEAABHJLwLoREcbjnp4JWxvCxzTPnTuXcKZIbgsV3gYCIAACIAACpgSsFCLuzHkXrbrDFi9eTDU1NaYsEA8EQAAEQAAEQCDHBKwXIjnmhdeBAAiAAAiAAAgIEoAQEYQJUyAAAiAAAiAAAtEIQIiE8Gpvb49GE7FBAARAAARAIMsEysvLs\/yG3JqHEAngzSJk\/aijtKn3l+h40Ru59QreBgIgAAIgAAIBBEaPHk3Lli2jpAiSghUifCleXV2d4+aRI0dSY2MjlZWVpdzO4ds\/3ZtGrX6H+ld0j1wh9u3bR9\/97ndp586dkZ\/FA\/khwJX73nvvpeHDh+cnARHfymVr5cqVToNkS5ojZjHn0cFUHjmYytGMLP4AABtzSURBVDJVPHfs2AEhIos2t9bU5XiPP\/44jRkzhnibb3NzMy1ZsoRKS0udxCgh8kDLTdS\/okfkBCqhg04iMrq8PGBj5VZlLEkNUl6c73opmMp7AExlmSaRZyJGRNR5IexuPldkz549XYSFuyhw\/N27d9Ps2bMDS4gSIl\/YfB1dU903cklKYmGJDMGiB2z0l41pjnuRAFN5D4GpLNMk8rReiPA5Ivv376dZs2bRgw8+6IgLnmqZM2eOc5CZV2yo23qrq6tDzxhRQuTT3++bGhEZOnSocYlqaWlxpn7wa9UYWV4jqsq9fft2a4Y7WXCvXbuWHn74YSopKckrv6S8HEzlPQmmmTM9ePBgygivX0xa32K1EFEnrLLYuPHGG2ny5MmO8ODpFu5YWKR4134oIfKJT3yCnnrqKWptbQ1dI\/LDXvPpQLffOIVgwoQJNHHiRKNSxXYbGhogRIxo5T+SEiIbNmygKIIznyk\/c+YMHT582EkvhIiMJ8BUhqPbCphmznTdunW0fv36ToaS9CO3YIVIW1tbSqSoURW\/NSJ3rOpJxZVvOQWAG3zTToo7tkmTJhWEEHELQhaB\/FHfVVZW0pQpU2jFihW0fPnyTguCM62e6lTdsCP81XogHjXjj9\/CZP5eCZFt27ZZMyLCovrQoUNOeiFEMi1Nl54HUxmObitgmjlTHhFRoyI2rmfTEbBaiHDm1EJT99SMGh0ZP358l+kXv6kZ7qz4+aVLl9KIESMcZmpq5lNPVNAtNVfqOHYJT+I8XhAErxBRf\/vxjwwy4AH3AmMeffIb\/VJ+3LhxY6eFyH4mbfTX6dOn6cCBA1RRUQEhIlSwwFQIpMsMmMoytbGt0hGwXoi4f826Mxt2zwx3WlVVVSmRwkJk0aJFnX6xQ4jois7lcLcQUetz3Gtw\/PiaW\/eP6fah34iMespkYbK7DNk03IkGPtNS1PV5MAVTeQKyFiFEZHnmzZp3\/Qh3avxxL2xVQuT2GUPo9plDIqc1qLA89uPXI9uK2wOVZaVU+9HLC3eVEJg2bRpt2bKlyyLhICHiPsvFncewG5U5nhrVqq2tddYDhS1A9l6KGGTbxsqNTlO+ZoApmMoTkLVoY1ulI5CIERFdJv3C3Z3guHHjugzdZ0uIlDX8ZzrJjdUzLEKerH1\/Kk1KiPAUCX\/q6+s7iTrpERHvCEiQEPF+zz6dMWMGNTU1pabgVCZsrNzoNOWrBZiCqTwBWYs2tlU6AlYLEW8HGJRZb8eog8Lh2RIiD2z8ncnrYx3nthuu9B0R4dGJqVOnOruX3OtDMhUibtHIUz+rV6921vOYjIi4QYaNnNhYudFpylcTMAVTeQKyFm1sq3QErBYinDleA7Bp06ZO23TdiyXvvvvuwDNFwuAoIcILVXnBatRPEgtLEAPvCIV38a\/01Aynw3SNiJ8QUQLGHWajv9BpRq2V+vhgqmcUNQaYRiUWHt\/GtkpHwGohErZI0b0OZNeuXU7HtXnzZh2PVDiEiDGq1FZddYaLVyAeOXKky2Jgc+v+MU12zXD5mD59Os2bN8+Zigk6W0aNgNl2SBAa+ExLUdfnwRRM5QnIWoQQkeWZsTUIkYwRihjw84OaBuHzWubPn+9Mp+TiHBGv+HCfIxJ23oiNlRudpkjx7WQETMFUnoCsRRvbKh0Bq0dEvL+81e253nMs1K9nvqnU9IMREVNSyYhnY+VGpylf9sAUTOUJyFq0sa3SEbBeiLiH1d2ZVds0WYSsWrXKd6dEGBwlRCqr+9B9m6\/XcewSnsTCEhmCRQ\/Y6C90mvIFDEzBVJ6ArEUb2yodgUQIEV0m0wmHEEmHmr3P2Fi50WnKlzcwBVN5ArIWbWyrdAQgRAIIKSHSv6IHPdByk44jRkQiE4rXAzZWbnSa8mUITMFUnoCsRRvbKh0B64WI91Izd4aDLjjTQeFwCBETSsmJY2PlRqcpX\/7AFEzlCchatLGt0hGwWoi4D6hS54XwGRHq0jv3dtIgEH4X3rmFCP973qFbdBwLekQkH7fvug85Y\/i6Y+F1DrSxcqPT1Hk1ejiYRmemewJMdYSihdvYVulyaLUQ8XaA7kOu2Fm6W1eVkHnppZe6LGZVIyIQIroiRF3OEcn27btsf+HChbRgwQLinVJh54PoU38pho2VGw28qXfN44GpOSvTmGBqSsosno1tlS5niRIi7ptWTTonFYch8ZHhfOiV+kCI6IrO5fB83L7rTl3YeTKmubCxcqOBN\/WueTwwNWdlGhNMTUmZxbOxrdLlzGohwplz35zrFh8\/+clPqLm5uctldgqI+lXNUzlsI0yIfPr7fYkXrQ4devnGWR3YlpYWsu2kTl2egsJzffuuNx1B02tR8qMq9\/bt26m8vDzKo3mLiwZeHj2Ygqk8gcwtHjx4MGWkvb09cX2L9ULEe5GZuvY97BRN9iiPnvDn1ltvpVmzZoUKkU29v0THi96gCRMm0MSJE41KFd9E29DQQDt27OjUsbV95Vqj5+McqfQDd9DgB5pSScz17btuNmEX2UVhqITIhg0bIgnOKO+QjnvmzBk6fPiwk96SkhJp8wVpD0zl3Q6mmTNdt24drV+\/vpMhb9+S+VvyZ8F6IZIOOv4FzY59+OGHidWlToiMWv0O9a\/o7jT4pqMi3LFNmjSpixB57XNF6SQ5Vs\/0u+OLvkIkV7fvNjY2OmtDlAhh0ckLkzP5KCGybds2a0ZEOP+HDh1y0gshkon3Lz8LpjIcvT8WUE4z48ojImpUZOfOncSnhEOIZMZU7GnTu2bU0e\/qxTxqMnbsWOKO02TXzBc2X0fXVPeNlO6gebxTr7wQyU4cI3e\/qopKBld1GRFRu5Rycfuu1EiIyoSN866YRpCvHWAKpvIEZC3a2FbpCFg9IpKOEPFOI7gBubeAsrO3fOY49eu4iiSFiM4hNob7+YGnvjZt2kQ8eiF9+660CGHmNlZudJrytQVMwVSegKxFG9sqHQErhQh3cnPnztXljerr67VD9mEjIkqIfOqJCrql5krt+9wRklhYggDk+vbdoEPsMjlLxEZ\/odOMVCWNIoOpEaZIkcA0Ei5tZBvbKl2mrBQiKlMS2zZNhAhGRHTFyP5wGys3Gnj5cgemYCpPQNaijW2VjoDVQkSXuUzC2dkbPvsaXX3hZsKISCYk7XjWxsqNTlO+bIEpmMoTkLVoY1ulI2CdEAlb4+HNbKZ3zaz5u1\/QiPN30u0zhtDtM4foWHYKT2JhiQTAssg2+gudpnwhA1MwlScga9HGtkpHwDohosuQVDg7WwmRe749iN5\/17BIppNYWCIBsCyyjf5CpylfyMAUTOUJyFq0sa3SEYAQCSDkFiK8UJWnZ6J8klhYouTftrg2+gudpnwpA1MwlScga9HGtkpHAEIkRIg8fu8P6NZz450dMxAiuqJkd7iNlRudpnyZA1MwlScga9HGtkpHIBFCxG877+LFi6mmpkaX\/8Bwdvb0mkV01+mvQ4hoKPrtXlLfVVZW0pQpU2jFihW0fPly50RUiY93C28m64E4PTZWbnSaEiWpsw0wBVN5ArIWbWyrdASsFyLug7NUJydxDb1biFRW96H7Nl+vY9kpPImFJQiAV4hI8NfBZr4bN24MvNRQ97w33EZ\/odOM6mV9fDDVM4oaA0yjEguPb2NbpSNgtRBJ52RVHRAVzs5e8Plv0dgzDzk37z7QcpPpo068JBYWEyHCIxNz5syh6urq1IgUj14sWrRIdESEBeju3bu1B9aZOs1Gf6GBN\/WueTwwNWdlGhNMTUmZxbOxrdLlDEIkgJB7RERSiJx78xc6n8Q+vFvvciruXZ5KpxKE06ZNoy1btpD3ErogIaIqlDfDJiekqluW1bMmz4SBtbFyo4GXrypgCqbyBGQt2thW6QhYLUQ4c+lMzXjPIhk3blyXIX529pdq\/4HGn\/ymw3DeoVt0LDuFBxWWoz+4NpKdOEbuWXEv9fnwsi5CpLW11fnOe7S+9IiI964ZZj1jxgxqamqiESNGpIXMxsqNTjMtV4c+BKZgKk9A1qKNbZWOgPVCRIkR790zQYtVvZ1Y0FXyytlTTnxfVIi8\/fztOp\/EPrz7wDG+QoRvM546dSpNnjyZxo8fLzY14x458VuUKnEJno2VG52mfFUBUzCVJyBr0ca2SkcgEUJEl0ldOI+qNDc3dxoVcaZmHqyju\/ZeEiK8RoSnaEw\/SSwsQXn3rtXx3t+TjakZd1qUEKmtrSUWQ+l8bPQXOs10PB3+DJiCqTwBWYs2tlU6AtYJEfe0isntujoAakTFT4jU1dWRGhH59Pf70vs+WmlizonT0tJC\/PyOHTuovPzyegpjAxZF9Fs07J4yO3LkiOhiVX7f9OnTad68ec5UDFdMXjPS2NiY9vZgVbm3b99ujb\/QacpXEjAFU3kCmVs8ePBgykh7e3vi+hbrhIjyhnuxIi+OTHd9QNBWU+\/UzKbeX6LPTvwkTZw40ahU8XqJhoaGghUiapSira2N5s+fT6tXrxbdNeM+RyQT\/ytnKn9v2LCBhg4dauTjfEc6c+YMHT582ElvSUlJvpOTiPeDqbwbwTRzpuvWraP169d3MpSkH7nWChHlEe\/C0yijJKqzZFtLliyh0tLSlKNVx1Rz8pvUr+MqumH2Yfrzz15v3Enx85MmTSoIIZJ5Ncu\/BeXvbdu2WTMiwuX30KFDTnohRGTKEJjKcHRbAdPMmfKIiBoV2blzJ61cuTJRfYv1QsTt4ii\/ksNECNv0CpEvbL6Orqnua1yikjiPZ5x5CyPa6C9MI8gXNDAFU3kCshZtbKt0BBIlRNyZDVs3ELRTxvs8r\/GoH7iWLrQNIAgRXVGyO9zGyo1OU77MgSmYyhOQtWhjW6UjkCgh4r1\/JOiQK15fsn\/\/\/tDjwZWz5\/75Wjr8nwOcS+\/48jvTTxILi2nebYxno7\/QacqXNDAFU3kCshZtbKt0BKwXImp0Y+vWrU5e\/Q4nc0PwrilRYd7zKZSz\/8df\/xPt2XItfeSLPenjj71PxzMVnsTCYpx5CyPa6C90mvIFDUzBVJ6ArEUb2yodAWuFiPQR315QytlP3P8k\/Wr18Mg38CaxsAQVpnzcvqvS4ndGiVts6oSpsmOjv9Bp6pq36OFgGp2Z7gkw1RGKFm5jW6XLoXVCJJ1ORgfBL1w5e93XnqKfzR5MUW\/gTWJhMRUiubh9l9OipuIGDx6cOkPEe8oqC1b+zJ49O7QY2OgvNPDp1OzwZ8AUTOUJyFq0sa3SEbBSiLz11lt0\/fXX6\/KWUbhy9tNLfkQvTDsT+QbeJBYWEyGSq9t3mS\/fL8OHmj377LOpM0rSPezMRn+h08yoivs+DKZgKk9A1qKNbZWOgHVCRJchqXDl7K0bnqctnznumI1y8V0SC4tOiOTy9l2VFu\/UjN\/fs2bNoqVLl4ZeiGejv9BpStX2y3bAFEzlCchatLGt0hGAEAkg5Hb2+lFHxYTIvz+0V+eT2IdX\/mXfTjuIdIfKSd++6wbkte3dtu299yYIro2VG52mfFUBUzCVJyBr0ca2SkcAQiSCEIly8V1QYVk05Fc6n8Q+nLcx83Zm9VFCJB+372JE5ABVVFTgZFWhWgMhIgTSZQZMZZlCiMjyzNiaxK2rJr+QeWrmnb1nIx1qFlRYkjwiwgtCWYzk8vZdrxDBGpGMq1VBG0CnKe9+MJVlCiEiyzNja37bRjM2+p4Bt7MlhYhU+uJkJ9e374ZNzWDXTJxKhn1pQacp7zMwlWUKISLLU8QaXzff3NwcekpqOi9yO\/uXSzvoV995S2REJJ20xP0ZPyGS7dt3FROcI4KpGcn6gU5TkuYlW2AqyxRCRJZnxtaCTklVhr2npbpfyAJm7ty5zleLFy+mmpqaTulxO\/v3\/\/wO\/Z\/GC3TrhFL65LIRRulOYmExyrilkWz0Fxp4+cIGpmAqT0DWoo1tlY5AQS5Wda9hYEB+2zvdzuZL7zbc81qk01WTWFh0hcnmcBv9hU5TvsSBKZjKE5C1aGNbpSNQkELEO53Dp29WVVV1GhVxO7v3ibP0Lx87HulQsyQWFl1hsjncRn+h05QvcWAKpvIEZC3a2FbpCCRCiLinWVSG\/aZbVJj32G+\/Y8CVs\/kG32FlRE\/f3tt5fNa+P9MxdcJbWlqorq6OduzYQeXl5UbPIFL+CCh\/b9++vZO\/eLdU\/4oenRLm\/Y7\/5o87nslz\/Ey68fg57jRPlhzB9l3BYgMhIgjzPVNgmjnTgwcPpoy0t7cnrm+xXoiwCNm0aVPqrhH2lu6uE+8ICNvYvXt3p\/tIVMekvD\/lxPedf969uQ\/1ubpYW7JaW1upoaGBWMhAiGhx5T2Cqtw1J79J\/Tquynt6kAAQAAEQCCMw4aWyxPQtVguRsO273hM23Q6NIkSWLVtGw4cPp5ceHOD8ep308yoa4PmF7FdYuGN75JFHaOfOnahNlhAYPXo0\/e3RL2tT++6ReAiV8+fPO2ktKSnRphkRzAiAqRmnKLHANAotfVzuW\/jDB2wm5UduwQoRdqS6kTVsakZNrfx4xu\/opf91jsbO6U9\/+dVr9KWFiLjArF6\/nkbt\/y69+eYH6bc7PmH0nF8kNezfv6I7DajsQYPe14t6l5VQv0FvUHHp8LTt5upBHp59++23adCgQbHtOLlS21SxMeQtX3rBFEzlCchaxBoRWZ4i1tKZmvFOxegWq3LnxKMhT37k90Y7Z\/a+epI212+g46+MDs2jW1wMvaWUPnzfQCrpVdRlTYIIqDwbQQMv7wAwBVN5AvIWUU5lmUKIyPIUsxZ1sWrU7btuIcKJDrqF9+LJdlp723Y6uO9DqbwpsfEX0wbT9Xf2c773Ln4UAxFjQ7wGZ+3atTRlyhSrRh1ijNRZ1wSmsh4CU1mebA1MZZlCiMjyzKu1KAeaqeF6dWHduG1V9MGRV3RKf\/P\/bKcXFl+6pZeFxgc+O4DumDc0r3mM08uTWHnyzRdM5T0ApmAqT0DWYhLLaEGuETEpFn7O\/tH01+j\/PX2cbhk\/gD61stIxc\/7wblrzt6edqRv+jP7yIPov\/32YySsKKk4SK0++HQim8h4AUzCVJyBrMYllFEIkoIy4zxFRIyIsNvgCPP7w1in33+8WvUH3bb6uIKddTKqZ2h6L7cwmtMzigKkZpyixwDQKLbO4YGrGyTQWzhExJZXleH5rQvxeWV9f3+lskCjJYmfPnDmzy\/bbz\/WYQf3fuq2TKRYhLwyYRIfOYhtlFMaICwIgAAIgEJ0AHzWwcePG6A\/G9InEjohI8GYxovZsS9iDDRAAARAAARDIlIBtRw3o8mu1ENFlDuEgAAIgAAIgAALxJpAIIRJ1+268XYLUgQAIgAAIgEDhELBeiKRzoFnhuBc5BQEQAAEQAIF4E7BaiKR710y8XYLUgQAIgAAIgEDhEIAQ8fE1H\/m+Zs0aJ4S3m44ZM6ZwSkQWc3rq1CmaM2cO1dbWgmmGnPl04Pvvv5\/279\/vWMpkh1iGSUnE4+pHDd+azZ\/FixdTTU1NIvIWh0yEXUIah\/TZkgZvOU1KWbVaiLATpKdm3BVm165dxKKksbGRysrKbCmrsUynEiFbt26FuMvQQ96RQPX3+PHj0XmmwVaVzerqaoefEnmPP\/44BHMaPL2PqPLJ36MtzQwol81FixbR8uXLE9UnWS9ElBiZO3duJw+n+4vGfRMvfsFnVmnU06phHzVqFLW1tTlnu2CUSYatsuJ3g7TsGwrHmleYFE7Os5NT\/rH43HPP0bFjxyBEMkTMP5T5\/JAlS5ZQaWlphtbi83gihIgUTm8DhAZJhuy+ffscQ1xxJk+eDCEig7WTFQgROajuSzFHjBghZ7gALTHLdevW0Z133kmrVq2CEMmwDLCoa25uhhDJkGOsH\/cbAeEGvqqqCkPeAp4LW1wsYL5gTWAqQcb17ulDrLmRYcrt59ixYx1jmObOnKl7\/SJbGzduXCJECUZEXGUDQiTzihJmAUJEnq9iylNdPOWFT+YEVDswbNgwMM0AJ08jvPjiiw5DLFbNAOR7j3rLZZLKqXVCxP2rRefakSNHRhoKxNSMjmhm4RAimfHzPg0RIsvTbQ0dZ2ZsuS199NFHaeLEicTTW+CZGc+gp5PC1Tohwg5RN+Pyv6W317qnYrBYVbbyQIjI8cROGTmWfpaSOhefXWqXrXu3l6sQHmVqampyxAk+mRNIyuJVK4WI233uObN0d8oE\/RLC9t3MK4rbAoSIDM8kDcnKEMnMinckFCIvM55+Tyfll7s8GXOLSd62b70QUW70TtlkstgMB5qZV44oMSFEotAKjhv0azMpC9dkKEWz4j0oKpP2I9qbCyM2hIiMn5NaThMjRNxuVqKEz6zAAToyFQBWQAAEQAAEQCAbBBIjRCRHRLIBGjZBAARAAARAAAS6ErBaiHjFh\/TCVRQYEAABEAABEACB7BKwUoioXTNYgZ3dwgHrIAACIAACIJBtAtYJkWyeI5Jt2LAPAiAAAiAAAiDQmYB1QgQOBAEQkCMQtAPH\/YZly5bR008\/TUuXLs3p+Q+mZyQk9UZSOS\/DEgjEmwCESLz9g9SBQE4JxOXyPN6mOH36dJo3b56R+OEDyHbv3o0j2XNaWvAyEJAhACEiwxFWQCARBOIiRKIKi6jCJRHOQiZAICEEIEQS4khkAwQkCPgJEZ76mDVrljM1M3DgQJo8eTLdfffdzhk9+\/fvJ7Vo\/OWXX6a5c+c6yfAerua+loHDw05B9jv4zrs2zG+helTxIsELNkAABDInACGSOUNYAIHEEDAVIpxhdVigOolYiQvvEeksEDZt2pSKrztC3e8UTm+6\/O6CwemdiSmGyEiBEYAQKTCHI7sgEEbAVIiMHz+eampqHFNeAeC+u4VHTubMmUO1tbU0ZsyY1KvDRINXZJjereMeucGlaijnIGAPAQgRe3yFlIJA1gmYCpHZs2enhEWYEPmbv\/kbZyqntbW1S9pHjhzpewVD0GhHXV2dYyPo\/CDcZZT14oEXgEBWCECIZAUrjIKAnQSkhcitt95K999\/Pz3++OOdRkTC6PgJERXfvVbEK0ggROwsc0g1CECIoAyAAAikCEgLETUi4p7K0eEOEyJeQVJdXZ2aIsLUjI4swkEgngQgROLpF6QKBPJCQFqI8DoSFharVq2ipqam1Jkg\/B7ecbNkyRIqLS3tlFfvAWV+a0T8RAcWq+alyOClIJAxAQiRjBHCAAgkh0A2hAjTYTGitvby397tvW6CSni4F7iqaRf3WhPvJZdxOQMlOaUBOQGB3BCAEMkNZ7wFBEAgAoGoZ4LgQLMIcBEVBGJGAEIkZg5BckAABIiiCouowgWMQQAE4kMAQiQ+vkBKQAAEXARw6R2KAwgUBgEIkcLwM3IJAiAAAiAAArEkACESS7cgUSAAAiAAAiBQGAT+f9T9HgNiTa+xAAAAAElFTkSuQmCC","height":263,"width":437}}
%---
%[output:1f037155]
%   data: {"dataType":"text","outputData":{"text":"     <strong>Ki<\/strong>     <strong>PendTs<\/strong>    <strong>ArmTs<\/strong>    <strong>PeakArmDeg<\/strong>    <strong>PeakVoltage<\/strong>    <strong>RMSVoltage<\/strong>\n    <strong>____<\/strong>    <strong>______<\/strong>    <strong>_____<\/strong>    <strong>__________<\/strong>    <strong>___________<\/strong>    <strong>__________<\/strong>\n\n    -0.5    0.227     0.489      10.246        6.5912        0.33742  \n      -2    0.229     0.472      10.255        6.5912        0.33762  \n      -5    0.233     1.316      10.273        6.5912        0.33806  \n     -10    0.239     1.498      10.303        6.5912        0.33895  \n\n","truncated":false}}
%---
%[output:646d833c]
%   data: {"dataType":"image","outputData":{"dataUri":"data:image\/png;base64,iVBORw0KGgoAAAANSUhEUgAAAiIAAAFJCAYAAACmb0YuAAAAAXNSR0IArs4c6QAAIABJREFUeF7tnQt8VdWd7\/8HTpDUF4mCEAIT2wuO422xdmagTK2opdKZC71tByHpHWiIllad9hbkqR2gVUACThmKlmImQCvgdEbbMuNUbAEzlspUrUyvH29RS9QYHrEGASWQkHPvf4d1XNnZj7X3Xme\/zm8rH0j2Wv+11ve\/9l6\/vZ6ZXC6XI1wgAAIgAAIgAAIgEAGBDIRIBNSRJAiAAAiAAAiAgEEAQgQVAQRAAARAAARAIDICECKRoUfCIAACIAACIAACECKoAyAAAiAAAiAAApERgBCJDD0SBgEQAAEQAAEQgBBBHQABEAABEAABEIiMAIRIZOiRMAiAAAiAAAiAAIQI6gAIgAAIgAAIgEBkBCBEIkOPhIMQOHXqFC1cuJB27NiRNzN58mRauXIllZaWBjGdqLiPPPIILVq0yDLPW7dupXHjxhn33n77baqrqzP+3dDQQOXl5aGW8+WXX6ba2lr62Mc+ljgf3XfffbRhwwZLXl7qnPBBW1sbNTY20qhRowriA5Ff2f8FSQhGQUATAQgRTSBhJjwColFrbW3tk2hFRUVBX\/J2peQ8bd68me666y6tQsjNrpMQ4byuWLGCpk2b5luIPPPMM\/TUU0\/RggULAjk4rUKEocyePVuJT6GEiNlHECKBqioiR0AAQiQC6EjSPwG5J0RuAGRxotow+M9F75jcENTU1JCXr2OVtFXsCiEiBIewK34\/ZswY3z0gwoYOnmkQIuYeBlGmwYMH+2asUg+cwuj0UdC8ID4I+CUAIeKXHOJFQsCpQeOGe9u2bb26\/sVX6P79+438mntMxNfjQw89RD\/5yU\/yQz1y42s1DCTuC7Egw+AGiwWA09CRLCCam5vzXf9CzHB+WdyY7YqhFrPgMAsRvi9\/GY8ePbrP0IxVz5JobM09Lcxt7dq1dM899xhJi+Edwea5554zeqIuueSSfDo33ngj3X\/\/\/QaLu+++m77+9a8bQzNXX301ffvb3zbsmIWSHU8ut+z7z372s3TLLbdY+tTsL7PPzffdxJpdD4NVD4e5vsni1Cq8Sl7MTETds\/IR++DRRx816pMsnMy+NpdZ5TmI5IFHokVBAEKkKNycnkKKl7LKV7rTEI54STuN\/9sJCkGTG\/8\/+qM\/shQMPJxhNa9ACAanIRUnu16EiCx2Jk6c2EuI\/OEPfzDmbJiHt0Sj\/fzzz\/eae+JViAjhx6y4MWbR8NWvfrVPeuI+z+1paWmxzJNoNO3yLNvgf5sFoCxAKysrLe87iRE7ISLqoojL6fA8HLnsct5YdPB9MUdEJS9Wwoxtcv2vqqrq4yMrIWJnQxZobs+Bud6l542CksSBAIRIHLyAPCgT8NIVLV6u8lepiC9+9w\/\/8A+GYBA\/yw0ZC4IpU6YYDZf44reaYOhlCMX8NSs3gCK\/5t4WpyEfu6EZLofM6tZbb7UUIk6TR82srSa82vWIcGMs99LIolCIQLn3wGpipbkHgcskxJMIbxYDBw4cMIShzFVmJISjVZ2w6lWSe5bsKqlZXMoi2apXSggRFlbmIT05r6Lu8YRsu7k+Tz75pCFG7NKUe+aswojfmZ8V83PA84xwgUChCECIFIos7BaEgKoQMTeQQkCYGzfRjS03QubG3a4LXNh0EiLmuGYhIjcO5t4eLwLHqhF1EiK8ssht1VEQIWJeGWI3pCYaQDn\/dsNpQojIczLM4kg0zHaiwqknyq6Xza63wG6Yz6ric35Er5RgY+51kuNxXszi0Wqlk9Xz4DYkx+mY57ds3LjREOROz0FBHmgYBQGcvos6kDQCThME5Tki4ovO3JNhJ0TkL3K3CaCCmVPPhbk739xgWKWhW4jIjbx5aEY0albzX8zzREQ5neZEiMZVniMiLxNWESLXXHNNryW+5qEMIUTkXpwwhYi5F4bzIzfcTsMbSREiKs9B0t4ZyG\/8CaBHJP4+Qg4lAnarZuSvaLvuZu4FsBua8fICNoshMXdBNJBiroP85W4edlERIiorTexEk938BUZpt4+IWSyZhZHVUIoII3oH3IQIz0mxG5oR82pE4y7Kz3nmuQ8qQsRpaIbrxXXXXed5hZPVHBF53oWdcDM\/uGYhZzU0I8eR67p5aMY8vKNraMbLc4AXEwjoIgAhoosk7IRGQHUfES+TVe1ewKInwTwBkQsrXv7mdL73ve\/Rgw8+2GfSohzHixARE0qt5lE4DTXIX+zmngPRYFs5zerLn4UGl4lXF8mbyIn4XoSIOU0xX+OnP\/2p5eZswraKELEachLpuU0+ttsAzG6yqvi922RVMxu3yaqcXysfyNysVleJdMyrZrxMVoUQCe01hoQkAhAiqA6JJKC6s6rq8l2nF7BbWub75lUv3FCtXr2a7rzzToM190hYzWUw90BY2TVPGrQTIub5C1YTTa2EmtNcDWYklgELYfbNb36TXnjhhfxkXrceEfPyXXnSqFV5mRdPxuR8mYduWHQ4TaCVBZPsX6fhKKuHwW35LrMwD19ZLRdXWb4rixCRF7OQsFoSLNLjcoqeJT\/LdyFEEvk6THymIUQS70IUAARAIAkECrWzahLKjjyCgBMBCBHUDxAAARAoMAG558ptA7UCZwXmQSB2BCBEYucSZAgEQCBtBOQVNTiMLm3eRXmCEoAQCUoQ8UEABEAABEAABHwTgBBxQMfLMHGBAAiAAAiAQJwI8PEAabogRGy8ySJk3rx5tG\/fvkT4e9Wow3TNRafyef3Uc5cnIt\/IJAiAAAiAgDcCY8eOpfr6ekqLIIEQsfG\/WDLHzh4+fLi3WhJB6CFrPt4r1aNzfxVBLuyTZEHHp7cmhWes4NlkBkz1ewlMwVQ\/Ab0WRR1tamqCENGLNn7WhBBJgrO72prp9dt6ekCyg6uIf75wwpdo8O09u1HG4UoSzzjwUskDmKpQ8hYGTL3xUgkNpiqU1MOkkWfiekTcjk\/XdUpkkpwtC5HK+heoZd7VRq3+4I9y6rW7wCGTxLPAKLSZB1NtKPOGwBRM9RPQazGNdTQRQkTeHdPuVE12tRAp5l0lraqBLGisbCbJ2a1Lr6eOF\/cYvSEVy3bne0dGPnDQ+F0crubmZtq0aRPdfffdlM1m45ClxOcBTPW7EEzBVD8BvRaT1Dapljz2QoRFyLJly2jJkiVkdQy2VUFFHJ6TYHXx1tbz58+nVatWGbfFv8Wx7vy7JDmbh2W4V6Tkz75AI+b\/M\/1+asYoV5yESEdHBx06dIhGjBgBIaL6dLqEA1NNICUzYAqm+gnotZiktkm15LEXIqoF8RKOe0P27t1LK1euJD6vgjcbqqqqInlYJ0nONgsPIUwuvL6WBt\/2j17QFCwsXvD60YIpmOon4G7R67YGXV1dxkfIsGHD8BFigdfrypcktU3utaknRFEKERYefC1YsMD42\/yz6BFZevuX6CtfvpWGVY4gOnuWhlZUMDLq6uo0HqizXZ3UP1tCF5zXnwaW9DPu5c52UqZ\/ybm\/eQgiQ7nuLjrZSfTeqdPUL1tC3F+Ry+Uok8nQ2a4z1C87gHLd3ZTplyH+7wNZog8MHNDLBhHP98hQrusMZbIlbIDa3u00wp+9b0JPD8i2TuPvP2z4Mr27p5GorNLoFYnDhUZTvxfAFEz1E3C2ePjw4URtaxA2Hz\/p8VJcnh7gJEiYu7hYCNbU1FASFlKo8ihaISL3gHAPCY8NC2EihIh5Sawq1EjClVVSZlFTT9Jvt1Bu5Sd7lOaq30eSHXOip0+fJj7+fOjQofgq0uQRMNUEUjIDps5M+ZTfOXPmYBm+pqonluI+\/PDDxrvR7tq8eTNt2bKl120IEU1O8GrGfKS7XXxxJLfdffNQjJ0Q6V5xLVUOT8YOdmWzN1LJFZ8witx5tJna5l5p\/HvwmpeoZEj0E1b56PUjR44Yqh+TVb3WfOvwYKqHo2wFTJ2Z8rDArFmzUvU1rr8WqVsUwyw7d+507RERvSLYR0Sdb8FCsmjYvn07NTQ05CevCoEyffp0mjJlCi1cuJB45YzcwyFnSHVoJsndX3GbsIphBP2PBJiCqX4C7kIkye\/FsHm5pednvoefOG75iPp+ooZmhOBggTFu3Lhe7Ng5LDBYoBw4cMD492OPPWbJ19wDkvTJqlaFFEKkc9E+uuKaP4+6nhEaTf0uAFMw1U8AQkQmYNcLL3rd7e6rnrDsR1T4iRN2PfGaXlEKkbQt37Vyen7lTEx2WEWj6fXRdA8Ppu6MvIYAUwgRKyEif\/zy8B33uldXV9Po0aOprq7O6H0XH8fcvtTW1tLq1av7fDCb6foRFX7ieH0Owg6fKCHCcNyGZngJrliea7ePiLCzaNEig3fSNzSzqjRH1s\/qWTkTkx1W8YLX\/2iDKZjqJwAh4iZE+L7oRZ84cWIfISLaF3mLCDuqfkSFnzhh1xOv6SVOiHABhSPkwoquMBYh69ato8bGRpI3KPMKJunOlrd9j8NW72g0vdZA9\/Bg6s7IawgwhRBxEyLyFAGrHhGOz70iy5cvpzVr1jhuxOmnnfETx+tzEHb4RAqRMCAl3dmyEInDDqt4weuvtWAKpvoJ+BMiV9+jftr3C3f3PincKsWo7P30to\/SyPKB+SzZzQERveh28xYhRLzVTAgRG15JFyJcrDitnEGj6e3BVAkNpiqUvIUBU39CpHzObmXQb99\/vWvYqOyxSLISIlYLJLgQdkJEXjzhdDSJn3bGTxxX4BEHSKQQkQ+s4yGZ1157rdeW7TqYpsHZQogM+\/v\/S6WVV+jA4tsGXvC+0dlGBFMw1U\/AnxC5fdtLyllZX92zx5HTFZW9BTddrkWImI8RsSurn3bGTxw33lHfT5wQ4UlCra2txkF1d9xxhzFbecyYMa57h3gFnQZnx2nlDBpNrzXQPTyYujPyGgJM\/QkRr5yTEt5pywi7HhE\/q2b+ZdqH6LLzuqjraLOBhofW3a4Bf\/+G4yZobvHjdD9RQsRpkpBqV5gq\/DQIkbb1tXRizybKDq6K\/MwZvOBVa556ODBVZ6UaEkwhRGQCqkKEt76XL6\/7iPzww2\/Q0AFdqtXUCAch4gmXvsAQIt5Ydh49SG\/c\/kEjUtQrZ\/CC9+Y7ldBgqkLJWxgwhRDxVmOChRYfvKJHpGTYKCq57EN0\/p\/\/TyqpGG0cdGq+0vCRbC5TonpEOPNi7E0emhFLqHiLd95HRMeVBmfHaeUMXvA6amVvG2AKpvoJQIiEydRPO+MnTphl8pNW4oQIF9JqHxGrTcn8ABFx0uDsOO0lgkYzSG20jgumYKqfAIRImEz9tDN+4oRZJj9pJVKI+Cmo1zhpcXZ+5czSXVR6lfuyOa+cVMOj0VQlpR4OTNVZqYYEUwgR1bqiI5yfdsZPHB15LaQNCBEbumlxdlxWzuAFr\/8xBlMw1U\/AZLG7m07+chud+u0viOecPff7w\/T1p09TU1NTalZsFJyhQwJ+2hk\/caIso0rasRcidjvbWRWOl\/Hy6btOG8ioQOEwaXF22\/dupRO\/eCjylTNoNFVrnno4MFVnpRqyGJh2n3yb3vm3tXTqpSYDCy8ZVVkuymH3nxhIcw8MgxBRrVAu4fy0M37iaMpuwczEXoiYS+506J3d7nd+6KXF2ade3EOHlvYMyUS5cqYYXvB+6lmQOGAahJ513KQyzZ3tpBNPfp9OPvPPnsWFG0Ve\/s9XdkgV\/bbzEvrqtueLRojYfQjPnj3b2MOK78+dO5cWL15snG3G+1xt2LChF1IR1oqzn3bGTxw3H0d9P1FCxGlNN\/YRsa5KcVk5k9QXfNQPqFP6YKrfO3Fj2v3ecTr245XUceBXnnounMjIwqJkSBWVfmQiXfAX1USZvktFzXbS2Ag6sbJqc06dOmVsoFldXU28YtMsRNgeixS+RNiKior87+T0\/PD0E0f\/k6LXIoSIDc80OTsOZ87E7QWv9zGKxhqY6uceGtNcjt55fC29++ufGIXoeHFP4MKwwOBeC5YT51\/7RbroxjrLfSiCJJSm96IKB7uPX+75qKqqookTJzoKEU6Dd1rl7SZWrVrV50R4Pzz9xFEpa5RhEiVEGJTT0Az2EbGuSkKInHfXf9Dwqz8RSX0L7QUfSemiSRRM9XPXwTR3+l1q\/9G3qOOV\/wzciyH3XgyouIIu+szXaMCIP9FfcEWLdo0g7+Kchqvs5iXGfDpxWQkR88aaTj0icq8I96CMGzeuFyY\/osJPnLj7JnFChIFa7SOiuqWuqkPS5Ow4rJzR8YJX9V2xhANT\/Z52Zdp9ltofXU6n\/s8uLSKDezB4J80LJ8ykgVdeq79Ami3avRfFx47m5EI3N\/KBg5ZCxLyFu9i3ymqOCGdaDM1AiKi5MJFCRK1owUKlSYi0bllMHTtWGECimrDq+oIP5q6ijA2m+t1+\/Ld76K2HF9PAgef5Hi6RezHOq7qaymtWUGbAQP2ZjcCi3XuRP3bScFUs2+3aIyKXU0WIuM1trKmp8TT5N01tk2AJIWLz9KTJ2XGYsIpGU\/9rGkzVmfIzwALh1As\/o\/Yf32dE9DsvQ8zFSJvIUKGZpveiSnlVDr1zG5rBHBF30rEXIlwRli1bRkuWLFHeH0TEWbt2rSsBMenIfEZNmh44CBHXapDIABAifd12+uDz9PbmOylHOX9Co6zSMDqw4r9R+bRvJWK4JMzKm6b3ogq3oEIEq2ZUKBPFXohwMeS13E5zQXgi66JFi4iXSjU2NvaZoWxGItZ8W51Tk7YHLuqVM2g01R5IL6GKlWn7I39Hp176D19zNMSwSemYiVR+8zLqXzasF\/JiZapa79L2XnQrtx8hgn1E3Kj2vZ8IISJn22rDGHFf9eA7UbkGDRpkRJ00aVKfU3vT9sBFPWEVL3jvD6dbjLQyzXV20FsNX6POwy977tXIC42rJlDZ1L+j7BBvcxfSytStLqneT9t7UbXchQrnh6efOIXKvy67iRMiOgrOQqS9vd3oOeGNacaPH28rRLgHprKyp7t26NChOpKPxEb7hlvpxJ5NRtojt3WGnge84PUjTzLTXNcZOrbp69R5+BXPYoPKKo39Ms7\/88\/RxX\/5Na1gk8xUKwgbY88++yx5nVwZRr6SmoYQFbt27XI8u+fw4cP5Ira0tKTOB0UpRIRHxfidkxCRK\/iMGTNo5syZyazz7S2UW\/FJI++ZRU3EL\/Mwr9OnT1NbW5sh5rLZbJhJpzatJDDN\/Ww1UfNzRL\/fp+4HUTfLhlPmc98iumyUetyAIZPANGARA0XnZaxz5szxtMojUIIpjyyEyMMPP+z4obt582basmVLLxppOngQQsSlR6S+vp6GDx+e7xFJaq9I59Fmapt7pVGOwWteIt7aOcyLRd+RI0cM1Q8hood8HJhyveo+3kZ\/+ME8ovY3idpblAonL3G9+JYN1P\/SkUrxCh0oDkwLXcYg9rnhnDVrFsk9xUHsFXtc0buxc+dO1x4R0Suyb98+4oUYECIJqj28dKq2tpZaW1uNXMuTXVV6RNLk7CgnrKLLW\/9DEzbTd\/71O\/Tusz\/xNJQilrqWfX6xcaZJ3K+wmcadhzl\/3HDOmzePuDHEpYfA2LFjadu2bcrGMEdEGVUyAhabEIlywipe8PqfiUIw5aXex5940NieXHWfDdG7cf7Yz9ElM+\/XX9AQLRaCaYjZDyUpFiP8R\/VipseOHaNLL70UvaEW0LiXWMxDVGEKIaJCqcBhzD0ccnJjxoyhhoYG5f1Gik2IvL11MR17LJodVvGC1\/9gBGUqlsF6ERw8SbTsc4uJl7+m8QrKNI1MgpYJTIMS7B0fQkQvT8\/W3DaH8Wqw2ISIvLFZ2Fu942XktXa6h1dlevLpbXT859\/31MPBgmPI3\/6AspeEO6nZvdSFDaHKtLC5SJd1MNXrTwgRvTw9W3PbXMazQYcIaXR2lDus4mWks3b22DIz5SWxh+65SXmjLzF\/49JZ66hf6QW9ztjQn9tkWEQ91e8nMNXLNI1tU6JWzYgeDKvjlPW6+v0TftM0WZUZiQmrZdO\/TWVfuFs3Nlt7eBnpRX38Z9+lk8\/8i1IvR37C6BfuptIP36g3Iymzhnqq36FgqpcphIhenr6ssRN4d1Uvc0H8JJRGZzOHtvW1+Y3NwhyewcvITy3sidP2YB11Hvm9q+h4f9Lo5+niv\/xb9HD4QI566gOaSxQw1cs0jW1TonpE2J06J6s6VY80OpvLG9XwDF5GCi+jXDe1LrvRVXCwJUN0lFfS2an1NOKqP8VqBAW8KkFQT1UoeQsDpt54uYVOY9uUKCHiNLnUzXle76fR2RAiXmtBYcKzGOxfXkmHvj1RWXTwkMrgrz7UK0N4wev3D5iCqX4Cei2msW1KlBDBZFU9FVrMEzn7qW\/QqNnh7PtQzC94Fh5H19cqi44Lrq2hiz51q+vQSjEz1fMk9LUCpvrJgqlephAienl6tobJqp6RWUY4un4WndzTaNwLa55IMb2M3vr+V+i9F54whsHsLjGf46KbvkoXjL\/ZVXRY2SkmpnpqvrsVMHVn5DUEmHol5hweQkQvT1\/WeI7I8uXLac2aNcobl\/lJKI3OFhyimCeSxpcRczz14h46sWeza28HC48LJ8ygC6+v9SU6IET8PMXe46SxnnqnoDcGmOrlmca2KZFDM3wCpNXldWdVp+qRRmfL5Q373Jk0vIxUh1hYdJR+5FNU9oW7tIkOCBG9L3M7a2mop+GQUk8FTNVZqYRMY9uUKCGi4iRdYdLobJlN2OfOJO1lxKLj5N4f0Xu\/edyxt0Ps0VGx5BfU9dbrBRUe5rqdNKa6ns1C2gFT\/XTBVC\/TNLZNiRIimCOir0Kfbt5Pb8672jAYxjyRuL+MvPR2lNcsp4FXfDxU0YEeEX1138lS3OtpOBT0pgKmenlCiOjl6dkaVs14RmYbIex5InF6GXHZM6UX0pHVf63W27F0tz7wGi3FianGYkVqCkz14wdTvUwhRPTy9GXtkUceob1799LKlSuptLTUlw2VSGl0trncYnim\/SPT6GPf3K6CxXeYKF9GLDw6fvcr14PfeJjl4r\/6Ol38V\/\/bdznDjBgl0zDLGWZaYKqfNpjqZZrGtilRQzOiRwSTVfVU7NMHf0Nvzr8mlOGZsF9Gxx5bSe\/tf8K2x0Msn61c\/QJ1v9se+TCLH4+GzdRPHpMWB0z1ewxM9TKFENHLM9bW0uhsK+Bi9Uyh54kU+mXU\/s\/fplP\/Z5ej8OCj7StiOszi52EoNFM\/eUp6HDDV70Ew1cs0jW1TonpE3Nz56quvUllZmZb9RdLobCt+rUuvzzfehRQjul9GJ36+kU48vdVReJReNYHKbl6SyN4Ot7rO93UzVUkz7WHAVL+HwVQv0zS2TYkXImIlzY4dOwj7iPir8GH0igR9GZ1peYneeug2Z+FhcR6LPyLJiBWUaTJKGW4uwVQ\/bzDVyxRCRC\/PQNZ40uqiRYvyNmbPnk0LFiwIZFOOnEZn28ERk1YHXjWhYEMXXl9Gbstpxf4dQ25vTG2Ph1tl9srUzR7uo5epEHUA9VQv1TS2TYnqEbGarOpHgJjtTJ48uc8qnDQ62+lxKHSviMrL6PSrz9IffjDPstdDTC4d+cBBvU91gq2pME1w8SLJOpjqxw6mepmmsW1KhBCRez8qKiqosbGRRo0aRffdd5\/hYS89IWIoZ\/z48TRt2jQSP7Nd2U4ana0iRLjBL0Rjb\/Uy4l6P4088QMd+Um+ZNc7L4Nsbied64OpLAC94\/bUCTMFUPwG9FtPYNsVeiDhtYuZHiFhVCau9SdLobLfHoZC9IuIFP+y8s3RyR72xp4f5ym+XnqKVLW7Mg9xHoxmEnnVcMAVT\/QT0Wkxj2xR7IcIu5BN3a2trqbW11fDo1q1bady4cb56RCBE7B+KQq2g4Z6PY\/\/6HTr++FpL8XH+n02hi\/\/HN4p2roff1xQaTb\/k7OOBKZjqJ6DXIoSIXp6+rHEvyIYNG\/Jx\/cwRkRMWPS7Tp083hmrEJZzNoqeystL49dChQ33lOUmRXq8uMbLLvRMV\/\/ByoKyfem4Hta3+fF8bZZV00ae\/QheMn0a8twcufwTQaPrj5hQLTMFUP4HgFg8fPpw30tLSQjU1NdTU1JRvm4KnEK2FRPSIWCEy95L4ESRifgjbN28ZL4SInPaMGTNo5syZ0XoshNRz8z\/Yk0pZJWUWNXlL8cgrlPvHWUTtLb3iHT6TpV8ev5g+Me97NPTKj3mzidCWBN5880169NFHaerUqUUhksOoBmCqnzKYBme6efNm2rJlSy9DECLBuWq1ICazWu0jYjes4yRCOHNCiNTX19Pw4cON\/HKPSDH0itT\/\/A364ubReR+V\/uUcKqu+19Zn7Y8up1OPfbvPfe5V4YmmAycvoOd+f5hmzZpFO3fuTI2K11qJfRjjOgqmPsA5RAFTvTzFuxT1NBhX7hERvSL79u2jtWvXokckGNLoY9utlJFzlsZxOC\/k7\/rxK1T38ChLccG\/5HkfVpfd\/h7FztMLe9WwYKpKSj0cmKqzUg0Jpqqk1MKlkWdih2bUXGYdiueZ8MRXpxN8reaIBEkzqXG\/9a01tLD9O47Z52GX0qtuoLKp3+w14fStk52085X36PUT\/ei1tzuIlXzF6DGGrdff7uhl87\/m9BU95kT\/41CWbt\/2khJKFXsfuV99DoyKvYdf7KT7nrAWaOZMq9jTnb+484tD\/sT4uzw3TPguDvlzqvxxzZ9g+ld3bSF+RlQuPB99KZn9y4zE\/EUVpnEOU3RCxO4EX\/OwDj888+bNMxrPYr9O\/sVc6hr8JwaGT7+3i9r7DaLfNT1C\/d57yxHNsf\/ZoIxu0I\/rXMOeGfkX9N41s1zDcQAVe7rz1\/HHn6WOP54S2\/zFnR\/yZ191VOpz3Pnh+dDr37fvv17pXZOEQEUnRLw4hcUI\/8EFAiAAAiAAAnEhwD0haekNYaYQInGpWcgHCIAACIAACBQhAQiRInQ6igwCIAACIAACcSEAIRIXTyAfIAACIAACIFCEBCBEitAL6ryIAAAgAElEQVTpKDIIgAAIgAAIxIUAhIiFJ+Rt5MW5NnFxWBLzoWMX3CSWO6w881JzrrMNDQ1UXl4eVrKpS0c+5Xvy5MmOy\/tTV\/gCFUh+l\/rZ\/bpA2UqkWWZZVVXV6ygSeRWo1YaeSSkohIjJU\/JL\/cCBA3jBB6zJ5tOT7c72CZhM0UYXPBkAhIj\/asDP\/Z133kmNjY00atQobQdq+s9R8mPKp5rzJpJ1dXVkPtMr+aUMpwRC0K1YsaKXEJFPoNd1Gn04JeqdCoSIibrsTLEDa3V1tXHaLy49BJL8wOghoM8Kv+wff\/xxOn78OIRIAKxWX5sBzCEqUR8xh+fee7UQHxqDBg0yIk+aNCkvRMwfedzzvHz5clqzZk3iekYhRKS6IYTH+PHjDWebf\/ZejRDDigBeSHrqBb94+DCsG264gdatWwch4hOr+YXu0wyimQhY9YgsWLAAH3UeagrXzfb2dqqoqKCFCxeSaJvYBD\/\/8+fPp1WrVhm9eOafPSQTeVAIEQshIveA4EtJbx0V80VWr16NF1JAtFw3r7vuOsMK5oj4h8kv+7lz5xqnGPMXJR\/\/gDki\/nnKMcVRGdyQimEvPZaLy4rVR7G5B0TU48WLFxvCJEkXhAiESGj1VXx58jAXfxnh8k+AX\/BPPfWUwRGTVf1z5JiiXo4cOdKYoMoXf31y44l66p+tfKaXYCp\/0fu3XHwxIURC8Lk8W92cnHlyTiGzg6GZwtGFCNHHluvpvffeSzNnzjS+fCBEgrG1GpoBUzANRkBvbDshgqGZgJzlZUdOYkOIlLC69uShGExWDejkc9GxUkYPR2HFvBxa\/D6sZ0RvaaK3ZvWcsxDZtm0blvD6dA\/EnU9wNtGshIh5KAaTVT0yZ4DLli2jJUuWKM\/uFXHWrl3rMTVvwbF81xsvt9DiAUI3txsp\/\/fx9e6fnYgpT6zEMEJwnmzBamgG7wF\/bO0WTmD5rj+eiYiFDc30ucnu6x2TAfUxhhDRw1IeIsbmW8GZisZzx44dhjEw9c\/UTohgQzP\/TBETBEAABEAABEAABAwCka+akRWdk0+gplFjQQAEQAAEQCB9BCIXIoyUu0S3b9\/ea0MmeYLjlClTsJwufXUPJQIBEAABEACB+PSIWO24ZzVx9LHHHoPbQAAEQAAEQAAEUkIg8h4Rp+2VIURSUstQDBAAARAAARCwIRC5EFEZmuFzX8TyukIv30VNAQEQAAEQAAEQCI9ALIQIF1ecSSAXfevWrcZ5JCxC+FAvnFUQXsVASiAAAiAAAiAQBoHYCJEwCos0QAAEQAAEQAAE4kUgVUJE3pBI9YwanK4brwqJ3IAACIAACBQXgdgIEVlE8JDMa6+9Rnv37lU+64F38BQHALEL5cOA7FwqdlBVFS3FVTVQWhAAARAAARAoPIFYCBFxJgGLhzvuuMM4envMmDGe9g6Rz4ooLS01zjmoqqoinuhqvsRKnUGDBhm3Jk2aZBmu8PiRAgiAAAiAAAgUN4HIhYi8fHf06NFUV1dnCBGepOrlDA358B92qfln2c2cZnt7O\/EBTAsXLqTx48dbCpGWlpbirh0oPQiAAAiAQOwIVFZWxi5PQTKUKiEi94BwD0lzc7Mhauwuu4OEODyLkHnz5tG+ffuC8I1l3O4PXEq7rvy1Zd4+9dzlscwzMgUCIAACINBDYOzYsVRfX09pESSRCxGGKoZV5KEZ0Tsyffp0pWET81BMUCFitZz4pptuIv6T9OsjD3\/OKEJrdihNGbaVhpx9ix5vvTlfrP\/6ov7da1944QXasmWLMXdn6NChSUcYi\/yDqX43gCmY6icQ3OITTzxB\/Ee+mpqaIESCo+1twarh9zKJ1MvQjEjZqUdE5IdV5\/Dhw40o3IAmvRE98fONdGLz14zyVPzgVN4JzzSfpJHfHJz\/Wb6nw9fMc9asWbRz587UPDw6uASxAaZB6FnHBVMw1U8guMXDhw8T\/+GLe+l5Y08IkeBctVsw94CoLMtVESJpcjZD\/\/3UjMH+zYpr6dq1TX38IO5nB1fRyAcOavOTEHZp46kNkA9DYOoDmksUMAVT\/QT0WkxjHY3F0IwON\/lZvlvMQuSDP8rZYhdi5AMf\/QwNXfy4DvcY83U2bdpEd999N2WzWS02i90ImOqvAWAKpvoJ6LUIIaKJp1gps3\/\/fleLvIy3oaGBysvLXcPabWgmBEd1dbWxGkdcxSZEWpdeTx0v7iG33o6TT2+jo2trDExDF\/yUPvCnk13ZuwXo6OigQ4cO0YgRIyBE3GAp3gdTRVAegoGpB1iKQcFUEZRiMAgRRVBeg7GA2L59ey\/B4XQqr1f7fsKn0dmip+O9D3+O\/vvfPeqI5fCK\/0HvPf9vRhin3hNVtngZqZJSDwem6qxUQ4KpOymv2xp0dXUZHyHDhg3DR4gFXq8rX9LYNkU+NOMkOLzsI+L++HgLkUZnCyGiKixEeB1iBC94b\/VPJTSYqlDyFgZMnXmleVsDbzVFX2ivS3HT2DZBiNjUp7Q5u6utmV6\/rWePEFUhwmF1iRG84PW9uIQlMAVT\/QScLVqtJgw7D2lKz88KmLS1TezPyIUIZ8JpaEZ1HxHdlTNtzj5y\/8307q9+5Do\/xMyxfM5uevaNG4xfu80tcfIBGk3dNZQITMFUPwE1IYLVb3rI+2ln\/MTRk9vCWYmFEOHiWe0jwoffyZNLC4ehr+W0OVtMVB141QSqWLrbE0odYgSNpifkSoHBVAmTp0BgCiHiqcIEDOynnfETJ2A2Cx49NkKk4CX1mEDanC2GWC7f3kmZ\/t6XzwYVI3jBe6yACsHBVAGSxyBgCiEiE7Bb4Tl79mzj+BC7+6of0X7aGT9xPD4GoQeHELFBnjZne52oaoXlkjm76Ndv3Ji\/5WWuCV7w+p9tMAVT\/QQgRKyEiDiIle\/J20GYD2rl+7ynVW1tLa1evdq1R99PO+MnTtj1xGt6kQgRVpHLli2jJUuWKO0PwoUScXhrWx2X3Z4jwnaanO13oqoVZ7lnhO+P+O6rVHLZB11dgkbTFZHnAGDqGZlrBDCFEHETInxf7Nw9ceLEXifGi7ji\/LSVK1dSaWmpLVQ\/7YyfOK4VP+IAkQgRISzq6uqINzVz6sYSgqGiooIaGxtp1KhRgZGp7MKaJmd3Hj1Ib9zeIxa89GLYgb76nl\/Ro\/vH52+rTGLFCz5wte1jAEzBVD8BCBE3ISJvOWHVI8LxuY1Zvnw5rVmzxvFj20874ydO2PXEa3qRCRE5o6wuN2zYYJl3LwffqRberFatzqVJk7NVd1RV5cfhFj72Mv33R\/8Xje\/4TyVBgkbTC121sGCqxslLKDD1J0T440T1euHuj7sGjcreT2\/7KI0sH5jPn90cENEu2e2DBSHi6uJeAWIhRLxlOXholZN60yhE\/KyYcaN93xMHaepDfYdmjF6S775C1K+\/YQIveDeS3u+DqXdmbjHA1J8Q4SFb1evt+693DRqVPRZJVkJEniMiZ95OiKhuxumnnfETxxV4xAGKVohUVVXRtGnTDPzmk3v5d+zs7hXXUuXwyohdpJZ82eyNVHrVBMvAr1eXGL8\/++VtdPn1f61m0GOorqPNdPSeicTzUWyvskpji+fskCp6PVtJx\/oPoouGDKN3+l1MZ\/oNpFyum\/qd7aRPXl5KufeOUe5MB+VOv0u5994x7tGZDuo6epBy1HNg3xtvdyjlcoT0hWMXQdUWx4\/K3rCunmPA5Yu3z8YhgkrVQDkQmNqj2n9yIH396dN9jqC\/fdtLynzXV1\/pGjYqewtuulyLEPE6R+SRG\/rTZQO6XLmIAC1vttDI9QfJ6\/bwygmEHBBCxEGIDFnj3oUYsr\/sk\/vTL1Dm5nrL+7n5PT0WmUVNRGUhCKvTJynXeCvR7\/fFBg8yAgIgEJzA\/hMDae6BYX2ESHDL8bTgduaZ1X0\/q2Z++OE3aKgHIcK0Bvz9GxAi8aw2arlSHZp5fNFUqp76eRrwgYso091Juf4llOHv8a4uymRLKHO2k3LZAVSSydH5pQOIuruJus4QlQwg6uqkTHaA8SWfO9tFXZSl9051GOGp+6yxl0euu9v4k+HhC+N3\/Y2fS3Jn6PwLzu+xlT2PiHsDjDDdRGf5dz1pvXOaqPO\/\/p2yr\/3a2PV0yP19v0o6jzZT29yeL5DBa16ikiFVapA0h9p74CiV\/mI1\/dE7v81b5l4Urxf3pui6MkRG30qmx6sms+\/f7QllSDkjRiaToVyu53cirvhdJtOPKMfWeiwbcc\/9jnj\/lrP81SP97pw9jpMP1y9j2JB\/138Ib8+f462QKZdhu0RdXWep49QpuuDCi4ioO59HLo1hi\/\/mOtOvJ0\/532X6GfWsVz6MPHa\/X9fy+ek26qVhJ5\/v9+tjpuQ8ynWd6bF3Lp1u6kf9OKxRb6W0jTK9b4\/rvdHTxXE5Df53pufvHOfnXJr878y5exye\/53j5+Hc7\/pl2Cfn4vH9fly+XM\/f5+x3n7tvPEfy8yT+fc5WV+dpOn3qPbrwoouNWiHCi+fUSL9ffzp79uz7z6RsQzyn0u\/6Z7Pn\/HAuj+KZl8Kc7eoi6pftKfu5PBp8mIHJftbwaxdR\/xLjvWHUK4P\/ubJ1n6Uu6l3OfgPOo+7OM0Q5zve58Of+nc1w3J608za4fIbdnr+5ruW6z9LzzW30t\/\/0GwiRc0+brn1EHv3ap2nwBQOpZMB51D\/XRbnuLsqwf43241x7we1Nvyy9\/vrrtHN3E\/3ND56HENHVGERhxzwUk+TJqod2baVTD37RwGi1IkZeujvygYOGYIniwti7fupgCqb6CThbTOP8hLAZyun54eknTpRlVEk7FkMzoiurtbW1T57HjBlDDQ0NyvuNqBQ6Tct3T+zZRG3ra22FyKkX99ChpT2Tw3Qs3VXhaxUGjaZfcvbxwBRM9ROAEAmTqR9R4SdOmGXyk1bkQkTsUsf7hPDM5LCutGxoJgsNqx6Po\/ub6OQ91wU6sE6HT9Bo6qDY2waYgql+AhAiYTL1Iyr8xAmzTH7SilyIuE0G8lMoHXGS4my5R8RKiBRiDxE\/fNFo+qHmHAdMwVQ\/AQiRMJn6aWf8xAmzTH7SilyIyPv2R3XSrhW4pDjbrUckyKm7fiqUXRw0mjpp9tgCUzDVTwBCJEymftoZP3HCLJOftCIXIpxp1c1f\/BTQb5ykOFsWIsOW7u6zl8jrt11u7O3R79PfoKpb7\/eLI3A8NJqBEfYxAKZgqp8AhEiYTP20M37ihFkmP2nFQoiEPVlVBVRSnO0mRMSpu4Nvb6QLJ3xJpegFCYNGUz9WMAVT\/QQgRGQCdstzZ8+ebcxp5Ptz586lxYsXG+egWR1XIsJakfXTzviJE3Y98Zpe5EJEDM2MHz8+v9Op10IUInxSnC0LESuxIYSIVW9JIbjZ2USjqZ82mIKpfgIQIlZCRN7iXZ5OwIfemYUIxxcLL9wWY\/hpZ\/zECbueeE0vciGCyapeXdY7vLxPiJMQiXIPEc4xGs1gfraKDaZgqp8AhIibEOH7Yu+piRMnOgoRDitvF2E+Pd6PqPATJ+x64jW9yIUIJqt6dZm6EInLZmYQIsF8jF6mwvCDuPPO1a4RFHsZebcYrxhlNy\/ptemj1Yey\/Du3HhEunVMb50dU+IkTL8p9cxO5EBGKcfny5bRmzZpAG5e57Q1i5QyrXVU5XJKcbTcPBEIk7o9fsPyhRyQYPwgR7\/zs3oviHeTdYrximHuO7eaIrFixwphKYDVHhEsk74kFIeLu48iFiJ2jRdZVd1ZV2S3VjENMLBKVSr6fRCFSNnUJld28NF+MzqMH6Y3bew68i3JXVfSIuD+IfkJAiPih5hwHTJ352L0XeXVeGq6KZbtde0TkcqoIEafpB37aGT9x4u6byIWILkDmY5ftejo4PVExBg0aZCQ\/adKkPhNlk+Rs8TViFiJvPXQ7HX\/igch3VYUQ0VXLe9tBo6mfK5j6EyL6PREPi25zGFWECOaIuPsyNUJE5URdgYMrT3t7O\/G28gsXLiSrFTtpECJx2VUVQsT9QfQTAo2mH2roEQlCLUnvxSDllNuKuro6Y6jFasNNNyGCVTNqXkiVEKmqqsr3bJhP2LXC4bR0WDxwW7duzR+1PHToUDWqIYdq\/dooY9Oy8z\/zNbpkxpp86kfvmUgdL+6h7BWfoIqlu0POFb7eCw0cQkQ\/YTB1Zvrss89STU0NNTU1peYIeqcS++kR2bBhQy+TKvuI7Nq1y5Hn4cOH8zZbWlpS54PIhYiuOSLmoRhdQkSuUTNmzKCZM2fqf\/sFtJhb8Umi9haiP\/1ryty8Km\/t\/d9\/gTI31wdMJVj006dPU1tbG7GYy2azwYwhtkEATPVXBDB1Zrp\/\/36aM2dO0QgR\/TWst0Xxwfvwww8b70a7a\/PmzbRly5Zet9MkBiMXInbgzV1ecjh5dYyYzLpx40YjiJitbB6qsUpHpUekvr6ehg8fbkTnihLHXpGjc640ekRKP\/FFKpv9UL6orX9Tavz7A1\/ZQoP+YmqhnylH+8z6yJEjhuqHENHjCjDVw1G2AqbOTLnhnDVrFoSIpqonhMjOnTtde0REr8i+ffto7dq1qfJBbIUI+5mdtG3bNlq5ciWVlvY0qnaXuQfEabKqsKEiRJKgOu0OthOTWLu+9u80+tpJmh4df2bQ5e2Pm1MsMAVT\/QTchUgxDc0Umq+fOTd+4hS6HEHtx16IsKBoaGhw3V\/Ez\/LdYhEiUW\/vzpUUjWbQR7VvfDAFU\/0E1ISIPHcu7DykKT0\/8z0gREKuASxCWltblXpEOGt2G5rZbSiTZiESp83MIEQK8+BAiOjnCqbOTLnhnDdvHvHwAC49BMaOHWv0\/KteECKqpDyEc5qsystrGxsbjVMNw76S5Oyj62vp5J5NvfYLgRAJu8aEnx4aTf3MwdSdKYsR\/qN6MdNjx47RpZdeivlhFtB43hz\/Ub2S1DaplinWQzOqhShEuCQ5m895OAEhUohqEGubaDT1uwdMwVQ\/Ab0Wk9Q2qZYcQsSGVJKcbSVETr24hw4tvd4oXdTbu3Me8IJXfSTVw4GpOivVkGCqSko9HJiqs1IJmaS2SaU8HCYSIeK2d4icedWzZlQLrBouSc4WQkQWHcee30lvr7gpFtu7Q4io1jpv4fCC98ZLJTSYqlDyFgZMvfFyC52ktsmtLOJ+JEJENXNRhkuSs3lYRhzDLXo\/XnvwNjq760EIkSgrUYHTxgteP2AwBVP9BPRaTFLbpFpyCBEbUklytpUQsdtbRLVi6A6HF7xuohju0k8UTMG0EAT02kxS26Ra8siFiNswDYZm3F0pzwcZ+cBBoxcEQsSdW9JDQNzp9yCYgql+AnotQojo5elozWmLd7uIdvuImMObxc\/kyZP77FWSJGdbCZHXb7vc2Pb9wglfosG3N4boOeuk8ILX7wIwBVP9BPRbRD3VyzRJbZNqySPvEXHKqJct3lV3VjVvYmZ3THOSnG0lRMT27pd+eQNdNPHLqvWhYOHwMtKPFkzBVD8B\/RZRT\/UyTVLbpFry2AsR1S3euTdk7969+Z4NlbNmBCRzXP59kpztJETisL0788TLSPWRVA8HpuqsVEOCqSop9XBgqs5KJWSS2iaV8nCYWAsRL1u8m0\/bVTl9F0JEtZoED4eXUXCGZgtgCqb6Cei3iHqqlymEiF6ehjVdW7ybe0DMp\/HaZV2kP336dJo2bVo+mHC2fLjT0KFDC0AguMnO3z2d37ysYu3LlB1SRa9XlxiGxc\/BUwlmAS+jYPysYoMpmOonoN8i6mlwpocPH84b8XNQXvAcFNZCrHtEvBTdjxAR80M4nZUrV1JpaWkfISLnYcaMGTRz5kwv2Qon7KvPUG5DjZFWZvZWovJKyq34ZM\/Pi5qIytTPMShUhk+fPk1tbW3EYi6bzRYqmaKyC6b63Q2mYKqfQHCLmzdvpi1btvQy1NTU5OmMmuC5KJyFRAoReXWMWN67ceNGg9KCBQuMv92GZpxECMcXPSL19fU0fPhwwyY3onHsFek82kxtc6808lg2eyNlR38i\/\/PgNS9RyZCqwtUgRcvM+8iRI8aDAyGiCM0lGJjq4ShbAVMw1U8guEXuERG9Inzy8dq1awlCJCBXt71DZPOq+4iYh2KcJqvarZSR003SOJx80i4v1eV9ROJ0zgxzRfdswIfGIjqYgql+Avotop7qZZqktkm15LHoEWERsX37dmpoaKDy8nIj70KscA\/HuHHjXMujunxX9Ja0trb2GY5JqhDhfIvlumVTl9DAqyZAiLjWmOQHwAtevw\/BFEz1E9BrEUJEL09XwcHAVZfvsjG7Dc1ED0h1dTWNHj2a6urqaP\/+\/b1KY+55SZqzhRDhHpHWg69SyeP3xOacGfSIFODBQS9TQaBCiOjHCqZ6mSatbVIpfeQ9Ik49H16FiEqBVcMkzdlCiORq1lHp\/n+hjhf3QIioOjuh4fCC1+84MAVT\/QT0Wkxa26RS+siFiOjJsBuaMS+rVSmUjjBJc7bY0v28G75MmSMHDCHCQzQVS3frwBHYBl7wgRH2MQCmYKqfgH6LqKd6mSatbVIpfSyECGdUwJUzzXt4qMwPUSmo1zBJc7Z8tgzvtMoTWCFEvHo9WeHxgtfvLzAFU\/0E9FpMWtukUvrYCBGVzIYZJmnOlk\/b5d4QvjqqH6A\/+fxXw8RmmxZe8PrdAKZgqp+Afouop3qZJq1tUik9hIgNpaQ520qIxOWcGUMUdXTQoUOHaMSIEdhHROXJVAgDpgqQPAYBU4\/AFIKDqQIkD0GS1japFC0WQoSX3tbW1hIvqTVfqvuIqBTWS5ikOfvI+ln07p5Gas0OpYqunu2ARz5w0JiwGocLLyP9XgBTMNVPQL9F1FO9TJPWNqmUPnIhorK5mEpBdIdJmrPffHA2nd71\/d4Y7nmJPnjFH+tG48seXka+sDlGAlMw1U9Av0XUU71Mk9Y2qZQ+ciHideMyp0LZ7SNijiPEz44dO4xbs2fPzm8NL8Imzdkn9\/+cjt4zEUJEpdanJAxe8PodCaZgqp+AXotJa5tUSh+5EJE3GwuyQsbrzqoMh3dtdTt9Nyn7+cvbvAvHY2hG5RFIbhg0mvp9B6Zgqp+AXosQInp55q3p2LiMe0P27t2b37bd6awZczGsDshLmrPNQoTnhrAQicvV3NxMmzZtoltuuSU1J0ZGzRZM9XsATMFUPwG9FpPWNqmUPvIeEbcD8FQnq5rFhNvpuwKO3dBQ0pwddyGSNJ4qD0\/UYcBUvwfAFEz1E9BrMY11NHIhostF5h4Q82m8VulwnA0bNtDkyZP7HIAnnM2bqvHR9XwNHTpUV3YLYuf16pK83ewVn4jNrqqcqWeffZZqampo165d6BHR5H0w1QRSMgOmYKqfQHCLhw\/3rITkq6WlxXiXJmXagErpi1qICEAsSMyn8Vrt9HrTTTfRjBkzVLhGEuay+8fn0z3yxc1El42KJB9WiR45coTmzJlD999\/P1122WWxyVeSMwKm+r0HpmCqn0Bwi0888QRt2bKllyEIkeBcA1mQV8eIoZuNGzcaNnkCKl+qQzMcVp7oOmpUT+PNqnPevHm0b9++QHkNM\/IPP\/wGDR3QZST5qecuDzNppAUCIAACIBASgbFjx9K2bdtCSq3wycSmR0QWFzwc8tprr\/WafOqGwjwU42Wyqt1kWRYj\/AcXCIAACIAACMSFAE8XEFMG4pKnIPmIhRARQyPz58+nO+64w+jV4J6OhQsXUkVFRZ89PqwK7Hf5blw3VAviVMQFARAAARAAgaQQiFyIyKtWRo8eTXV1dYbw4D1FvC7rtdvQzLxXiXlDM6vJqklxIPIJAiAAAiAAAkkmkCohkmRHIO8gAAIgAAIgUIwEIhciDF1sRiYPzYjekenTp9O0adOK0TcoMwiAAAiAAAiknkAshAhTtlouu2LFikhEiNhfhPPFE2eDbD2f+hqkUEDz6cpWZ\/somEEQGwJehzAB0pqAPLSL4Vo9tUR+l+K5D8bUagGGvCGo6uafwXJRmNixESKFKZ53q\/JL\/cCBA8Yy4IaGBiovL\/duDDHyZ\/mIeT92Z\/sAlT8CgifHRj31x1B8CN15553U2NhIvITfy\/J\/\/6mmO6Z87AbPy+P5f+jh9udzIejMH+dyPU1ynY1UiMhqOS5qTnamrgP5\/FW99MZK8gMTN6\/wy\/7xxx+n48ePQ4gEcI6X5f4BkimqqH6P3SgqSC6FFR8agwYNMkJOmjQpP0pgPp6Ee56XL19Oa9asSdyHc2RCxLybKb9Qt2\/fHunLVAiP8ePHG842\/4wHRA8BCBE9HPnFs3nzZrrhhhto3bp1kT47ekoUjRW786aiyU16UrXqERE9o+kpZWFLwnWzvb3d2MaCt7MQbROnat6I02pjzsLmTp\/1SISIVU9DHHofrPKALyV9lU08PLW1tbR69WrMvQmIluvmddddZ1jBEKJ\/mPyynzt3Lk2dOtX4ouTjHjBHxD9POaaY+8cNqRj20mO5uKxYfRSbe0BEPV68eLExvJikKxIhYvUFEofeBwiRwlZd4Xee\/Cu24i9sium1zi\/4p556yuCIyarB\/Czq5ciRI43DL\/nysplisNTTG1vu9RZM5S\/69JZcf8kgRPQz7TOBkZOIkxDB0Ix+p0OE6GPKz8q9995LM2fONL58IESCsbX6MAJTMA1GQG9sOyHCW16sWrXKeA9gaMYj87j2iIgu7qqqql5zRKqrqzGM4NHHcnCslAkAzyKqeTm0CILub3+crXpCWYjwoWLcQ1JaWurPcBHHgrjT63wrIWIeisFkVY\/M4yxEsHzXozNdguMsH708razh6z04Y3liJYYRgvMUH3U83wbDXcF52o0YYPluALbyJixuZqJY1osNzdy8on7f7usdkwHVGbqFhBBxI6R2X97QDJtvqTFzCmU+0wtM\/TO1EyLY0Mw\/U8QEARAAARAAARAAAYNAJKtmwB4EQAAEQAAEQAAEIOTfDQ4AAByQSURBVERQB0AABEAABEAABCIlgB6RSPEjcRAAARAAARAobgIQIsXtf5QeBEAABEAABCIlACESKX4kDgIgAAIgAALFTQBCpLj9j9KDAAiAAAiAQKQEIEQixY\/EQQAEQAAEQKC4CRStEJE3L1qxYoWxpTsuEAABEAABEACBcAkUpRCRDwdi3PLBQeHiR2ogAAIgAAIgUNwEilKIyOdK8IFWvKW7OOiuuKsDSg8CIAACIAAC4RIoSiEiHxTEuM0\/h+sCpAYCIAACIAACxUugaIWI3APCPSTNzc20YMGCXjWhpaWleGsGSg4CIAACIBBLApWVlbHMl99MxUKIyBNHzQUpxERS81CMlRBhEXLmGyP8cg093hN\/uIDqmweHni4SBAEQAAEQCJfA2LFjqb6+ntIiSCITIvLxxU5iQ4iUiooKamxspFGjRgX2uMrQDB+tXlNTYzh7+PDhgdMslIH+D\/0NXfLOK\/TOf\/sUnf7stwuVTGC7+\/bto7Vr18aeZ+CChmgATPXDBlMw1U9Ar0VRR5uamiBEgqBlEbJs2TJasmQJlZeXK5kScbgxC3qZe0CsJqsKIRJ3Z79+2+XU1dZMF074Eg2+vTEomoLFTwrPggEogGEw1Q8VTMFUPwG9FtNYRyPrEdHrGm\/WVJbvJsXZrUuvp44X99DAqyZQxdLd3kCEGDopPENEEjgpMA2MsI8BMAVT\/QT0WkxjHS1KIcLVwm1Ds6Q4OylChCcDb9q0ie6++27KZrN6n8witQam+h0PpmCqn4Bei0lpm7yUOhIhIs8PmT17dp\/VKl4KUKiwSXF2UoRIR0cHHTp0iEaMGAEhoqnSgqkmkJIZMAVT\/QT0WkxK2+Sl1JEIEZFBnpuxYcMG40edk1G9ALALmxRnQ4jo8HYybaDR1O83MHVn6nVbg66uLuMjZNiwYfgIscDrdeVLUtom95r0fohIhYjIhtxDwr+LQy9JUpwNIeKluqcrLBpN\/f4EU2emLELmzZtHvHIDlx4CXpfiJqVt8kInFkJEzjBPJK2traXW1tZIe0mS4mwIES\/VPV1h0Wjq9yeYOjNNyrYG+mtGYSz6WYqblLbJC7HYCRE58wych28aGhqUl\/l6KbxT2KQ4u219LZ3Ys4myg6to5AMHdRVfux284LUjJTAFU\/0E1IRI3Lc1CJuL3\/T8tDN+4vjNX1jxYidE5B4RhrB161YaN25cWDzy6STF2RAioVeN2CQIIaLfFWAKIaK\/Vtlb9NPO+IkTZpn8pBULIXLq1ClauHAh7dixwyjD5MmTaeXKlcQn40Z1JcXZECJR1ZDo00Wjqd8HYAohIhMwz18U98Q8Rrv7qh\/QftoZP3H0Pyl6LUYqRORVM1H2flghTYqz39p4Gx3f+SCGZvQ+F4mwhkZTv5vAFELESojwgaiiZ158OFdXV9Po0aOprq7O2IJC3Be9+qtXr3btzffTzviJo\/9J0WsxEiEiq8g49H4kWYigR0TvA5Eka2g09XsLTCFE3IQI3xfHgkycOLGPEOH7vGHm3r17XXv2\/YgKP3H0Pyl6LUYiRF555RVavnw5sWKM4qwZFYRJcfZbDX9Lx3\/2XfSIqDg1ZWHQaOp3KJhCiLgJEfEhzb0gVj0iHJ97RbiNW7NmjWMb56ed8RNH\/5Oi12IkQoSLIPeKOI2nFeL0XRWESXE2ekRUvJnOMGg09fsVTP0Jkavv+ZWyM164++OuYaOy99PbPkojywfm82c3B0ScGC+LEnlRBYSIq4t7BYhMiMi5MM8Vke8Jh3srVvDQSREiJ3\/5CB39znSjwB\/8US54wQtkAS94\/WDBFEz1E\/AnRMrnqB+4+fb917tmOyp7LJKshIg8B8Stx4Tvq2494aed8RPHFXjEAWIhRCJmYJl8Upzd\/k9Lqf1HyyBE4liJCpwnCBH9gMHUnxC5fdtLys5YX32la9io7C246XItQgRzRFxdHL8eEW9ZDid0UoQIb2bGwzPoEQmnXsQpFTSa+r0Bpv6EiH5PxMOi3dCLyJ3Vfaya8e479IjYMEuKEEGPiPdKn5YYaDT1exJMIURUhl7MQmT\/\/v29wGEfEW\/PJoRIwoUIekS8Vfg0hUajqd+bYAohor9W2Vv088HrJ06YZfKTFoRIwoUIekT8VPt0xEGjqd+PYAohor9WQYi4MYUQSbgQOfXiHjq0tGcWOh96x4ffxfHCC16\/V8AUTPUTgBAJk6mf3g0\/ccIsk5+0UiVExJ4jDMJp2a95bbjV7q5JcbY8NAMh4ucRSG4cCBH9vgNTCBH9tQo9Im5MYyNEZBHBE31ee+01pS1yRQF5pvL8+fNp1apVxq\/Ev0eNGtWLgTgnYPz48TRt2jQSP1dUVBjnBYgrKUIEPSJuVTy999Fo6vctmEKI6K9VECJuTGMhRHhDs9bWVkM83HHHHYYgGDNmjHEir1kg2BXIvG5bnAXAYsPtslrznRQhgh4RN++m9z4aTf2+BVMIEf21CkLEjWnkQsRp337V3em4kCw8+BK9GuafnUAkWYigR8Stiqf3PhpN\/b4FUwgRmYDdFu+zZ8822hq+P3fuXFq8eDFx77vVLuEirBVZPx+8fuLof1L0WkyVEKmqqjKGW\/hicdHc3NxruMUKnaho06dPz8flcMLZPExUWVlpRB06dKhe+hqsnXr6h\/kNzSrWvkzZIZisqgFrIkyg0dTvJjB1Zvrss89STU0NNTU15d+L+r0QH4tWG5aJ4fzq6mrj0DuzEJE\/iO2G\/kUJRTuza9cuR56HDx\/OQ2lpaUmdDyIXIkI08JHJ8tCMONXQLBDsqqh5KEZFiIhKwjZXrlxJpaWlefOigsjpzZgxg2bOnBmfp4Rz0t5CuRWfNPKUWdREVNYjmuJ2nT59mtra2gwxl81m45a9ROYHTPW7DUydmfLGXXPmzClqIcKERHszceJERyHCYeX5i+Y5i6Kdefjhhx0\/dDdv3kxbtmzp5Zw0icFYCBGma9Xw2618kSe28lyShoYG2rhxo+Ek1aEZJxEi56e+vp6GDx9u2OZGNG69Ijw0077yM0b+Bt\/9JJVc8Qn9b2cNFpn3kSNHDNUPIaIB6P+v62Cqh6NsBUydmfJ7etasWX2EiDhmQr9HwrVYdvOSXlsgWPWImKcTOPWIcO7lHhT5hF65ndm5c6drj4joFdm3bx+tXbs2VWIwNkIkaHUz94A4TVZ16y6TK0jcVSfmiAStOcmNj2EE\/b4DU3chYjU08\/upGf3OiMCieQsEuzki4iPZao6I\/EGsKkS8tDOYIxJBxVBNUnX5LtsTq3TMwzFyWklxtixEhi3dTaVXTVBFFmo4vOD14wZTMNVPwJ8Qef22y8POSkHSq1i227VHRE5YRYg4HZznp53xE6cgsDQajbxHxE5xmsvoNPNYhLXb0Mw8uaiuro7MhxSJIZ7y8nLDXFKcDSGi8WlImCkIEf0OA1N\/QkS\/J+JhUeX0XbehGZU5IugRyeVyUbucBcT27duNuR5CCMirWaZMmeJpTxEd5UmKEOGyim5R9Ijo8HxybKDR1O8rMIUQMfd48Icrzz00z+\/gcG49Im7TAPy0M37i6H9S9FqMTY+IlaPlfUQOHDhgDKk89thjegnYWEuKs7vamkl0iw6+vZEunPClUPh4TQQveK\/E3MODqTsjryHAFEIkqBDZsGFDL4jYR8T9KYQQSZEQQY+Ie4VPUwg0mvq9CaYQIvprlb1FPx+8fuKEWSY\/aUUuRDjTbkMzvEmZ2P2Uly2FcSXJ2WJoBj0iYdSM+KSBRlO\/L8AUQkR\/rYIQcWMaCyHCmbTaR4R3NeVxORYh69ato8bGRmMb3TAuCBG9lPGC18uTrYEpmOonACESJlM\/7YyfOGGWyU9asREifjJfyDhJcjYmqxayJsTXNoSIft+AqZoQkY++0O+F4rHoZ7v2JLVNqp6EELEhlSRnCyFSNnUJld28VNX3oYbDC14\/bjAFU\/0EnC1ywzlv3jzi3T1x6SEwduxY2rZtm7KxJLVNqoWKhRDhdda1tbXU2traJ9\/m\/T1UCxY0XJKcDSES1NvJjA8hot9vYOrOlMUI\/1G9mOmxY8fo0ksvxfEOFtD42AtxsKoK0yS1TSrl4TCRCxGxznr8+PEk9gsRpxo6rd9WLaDfcElydl6I3Pp9Kvv0rX6LXNB4eMHrxwumYKqfgH6LqKd6mSapbVIteeRCxLxznXxGDAPnLiunrdhVC+o1XJKczfuI8H4iA2\/6OlXc8h2vRQ0lPF5G+jGDKZjqJ6DfIuqpXqZJaptUSx47ISIfXidvaCZ2XFUtWNBwSXK2ECK8mRkv4Y3jhZeRfq+AKZjqJ6DfIuqpXqZJaptUSx65EOGMci8IX7y7qiw+nnzySdq7dy96RFy8CSGiWt3TFQ4veP3+BFMw1U9Ar0UIEb0889bkeSK8eRkLE94mt6KiItS9Q+TiJcnZECIFqpgxN4tGU7+DwBRM9RPQazFJbZNqyWPRI6Ka2TDDJcnZrUuvp44X99DAqyZQxdLdYWJSTgsveGVUygHBVBmVckAwVUalHBBMlVEpBUxS26RUoDismnE6ZhlzRNTcCCGixiltofCC1+9RMAVT\/QT0WoQQ0cvTsAYhEhwqhEhwhkm0gEZTv9fAFEz1E9BrEUJEI09eHbNo0SJXi05HKLtGDhAgSc5uW19LJ\/ZswtBMAH8nMSoaTf1eA1Mw1U9Ar8UktU2qJY98johTj4hqIQoRLknObnuwjk7s+kfKDq6ikQ8cLASOwDbxgg+MsI8BMAVT\/QT0W0Q91cs0SW2TaskjFyKqGQ07XJKc\/db3v0LHn9ygTYi8\/fAi6nj5GWMCLC4QAAE9BPhDoVivrq4ubO+u0fktb7bQyPUHPW0NrzF57aYiESKiF2T\/\/v2uBfJy1ow83LNixQripcBuF59zM3\/+fFq1ahWNGjUqHzxJQuQPW+6kd3asMfL+wR\/l3Irc5z7vynp0fS2Eh2dyiAACIAAC0RAY8PdvQIhEg94+VVlQcCgrcWGOLfYvee655\/rsV5IkIXJidyO1PTDLsxDpbHmJ3vjGn\/SB2podSiWDq+h\/X7qcLr1kEH14+AV0\/RXl9LGRF9HFpVnq3y\/jyf3\/8psj9NzBdjp+8l0aUHo+dXX3RG\/+wynj71yOKJPp+XvH7R91tT15\/W9cw4gAKvbue+IgPf3KMSWbKvbs8ifKKCekYs8uf\/yVyX8GDhyYN6liL778ekT0lPUvnCvP+6K6d43Lkfj5sa9ezTXI+L\/nMv2biL7z82Z6+tVjfLAWiYjGv4moH+WMqBnqsfmPXxxFRw610vDKEUY9z7DTDLM9lTbXfZa+tPlFIyzH4at\/7izlMhnj727qd+5eT\/jvTR9FlOnX20bXGaJ+\/Ym6zxoVf\/uvD9OvD7YbYbK5Luo+F57zyOlkqZO6qT\/1p7P0rSk9H0u5ztOUyWYp13mGMv2z556jbuMhWvlvv6OzmWyPrXP5GUBnqIuyVJLrpK5M\/3x559w40rBF2RKi7nMPZi5Huc5TlMmeR7nODtr72nv025bjRvpsb0DuDHVmSqgfcfgMZaibzsudoTNUQjP\/7FLKnLOVO9tJ1C9LZ947TsffPUVlgwZR\/2yWHvnPVhqQ66TOTJZKqIu6qCc\/A3On6XRmwPv2czn67NVDDPY9eRxwjll\/Imbe2UGZkoH0f1vepoPtZ438cP74bzmP7\/+uk67948so18XszuuxcbaLMv2y+d+xf5965Z1zNjrpTKaESnJdRl77sxdyZ+lspr\/BtiuTpY9ffiFlzvmyu6uzp+xdnfm8ch4PvpOjd06+R51UYtjgnHIehQ3mepb6G7\/7aEUpZfqXELNjW7nubsM+54uYZ\/8S+vdfvUivvXmIZj7wrxAiSm\/tEANxb4i8C6t8Zo1dNsTyYL6f5B4RnqjKE1b5Uu0REQflCTbcbVyxbLcxvFOIC+PE+qmCKZjqJ6DfIuqpXqZJ+khWLXkkQzNWmbNaRaM6vML25G3irX42p8nDQ8uWLSM+6Zfj2gmRrVu35lXn0KFDVbmGGq7zd0\/ToaXXG2lWrH2ZskPsxcSJx+6l9n9a+n7+yipDmeCKl5H+KgGmYKqfgH6LqKfBmR4+fDhvpKWlhWpqaqipqQk9IsHRvm+BRcj27dupoaGBxOF2Yh7J9OnTleZ6mHtA5MPz7IQP\/\/6aa65xnCMix50xYwbNnDlTZ9H12Hr1GcptqDFsZRY1EZVV9rXb3kK579UQtbf03Cur7Akb0nX69Glqa2sjFnPZbE9XMq5gBMA0GD+r2GAKpvoJBLe4efNm2rJlSy9DECLBueYt6NrQzIsQ4fkk7Ni77rqLWF06TVatr6+n4cOHG\/nlRjSOvSLcI9J2z0Qjj4PXvEQlph6R19\/uoOzSD+dFSHbsNBpyxyaNXnQ3xfNxjhw5Yih4CBF3XiohwFSFkrcwYOqNl0poMFWh5ByGe0REr8i+ffto7dq16BEJjvV9C36EiDyMI1bVbNy40TDKJ\/jyZR6qkfPM96677joaN24cpWHVDK964YPv+OJ9RMzzPPZ97eM0+NAzxv0B3ztBlZdcoNOFSrbQPauEyVMgMPWESykwmCph8hQITD3hcg2MOSKuiPwF0DE0Yx6KsZus6rR0mOeDsDjhK0nOPvXinvwcEbMQefrffkwVmz5nlGngA29TxeAyf04KGAsvo4AALaKDKZjqJ6DfIuqpXqZJaptUS56ayap+lu8ypDT0iHA5xCqYYUt3U+lVE\/L+F78\/76rrafjSXar1Qns4vIy0IyUwBVP9BPRbRD3VyxRCRC9P7dbsNjQT+4XwChnR4yEST4MQkYdmZCHyxtJPUeeLv9C242oQh+FlFISedVwwBVP9BPRbRD3VyxRCRBNPeXgkqkPt3IqSNGeLno\/BtzfShRO+ZBRP\/O6Sb\/2KLr6yZ8gpqgsvI\/3kwRRM9RPQbxH1VC\/TpLVNKqWPdGiG53Fs2LDByGdFRUWf3U1VClCoMElzthAdZV\/+PpVNvJVefOpnVPrdzxh4VDc5KxRLtouXkX66YAqm+gnot4h6qpdp0tomldJHKkREBs0TSOPQS5I0Z\/OqGR6iKbnxNhrxlfX53pCBV02giqW7VepCQcPgZaQfL5iCqX4C+i2inuplmrS2SaX0sRAickZ5zkZtbS21trZG2kuSNGcLIcLDMjw8I3pI4tAbgh4RlUfRexi84L0zc4sBpm6EvN8HU+\/MnGIkrW1SKX3shIicaXEWjLzjqkqhdIRJmrP5rBk+c4Z7QLKDhtHJX26LxSRV4Yvm5mbatGkT3XLLLanZllhHPQtiA0yD0LOOC6Zgqp+AXotJa5tUSh87ISL3iHAB5L09VAqkK0zSnP3KD5ZSv58u61X80o98ioZ980ldSALZSRrPQIUNKTKY6gcNpmCqn4Bei2mso7EQImJ57Y4dOwyPTZ48mVauXEmlpaV6PejBWtKcLS\/hFcWMy7AM5ydpPD1UlciCgql+9GAKpvoJ6LWYxjoaqRCRV81E2fthVU2Es+XTd\/VWJ73WWIh0L782b\/TwmSyNXH9QbyIBrIkTI5PCM0BRQ4sKpvpRgymY6ieg1yJO39XEU14lE4feD6tisbPnzZtHfMBQUq6ff+x94bHk1SH0y2PnJyXryCcIgAAIgIAigbFjx9K2bdsUQ8c\/WCQ9IixE2tvb6UMf+lCsCbEY4T+4QAAEQAAEQCAuBPgUc\/6TlisSIZIWeCgHCIAACIAACIBAMAIQIsH4ITYIgAAIgAAIgEAAAhAiAeAhKgiAAAiAAAiAQDACECLB+CE2CIAACIAACIBAAAIQIhbw5GXFUW2oFsCnsYtq3qQuDmcJxQ5SgAxFuQNxgGzHLuojjzxCixYtMvIV19V8sYPmkiH5XYrnPpj3mGVVVRVNmzYtb0hegTpmzBiKYhfyYKXqiQ0hYqIov9QPHDhA7PykOldHBQlqQzwoCxYsoHHjxpH4efr06b0eqKDpFGt8wZPLj3rqvxbwc3\/nnXfmTwDn554vrre4\/BFgYbd3715jc0retLKuro7w3PtjKQTdihUrer035Xqa5DoLIWKqF7IzxY6v1dXVRiOKSw+BJD8wegjos8Iv+8cff5yOHz8OIRIAq9XXZgBziEpkfMTJYg7PvfdqIT40Bg0aZESeNGlSXoiYP\/K453n58uW0Zs0aKi8v955YhDEgRCT4QniMHz\/ecLb55wj9lKqk8ULS405+8WzevJluuOEGWrduHYSIT6zmF7pPM4hmImDVIyJ6RgFLjYDYc6uiooIWLlxIom3i2Pz8z58\/n1atWkWjRo3q87NaCvEIBSFiIUTkHhB8KemtqGK+yOrVq9HLFBAt183rrrvOsIIhRP8w+WU\/d+5cmjp1qvFF2draijki\/nH2iimOyuCGtLGx0WgwcXknYPVRbO4BEfV48eLFieMMIQIh4v2p8BlDfHnyMBfG3n1CPBeNX\/BPPfWUwRGTVYOxFPVy5MiRxnwGvvjrkxtP1FP\/bFkcs6iTmcpf9P4tF19MCJEi8jmGZgrnbIgQfWy5nt577700c+ZM48sHQiQYW6uhGTAF02AE9Ma2EyIYmtHLOTbW5KEYTFbV4xaslNHDUVgxL4cWv0f3tz\/OVs85CxE+VIy\/5ktLS\/0ZLuJYEHd6nW8lRMxDMZisqpd5pNawfFcvfvEAoZtbL1fZGr7eg7OVJ1aKoRkMIwTjajU0g\/eAP6Z2CyewfNcfz0TEwoZm+txk9\/WODaP0MYYQ0cNS3tAMm28FZyoazx07dhjGwNQ\/Uzshgg3N\/DNFTBAAARAAARAAARAwCGDVDCoCCIAACIAACIBAZAQgRCJDj4RBAARAAARAAAQgRFAHQAAEQAAEQAAEIiMAIRIZeiQMAiAAAiAAAiAAIYI6AAJFTMBuVZOMpL6+nn74wx\/mz7QIC5fqXh5J3j8hLJZIBwTiTABCJM7eQd5AIGQCcTmQ0Ou5Gbz0trm5GVuyh1xfkBwI6CAAIaKDImyAQEoIxEWIeBUWXoVLStyFYoBAKghAiKTCjSgECOghYCVE5OPGL7nkEqqrq6MpU6ZQQ0ODcaiZ2Fr++eefp0WLFhkZMW9YJ05hFblcsWIFTZs2zTLTVtuDmzfHstrO3qt40UMMVkAABIISgBAJShDxQSBFBFSFCBeZhUh5eTmJnYiFuDCfLcQCYfv27fnwbmcPWe0Ua86XvCW7OAsGO8ymqCKiKEVFAEKkqNyNwoKAMwFVITJ9+vR8j4ZZAMjbUXPPycKFC6m6uprGjRuXT9xJNJhFhup5RXLPDZ9KjAsEQCAZBCBEkuEn5BIEQiGgKkQWLFiQFxZOQmTixInGUM7+\/fv75H\/MmDH5XhL5pl1vR01NjRHM7pRhqyGdUKAhERAAgUAEIEQC4UNkEEgXAd1C5JprrqHa2lpavXp1rx4RJ2pWQkSEl+eKmAUJhEi66iJKUzwEIESKx9coKQi4EtAtRESPiDyU45YJJyFiFiTjx4\/PDxFhaMaNLO6DQDwJQIjE0y\/IFQhEQkC3EOGVMSws1q1bR42NjSTmbnA6vOJm5cqVJCabigKbNyizmiNiJTowWTWSKoNEQSAwAQiRwAhhAATSQ6AQQoTpsBgRS3v5Z\/PyXpmgEB7yBFcx7CLPNdm6dWuv4Z647IGSntqAkoBAOAQgRMLhjFRAAAQ8EPC6Jwg2NPMAF0FBIGYEIERi5hBkBwRAgMirsPAqXMAYBEAgPgQgROLjC+QEBEBAIoBD71AdQKA4CECIFIefUUoQAAEQAAEQiCUBCJFYugWZAgEQAAEQAIHiIPD\/AJ\/QJeUV6nDaAAAAAElFTkSuQmCC","height":263,"width":437}}
%---
%[output:45c99321]
%   data: {"dataType":"text","outputData":{"text":"\nDISTURBANCE REJECTION RESULTS\n","truncated":false}}
%---
%[output:2999e48c]
%   data: {"dataType":"text","outputData":{"text":"PD final arm angle = -2.1221 deg\n","truncated":false}}
%---
%[output:72c3983f]
%   data: {"dataType":"text","outputData":{"text":"PID final arm angle = -0.3530 deg\n","truncated":false}}
%---
%[output:8bd217ca]
%   data: {"dataType":"text","outputData":{"text":"PD final pendulum angle = -0.0000 deg\n","truncated":false}}
%---
%[output:13f2908c]
%   data: {"dataType":"text","outputData":{"text":"PID final pendulum angle = -0.0001 deg\n","truncated":false}}
%---
%[output:1da7f6f8]
%   data: {"dataType":"text","outputData":{"text":"PD peak voltage = 0.500 V\n","truncated":false}}
%---
%[output:91369479]
%   data: {"dataType":"text","outputData":{"text":"PID peak voltage = 0.500 V\n","truncated":false}}
%---
%[output:1680fea2]
%   data: {"dataType":"image","outputData":{"dataUri":"data:image\/png;base64,iVBORw0KGgoAAAANSUhEUgAAAiIAAAFICAYAAABtM5WLAAAAAXNSR0IArs4c6QAAIABJREFUeF7tfQ+YV1d55kecJEw1GoYQYRjQREc3RSWmdTPO2grVtHXdyba2yQCtSQbCTgylaRNgmKxZhjUywwB2gZIuq5OBWMmQPEbLtGu3sUKpTUPVWNpmtRk3IYgDZMxMLMaBBMM+547nx5nLufee79xz7+\/+eX\/PwwPMnL\/v957zvb\/v\/Jty7ty5c4QPEAACQAAIAAEgAASqgMAUCJEqoI4qgQAQAAJAAAgAAQ8BCBEQAQgAASAABIAAEKgaAhAiVYMeFQMBIAAEgAAQAAIQIuAAEAACQAAIAAEgUDUEIESqBj0qBgJAAAgAASAABCBEMs6B8fFxWrt2LQ0ODlJ3dze1trZmvMUXNm\/jxo20c+fO0HbPnz+f+vr6qK6uLnP9U22gNm7Pnj3U1NSUqfbu3buXjhw5Qh0dHYm2y6QekaazszOwHX78RkdHadmyZXT48GGywVbaafHixU7tMjQ0RG1tbV4\/+vv7qbGxMVFs0yw8iNtqG9rb2634JMe9bX4THARn7rnnHrr33nsrdkmjXpO2IY05AhAi5lhVJSWESFVgr1T65JNP0pIlSwIb0dLSQj09PVRbW1vdhhJRWhOwaT1RQkQApjqpOEIkTt4ow5VdiPjtFIWX\/L0pT0zL86cLskvS9dq2F\/mCEYAQyTg7iiBEVIiTdBiuTam21S841ChPViJVaU3ApvVIIaITayp+NtEPv62T5FVZhIguciFtWF9fn7loUJHt4nouy3p5ECIZt5CNEPEvhfgdgX\/S\/pu\/+ZvK0knQhKOWKcpbunQprVixgh2uDnMY\/jCxvy1q3j\/+4z+mz372s14YX7Tn9ttvp0984hNeezZv3uxFB8TvxEcKBX8foiIZchLWLRvJtjY3N1+wXCYnyOHh4Qq7\/M5WddISS5ne7xDUfssCVZtGLR3p8vvrUMXFBz\/4wUlRIIlfVD3+oRQmRNSyZFuCuKHDU22\/7vfSZoIjYlkwrL9iGcuWWzrnHYW3zfjzR5fCOCmWccXHRDzo7KDaMcjZR41VUUaQYPVHGYOWbsL6rItUyjGxbds2rc11dvF\/iVD7u2PHDnrwwQe9ZXHxyfLyccbdWGTzIEQiIapuAo4Q0Q002Xp1EIWl0w24sD0eJpOdSUQkrE3SiQelEZPJdddd563jq85f1ivaOGPGjIowkT8Pi2RETdBBrAhbjlDri1q2kGnDcJETeJhAeMc73lHZd+Fvs+oAovbxCBsIDsn9SmpZQRGNMCEi8vuFnviZf4+ITmT47edaiKh9i+KWSBu0vBSEt6vxZzqmwyJOUTzXiXGTsRokRIJ4HxZxVHGUfX7mmWcuWDINEyJhS6xRolatP0tLsdX1TG5rhxBxi6fz0jhCRBdGVScN3TdPdTJTB6ucvNRJXvfN2JUQ0X17ku2Rg19gIR2V\/9uJ2s6wfoq9HNKZhk0qHNyl0XVYqw5XxUqdkHW4yrYdO3bsgo2SEhc\/9joMZT060aH2X7dUEtQfF0szAhfZD2lLnRDxpxGbmaOco+p4g9rq\/7na1zBuqZjpxpsJ3kE8Nh1\/alv90T7Vzv7xo9vHZLJZVdhFFdEmY1XU5U+ni66o9YfNObo+m+4RUetQ7ReFd5StnU\/2JS4QQiTjxjd1iGHpwr55qhOMLjSucwQCMtv1WV0dUZOhdLjTp0+vCJGgkKqIiMgJLejbXtQ3ddE\/U9xV+gRhpZtEg5Z9\/G1TnZaoK0z4RQkE\/7dRnRAJ+maqEzJRpyGicDYRIv5oR1B4PGhZx0aIhIXr1VMzOruqfAjCW7Wp7fhT6zEdP7rTPlF5\/XyISq\/y04991MZvyaegceSfqk2FiMnykqxb5ZsqaG3nu4y7l8w0D0IkM6bQN8TUIYbtvTCZ8EXtujKCnIl\/YDY0NFwQttdFHHR1RIWqOUJE9EM6iyDsohykX4hEOVxpuaByde0ISqv7edDyhN8p65xu2NKGTohE7aUICrnr2BuFs8nSjBo58dehtr8aQkRnVxO8VSGiOjvO+FOxMB0\/UUJEF0kM26els3mYEIlajpT1R\/FG1msqRMKEjUnUJs4Xr4y7l8w0D0IkM6aIJ0RsIyJRE6FpRCSOEHEhtqLCvrr9GVHrvUFRC1WoiIlX3tlhExHxtyFqEvZ\/Iw0LmatpVdEiJ99qC5Gw5ZGgfQ1+p6vbP6Rbmgna3Bu1UVZ1Qmq0zS\/chR1uvPHGihgPw5sjREyiA6bjRzfDBEUNVUGl9oVTV1BEJGrTp0mfw8SBqbjQ9T1I3CAikqyjhBBJFt\/YpdsMfPVbSdQekSghkvYeEXWSClum8DuqJISIip3J8V3dPhVBgLC9BFFCRJz8EfeYqDYNch5hjl23+bWaQkT9dhwmJqL2g+j6pRMiQXuhuEIkbN+AbulQxyGOEIkaf7L90vZh4ydqj4g\/GqYupeiW5qLqChIEQtCF2c20z6YRkaBxHLZHRI2sIiIS241FFgAhEglRdRNErcmK1ukmU3+rg3bYRwkRNRSvlinKGxkZ8X7EuW0yKIQeFtKO+tYbNFHEWZqRfY1a1w4SEjrWmERl\/OJLlKM7qSJ+HrRZVdYt6hO3rAbdahtXiKj16G78jQrFq9z1RxiiTkqJ9GGnRiQ2L774YuiFdFwhorOr6ekj3aZr2\/Hnt7\/J+OFERGRaKSZUrpnWpVsqDDqdZXpqJqwdYUe2uadmIETS9XsQIuniza6NI0T8k4f8f9i9FCYToV+MiPI+9rGPWV17HbaXRbfWbdq+JCIiEr8gGwQd\/\/VP1LoNppw9IjoxqCvTj59\/uUA6fp3tTDd1+gWD+H8QDmFCJKr9qt11+OvC+6qzCTqhJNsrBRpHiIi8\/jtq\/GPL31bdWFEjJ6b89jtSXf+jxo+NEAmKJpjUFcSpsE3TahtN+qyWFXV3jEmbsTTDdlFOMuRSiPgJanIzo06JR+0RcIJwzguJWm6IWu\/NeffRfCAABCwQCFo+tCgKWUqAQO6EiBAhq1atqiwH+P8fpvp1t2CWwMaxuhgVkTE9URKrEcgMBIBAbhDwf1HMyhMIuQGwhA3NlRCRTlE9qSDD1uLvoBdHZUhO\/D5rr6XmgXNBYgQiJA\/WQxuBQLoIqMsliDqni31ea8uVEAkSFEKBi6WXoGfkxfLChg0baMuWLZl8Zj6v5EG7gQAQAAJAAAjERSBXQkQIijVr1lBvby+pl\/NELc\/oNs1BqcelDvIDASAABIAAEIiPQCmEiIiWiBcU\/TduCvjCXmAV73zgAwSAABAAAkAgSwiICySL9CmFENEZTJ4GEcfxdPtGhAhZvXo1HTp0qEj2Rl+AABAAAkAg5whcf\/31tGnTJiqKICmtEJH7TRYtWkS6y5jkzm9h7NmzZ+ectu6aL4TZ1q1bvUEAXCbjCmz0PAMuweMP2AAb7uwsOXPw4EEIES54LtLbblbV1W0qRIpkbBc2kAINuFyIJrDRMwy4BI88YANsuPNyETmTq4iIzfHdoDxBG18lKYpobC7hdemBCyZOLo\/AGXCGyxmRHrwpj7DPlRBRySlvU406MaPLI6MhYm9I0N0jGATlGQQ2kyREmjlqGEsQIuZsOZ8SvCnPHJw7IaIKC2km\/xXv4pSM+Kgiw3\/bX9RlXBgE+kEg3ujYtWsXffKTn6Samhqb+aWweYANOMMlNzgTjBiwgRDhjqfCpYcQ0Zv09OnTdPz4cZozZw6EiA8iYAPOcCdCcCYYMWADIcIdT4VLDyECp8IlNSZOcAac4SIAIcJFrIi+KZdLM1zD2aQvorFtcPDngbPFxMnlETgDznA5I9KDN4iI2PCmUHkgRPDtlktoTJzgDDjDRQAijYtYEX0TIiIBLCiisbmE16WHs8XEyeUROAPOcDmDiEgwYkX0TRAiECKsOQJOBU6FRRiE2EPhyst4qsa7W2fPnvU2xs+aNavQG+O517RDiHBnoBynL6KxXZgjLxOni75yywA2WJopImfw7hbXqrz03HdjiuibEBFBRIQ1auBsERFhEQYRkdxHRPDuFpfx5ult3o2BEDHHN\/cpi2hsF0aBEIEQ4fIInMk3ZzAXchlvnt4GW5s85i2qTkpERBARYTEPTiXfToVlbEeJwZl8c6aIjs8RtWMXY4OtTZ7YDU24AAgRCBEWxeBU8u1UWMZ2lBicyTdniuj4HFE7djE22Nrkid3QhAuAEElAiAx3LaTTTx+gqx89l7D50i8eTiXfTiV9xuBiqjDM8zCeiuj4qjEOdHXaYGuTJyv9DWoHhEgCQuTZm6Z4pc5Y0U+XLbgt6xxgtS8PEyerQw4TAxs9mMAl3+K1iI4vbNiPj4\/T2rVraXBw8IJk3d3d1Nra6v3c\/5CqTNzS0kI9PT1UW1sbObvYYGuTJ7IhVU4AIeJYiIw\/fYCOdy30Sp120zqadnNXlU3stno4lXw7FbdsMCsNnMk3Z4ro+EyEyOLFi6mpqamSdHR0lJYtW0aLFi3yxIjA5eGHH75AdIjX34eHh43EiA22NnnMRmr1UkGIQIiw2Aenkm+nwjK2o8TgTL45U0THZyNERJ69e\/fSkSNHqKOjI1CIyIhKc3NzJXoSVJ8NtjZ5HA3lxIqBEHEsRMYe6aKxR9d7pYplGbE8U6QPnEq+nUo1uAjO5JszRXR8SQoRv2AJq8sGW5s81Rj3nDohRCBEOHzBi5ghaMHh6sEBLsUUIi07vm08dwyueG9k2mqVt2PxNTS3bmqlfTKi4V+aGRoaora2Ntq8ebO3ZBO0NCMKCvudCoSNqLDJEwl+lRNAiECIsCgIp5Jvp8IytqPE4Ey+ORPk+Oru3m\/MkNHPTOybC\/tUq7x\/\/OT7tULEZLOqbo8IhEiUpS\/8PYSIYyFyan8\/jTyw1Ct16rwFVN9lPlj55ks\/B5xKvp1K+ozB8d0wzPMwnoKESLUiGAJPlxEW04iI345hUQ91L0mY\/W2iGzZ5qjHuOXVCiDgWIiM72ujUgV0QIhwWFiRtHpxKNaAGLvkWr0V0fGHjIGhpxlSIYLMqf5aBEIEQYbEGTiXfToVlbEeJwZl8cwZCRG8\/HN91NEEQEYQIhAiLTXAq+XYqLGM7SgzO5JszECLBQmTJkiUX\/LK9vd073mvyscHWJo9JW6qZBkIkQSFSM+OtNPeB56ppX+d1w6nk26k4J4RBgeBMvjlTRMdnQNtUkthga5Mnlc7EqARCBEKERR84lXw7FZaxHSUGZ\/LNmSI6PkfUjl2MDbY2eWI3NOECIEQcCxH54J0oFhGRhNmbseLhcPUGAS4QIhkbqplpjo2osMmTmQ4HNARCBEKExVE4lXw7FZaxHSUGZ\/LNmSI6PkfUjl2MDbY2eWI3NOECIEQgRFgUg1PJt1NhGdtRYnAm35wpouNzRO3Yxdhga5MndkMTLgBCJEEhIoq++tFzCZsw3eLhVPLtVNJly0Rt4Ey+OVNEx1eNcaCr0wZbmzxZ6W9QOyBEIERYHIVTybdTYRnbUWJwJt+cKaLjc0Tt2MXYYGuTJ3ZDEy4AQgRChEUxOJV8OxWWsR0lBmfyzZkiOr4wasubUU3emtm4cSP19fVRXV2d99Cd7l6RlpYW6unpodra2guqtcHWJo+joZxYMRAijoXI0TuvorMjRyqlYmkmMe5mrmA4XL1JgAuESOYGa0iDgq54Hx0dpWXLltGiRYuotbXVEx5+IaJ7BE+kGR4e1ooRG1Fhkyfr+JdGiEgSHT582LNJ1O13tsaGEMk65ZNrHxwuhAiXXXngjO1cyMUiK+nD3ppRH7MzFSJhb8\/YYGuTJyvYBrWjFELEr2T9\/9eBY2tsCJGsUz659uXBqSTX+3x\/668GLqLOPHDGdi6sFqZx63UtRER7gl7jtcHWJk9cTJLOXwohIkgwMDBQWcsToPrVrB9oW2P7hYi44l1cbFaUTx4mzmphDWwQEeFyLw+cCZoLn71pCre7mUzvn6ODhMjQ0BC1tbXR5s2bqampyXhpRvob3bKNjZ+xyZNJ4JVGlUKIiDU68VEfIpJREfEzQSpXQsQ\/OCFEsj4E3LUvD07FXW\/NSwIu+Y4WlVWI2GxW1YkNCJHouaLwQiRofS5qecZWdUKIRJOuqCngcBER4XI7D5wJmgvHHunidjeT6afdPLkfYUszagdM94iIPFiaCTc9hMjPdkAjImI2R+Rh4jTriftUwAZChMuqPHDG9ksZF4uspHctRLBZNdqyECIhQuTKLe+PRjAiRf3WIaq5EntEYgOZgwLy4FSqASNwyffSzDe\/+U3vfoyDBw9SQ0NDNSiUap2uhYjJ8d3Brtto1hsvJXplfKKvr56hczWXEp19hV57eZTOvnKGLppCJHbliD9fHxyg931uqDD2gBBJWIhM6TxINK04g\/fMmTM0MjJCM2fOpJqamlQniKxXBmz0FgIuwczNAzbiyoO7774bQsRnRt3SjO5Cs7CrImS06U\/f\/X2aeclZ1hR3yR99H0KEhViVE9tuVv3D226mu+66q2LsmTPfTG9+80yvNxdrohyvvjBxkZm40Gys5yPev2d88nG6+J0fqDIC7qoX3xZOnjzpYQIhMhlXYKPnGXAJHn8usRHzz6R56bXX6OxLx+nM975BZ579Fr32kx\/RK8\/\/0+TGjP3g\/P\/HjmkbevjUVLrnmVmlESLuZsvokqQQ2fsrr6M3GwqRYz+YsNPcHc9BiERDnJ0UaR7fFb0ef\/oAHe9aOEEWHN\/NDhESbgmWIPQAA5cLcZG3L4+Pn6Yf\/nCEZl5RR2ef+xadeeZJeuUH36lkOKt8uUmYvoHFQ4gkh7zN\/hubPMn1wE3JhV+aETDJEzLimK44rht1YkbkiWNsVYjM6tpPtfMWuLFWBkqBUwk2ArAplxBRn3I4OzpMLx\/6Ip159ikPhCwICNEO\/x1G6n61i2e8laZcUks10xvokquupUsa5tHr6uppyusuPi+ERo7Qk08eolvu6kREJIH518bP2ORJoOlOiyyFEFHFSNJXvPsjIhAiTvma6cIgRPIrRFRR8crRf6GX\/+FL9OrJZyuiQv19EiRUBYMqFi6Z+x6a+vb3Ue27P0SvmzZrUtWiTWlcllhEx5eEDW3KtMHWJo9N29LMUxohwgU1jrEREeGiXYz0ECLZEyJSQJweOkTj3\/5LenXkiBetcC0s\/EJC7NUQEYba6z5KF116\/tVVv3DIA2fkXLhnz57C7EnIyoxz7Ngx9omkOL4pK\/32twNCJMAycYwNIZJVuifbrjw4lWQRSFeICDFx7tw5OvVXO+n09w45ExhSLIjIhFi+uGTuu+j1\/\/43iS66yOugyyhEHjgjnOXq1avp0KFD1aBP4eu8\/vrrSdzIavqJ45tM60g7HYRIAkJETJDizRnxmbGiny5bcFvadk2svjxMnIl1PqJgYONWiIhx9NNTo\/RvX9nuRTJOP33A2rSquLhk9jX0xl\/7BF1Ue5lzYcFtYF44I8SI+JPmR2Dz0ksv0RVXXFHoE3riBCLnfhYIkTRZWOW64hgbQqTKxqtS9XlxKmnDE4SLXB55+Rv7vD0ZtksmQmR40YuZb6c3ffQP6KKpr6+6wDDFGJwJRgrY6LGJ45tMeZl2OkREEoiIiCLlmzPYrJo2patXHybOkIjIs\/9Klz7yB14CTmRDjWS88cPLaeo7m3MjMkyYCM5AiJjwRE0DIcJFLMfp4xgbEZEcGz5G08vuVATvXzvzE\/rh51awohsyojH1bb9IdR\/f5G0kdbkPI4ZJE89ads6EAQxsEBFJfABmvQIIkZBvt8eP05w5cwq9bmvDzzJNnEIsvPTljfTKD75rFuGYNnETr7hTZ9rN6woV1bDhisxTJs5wcQI2ECJczhQuPYQIhAiX1EWdOD3R8aVuemX4mUjRISMZr3\/fjfSm\/\/SHHoRnL5tJxyFetXQqKme4Y0eXHthAiLjgUa7LiCNERMflHhGcmsk1DViNL8rE+dJjn6af\/NNXjUSH2CQ64xN9dPGbrw7Eqii4sMhgmBjYBAMFbCBEDIdRcZO5EiLTblpH027uKgxQmByKNXGKaMcLO9qMREftu3+Fpv32fez9G+BMsTiT1mQG3kCIpMW1zNYDIYKlGS458zBxmggPuXn0yhX9HgRxN47mAReurV2lBzYQaVwuxfVN3PrSSI\/juwEoxzW2XJpBRCQNGmejjiw6FVPhIY7GvuGXlsQWHTpLZBGXbDCGCNhAiHC5GNc3cetLIz2ESMJCBPeIpEHjbNSRBacihMfYYxvo1Fc\/GwiKiHDM+L1dVPvzH0wFuCzgkkpHLSoBNhAiXNpAiHARy3H6uMZGRCTHxrdserWcyqsnvkcj\/3N54D4PITyuWP4AXdJwTSIRjyi4qoVLVLuy8HtgAyHC5WFc38StL430iIgkHBHB0kwaNM5GHWk5FRH1OHVgN409ot8ELYTHz133H+ny\/7y6KsLDb420cMkGC3itADYQIjzGEEGIcBHLcfq4xpYREfHgnTjCW5QPJs7qTJzekssj6+nUgV3aBgjxMfeB5zJJM3CmOpzJJBkYjQJv9GDF9U0ME6SWFBGRhCIi4vVd4TwgRFLjctUrcj1xhokPITzkLaVxT7UkDZxrXJJub5rlAxuINC7fIES4iOU4fVxjQ4jk2PiWTXfhVDzx8cVP06m\/\/twFrRCC4w3\/oZXqfqfHsoXVyeYCl+q0PPlagQ2ECJdlcX0Tt7400iMigogIi2eYOJOZOMf\/5Wt0fP2HtOLjjb9+J11+42qWnbKUGJxJhjNZsnESbQFv9KhCiCTBtoyWGdfYiIhk1LAJNos7cQbd8eFtNv3FFrq85e5MbDaNCxkXl7j15Sk\/sIFI4\/I1rm\/i1pdGeucREQlSUOP37NlDTU1NafQtVh1xjQ0hEgv+XGY2dSovPvj79KOvbJ\/UR\/U206zv+eAaxxQXbrlFSA9sIES4PI7rm7j1pZHeiRAZHR2lZcuW0eHDh6m9vZ06Ojq0bR8fH6e1a9fS4OAgzZ8\/n\/r6+qiuri6NfrLriGtsCBE25LnPEOZUwqIfWT3t4sogcLZwtjZcAm\/0qMX1TTa2SDpPbCEiRMj69etp3bp1LFFhmy9pQGT5cY0NIZKWpbJTj27ifPnJL9LJLb99QfTjDc2tVPe7+dp0aos0HAqEiA13wBsIERveFCpPXCEy3LXQu+ly6rwFVN+1vzDYYHIwcyov3H\/DBTediiWX+vX7C7Hvg0NocMaMMzU1NRxYC58WvIEQKTzJozoIIaJHCJNDMHNOHf0ujey4jejZQ5VE3n0f71pIM+58MIpyhf09OAMhYkNu8AZCxIY3hcoDIQIhYkposf9jeN1C7wI7+REC5M2rH6NLr3qvaTGFTQeHAiFiQ27wBkLEhjekblqNKiDrp2cgRCBEojisEyA0rcFbipta\/\/ao7KX5PRwKhIgN2cEbCBEb3nh5pAPv7u6m1tbWSjl79+6lzs5OEgJk+vTp1NbWRitXrpyUxrrSBDJCiECIBNFKCBCxGVn9iAjItLVfoR\/+9FKaM2cOYb3\/PDpwKBAiNlM0eAMhYsMbksdz6+vrtUd4N27cSMPDw9TT00P79u2jJ554wvt3bW2tVX1JZoIQgRDxIxC0BCM3oGLiBGe4cxI4A5HG5Uxc38StL430sY\/vqo2USzOLFi3SRjpEVGRgYMC7P+Txxx+v\/DuLd4nENfbIjjbvpdQsv4pqQ7AyTpxRAkTiWEZsTDgEXOBsTXjiTwPeICJiwxt2RESKEggRK7irkqlsk4O8D0aCHXYEt2zYmBIQuECImHJFTQfeQIjY8MbLY7JHRNyqKm5YDVrCiarcf428ycZXsSy0c+fOSUW3tLQELg0hIlLuMLu8B8ZEgCAiEj5i4VAgRKLmdN3vwRsIERveVPLoTs\/IK93FfhAhQsTHZn+IEAirVq2i\/v5+amxs9ISP+n9dw+XelebmZuPNsRAi5RQip\/b308gDSyud51xChomznJyJM1mCMxBpXP7E9U3c+tJI73SPSNINDtoMK6Id4hP0xo0URuL3pg\/uxTU29ogkzQa35ftPwggBMnPtPrpk7ruNK4JTgRAxJsvPEoIzECJczsT1Tdz60kifKyESJCiEYYQYCXpEb2hoiDZs2EBbtmwxfg8nrrEhRNKgr5s6\/PtALltwG81Y0c8uHE4FQoRLGnAGQoTLmbi+iVtfGulzJUSEoFizZg319vZ6yzLyE7U8I+8wUQEN2x8i0sU19pFd99Jrf9GNUzNpsNiyjh\/\/7RfohW2\/W8nNWYbRVQmnAiHCpSI4AyHC5Uxc38StL430iQgRdY+IcPjiZV7xQi9nj4au87ZCRERLBgcHK\/tK5BKPqCNon0pcY4890kVjj673unH1o+fSsGUqdRRh4vQfx40rQCTwRcAmCRIBFzhbG16BN3rU4vomG1sknce5EFGjE0899VTl0rJjx47Fvk3VVogEiRpxu+vmzZu1+0akscWJnIaGBq+ImTNnGtvj1GP3V4TI3IdfNc6X9YR5nxxUuwisa975Abryzn6qufKtsaHPOzaxAQgoALhAiNhwC7w5j9qJEycq\/xG+dMmSJXTw4MGKb7LBN0t5nAoR\/+kUsSSi3p7q\/z8XCJdCJOryNf8RYdHWW265hW699VajZp97fCuR+ENEU3qfNcqTh0RnzpyhkZERT5Tl6hrzsWN0rvuXz0M8rYGm3LGHxNswrj65xcYVAAHlAJdggIENsDEZfrt376aHHnpoUlIIkQDk\/M5dJ0RMLzHz3\/vR3t5Oy5cvp2XLlnmnY9TTL1GbVXXNNRUimzZtotmzZ3tFCOdrGhUR37xPfenTXr76z4+bcC0XaYTYPHnypKfE8yJExDLZ+ODEySrxmf6JPrq0eYlzvPOIjXMQNAUCl2CUgQ2wMRmDIiIioyKHDh2irVu3IiISBJz\/eK1fiKhvzdi8L2NzfDcoT1B0RfYt7joc9oiYDK9k0yS1FySo1Qgl65EBLsE8BzbAhjsLxvVN3PrSSO90aUY0WN1b8fzzz1eWZsQjd\/L1XdMcuEO+AAAgAElEQVS7PHQAqOWLcqJOzPjbJPLIaIj4d9DdI3GNDSGSBn31dQgBcvqZJ+mF\/7G4kmDGHZ+jyz60LNFGwalAiHAJBs5AiHA5E9c3cetLI71zISIarbtZVVznLm9DjduxqCvedRec+fOIpZ4gEaKKF9t1OAiRuFa2y6+Lgog7QWrnLbArkJELTgVChEEXLyk4AyHC5QyECBexHKePa+zxpw\/Q8a6FHgJzH3jOu0+kCJ8sT5y621EF9ml9soxNWhjo6gEucLY2\/ANv9KjF9U02tkg6TyIRkaQbnUb5cY196sAuErerQoikYS3yjkqLKJT4CNGXVhRE7R0mTkREuGwHZyDSuJyJ65u49aWRHkIkAOW4xoYQSYO+RGlvSA3rFZwKhAiX9eAMhAiXM3F9E7e+NNLHFiK6\/SBhDZev8NbV1aXRP+s64hobQsQaeuOM\/qWY2nd\/iGb9t68a53edEE4FQoTLKXAGQoTLmbi+iVtfGuljCxF\/I8WxWHFj6cqVK6m1tbXya3GUd\/v27c42rCYNTlxjQ4gkZyEhQF47\/TIdu\/tdXiWurmiP22I4FQgRLofAGQgRLmfi+iZufWmkdypEgu7skB2Je49IGoDIOuIaG0IkOWvJl42lCElzQ2pYr+BUIES4rAdnIES4nInrm7j1pZHeqRCJuq1UREVMb1ZNo\/NhdcQ1NoSIewtmaT+IrndwKhAiXNaDMxAiXM7E9U3c+tJI71SIICJy3mTq\/oVZXftTucciDcJUa+L07wd540dW0hVLt6XRZeM6qoWNcQOrlBC4wNnaUA+80aMGIWLAJglSd3d3qfeIqPeIQIgYECckiV+EZBVPTJyIiHCZDs5ApHE5AyFiiJjuJE1LSwv19PSQzRszhtU6TRbX2BAibsyh4piVTalBPYNTgRDhsh6cgRDhciaub+LWl0Z6p0szaTQ4rTriGhtCJJ6lRBTkJ0\/9b\/rh51Z4BWVdhIg2wqlAiHBZD85AiHA5E9c3cetLIz2ESADKcY0NIRKPvupbPXkQIRAicCg2jIcQAW+4vInrm7j1pZE+thARyzDr16+ndevWEeeSMtt8aYAi6ohrbFWIiOvGL1twW1pNT7SepCdOEQl5YUcbnX76QCUSkpXjuVHAJo1NVP1Z\/T1wgbO14SZ4o0ctrm+ysUXSeWILEdFAdU9I2Ku28lTN4OAgZf2G1bjGVjdYQoiY0dh\/PHfqvAVU37XfLHMGUmHixNIMl4bgDEQalzNxfRO3vjTSOxEiakMlSEGN37NnDzU1NaXRt1h1uDD2szdN8dqQ1VMeNgAlNXH6RcjlH7uX6hZ\/2qaJVcuTFDZV65CjioELnK0NlcAbRERseFOoPHGFCCIi5nTwi5D69Qdo6s9\/0LyAjKTExImICJeK4AxEGpczcX0Tt7400juPiKTR6DTqiGtsCBEzK\/lFyJztQ3TxzLebZc5YKjgVCBEuJcEZCBEuZ+L6Jm59aaSHEAlAOa6xIUTM6Hv0zqtIYCU+eV\/CglOBEDFj\/flU4AyECJczcX0Tt7400kOIQIiweOZy4iySCBEgusSGZZSMJwYucLY2FAVv9KhBiNiwKad5XBhbbladdtM6mnZzV06RmNxsF5ODfzkm75EQiZALbApBEl8ngAuEiA2vwRsIERveFCoPhEgyYXa\/CBF3hIgLy4rwwcSZDGeKwI2gPoAzEGlcfrvwTdw6k06PpZmElmZEsTIigntEJkC+QITseI5qriyGCBH9g1OBEOFO2OAMhAiXMxAiXMRynN6FsbE0c54AfhHS8Ef\/ly5puCbHDLmw6XAqECJcQoMzECJczrjwTdw6k06fSEREvWlVvLorrn8X18A3NzdTa2tr0n1yUr4LY0OInI+EqNe2z97wJF3aeL0TO2WpEDgVCBEuH8EZCBEuZ1z4Jm6dSad3LkQESKtWraL+\/n566qmn6IknnqCenh46duwYtbW10cqVK3MhRlwYG0JkYjlm7JH1dOrALo\/Ll\/\/GWqr7ne6keV2V8uFUIES4xANnIES4nHHhm7h1Jp3eqRCRb8nIyMfevXsrQqS2tpb8\/0+6c3HKd2FseTxVPHgn9okU4cOdOH\/0539EL+6+2+t63t6O4dqLiw23\/LymBy5wtjbcBW\/0qLnwTTb2SDKPUyEil2QWLVrkRT10QmRgYID6+vpYL\/UmCUBQ2S6MXXohcu4cPXvzRR7E4mRMXl7RteUbJk5ERLjcAWcg0ricceGbuHUmnd6pEJERkfr6euro6LhAiGzcuJGGh4e9pRoRIcnyx4WxyyxExp8+QMe7FlZESP36\/YU5phvEWzgVCBHunAbOQIhwOePCN3HrTDq9UyEiGitBEq\/sPv\/885WlmX379lFnZyeV6fXdMgsRuT9GRELKIEIE9+FUIES4EzY4AyHC5QyEiCFi6qkZmUVEScQG1sbGRsNSqpvMhbHLKETUN3bKJEIgROBQbGYsCBHwhssbF76JW2fS6Z1HRJJucFrluzB22YRIUa9uN+UcnAoiIqZckenAGQgRLmdc+CZunUmnhxAJQNiFsYe7FtLppw\/Q2Hta6RfuG0jalqmUHzZxyv6KhhTp6nZTYOFUIERMuQIhEo0UxpMeIxe+KRr9dFOUTojIDbWLFy+mpqamQLRdGFs65iIdWw2aHH588E\/phe0f9\/CcvnQbvekjK9NlcgZqw8QJIcKlITiDiAiXMy58E7fOpNPHFiK6\/SBhjZ4\/f35Vj++Kkzs7d+6M3DTrwthlESL+fSFFP6YbxG84FQgR7oQNzkCIcDnjwjdx60w6fWwhknQDXZXvF0xRp3dcGLssQqSMJ2R0vIRTgRDhzlfgDIQIlzMufBO3zqTTl0KISBEyd+5cWrp0Ka1YsYI2b96MpRkLdvknTrkhtwwXlkXBBacCIRLFEf\/vwRkIES5nIEQiEOMs00RFJLjGMU0\/NDTkvXmThhAZ2dHmvbFSxD0isy79KY3+r+XeZlzxKePmVDgVs1EHZwtna8aUyanAGz1qECIGbJIgdXd3T3rcTlz3Li80mz59etUewOMKESGYGhoavJ7PnDnTAIHzScZ2Lp947G1aQ2GuN5eTw4xjT9DoA7d5nb1i7V\/Qz83\/VRY2RUyMiRMRES6vwRmINBPOnDhxopJMPCC7ZMkSOnjwYMU3mZSR5TROl2b8V7z7O65e8S5uWpUv86Z53TtXiKh9uOWWW+jWW281tue5R1YTffOLnhCZ0nnQOF+WE545c4b+7dt\/RVc8dtdEMwvUt7i4C2xGRkY8wVpTUxO3uMLkBy7BpgQ2wMZkoO\/evZseeuihSUkhRAKQ8z96508moiLy0bvHH3+88u+6ujoTWzhJwxUimzZtotmzZ3t1CwfDiYqM7bydxr\/+Be+NlSs\/8x0n7a92IePD36Oxjnd7zShSv1zgKoT4yZMnvW8pECLnEQUuwewCNsDGZO4REREZFTl06BBt3boVEZEg4LgREdcv8crlH9m+lpaWCx7Y4wqROKpT7hEpykZOcUz3hR1tlX0hVz96zmQMlSYNwux6UwOX4CEAbIANd4LEHhEDxEz2iIi7RNauXUvylV6DYp0lSVOIjP5pB730Z71e5KAId2uc\/u7f0fB9H\/BsMecL43TxJVOd2aUIBcGpQIhweQzOQIhwOQMhYoiY7vSMvMhM7AcRIkR8enp6KM39IaLONIXI2CNdNPboeq+veY8ejD99gI53LZxgwM8232L5YfKAgFOBEDGcIivJwBkIES5nIES4iGUwPYQI3yjqzane5tQ79tCc97wf+yB8UMKpQIhwRxc4AyHC5QyECBexHKd3YeyiRETUx+zqPz9Ox48fpzlz5kCIQIgYjXA4WzhbI6JgPBnB5MI3GVWUYiKnx3dTbHfiVbkwdhGEiLokM7NjH130rhsgRALYB4eLiAh3YgJnINK4nHHhm7h1Jp3euRCRJ2cGBwe1ba\/2o3emgLowdhGEiPqOjNhwi4kTE6fpGJLpwBlwhssZkR680aPmwjfZ2CPJPM6FiLi0TADV19dHad4P4hokF8ZWowl5uwJdPaqrnvrB5ACnwh1r4Aw4w+UMhEgwYi58k409kszjVIhEXWiWZEdcl+3C2OJ6d3GXiPjkToiMDdPR\/zJxkdusrv1UO2+B9284FTgV7lgDZ8AZLmcw10CI2HDGywMhMhm6vAoR9ZSM\/w4UOBU4Fe4EAc6AM1zOQIhAiNhwxssTdbOqdcFVyFjmiMjRO68iIUaECKlfv9\/7W37gVOBUuMMRnAFnuJyBEIEQseFMJY904OLV2qamplhlVTNzWYXIK0f+kY6tfq8Hve4SNjgVOBXuuARnwBkuZyBEIERsOOPl0d2o6i+sTKdm8rY0oy7JTJ23gOq79l\/ABTgVOBXuBAHOgDNczkCIQIjYcKZweVxERNRTM+qGz6yCJS8uC3sbB04FToXLX3AGnOFyBkIEQsSGM0Z5xB6Sbdu20fLlyzN\/tLdsQuS10z+mIx+\/zLNjmGiCU4FTMRrsSiJwBpzhcgZCBELEhjOhedQlmzItzeQlIhJ2SsZvWDgVOBXuBAHOgDNczkCIQIjYcEabRz4wNzw87P2+paWlKi\/u2nSoLBGRoIvLgjCDU4FT4Y4ncAac4XIGQgRCxIYzk\/JIJy5\/2N3dTa2trbHLTbMA10Jkxop+umzBbWl2waguNWqjOyWDiIgRjF4iOFw9VsAFQsR8FJ1PCd7oUXPhm2zskWQepzer7t27lzo7Oyvtve+++2jfvn3U29tLjY2NSfbDedmujC3fasnqZlX\/WzJRQGJygFOJ4gjEqzlCGE8YT+ZsmUjpyjdx600yvRMhIt6X2blzp9dOdQ+IWJpZs2ZNaYWIuvciixGREz030k++NfE4oekV9Jg4MXFyJyRwBpzhcgYRxmDEIEQ02IRd6w4hcoTELaXik0UhIqMhb\/roH9L02z5jNFfAqcCpGBFFSQTOgDNczkCIQIiwOaPuCamvr6f+\/n5vKQZCJLtCRL3GXURDTD9wKnAqplyR6cAZcIbLGQgRCBEbznh5\/KdksEeESEYdpt20jqbd3GWNrcuM6pKRyQZVtW44FTgVLhfBGXCGyxkIEQgRG85MyuO\/6r2sp2YEKFkUItwNqhAiZkMCDlePE3CBEDEbQZNTgTd61LBHhMkm+Rrv4ODEhsiy3SOSRSFyvGshiSO74sONhuBbSvgAwMQJIcKcInHkOwQwjCcIEe54ikwvT9aU6WbVLAoRGQ2pW3w\/Xf6x\/xppN38CTA74dsslDTgDznA5gy89wYghImLDJl+er33ta3TttdeW4q0ZVYic+nAHzW\/vcYCgfREmj9pFlQ6nAqcSxRGIV3OEMJ4wnszZMpESQoSLWI7TuzK2PJ0iblUVR3ir+ZHREJslGdluTJyYOLkcBmfAGS5nEBFBRMSGM4XLUyQhwnnULsqQcCpwKlEcQUTEHCGMJ4wnc7YgIsLFKvfpiyREXj70GJ3c\/FueTeJEQ\/AtJZzWcCp6fIALnK2NQwBv9Ki58k02Nkkqj5Mr3pNqXDXLdWXsLCzNyCWZqfMWUH3X\/liwYnKAU+ESCJwBZ7icwZceLM3YcKZweVwJEblBdOw9rfQL9w2kjpN6XNf0PZmwRsKpwKlwSQzOgDNczkCIQIjYcKZweVwLERfRCBuQZTTkjb96B12x\/E9sipiUB04FToVLInAGnOFyBkIEQsSGM5U8\/ltV\/YWV7R4RGRGphhBRj+vWr99PNTPeGsu2mBzC4YPD1eMDXCBEbCYe8EaPmqsvyTY2SSqP0z0i8iZV0dienh6qra1Nqt2Jl+vK2NUSIupJmasGXqEpr7vYCWaYHOBUuEQCZ8AZLmfwpQcRERvOeHlkNGTRokXU2tpqXY5pRvHI3oYNG2jLli2RF6TJm13VssOunHclREZ2tNGpA7u8aATnlVtTDILSubi8TFc2nAqcCpeb4Aw4w+UMhAiEiA1nvDwyItLc3Jy4EJGiR9Tb19cXKkRs2pV3ISL3hszq2k+18xZY29SfEU4FToVLJnAGnOFyBkIEQsSGM5U8IkqxZs0a6u3tpcbGxlhlBWWWIkH83mTPiRQtHR0d1NTUZNSmvAoRsSQzvG4hib+TiMLAqcCpGA0gJRE4A85wOQMhAiFiw5lKnqQ3q0qB0N3d7dU5MDAQGRHhLOHIjrgSIqNf6KSXvtyTiCjQGUrdGxL38jJd+XAqcCrcCQKcAWe4nIEQgRCx4YyXJ+3Nqnv37jUSIiJdZ2fnpH6F7Q8RCV0JkbFHumjs0fVe3UkIA7VTSUdDMDmEDw04XD0+wAVCxMapgDd61Fz5JhubJJXH6amZtDermgoRsVF1cHCQ+vv7veUiE8Ekjb1nzx5qaGjw8J85cybbDqceu78iROY+\/Co7PyfDq\/\/6dRIXmIlP\/dYhqrky\/nFdf\/2YHOBUOJyEeIV45fJFpsdccx65EydOVP5z7NgxWrJkCR08eLDim2wxzko+p0LEZlNoHCBMhYiuDrFc09bWRps3b9buG1H3ocj8t9xyC916662sJp97fCuR+ENEU3qfZeXlJj635uqJLNMaaErnQW52o\/RnzpyhkZERT5TV1NQY5SlLImCjtzRwCR4BwAbYmMyPu3fvpoceemhSUgiREOSiHLwJ6KZp4giRqOiNFCKbNm2i2bNne00SzpcbFRFRipH7b\/Dy139+3LRr7HTjTx+gsZ6PTNSzdYiobiKK4\/ojxObJkyc9JQ4hMhldYKNnG3AJHoXABtiYzNEiIiKjIocOHaKtW7ciIhIEXNRGVZHP5JSLSOe\/96O9vZ3EqRf1k4YQias6xR0i4i4R8XHx1ksQ9vK4bhInZdQ6ES4NnjaAjR4b4ALOmDhbfxrwRo8a9ojYsCnBPCZCRC4X1dfXTxIyUceMXRk7DSGinpRJUuwIU2JygFPhDmlwBpzhcgZzTTBirnyTjU2SypPIHpHFixcb39cRp2MmQkSUr248FfeIyMiN+Lc\/yiLb48rYaQiRtKIhmBzC2QqHi4gIdz4DZyDSuJxx5Zu49SaZ3qkQidp34bojQUJELOuIjyoy\/JtPdUs9avtcGfuZv\/1Lqtk2sXcjiWhF0veGIFxqzlo4FQgRc7ZMpARnIES4nHHlm7j1JpneqRBJ+9RMksC4MrbYRCqP1Lq+bl30P81oCCZORERsxhycLZwteGODgD6PK9\/krkXxS3IqRERzovZexG9yOiW4MnaSQkQtO+nL0iTqcCpwKtwRCM6AM1zO4EtPMGKufJONTZLK41SIuDw1k1SHTct1ZWxVLJz9\/a\/QO37p102bEJnu6J1XJfamTFDlcCpwKpHE9CUAZ8AZLmcgRCBEbDhTuDyuhMjR0dN0tr3Ww8elEFEFThJ7TyBE+JSGw9VjBlwgRPijCftngjBz5ZtsbJJUHqcRkahGij0k27Zto+XLl1NdXV1U8qr+3pWx1c2kM1b002ULbovdrzTelIEQ4ZsJDhdChMsacAYijcsZV76JW2+S6VMRIuqSjemFZkl22qRsV8ZOSoiIZRnxSTMagnBpOHPgVCBETOYWNQ04AyHC5Ywr38StN8n0iQoRed378PCw14eoF2+T7Ci3bJfGlidbxhf\/Cc372B3cplyQfrhrIZ1++gAlfYuqrqGYODFxcgkMzoAzXM7gS08wYi59k41dksiTiBDx39nR3d1Nra2tSbQ\/sTJdGlsKkWk3raNpN3fFarMaYUniOHBU4+BU4FSiOOL\/PTgDznA5AyECIWLDGS+PuGCss7Ozkv++++6jffv2UW9vLzU2NlqXW42MWRUi1YyGYHIIZyIcrh4f4AIhYjOHgzd61Fz6Jhu7JJHHSUREfaBO3QOS5ztFXBpbHrMVG1XFhlXbT7WjIRAiECI23IVDgRABb2wQgBAxRi3sWncIkQkYK0LkQ7fTjDs+a4ytP2G1oyEQIhAiNuSFEIEQAW9sEIAQYaGm7gkRr9z29\/d7SzEQIj4hEjMiIveazOz8c\/q56z7KspGrxHAqcCpcLoEz4AyXM\/jSE4yYy2i9jV2SyONkaUY2zH9KBntE3AmRF3ffQz\/68894J2Xq1+\/3\/q7GB04FToXLO3AGnOFyBkIEQsSGM5Py+K96L\/upGbmkMnXeAqrv2s\/GV90bYlsGu9KADHAqcCpcLoEz4AyXMxAiECI2nNHmka\/xDg4Oer8v6z0icYXIqy8coe+vmLjALK3H7YJIAKcCp8KdIMAZcIbLGQgRCBEbzkTmkSdrynazqgBmZEcbnTqwy\/oCsmo8bgchEknpCxLA4eoxAy4QIvzRhLdmgjDDHhEbNuU0j0tjj35hLb305Y1WQqRaj9tBiPCJC4cLIcJlDTgDkcbljEvfxK07qfRON6sm1chqlOvS2DIiYrO0koUjuyr+mDgxcXLHIzgDznA5g6UZLM3YcKZweVwKkbFHumjs0fUeRpw9Huom1bQft0NEhE9pOFxERLisAWcg0riccembuHUnlR4RkQBkXRpb7A8RURGuEDn+3z9M4\/\/811U\/souIiNnwg1OBEDFjyvlU4AyECJczLn0Tt+6k0kOIpCxETCMbajTk8t\/6JNUt+lRSHGCVi4kTEyeLMIRNh2F4YTxhPHHHE4QIF7Ecp3dpbDUiYiNETPOkATcmTkycXJ6BM+AMlzMiPXijR82lb7KxSxJ5EBFJISJic\/Ila5tUJUyYHOBUuBMROAPOcDkDIRKMGISIDZtymselsVUhMqtrP9XOWxCKShZe2Q1qIJwKnAp3SIMz4AyXMxAiECI2nClcHpdChCssjt\/\/azR++K+s7h1J2hBwKnAqXI6BM+AMlzMQIhAiNpwpXJ6khMiMFf102YLbAvFSRUvtuxbSrHVfyxS2cCpwKlxCgjPgDJczECIQIjacKVwel0JEgPPsTVM8jKKEiM1+kjTBh1OBU+HyDZwBZ7icgRCBELHhTOHyJCVEpt20jqbd3BWIV1Y3qcoGw6nAqXAHOzgDznA5AyECIWLDmcLlSUqIiGUZERUJ+sjIyZxtz9DFsxozhyucCpwKl5TgDDjD5QyECISIDWcKl8e1EJEv6F76oTto9h1\/osUri1e6+xsKpwKnwh3s4Aw4w+UMhAiEiA1nCpcnKSESFhHJ+rIMJodwmsPh6vEBLhAiNg4CvNGj5to32djGdZ7SXGi2d+9e6uzsrODX3t5OHR0dgXi6NrYUGVPnLaD6rv3aeuWyjMldI66JYFoeJgc4FVOuyHTgDDjD5Qy+9CAiYsOZTOcRImT79u3U399PjY2NNDo6SsuWLaOmpqZAMeJaiIhH78RV7zUz3kriynb\/Jw\/LMpgcEBGxGegQIhAi4I0NAoiIuEOtyiWNj4\/T2rVrqbm5mVpbWyutEUJj1apVFXHib6ZrITI6cB+99MX7vWqufvTcBajkYVkGQgRCxGY4Q4hAiIA3NghAiLhDLaMlDQ0N0Zo1a6i3t9eLkiQtRNSH73RCJA\/LMhAiECI2wxlCBEIEvLFBAELEHWoZLUks1wwMDFBfXx\/V1dWlKkT8r+nmZVkGQgRCxGY4Q4hAiIA3NghAiLhDLYMlcfaI7NmzhxoaGrxezJw507o3r\/7r1+l410Ivf\/3WIaq58q2Vsl64\/wY6\/fQBomkN2v0j1pUmkBFOBU6FSytwBpzhcgZfeiYjduLEicoPjh07RkuWLKGDBw9WfJMNvlnKU5pTMxJ0uWfk6NGjgdEQkVbuEVGNdcstt9Ctt95qZ7+xY3Su+5e9vFPa9xC9ralSzrk1V\/\/s518getv77cpPKdeZM2doZGTEE2U1NTUp1ZqPaoCN3k7AJZi\/wAbYmMxuu3fvpoceemhSUggRE+QymMZUhKhCZNOmTTR79myvN8L5xomKDH+81itnxicfp4vf+QHv3+JtmbGej3j\/FpESqpuIvmT1IzA8efKkp8QhRCZbCdjoWQtcgkczsAE2JnO9iIjIqMihQ4do69atiIiYAFeNNP67QlpaWqinp4dqa2uJI0JUIeJSdcoNqep7M3k5LSPtiTB7MLOBjR4b4ALO2PgD8EaPmusTnTa2cZ2nFEszXBGSlBD5+uJZVH\/2BKm3q1Ze5b3zQbpsYZtr+zovD5MDnAqXVOAMOMPljEgP3kCI2PAms3k2btzo7fkIOiGja3gSqvNLd\/8Gzf\/+n5G8XVUsy8gNrFm+TVXFB5MDnAp3oIMz4AyXMxAiwYgl4Zts7OMyT+EjIuK+kLa2NhoeHtbiJk7FiBtW\/Z8kjP1POzvoDV\/t9aoSd4nkbVkGk0P40IPD1eMDXCBEbJwWeIOIiA1vCpUnCSHy4K4BWvAXiz2cRARERkOmL91Ob\/rI7+UCP0wOcCpcooIz4AyXM\/jSg4iIDWcKlycJIfL1771E9Z3TPKzEPhFx26r4+C84yzKYcCpwKlx+gjPgDJczECIQIjacKVyepIQI3XeNt2FVfsJe480iqHAqcCpcXoIz4AyXMxAiECI2nClcniSEiACp7u799M3v\/4qHl3iJt379fu\/vvHzgVOBUuFwFZ8AZLmcgRCBEbDhTuDxJCZFr7\/97ajo6QG1T\/4He095NtfMWXIDd0dHT9I0jP6Jdf6\/fYKtm2LH4GppbNzUUf1Heioe\/Y2Sjjl+7ij7w9ssD0wqn0v75f6bRV8xuVU27faLhoq+izyYf1+27df5U+o2mxtDL3qrZvij7JoHfsy\/82OPM1KnhPBV1V6N9LscHF78tv3kVXXxmjObMmRPImWq2z\/X44NpXzDdhvKl2+6LmmCTaV\/PD7+KK9yjgi\/L7pITIXXu\/S58\/dNyDafQzE2\/P+D\/CUT38jfPLN2GY7rvzvaHCQeQVE5kQQCYfMXAWvy\/4TR0xMbTs+DZ96wdmjj7t9ok+ivb93f97yaS75Lp9XR++gu781WtChUg12xdl3yTwE0LkF3u+YWSParTP5fjg4vfI0n9Hb3v96Ugh4mr8ctvnenyUzb5J4HfVT49AiBjNJgVIlJQQEZPejQ982wNewEUAAAyASURBVHOAQZEMIUI2\/p\/nPBTnTAv\/FmnyDUNOPiZmiSpPCJGuL3+Hnn7RpDSzb7gu2yfKEtiJjcEmn6j+yjKEeIj6nD17lpb9whsiIyLVap9ov0l\/XbdPildXERHX7asm\/+764MxIIVLN9pnwJan2ifEk\/oTxpprti5oPTMcbFz9EREyQL0iapIRI3uHBen+wBYGNHhvgAs7YzHvgjR61Ivqmwl9oZjMARJ4iGtsWCzUfJgc4FS6PwBlwhssZkR68gRCx4U2h8kCI4Nstl9CYOMEZcIaLAEQaF7Ei+iZERAJYUERjcwmvSw9ni4mTyyNwBpzhcgYRkWDEiuibIEQgRFhzBJwKnAqLMAixh8KF8YTxxB1PECJcxHKcvojGdmEOTJyYOLk8AmfAGS5nEBFBRMSGM4XLAyGC9X4uqeFwwRlwhosARBoXsSL6JizNYGmGNQ7gbDFxsgiDpRkszXAJ87P0mGv0wEGIWBIqj9mKaGwXdsDkACHC5RE4A85wOYOlGSzN2HCmcHkgRBBm55IaDhecAWe4CECkcRErom\/C0gyWZljjAM4WEyeLMFiawdIMlzBYmglFDELEklB5zFZEY7uwA4QIhAiXR+AMOMPlDJZmsDRjw5nC5YEQQZidS2o4XHAGnOEiAJHGRayIvglLM1iaYY0DOFtMnCzCYGkGSzNcwmBpBkszlpwpXLYiqk4XRoIQgRDh8gicAWe4nMHSDJZmbDhTuDwQIgizc0kNhwvOgDNcBCDSuIgV0TdhaQZLM6xxAGeLiZNFGCzNYGmGSxgszWBpxpIzhctWRNXpwkgQIhAiXB6BM+AMlzNYmsHSjA1nCpcHQgRhdi6p4XDBGXCGiwBEGhexIvomLM1gaYY1DuBsMXGyCIOlGSzNcAmDpRkszVhypnDZiqg6XRgJQgRChMsjcAac4XIGSzNYmrHhTOHyQIggzM4lNRwuOAPOcBGASOMiVkTfhKUZLM2wxgGcLSZOFmGwNIOlGS5hsDSDpRlLzhQuWxFVpwsjQYhAiHB5BM6AM1zOYGkGSzM2nEktz\/j4OK1du5YGBwcrde7Zs4eamppC27Bx40bauXPnpDQtLS3U09NDtbW1F+SFEEGYnUtqOFxwBpzhIgCRxkWsiL4pV0szUoQIw0kBIY0SJkZkvubmZmptbTWyexGNbdTxiERwtpg4uTwCZ8AZLmcQEUFExIYzqeQZGhqiNWvWUG9vLzU2NlbqFNGO4eHhwOjG6OgoLVu2jDo6OiIjJ7JQCBG9SY8cOUK7du2i22+\/nRoaGlKxe14qATbgDJer4EwwYsBGj00RfVOuIiJBlN27dy898cQTgUJECJgNGzbQli1bqK6uzmiuKKKxjToekQi4lOubCjjjAgFwxgZFzDUQIja8qUoeuexSX1\/vRTx0HyFUOjs7J\/0qbH+ISIhBUJ5B4Iq44Aw4w+USOAORBs4Q5T4iYrJHRCzdiM2t\/f393pKObq+JnwyYIOBUMEFwEQBnuIhhnoEQAWdyLkTEkktbWxuJ6EZQNCTIyDLv5s2btftGVIGDvRDnUTx27BgtWbKExOZg4DKZXcBGP9qAS7CrATbAhitEJGcOHjxYmDk4txGROCJEGF5uYF20aJH2JI0w9urVq+nQoUNcniA9EAACQAAIAIHEELj++uvp4YcfTqz8tAvOrBDx3\/vR3t5eiXrEFSEmQkSkEWJE\/MEHCAABIAAEgEBWEBDR6CJFpDMrRKKWVEyXY4I2swYdBc4K0dAOIAAEgAAQAAJlQCBXQkQup4hbVDl7QvwbWm3LKQMh0EcgAASAABAAAmkikCshojuGK8GaP38+9fX1efeEiGUd8VHFihQjMr261JMm4KgLCAABIAAEgAAQOI9AroQIDAcEgAAQAAJAAAgUCwEIkWLZE70BAkAACAABIJArBCBEfObyv+4bdQNrrqwds7G6pTF1SSxm8bnLLrmyePHiC+6i8S8FmrwQnTsAQhochI3cn3X48OFJubu7u40fpMwrTv7xo1seLiNvonApM2f8fNCNkyJwBkJEmdX8J2xMro\/P66Ro027d3hubcoqSRx4x94sMMTGsWrWqcpOv\/\/9F6X9YP4KwKetpNeFst2\/fXuGEbsN8GXljgktZOeO\/dFP+f+XKlRXRXhTOQIgos6nOYZR1EPidjBRlzc3Nhf\/mGiUU\/N\/QVCESJF7LIuLCsBG4ijEmsJAby6OwLsLvg8aOOt+IOyHWrl1L\/jeziswbE1zEkxxl5Izgve5VefWBV5GmKJyBEFFmOt0rvnDAEwAJB3PPPffQvffe673XU9aPdLRz586lpUuX0ooVK0h9JkD+XpzYEsfM5acMk2kUNgILMcbE8+6c4\/dF5Zr6JWf69Om0bNkyD5ey8cZvX\/+XP3DmPEKqOBG+qSicgRBRRoHu2weWZyYA8q9Dip+VeX+I6L\/uvaKgCFrZlmd02Pj3X8mhV4b9IToxJRzswMCAFx168cUXac2aNdTb2ztJ6JeNN1KsSlxqa2u9b\/3i0VL1U0bO6JZqisIZCBEIEaMvnHJDmboMIYSbmCjLFGZXwYIQCaaODhs1YtLT00PCyejWvY0ImfNE\/j0iELDnI6\/iW768tBKcOf8umtjgrR6eKBJnIEQgRKyn9KiHA60LzklGCBGeEAlKrUYGxIWERf\/IyNDRo0crIr5ITsXWfjpcwJnJCBQ1igYhAiFiO29Q2ZetIETcCJEyLT8EOduyCxGOCJFLxerJNOtJLGcZ1S9\/1113XWGW8yBEFCJisypvVEKIDFFbWxs2q2pooxNpQewqixAJc7Zl3uTMFSEQIsto0aJFdMMNN2CzKs9l5SM1ju8G20l3lCxo8syHteO3MmxDZpmOYeqQDIoW+YWbyKv7AhDfOtkqIcrZlvXYdxQuQYK26JwJezVejiFxWADHd7M1zp20RhpfFCY204mPztBOKstZIf5NhX6sxMbDsn2CJkn\/a89l+cav2j8IG\/8GZz9WReWQycbuMvLGBJeycsbPB92cWxTOYGnGN\/Phivfodf\/h4WEvUdmvvw9bfijCtctxREEYNvLWVVl+0a+\/l1jIcePHVe1\/mXjDwaVsnJEcMXk1vgicgRCJM9siLxAAAkAACAABIBALAQiRWPAhMxAAAkAACAABIBAHAQiROOghLxAAAkAACAABIBALAQiRWPAhMxAAAkAACAABIBAHAQiROOghLxAAAkAACAABIBALAQiRWPAhMxAAAkAACAABIBAHAQiROOghLxAAAkAACAABIBALAQiRWPAhMxAAAkAACAABIBAHAQiROOghLxAAAkAACAABIBALAQiRWPAhMxDIDwLybaDDhw+HNrq7u5ve8pa3UFZeN+W+aSTS33PPPXTvvfdSY2NjfgyElgKBkiIAIVJSw6PbQEB9Ury1tTWzgIjrvcWno6PDuI3i2muRr6+vj+rq6ozzISEQAALpIwAhkj7mqBEIZAKBPAgRW0Eh34xqbm6mLIusTBABjQACVUYAQqTKBkD1QKBaCIQJEf+LwSK6IB5tu\/baa+lTn\/qU1+T6+nrq7++nF198kZYsWVLphu4RO\/Fse2dnZyVNe3t7ZIQj6il09RE5XZ22IqZa9kC9QKCsCECIlNXy6HfpEeAKkZ07d5IUEOor1eorzEJwbN++3RMocn+GEDGDg4OVn8l6m5qaQsWI7gVf+bOVK1dWIh1+0SQNm4eIT+lJCACAABFBiIAGQKCkCHCFiHD46p4LnejwiwedcBBwy6fLdZEMaQ6dwAgSHToTBkVUSmpudBsIZBYBCJHMmgYNAwLJIsAVImIppKenh2pra72GmQgRXRqR1yRaIfIODAxMEj\/qyR+T5R25pKS2O1lUUToQAAJcBCBEuIghPRAoCAJpCRF1b4gfOnFUOGgzqRAR\/iiMzC9+J5aK5CdIlECIFISs6EahEYAQKbR50TkgEIxAWkLEH9UwtYkuIqLLKzfC6sQIhIgp2kgHBKqHAIRI9bBHzUCgqgikIUR0G05Fp4N+rgJiuh9E7gURedUlGOwRqSq9UDkQMEYAQsQYKiQEAsVCIA0hIhDzn5oJEg5+dHViRbfJNWhDrMk+lGJZFL0BAvlEAEIkn3ZDq4FAbATSEiKioTb3iEgRI\/5Wb1WVYkQFQLfXBPeIxKYICgACqSAAIZIKzKgECAABGwRMl2f8ZeNmVRu0kQcIVAcBCJHq4I5agQAQMEQAb80YAoVkQCCnCECI5NRwaDYQKAsCeH23LJZGP8uKAIRIWS2PfgMBIAAEgAAQyAAC\/x+0yI9vaqFZigAAAABJRU5ErkJggg==","height":263,"width":437}}
%---
%[output:6c187960]
%   data: {"dataType":"text","outputData":{"text":"\nLONG-TERM DISTURBANCE RESULTS\n","truncated":false}}
%---
%[output:7acd5aa2]
%   data: {"dataType":"text","outputData":{"text":"PD arm angle at 30 s = -2.12210 deg\n","truncated":false}}
%---
%[output:9e4ee1bf]
%   data: {"dataType":"text","outputData":{"text":"PID arm angle at 30 s = -0.00499 deg\n","truncated":false}}
%---
%[output:43d69068]
%   data: {"dataType":"text","outputData":{"text":"\nInitial five-gain cost = 6.587187\n","truncated":false}}
%---
%[output:82eb347a]
%   data: {"dataType":"text","outputData":{"text":" \n Iteration   Func-count         f(x)         Procedure\n     0            1          6.58719         \n     1            6          6.32076         initial simplex\n     2            8          2.72183         expand\n     3            9          2.72183         reflect\n     4           10          2.72183         reflect\n     5           12          2.07904         expand\n     6           14          1.40225         expand\n     7           15          1.40225         reflect\n     8           17           0.1494         expand\n     9           19         0.122789         reflect\n    10           21         0.122789         contract inside\n    11           22         0.122789         reflect\n    12           24         0.122789         contract inside\n    13           25         0.122789         reflect\n    14           27         0.122789         contract inside\n    15           29         0.122789         contract inside\n    16           31         0.122789         contract inside\n    17           33        0.0700606         contract inside\n    18           34        0.0700606         reflect\n    19           36        0.0677866         reflect\n    20           38        0.0677866         contract inside\n    21           40        0.0646604         reflect\n    22           42        0.0646604         contract inside\n    23           44        0.0643852         reflect\n    24           45        0.0643852         reflect\n    25           47        0.0643852         contract inside\n    26           49        0.0643852         contract inside\n    27           51        0.0643852         contract inside\n    28           52        0.0643852         reflect\n    29           54        0.0643189         reflect\n    30           56         0.062239         contract inside\n    31           58         0.062239         contract inside\n    32           60         0.062239         contract inside\n    33           61         0.062239         reflect\n    34           63        0.0615637         contract inside\n    35           64        0.0615637         reflect\n    36           66        0.0615637         contract inside\n    37           68        0.0615637         contract inside\n    38           70        0.0607244         expand\n    39           71        0.0607244         reflect\n    40           73        0.0607244         contract inside\n    41           75        0.0607244         contract inside\n    42           76        0.0607244         reflect\n    43           77        0.0607244         reflect\n    44           79        0.0588649         expand\n    45           80        0.0588649         reflect\n    46           82        0.0588649         contract inside\n    47           84        0.0588649         contract inside\n    48           85        0.0588649         reflect\n    49           86        0.0588649         reflect\n    50           88        0.0576751         expand\n    51           89        0.0576751         reflect\n    52           91        0.0568894         expand\n    53           92        0.0568894         reflect\n    54           94        0.0553427         expand\n    55           95        0.0553427         reflect\n    56           97        0.0553427         contract inside\n    57           99        0.0553427         contract inside\n    58          101        0.0553427         contract outside\n    59          102        0.0553427         reflect\n    60          103        0.0553427         reflect\n    61          104        0.0553427         reflect\n    62          111        0.0553427         shrink\n    63          112        0.0553427         reflect\n    64          114        0.0553427         contract outside\n    65          116        0.0552583         reflect\n    66          118        0.0552583         contract inside\n    67          120        0.0548991         expand\n    68          122        0.0548991         contract inside\n    69          123        0.0548991         reflect\n    70          125        0.0548299         reflect\n    71          127        0.0548299         contract inside\n    72          129        0.0547447         reflect\n    73          131        0.0547447         contract inside\n    74          133        0.0543159         expand\n    75          134        0.0543159         reflect\n    76          135        0.0543159         reflect\n    77          137        0.0543159         contract inside\n    78          139        0.0542163         reflect\n    79          141        0.0541122         reflect\n    80          143        0.0541122         contract inside\n    81          145        0.0540962         reflect\n    82          147        0.0540962         contract inside\n    83          149        0.0540962         contract inside\n    84          151        0.0540962         contract inside\n    85          153        0.0540962         contract inside\n    86          155        0.0540941         reflect\n    87          157        0.0540941         contract inside\n    88          159        0.0540941         contract inside\n    89          161        0.0540941         contract inside\n    90          163        0.0540941         contract inside\n    91          165        0.0540941         contract inside\n    92          167        0.0540941         contract inside\n    93          169        0.0540941         contract inside\n    94          171        0.0540941         contract inside\n    95          173        0.0540941         contract inside\n    96          175        0.0540941         contract inside\n    97          177        0.0540941         contract inside\n    98          179        0.0540898         reflect\n    99          181        0.0540898         contract inside\n   100          183        0.0540898         contract inside\n   101          185        0.0540898         contract inside\n   102          187        0.0540898         contract inside\n   103          189        0.0540734         expand\n   104          190        0.0540734         reflect\n   105          192        0.0540433         expand\n   106          193        0.0540433         reflect\n   107          195        0.0540135         expand\n   108          196        0.0540135         reflect\n   109          198        0.0539688         expand\n   110          200          0.05391         expand\n   111          202          0.05391         contract inside\n   112          203          0.05391         reflect\n   113          205          0.05391         contract inside\n   114          206          0.05391         reflect\n   115          208        0.0538014         expand\n   116          209        0.0538014         reflect\n   117          211        0.0536841         expand\n   118          212        0.0536841         reflect\n   119          214        0.0535378         expand\n   120          216        0.0533212         expand\n   121          218        0.0533212         contract inside\n   122          220        0.0533212         contract inside\n   123          221        0.0533212         reflect\n   124          222        0.0533212         reflect\n   125          224        0.0530382         expand\n   126          226        0.0526867         expand\n   127          227        0.0526867         reflect\n   128          229        0.0526409         reflect\n   129          231        0.0520008         expand\n   130          233        0.0513551         expand\n   131          234        0.0513551         reflect\n   132          236        0.0506235         expand\n   133          237        0.0506235         reflect\n   134          239        0.0488036         expand\n   135          240        0.0488036         reflect\n   136          242        0.0488027         reflect\n   137          244        0.0467674         expand\n   138          245        0.0467674         reflect\n   139          247        0.0461225         reflect\n   140          249        0.0447196         expand\n   141          251        0.0447196         contract inside\n   142          253        0.0445812         reflect\n   143          255        0.0445812         contract inside\n   144          257        0.0444732         reflect\n   145          259        0.0440269         reflect\n   146          261        0.0440269         contract inside\n   147          263        0.0440269         contract inside\n   148          265        0.0440269         contract inside\n   149          267        0.0438875         reflect\n   150          269        0.0438875         contract inside\n   151          270        0.0438875         reflect\n   152          272        0.0437036         reflect\n   153          274        0.0437036         contract inside\n   154          276        0.0431126         expand\n   155          278        0.0431126         contract inside\n   156          279        0.0431126         reflect\n   157          280        0.0431126         reflect\n   158          282        0.0431126         contract inside\n   159          284        0.0426745         expand\n   160          285        0.0426745         reflect\n   161          287        0.0426745         contract inside\n   162          289        0.0426745         contract inside\n   163          291        0.0426745         contract inside\n   164          292        0.0426745         reflect\n   165          294        0.0426014         reflect\n   166          296        0.0426014         contract inside\n   167          298        0.0414864         expand\n   168          299        0.0414864         reflect\n   169          300        0.0414864         reflect\n   170          302        0.0414864         contract inside\n   171          304        0.0413972         reflect\n   172          306        0.0412864         reflect\n   173          308        0.0412864         contract inside\n   174          310        0.0412864         contract inside\n   175          311        0.0412864         reflect\n   176          313        0.0412787         reflect\n   177          315        0.0412128         reflect\n   178          317        0.0412128         contract inside\n   179          319        0.0411278         expand\n   180          321        0.0411275         reflect\n   181          323        0.0411061         reflect\n   182          325        0.0410732         reflect\n   183          327        0.0410229         reflect\n   184          329        0.0410035         reflect\n   185          331        0.0410035         contract inside\n   186          333        0.0409692         expand\n   187          334        0.0409692         reflect\n   188          336        0.0409692         contract inside\n   189          338        0.0409581         reflect\n   190          340        0.0409581         contract inside\n   191          342        0.0409541         reflect\n   192          344        0.0409541         contract inside\n   193          346        0.0409541         contract inside\n   194          348        0.0409541         contract inside\n   195          350        0.0409541         contract inside\n   196          352        0.0409541         contract inside\n   197          354        0.0409541         contract inside\n   198          356        0.0409541         contract inside\n   199          357        0.0409541         reflect\n   200          359        0.0409537         reflect\n   201          361        0.0409537         contract inside\n   202          363        0.0409537         contract inside\n   203          365        0.0409527         reflect\n   204          367        0.0409527         contract inside\n   205          369        0.0409481         expand\n   206          370        0.0409481         reflect\n   207          372        0.0409481         contract inside\n   208          373        0.0409481         reflect\n   209          375        0.0409442         expand\n   210          376        0.0409442         reflect\n   211          378        0.0409374         expand\n   212          379        0.0409374         reflect\n   213          380        0.0409374         reflect\n   214          382        0.0409362         expand\n   215          384        0.0409261         expand\n   216          385        0.0409261         reflect\n   217          386        0.0409261         reflect\n   218          387        0.0409261         reflect\n   219          388        0.0409261         reflect\n   220          390         0.040919         expand\n   221          391         0.040919         reflect\n   222          393        0.0409112         expand\n   223          394        0.0409112         reflect\n   224          396         0.040892         expand\n   225          397         0.040892         reflect\n   226          399         0.040877         expand\n   227          400         0.040877         reflect\n   228          402        0.0408491         expand\n   229          404        0.0408113         expand\n   230          405        0.0408113         reflect\n   231          407        0.0407853         expand\n   232          408        0.0407853         reflect\n   233          410        0.0407036         expand\n   234          411        0.0407036         reflect\n   235          412        0.0407036         reflect\n   236          414        0.0406937         reflect\n   237          416        0.0406937         contract inside\n   238          418        0.0406937         contract inside\n   239          420         0.040677         reflect\n   240          422         0.040677         contract inside\n   241          424        0.0406399         expand\n   242          426        0.0406399         contract inside\n   243          428        0.0406399         contract inside\n   244          429        0.0406399         reflect\n   245          431        0.0406399         contract inside\n   246          433        0.0406399         contract inside\n   247          434        0.0406399         reflect\n   248          436        0.0406399         contract inside\n   249          438        0.0406399         contract inside\n   250          439        0.0406399         reflect\n   251          440        0.0406399         reflect\n   252          441        0.0406399         reflect\n   253          443        0.0406399         contract inside\n   254          445        0.0406399         contract inside\n   255          447        0.0406399         contract inside\n   256          449        0.0406399         contract inside\n   257          451         0.040637         reflect\n   258          453         0.040637         contract inside\n   259          454         0.040637         reflect\n   260          456        0.0406345         reflect\n   261          457        0.0406345         reflect\n   262          459        0.0406345         contract inside\n   263          461        0.0406345         contract inside\n   264          463        0.0406345         contract inside\n   265          465        0.0406335         reflect\n   266          467        0.0406335         contract inside\n   267          469        0.0406335         contract inside\n   268          470        0.0406335         reflect\n   269          472        0.0406335         contract inside\n   270          473        0.0406335         reflect\n   271          475        0.0406335         contract inside\n   272          477        0.0406335         contract inside\n   273          478        0.0406335         reflect\n   274          480        0.0406326         reflect\n   275          482        0.0406326         contract inside\n   276          483        0.0406326         reflect\n   277          485        0.0406309         expand\n   278          486        0.0406309         reflect\n   279          488        0.0406309         contract inside\n   280          489        0.0406309         reflect\n   281          491        0.0406309         contract inside\n   282          493        0.0406304         reflect\n   283          494        0.0406304         reflect\n   284          496        0.0406298         expand\n   285          498        0.0406262         expand\n   286          499        0.0406262         reflect\n   287          500        0.0406262         reflect\n   288          501        0.0406262         reflect\n   289          502        0.0406262         reflect\n   290          504        0.0406242         expand\n   291          506        0.0406186         expand\n   292          507        0.0406186         reflect\n   293          509        0.0406146         expand\n   294          511        0.0406092         expand\n   295          513        0.0406035         expand\n   296          515        0.0406003         reflect\n   297          517        0.0405897         expand\n   298          519        0.0405706         expand\n   299          520        0.0405706         reflect\n   300          522         0.040552         expand\n   301          524        0.0405259         expand\n   302          525        0.0405259         reflect\n   303          527        0.0405018         expand\n   304          529        0.0404429         expand\n   305          530        0.0404429         reflect\n   306          531        0.0404429         reflect\n   307          533        0.0404024         reflect\n   308          534        0.0404024         reflect\n   309          536        0.0404024         contract inside\n   310          538        0.0403518         expand\n   311          539        0.0403518         reflect\n   312          541        0.0402773         expand\n   313          543        0.0402773         contract inside\n   314          544        0.0402773         reflect\n   315          546         0.040219         expand\n   316          548        0.0402143         reflect\n   317          549        0.0402143         reflect\n   318          551        0.0401642         reflect\n   319          553        0.0401642         contract inside\n   320          554        0.0401642         reflect\n   321          556        0.0401213         reflect\n   322          557        0.0401213         reflect\n   323          559        0.0401213         contract inside\n   324          560        0.0401213         reflect\n   325          562        0.0401213         contract inside\n   326          564        0.0401213         contract inside\n   327          566         0.040119         reflect\n   328          568        0.0400907         expand\n   329          570        0.0400907         contract inside\n   330          572        0.0400525         expand\n   331          574        0.0400525         contract inside\n   332          575        0.0400525         reflect\n   333          576        0.0400525         reflect\n   334          578        0.0400429         reflect\n   335          580        0.0400429         contract inside\n   336          582        0.0400429         contract inside\n   337          584        0.0400429         contract inside\n   338          585        0.0400429         reflect\n   339          587        0.0400422         reflect\n   340          589        0.0400422         contract inside\n   341          591        0.0400277         expand\n   342          593        0.0400187         reflect\n   343          595        0.0400187         contract inside\n   344          597        0.0399905         expand\n   345          598        0.0399905         reflect\n   346          600        0.0399905         contract inside\n   347          601        0.0399905         reflect\n   348          602        0.0399905         reflect\n   349          604        0.0399905         contract inside\n   350          606        0.0399553         expand\n   351          608        0.0399553         contract inside\n   352          610        0.0399553         contract inside\n   353          612        0.0399553         contract inside\n   354          614        0.0399553         contract outside\n   355          615        0.0399553         reflect\n   356          616        0.0399553         reflect\n   357          618        0.0399553         contract inside\n   358          620        0.0399427         expand\n   359          622        0.0399427         contract inside\n   360          624        0.0399427         contract inside\n   361          625        0.0399427         reflect\n   362          627        0.0399427         contract inside\n   363          629        0.0399427         contract inside\n   364          631        0.0399427         contract inside\n   365          632        0.0399427         reflect\n   366          633        0.0399427         reflect\n   367          635         0.039939         expand\n   368          637         0.039939         contract outside\n   369          638         0.039939         reflect\n   370          640        0.0399319         reflect\n   371          642        0.0399296         reflect\n   372          644        0.0399286         reflect\n   373          646        0.0399286         contract inside\n   374          648        0.0399286         contract inside\n   375          650        0.0399206         expand\n   376          652        0.0399206         contract inside\n   377          654        0.0399206         contract inside\n   378          656        0.0399206         contract inside\n   379          657        0.0399206         reflect\n   380          659        0.0399206         contract inside\n   381          660        0.0399206         reflect\n   382          662        0.0399145         expand\n   383          664        0.0399145         contract inside\n   384          665        0.0399145         reflect\n   385          666        0.0399145         reflect\n   386          668        0.0399145         contract inside\n   387          670        0.0399096         expand\n   388          672        0.0399088         reflect\n   389          674        0.0398971         expand\n   390          676        0.0398971         contract inside\n   391          677        0.0398971         reflect\n   392          678        0.0398971         reflect\n   393          680        0.0398945         reflect\n   394          682        0.0398945         contract inside\n   395          684        0.0398859         expand\n   396          685        0.0398859         reflect\n   397          687        0.0398859         contract inside\n   398          689        0.0398859         contract inside\n   399          691        0.0398859         contract inside\n   400          692        0.0398859         reflect\n   401          694        0.0398859         contract inside\n   402          696        0.0398859         contract inside\n   403          698        0.0398827         reflect\n   404          700        0.0398827         contract inside\n   405          702        0.0398827         contract inside\n   406          703        0.0398827         reflect\n   407          705        0.0398826         reflect\n   408          707        0.0398815         reflect\n   409          709        0.0398815         contract inside\n   410          710        0.0398815         reflect\n   411          712        0.0398815         contract inside\n   412          714        0.0398815         contract inside\n   413          716        0.0398796         reflect\n   414          718        0.0398796         contract inside\n   415          720        0.0398796         contract inside\n   416          722        0.0398795         reflect\n   417          723        0.0398795         reflect\n   418          725        0.0398795         contract inside\n   419          726        0.0398795         reflect\n   420          728        0.0398788         expand\n   421          730        0.0398788         contract inside\n   422          732        0.0398774         expand\n   423          734        0.0398774         contract inside\n   424          736        0.0398774         contract inside\n   425          737        0.0398774         reflect\n   426          738        0.0398774         reflect\n   427          740        0.0398757         expand\n   428          741        0.0398757         reflect\n   429          743        0.0398757         contract inside\n   430          745        0.0398736         expand\n   431          747        0.0398735         reflect\n   432          749        0.0398735         contract inside\n   433          750        0.0398735         reflect\n   434          752        0.0398701         expand\n   435          754        0.0398701         contract inside\n   436          756        0.0398671         expand\n   437          758        0.0398671         contract inside\n   438          760        0.0398671         contract inside\n   439          761        0.0398671         reflect\n   440          762        0.0398671         reflect\n   441          764        0.0398663         reflect\n   442          766        0.0398663         contract inside\n   443          768        0.0398663         contract inside\n   444          770        0.0398663         contract inside\n   445          772         0.039864         expand\n   446          773         0.039864         reflect\n   447          775         0.039864         contract inside\n   448          777         0.039864         contract inside\n   449          779         0.039864         contract inside\n   450          780         0.039864         reflect\n   451          782        0.0398621         expand\n   452          783        0.0398621         reflect\n   453          785        0.0398596         expand\n   454          787        0.0398596         contract inside\n   455          788        0.0398596         reflect\n   456          789        0.0398596         reflect\n   457          791        0.0398595         reflect\n   458          792        0.0398595         reflect\n   459          794        0.0398595         contract inside\n   460          796        0.0398595         contract outside\n   461          798        0.0398595         contract inside\n   462          800         0.039858         expand\n   463          802         0.039858         contract inside\n   464          803         0.039858         reflect\n   465          805         0.039858         contract inside\n   466          806         0.039858         reflect\n   467          808         0.039858         contract inside\n   468          810         0.039857         expand\n   469          812        0.0398559         expand\n   470          814        0.0398558         reflect\n   471          816        0.0398534         expand\n   472          817        0.0398534         reflect\n   473          819        0.0398527         expand\n   474          821        0.0398527         contract inside\n   475          823        0.0398493         expand\n   476          825        0.0398459         expand\n   477          827        0.0398459         contract inside\n   478          828        0.0398459         reflect\n   479          829        0.0398459         reflect\n   480          831        0.0398435         expand\n   481          833        0.0398435         contract inside\n   482          835        0.0398431         reflect\n   483          836        0.0398431         reflect\n   484          838        0.0398407         reflect\n   485          840        0.0398407         contract inside\n   486          841        0.0398407         reflect\n   487          843        0.0398407         contract inside\n   488          844        0.0398407         reflect\n   489          846        0.0398407         contract inside\n   490          848        0.0398407         contract inside\n   491          850        0.0398398         reflect\n   492          852        0.0398398         contract inside\n   493          854        0.0398398         contract inside\n   494          856        0.0398398         contract inside\n   495          858        0.0398398         contract inside\n   496          860        0.0398395         reflect\n   497          861        0.0398395         reflect\n   498          863        0.0398395         contract inside\n   499          865        0.0398395         contract inside\n   500          867        0.0398389         expand\n \nExiting: Maximum number of iterations has been exceeded\n         - increase MaxIter option.\n         Current function value: 0.039839 \n\n","truncated":false}}
%---
%[output:852ca1f2]
%   data: {"dataType":"text","outputData":{"text":"Optimized PID\/PD gains:\n","truncated":false}}
%---
%[output:4bff9bbd]
%   data: {"dataType":"text","outputData":{"text":"  -10.7987   -1.5037  -71.3774   -2.7185   -5.6003\n\n","truncated":false}}
%---
%[output:0fd6c025]
%   data: {"dataType":"text","outputData":{"text":"Initial cost = 6.587187\n","truncated":false}}
%---
%[output:18b38148]
%   data: {"dataType":"text","outputData":{"text":"Optimized cost = 0.039839\n","truncated":false}}
%---
%[output:806ac247]
%   data: {"dataType":"text","outputData":{"text":"Exit flag = 0\n","truncated":false}}
%---
%[output:3cce0d56]
%   data: {"dataType":"text","outputData":{"text":"Optimized PID closed-loop poles:\n","truncated":false}}
%---
%[output:836d1216]
%   data: {"dataType":"text","outputData":{"text":" -20.7732 +30.6923i\n -20.7732 -30.6923i\n  -1.0796 + 6.1075i\n  -1.0796 - 6.1075i\n  -0.5429 + 0.0000i\n\n","truncated":false}}
%---
%[output:3aa08a5b]
%   data: {"dataType":"text","outputData":{"text":"Optimized PID\/PD is stable\n","truncated":false}}
%---
%[output:58719600]
%   data: {"dataType":"text","outputData":{"text":"\nFINAL PID PERFORMANCE\n","truncated":false}}
%---
%[output:758dd0d9]
%   data: {"dataType":"text","outputData":{"text":"Pendulum settling time = 1.191 s\n","truncated":false}}
%---
%[output:5be64135]
%   data: {"dataType":"text","outputData":{"text":"Arm settling time = 1.846 s\n","truncated":false}}
%---
%[output:5316b45f]
%   data: {"dataType":"text","outputData":{"text":"Peak arm angle = 10.291 deg\n","truncated":false}}
%---
%[output:2a9ce404]
%   data: {"dataType":"text","outputData":{"text":"Peak voltage = 6.229 V\n","truncated":false}}
%---
%[output:4333444d]
%   data: {"dataType":"text","outputData":{"text":"RMS voltage = 0.185 V\n","truncated":false}}
%---
%[output:53a083d8]
%   data: {"dataType":"text","outputData":{"text":"Voltage limit exceeded: 0\n","truncated":false}}
%---
%[output:91e24d30]
%   data: {"dataType":"image","outputData":{"dataUri":"data:image\/png;base64,iVBORw0KGgoAAAANSUhEUgAAAiIAAAFJCAYAAACmb0YuAAAAAXNSR0IArs4c6QAAIABJREFUeF7tnQt4HsV5718ZGSwuiZG5CFkGNSAuuWDAECsGTkJpEprGbi5Po0tSO4pD\/Rwu6SnGsmxoXSfEkmWb1nGgxwmKsJvaJm1CgnLaAE3TChC4CRfn0gSbi2xkIcfcb7LAts7zrpiP+Va7395md2ZW\/+95SCx9M++8+\/vP7v41MztbNjo6Okr4gAAIgAAIgAAIgIAGAmUwIhqoo0kQAAEQAAEQAAGHAIwIOgIIgAAIgAAIgIA2AjAi2tCjYRAAARAAARAAARgR9AEQAAEQAAEQAAFtBGBEtKFHwyAAAiAAAiAAAjAi6AMgAAIgAAIgAALaCMCIaEOPhkEABEAABEAABGBE0AdAAARAAARAAAS0EbDOiNxxxx20bNkyT2Dt7e3U0NCgDSYaTkaglLYzZ86krq4uuvfeex39VWot2g2KOTw8TG1tbdTT01M40Orqauru7qa6urpEB\/\/CCy\/QwoULnRh8nJWVlZHjqYgR1GhQG7t27aKWlhYaHBwcF2rRokW0dOlS5\/eCufhdKe23bNlC9fX1QamV\/H716tW0ceNG8osVdFyJGldQWeTPoebOnUsdHR1UUVFRxJJ\/EOdJnP4j6xJ0LohDCnvuKECAEDkmYIUREReJHTt2lLwBiZNC1c0hx7obeWgmG5FSN1iGGfbCLYPnm8uHP\/xh5yar4kaoIkZQxwhqI4iT23iEMSJx+bpZ58WIuK9vskmBEQnqwfjeRALGGxG+8K1cuZJWrFgR+q9EUWf9+vUmMkdOPgR0\/XUV1K48EuL312gU8yvHU\/HXfpYdKqwRmTVrVtFf7Q899BA1NzcX\/mIXI1tuI+I2dEKbpDfYoBGRLBnGaUvkf+mll9J9991XGNmR\/0jDiEgcsqhjAgHjjYgJkJBDNgSCDIHX0LFcp7+\/3xl+54\/bMMh\/Nbov2EHtir\/yTzzxRM9pExFb3ETFz9\/85jfp29\/+NvFIHn\/YdPAN1T29w7m2trbSNddc45TjqZnnn3\/emeLgNi+\/\/HK6+eabne\/EjVs+HmFm3CaBy\/N0j2hfVlHUEQZBfOc2Au4bnTgmkad7CkCwchsREWf\/\/v3OVNYjjzziTLEFGRFuR4WJCIrhZbBEndtuu41+9KMfFabk5Ckm93Sd2zB5TefJfVP0veuuu45++tOfOlp5ja6JXLht7uMiB6Efx9yzZ0+h\/7Aubu28zLI8CskxzjvvPPra175WlIN7pFI2z0HnTjZXDrRiOwEYEdsVzFH+YdYJuC98YdYM+ZUJcxOUzY98A5KxyzcDnrv\/xje+UTBEbnn4JvyDH\/ygaJ1JKSPitdbCHVPc\/ITxECYhyIjw9zxK4f6IG6H7RiaX8xuh8DMicUdEvMxnnC6fxIh4tednKt0m122A3YbPq296jZK5ze2pp57qjDjdddddjqFzG0RhZL36j4if5Nxxx4gzNRlHR9TJJwGrjEipC6Msj98NI58S5ueokhgR+cYo\/\/UoFkeWMg7iYu53MXUvrHQTd998hRGR\/\/IVOfHv\/uZv\/oa++tWvOmbEbzRDvpGIMiKG23iIUYZp06b5LniVz52wOezcubNoOoX\/yg6aKkm6RsRLgyD+Yc6AJEZE6MjtiNEszvO0005z+HiNcITtS0E8xbG5R2cefvhhuuWWW+g73\/kO8b\/Xrl3rjBwJE8ojcTxy4pWbW38v48m\/++hHP+r0J9G\/eEG2u68HnTthtEEZELDKiIi\/jrZt21Y0RC4uso2NjTRv3jznYsHDkF43IUhuLoEww7x+IyKy+RR\/fbsNqXsaQlykgy6mQTdCvxER+S9beXqH\/3rt7OwMZUTk6SB3HmLYn29EPNLiZ0S81rjw7\/ymbcQQvpg+kW+qYdeIeP0lLsfxe2omqhEJM\/3APT6JEfHKm3\/HH78n+Nx9z22y\/Rbt+p2dcv67d+8uGgXh0RF5ak\/0L9EvxBNd8vQYr5+76aabCsZFTLHJ59cFF1zg+wRUmk+xmXuFQmZpEbDKiIgTiQ2G+3E+vhnwycrz6\/yXHP\/7zjvvTIsb4qZAIIkRkW8WbiPijus2DkFGJO4akbSMiDjWMEZENiHyqFGp0UUVRsS9RsTdXaIYEfcaHDlWFkbEb01EGCPiNkBRjls+TjkO\/16eUmNTc+WVVxZGw2BEUrg4IWSqBGBEUsWL4FEIpGFExAVaHl4W7YQdEfG7mYsROv6rWF4IKE\/DiP0e3G2K6ZugqRmvEZEoRsQ9nSP+8g3z5I57XUeUqRlVRsQrhyh9SpRNMiLiZ0S8pmbk3LwMrHvaMEyfd4\/onHnmmUWjWZyf+B2X5T\/G0pqa8TOUWCMSp1eijiBglRERF\/5SUzO8oRmf3H19fYTHd+3q6GEuyn5TM34jIl\/5ylfGPaUiqIQ1Ilw+aO2D3L7fAkWO417vwb8LempGbHDmPvagEZFSCxblNQ7uXiK4lJq+ibpYNeyIiF+PTXqjK6UJH8uaNWtoyZIlTvOCt5d5kTUQ08DyBncif9kceD21FHahtJeRkp+8EgbYPS2X9mLVqPnbdSVCtlkTsM6IMCD3XL98gecLxYYNG5Tsdpm1GBO9vTSMCE\/jySaCL9zyIj\/5UdKgm13YnVX9HvuU\/7KW+7DXjVB+fDctI8Km3W\/djNi1U9Xju3GNSJT9WUqdP2kYEebn1SdK6cyLSq+\/\/vqC4Qm7U7DfFI\/bNMpGKsy0lbx2Jezju1475AadOxP92objL03ASiMCUUHAZAJB0wAm547cQAAEQCBrAjAiWRNHe7knACOSe4lxgCAAAgoJWGlE5OFEHgblx9l4TYj8IiiFjBAKBCIRgBGJhAuFQQAEJjgB64wIX+R5jwLx3DyvARCLt7B3yATvzTh8EAABEAAB6whYZUTkfUTE42piTxF5H5G4r8B2qzcwMGCdoEgYBEAABEAg3wRqampydYAwIj5ysgk59+Zd9K57ltKkN57Lleg4GBAAARAAAXsJzJ4923nkPC+GxCojwt1G7BEiT82I0RHe4p0fqVPx4RGWT3xvmG6YNUIXnz5VRUjEUExg+\/btzl4xfEJOnz5dcXSEU0UAOqkimW4c6JQuX1XRhU69vb0wIqqgxonjtY+I6ufYhRG566rz6ZIzYETi6JR2HdEP8nRCps1MR3zopIN69DahU3RmOmrkUSfrRkSyEl4YkVuazqGmi6qyahbtRCCQxxMywuFbUxQ62SEVdIJOughMeCPCu27yNA+\/DVW8pZLFwIiIri4Zvt3+\/n66\/fbb6cYbb6Ty8vLwFVEyUwLQKVPcsRuDTrHRZVoxj4bReCNS6i2hbvX93n\/h10vc7+rwMiIYEcn0HIvU2IEDB+jZZ5+lGTNmwIhEIpdtYeiULe+4rUGnuOSyrQcjki1vz9Z4sarfS+\/Eo7xh0xSP\/HJ5vxGRpR+vpaUf\/4OwIVEuQwK4cGYIO0FT0CkBvAyrQqcMYSdoCkYkATwVVeV9ROrr64tCRt1HhGOtXLmSmpqaiDdJgxFRoVC2MXDhzJZ33NagU1xy2daDTtnyjtsajEhccorqqTQiPLLCnwsuuKDkGpFLTzlEtzSd7ZStqsKiVUVSKgmDC6cSjKkHgU6pI1bSAHRSgjGVIENDQ4W4vMdVc3Mz5elpQePXiLhVLTU1E3YfEV6gumnTJrrhhhuIRS21WPXIPQ\/Q0Y98x0lj\/vz5tGDBglQ6GoJGJzAyMkL79+93DCIWq0bnl1UN6JQV6WTtQKdk\/NKszferzZs3FzUBI5Im8RCxvfYR4Zffuadr\/ELxVMyHP\/xhp3zQUzM8IrLs0mMLIyIYFQkhUEZFeLHxvn37nE19YEQygh6jGegUA5qGKtBJA\/SQTfKIiBgVwYZmIaGZXKzUUziymRGP7\/IeIvzkDD7mEcBQsnmaeGUEnaCTHQTsyBJrROzQKVKWQSMiMCKRcGZaGDe4THHHbgw6xUaXaUXolCnu2I3BiMRGF7+ieLplxYoVFPatuqIOv4ck6AMjEkTI3O9x4TRXGzkz6ASd7CBgR5YwIpp0kqdTSq0F4YWsy5Yto+rqauru7i7aKTVq6mJqhl9413P1+VGro3wGBHCDywCygiagkwKIGYSAThlAVtAEjIgCiElD8ELTjRs3eoZR+eI7GJGkSqVfHxfO9BmraAE6qaCYfgzolD5jFS3AiKigaEkMGBHzhcKF03yNOEPoBJ3sIGBHljAiduikJEsYESUYUw2CG1yqeJUFh07KUKYaCDqlildZcBgRZSjNDwQjYr5GuHCarxFGROzQCDrZoxOMiD1aJc4URiQxwtQDwIikjlhJA9BJCcbUg0Cn1BEraQBGRAlGO4LAiJivEy6c5muEv7Tt0Ag62aMTjIgBWvG+Hy0tLTQ4ODgum5kzZ1JXV1fo\/UZKHY4wIqdWTqHHbvyQAUeOFNwEYETs6BPQCTrZQcCOLGFENOvE70Joa2tz9glZunRpqtnAiKSKV0lw3OCUYEw9CHRKHbGSBqCTEoypB4ERSR1x6QbExmZsQsK+4M4rovt9M3PnzqWOjg6qqKgoFIcR0Sx2iOZx4QwByYAi0MkAEUKkAJ1CQDKgCIyIZhHEiEhTU1NsIyJizJkzhxoaGshvlAVGRLPYIZrHhTMEJAOKQCcDRAiRAnQKAcmAIjAihojAu6uqWgvCh8Rbw\/f19RWNisCIGCB2QAq4cJqvEWcInaCTHQTsyBJGxACd0lisWsqITHrjucJi1aqqKgMIIAVBADc4O\/oCdIJOdhAwN8uhoaFCcgMDA9Tc3Ey9vb1UU1NjbtIRMisbHR0djVBea1H3tIqKZMR6kcbGRmeqRnzEiAj\/PPWHC51fz58\/nxYsWKCiWcRQQGBkZIT2799PbBDLy8sVRESINAhApzSoqo8JndQzVRVx06ZNtHnz5qJwMCKq6EaMo2qxqmhWGBv+2W+xKn\/3r58bW8TKNzyMikQULcXirN++ffucvwpgRFIEnTA0dEoIMKPq0Ckj0DGa4RERMSqyfft2Wr9+PUZEYnBUUkXFYtUwJoTLyCMiL9x8mZL8EUQtAQz5q+WZVjTolBZZtXGhk1qeaUXDGpG0yEaIy2tEVq1aRevWrYu9cVmY\/UhgRCKIoqkoLpyawEdsFjpFBKapOHTSBD5iszAiEYGpLu7e\/8MdP+zOqvzUDe\/M6p6OkePBiKhWT308XDjVM00jInRKg6r6mNBJPdM0IsKIpEE145h+ZsZtYmBEMhYmRnO4cMaApqEKdNIAPUaT0CkGNA1VYEQ0QNfVJIyILvLh28WFMzwrnSWhk0764duGTuFZ6SwJI6KTfsZtw4hkDDxGc7hwxoCmoQp00gA9RpPQKQY0DVVgRDRAl5tUtUYkzGHIRoTfvstv4S31mXvLo87XtzSdE1g2TPsoE0wAF85gRiaUgE4mqBCcA3QKZmRCCRgRE1TwyIENyuLFi2n58uVUV1enJMsoRqTyup8VtYnHfZVIEBgEF85AREYUgE5GyBCYBHQKRGREARgRI2TwToLF2bp1a8knYaKkH9aInHfTg7TnhQPOKAj\/v\/jAjEShHa8sLpzxuGVdCzplTTxee9ApHresa8GIZE08QnssjsqX4YU1ImI0RBgP8fOlZxxPP7rqvAhHgKJRCeDCGZWYnvLQSQ\/3qK1Cp6jE9JSHEdHDPVSrYfYGCRXo7UJhjAivC3ngyZec0RBeR8Kfw6OjdMLi\/3T+jVGRKMSjl8WFMzozHTWgkw7q0duETtGZ6agBI6KDutRmqcWq1dXV1N3dnekaEfdoiEgVoyLZdBRcOLPhnLQV6JSUYDb1oVM2nJO2AiOSlKBF9YNGRBb\/8+PU\/eBg0WiIfHh+JsUiBManigun8RI5CUIn6GQHATuyhBGxQ6dQWd5xxx20bNkyp2x7ezs1NDQU1QsyIsJo\/NHZ0+h7f3HuuDbF9\/Prq+nvP3dWqJzcheSpn8lHTKKfL5sdK05eK+EGZ4ey0Ak62UHAjixhRDToFLR3iJxS2HfN8IvzWltbqbOz06ku\/i0\/+isbkbuuOp8uOWNq0dEHjXj8038\/S9du+51TJ+pakau3\/pa2\/nzIk\/anzzuJuua\/T4MS5jWJG5x5mnhlBJ2gkx0E7MgSRsQOnQKz5NGQvr6+wqO+vNC1tra2aFSklBE5dHiUTrw+eEGqMCu7vnYJTTtmcmBeXECMgvC\/eRHsw8vr6TeDr9FHbv5Fob68ODZUUKlQ\/\/PDBYPEv\/6jc6bRX\/7hqVHDGFEeNzgjZAhMAjoFIjKiAHQyQobAJGBEAhHZUYCNB3+WLl3q\/L\/7Z\/6dbET+4U9PpItPn0pVVVVO+U9v\/JXztMzs046lnqvP9z3ohtt+TT\/b+aLz\/e87Lw2E09D1G\/rZ4y845f76j0+jay8rNggPPf0yzfuHXxbi9N80h44+8ojAuKvu3k1\/\/9M9geWE+bl\/8SyaMnlSyfJvHjpMN971NO36\/Rv0zIsHivZQERXFbrQzjp9CZ518NM2uPY4uO7OSph5dPi72ayOHHMP14NOv0DMvjdBT+4cD851URnRKxSGqPvHddPzRk+ndU8ppcnkZTZ5URgcOjtLrI4fo9TcP0asjh+iNNw\/TmwdH6ann3qDDo96hOd6ksjKqPaGC+N\/lk8roiElj8UZprBLXLSOitw6NOv8+NDr2\/6OjY9\/vfuEAvf1P52dmwOU5Dv++rOzt\/4jo2KMm0fBbXH+srqjH5fk3h\/h\/pFy57sHDo05uZRyVC3LssrG8+PP2r5yfy48gOrJ8Eh1483AhzNFHcpuH6ajysf8Xn8OHR6n8iDLn9wek3x99ZBkdcHIsZnbMkZPolQOH6JijjnCVn0SvHjjkHK\/4OMcy\/CqVHXVs0e\/5e47\/6oHDRb9nHszG\/XsOybHcOTrHOuntY5VyFyk4DFzHxNzHH+tY7uOPqYzeeHN8pzl6chm9OlKcuzgmd\/mxYzpiHBv\/Yxp1+p87d99jmlxGwwejHZObL9M9OPyap05Cb1lXzoWvE269+Vi5nJuvX+5++jFfv2Pi85nbdus6\/piIjjmyjF730u\/I8bmLY+L48odzPGLS+L7nf0ze+pU6Jr++x8dEo4eks5voe\/+0iX7+D9dSTU1N4HXShgJlo+IKakG2QdM0Yadm3CMgPELS399fMCaMQjYix97fSeXPPU7z58+nBQsW0KwN\/Q6tB686jY7ku0CJjyj78LW1JctxR7\/om2Nxm897Fy2+tNK3vIjJBarfVU49C8Z3xsFXDtLf\/vtz9PDedzZZE+X5\/085bswMuL+3oBsgRRAAARCY8AR+eV0djIhJvSDqFu9RjQiPiJx21GvOiAj\/V738QefwB1eN7R1S6lO\/9tHCaEGp8iIm\/wX90PX+oyyircbu31HvrrHRFmEw\/MwFx\/zcrJPpusuqS+Y68NII\/dX3n3JGe4I+8mjHn11wEn3m3ErnL2rx4emrXzzzOv341y\/Q74Zed37tN3Ii6sjv8+FRFPHhkQD+yCMN\/PPBgwedmOXl40dY\/PKX4\/qV4ZhxP+74SWLFzcG0eqwTf6LoZNoxTIR8oJMdKg8MDDiJ8t5VGBExTLMoW7xHnZqRF6vufWmEPvDVPt\/Hdr2wBC1slbeJFxujhcXrfs+NXC\/JWpKw7esshzltnfTDtw2dwrPSWRI66aQfvm2sEQnPKvOSUbZ4d0\/FRFmsKhaT8pqRUutDZADyAlT3EzSlvosC8Vv3DVDPL\/c7Ve648txQa0eixDexLC6cJqoyPifoBJ3sIGBHljAiBusUZYv3JI\/vihGI59dd5iw8DPsR9f74fSfQPy38gFNNNiG\/W3kxnXTckWHDoRw2yrKmD8CI2CEVdLJDJxgRzTqp3OI9yoZm8tRM0DSLH6IX33iLTr\/xfudr95t6r7ykhlZ\/pk4zXfuax4XTDs2gE3Syg4AdWcKI2KGTkiy99hERm5TFXXvxjZ\/tob\/tebIov9v+\/H30mfNPUpLzRAuCG5wdikMn6GQHATuyhBGxQyclWXoZEbGoNMr6EHcye144QL\/Y\/Qq9u+IIuvzsaUpynahBcIOzQ3noBJ3sIGBHljAiGnQK2jtETinsPiJhDsPLiMSdlgnTHspEJ4AbXHRmOmpAJx3Uo7cJnaIz01EDRkQHdVebvLZj27Zt1NXVRZWVY5t+CbPCO6XW19cryVI2Irc0nUOXnjGVzv3ag5Ee21WSCIL4EsCF047OAZ2gkx0E7MgSRkSzTqUMR5THd8MchmxEln68lu5\/4iVno68k0zJh2kWZ8ARwgwvPSmdJ6KSTfvi2oVN4VjpLwojopB8w8pGmEfm7PzuL\/uqfHx8bfbn5Ms0U0LwggAunHX0BOkEnOwjYkSWMiAE6lZqaaWxsLHqDbpJ0WexP3v4MHT76BFp+xR\/Qqp88DSOSBGgKdXGDSwFqCiGhUwpQUwgJnVKAmkJIGJEUoMYJKYSQ627ZskXZ+hCOKxuRRZfW0Mb7xvb3x4hIHMXSqYMLZzpcVUeFTqqJphMPOqXDVXVUGBHVRDXFcz+JM3fuXOro6KCKiopCRrIR4Vda80vc4u4foukwc98sLpx2SAydoJMdBOzIEkbEDp1KZjk8PExtbW00Z84cZxpH\/FxdXU381I34yEZE\/A4LVc3qALjBmaWHXzbQCTrZQcCOLGFEDNCJ3xPT0tJCg4OD47KJu48Irzvp6+srGhXxMiI\/\/N\/n0f+qO94ACkiBCeAGZ0c\/gE7QyQ4CdmQJI6JZJ7\/Ri6Rp+RmRebc+RgdPOKsQHutDkpJWWx83OLU804oGndIiqzYudFLLM61oMCJpkQ0ZN42Ny0RM9xM3LLbbiPyi7SJnnQg+ZhDAhdMMHYKygE5BhMz4HjqZoYNXFkNDQ4VfDwwMUHNzM\/X29lJNTY25SUfIrGx0dHQ0QnmtRcWISFNTk5InZEQ8PiivxaqfWvvv9OapFxeO+Zqq31DLn\/2JVgZo\/B0CIyMjtH\/\/fqqqqqLy8nKgMZQAdDJUGFda0MlcnTZt2kSbN28uShBGRKNeUTcuc68pEY\/5ljIhfHjczme+uo0OnP2nhaP94RdOoQ++t1bj0aNpmUB\/fz\/xCbpw4cLc\/GWQR4Whkx2qQidzdeIRETEqsn37dlq\/fj1GRHTJFfQCvLCLVcOsNWEj8tkbbqPhmZ8vHC7WiOhS3rvdPM6VmkVYTTbQSQ3HtKNAp7QJq4mfR52smppRIyPR6tWrnadu3NMxcnwWu\/HLX6FXPrba+TX2EFFFX12cPJ6Q6uiYEwk6maNFqUygE3TSRWDCGRG\/URX3aIo4KV\/6VJejTe2U1+iuq87XpRPa9SAgFm3xdFteFm3lUWjoZIeq0MkunbBGxA69EmXJJ+XiFavp3nd\/xokz5X++T1N2\/muimKgMAiAAAiAAAkkJzJ49m7Zu3Zo0jDH1rRwR4X0\/li1b5kDkv4Z37949bkMyFYTZjPB\/+IAACIAACICAKQR4BDhPo8DWGRGxvqO1tZWuueYaZ1t2nlbhbdvd27Sb0mmQBwiAAAiAAAiAgDcBq4yIvKHZmWee6Ty2yUakvr7eedyWTUpXVxdVVlZCbxAAARAAARAAAQsIwIhYIBJSBAEQAAEQAIG8ErDKiLAI4r0w8tSMGB1xb9OeV9FwXCAAAiAAAiCQFwLWGREGLx6tlUVob2+nhoYGJbrwFM\/GjRudWGInViWBEUQZAa\/HsFX2AWWJTuBAfB7V1tYWnZeybmE3IJzACDM5dC+d3NdYXn\/X3d1NdXV1meSERsYIuK9zc+fOLdr\/Ki\/nk5VGJM1OKq812blzJ9adpAk7QWzeun\/VqlW0bt06rAlKwDGtqsLMu80h\/54\/vLZL\/ndaeSBuaQJ+OvHIM2\/5zjrho4eA2AF8zpw5jpn32hE8L+eTNUZEHqVI8y8pWVjVL9nT053z2SobRn6OvtTuuPk8crOPSvyFNnXqVCfRK664ojAi4n57NsykPi1L6cRZeY2S6MsWLQsCYmkCX\/f4\/iQ\/sGHz+WSFEXFvyc5ibNu2TfkTMn4OVDhSnA7mEJBPyIqKCnMSm+CZ8A3uxRdfdB6l50fq5XOHL5S8tquzs9MZ4nf\/PMHRZXr4pXRyXwczTQyNlSQgX\/d4j6u8nE\/GGxGvUYm0Riq84uIvAzOvDPIIGWfonjs1M+uJk5XXzcz9FxvfDBcvXkzLly\/H2gNNXcNLJ6y\/0iRGQLNCF\/FQRp7OJ+ONiHs4l7VKy7HDiJh5Arqzcs+Vhnmbsh1Hlp8sYUTs0NJPp5aWFlq7dq2zRxPf8OSf7TiyfGUpdOKjEtPRMCIZaqzDiLgXB2FqJkPBYzaFDe1igkupmt8NLi9DySlhyzxs2D\/qsLA4c2kKDXqZEP4yT1OdGBFx9S95KiatKSB9XTq\/LWPxqlna+g35y1MxNi+uM4t2\/GyiGBH3o9jxW0XNsARKjfa6pzZtPp9gRFw9Ao\/vhj1F9JVzj5K55071ZYaWBQG\/G1xeHjfMi9JeOrlHF\/nn66+\/HvuIaBDd\/aCGO4W8nE\/WGJEdO3YEdgNVj\/ViQ7NA1NoLuBfULVq0CHseaFflnQT8jEheNmAyCHWiVPx0cm9oho0dE2GOVdlr0TAHku9zeTmfjDcisRREJRAAARAAARAAASsIwIhYIROSBAEQAAEQAIF8EoARyaeuOCoQAAEQAAEQsIIAjIgVMiFJEAABEAABEMgnARiRfOqKowIBEAABEAABKwjAiFghE5IEARAAARAAgXwSgBHJp644KhAAARAAARCwggCMiBUyIUkQAAEQAAEQyCeB3BsRv23a+XXKy5Ytc1Rtb2+nhoaGfCqMowIBEAABEAABgwnk2ogIE9LT00PyzoDyy4JYG\/lFXAZrhdRAAARAAARAIHcEcmtExKurZ82aRXv27HG2\/+ZXWvOHR0P6+voKr1OWX3SXO4VxQCAAAiAAAiBgMIHcGpG9e\/c62CsqKmjhwoVFRsT9Smu\/V1wPDAwYLB1SAwEQAAEQmIgEampqcnXYuTUiQiX3m1r59+4REB6yUNATAAAgAElEQVQh6e\/vL3ppGpuQJUuW0N2n\/IUT6sg9D9DRj3wnV+LjYEAABEAABOwjMHv2bFqzZg3lxZDAiLw9VeM2Ivz2ycYvf4Ve+djqQi9tGP4effzjH7ev1+Y048cee4w2b97srPGpqqrK6VHaf1jQyQ4NoZO5Ot19993E\/8mf3t5eGBFzJSvOzG9EhEvxuhExQiL\/zP9mI9I0v4Ve\/uSthYA\/\/MIp9MH31tpy6LnPkzX60pe+RPfcc09uTsg8igad7FAVOpmr09DQEPF\/\/Nm+fTutX7+eYEQy1kt+1NbddNCjt15GxD0V47VYlU\/KT6\/6IY2c8c4IyGM3fohOrZyS8dGjOT8CrFFzc3OuTsg8qg2d7FAVOkEnXQSMnZoRBmLHjh0l9\/kQJqW6upq6u7uprq6uiKWXEQnz+C6flPNueYQOnnhOIR6MiK5u6t0uT6fdfvvtdOONN1J5eblZySGbAgHoZEdngE526JRHw2ikEWHzsHLlSlqxYgVVVlaG6h2iDg9ZyR8vI8LfB21o5hiRWx+jgyecVQj3l394Kq345Omh8kGh9AkcOHCAnn32WZoxYwaMSPq4Y7cAnWKjy7QidMoUd+zGYERio7OvopcRufj0qdRz9fn2HUxOM8aF0w5hoRN0soOAHVnCiNihk5IsWexP3v4MHT76BJo+9Sja+9KIE\/eFmy9TEh9BkhPADS45wywiQKcsKCdvAzolZ5hFBBiRLCgb0oZsRC4\/u5J++rsXYEQM0UakgQunYYL4pAOdoJMdBOzIEkZEg07yotVSzS9atKhoQ7KkqbLYn\/jesBNm0xffTwtu\/7XzbyxYTUpWXX3c4NSxTDMSdEqTrrrY0EkdyzQjwYikSbdEbF5Yum3bNurq6iosXhUGpbGxkebNm0dtbW3ET86IvUGSpiobkVuazqGrt\/4WRiQpVMX1ceFUDDSlcNApJbCKw0InxUBTCgcjkhLYUmH9nnrhOiwI7wHCBmXnzp3Ov++8804lWcpG5K6rzqd5tz4KI6KErLoguHCqY5lmJOiUJl11saGTOpZpRoIRSZOuT2xTjMg1235Le144QJ\/\/4Cm0ofFsDSTQpJsALpx29AnoBJ3sIGBHljAimnQKmpppaGhw9gXp6+tztr5V8XGPiKy++2l64MmXCI\/wqqCrJgZucGo4ph0FOqVNWE186KSGY9pRYETSJlwivoAvF9myZQvV19c7JmTDhg2eO6vGTdltRB7f9zot+f5OJxwe4Y1LVW09XDjV8kwrGnRKi6zauNBJLc+0osGIpEXWwLhuI3LJGVOp8rqfOZniyRkzBMOF0wwdgrKATkGEzPgeOpmhQ1AWMCJBhHL0vduI8MvuzrvpQRgRgzTGhdMgMUqkAp2gkx0E7MgSRkSjTvK7YXhKZvfu3c6akI6ODqqoqFCemWxEeASEPzAiyjEnCogbXCJ8mVWGTpmhTtQQdEqEL7PKMCKZoS5uiB\/LHRwcpNbWVrrmmmucvUJmzpwZe++Q4eFhp25PT0+hIfeGaJia0SR2hGZx4YwAS2NR6KQRfoSmoVMEWBqLwohogC8\/vnvmmWfSwoULHSPCi1TlfUTCvqWXD4FjLl68mJYvX051dXWeR+UeEeGpGbFG5NtfeC999oKTNdBAkzIBXDjt6A\/QCTrZQcCOLGFENOiUhhHZtWsXrVq1itatW1fYqdV9aF5GhKdmeC+RpouqiHdbxUcvAdzg9PIP2zp0CktKbznopJd\/2NZhRMKSUlxO7BEiT82I0RHe4p33EYnyCTOSIhuRH39xBvGISPt9r9LWnw\/R7NOOpZ6rz4\/SJMqmQAAXzhSgphASOqUANYWQ0CkFqIpCDg0NFSINDAxQc3Mz9fb2Uk1NjaIW9IYpGx0dHdWbQrjWvfYRaW9vj2xCuDV54Sv\/zOtN5PfY8O9kI\/Kue5bSpDeeoxMv+zLtevfYwtWHr60NlzhKpUZgZGSE9u\/fT1VVVVReXp5aOwicjAB0SsYvq9rQKSvS0dvZtGkTbd68uagijEh0jkbVEItfxRM37p\/dRmTjR8toxvFT6M0jp9KnvvuscyyDq8YMCT76CPCi43379jl\/FcCI6NMhqGXoFETIjO+hkxk6eGXBIyJiVGT79u3ODuIwIubqFSszXjPC0z6dnZ2FxavyiIjYSZXXh+AR3liIU6mEoeRUsCoPCp2UI00lIHRKBavyoFgjohypd0CxQHXHjh2BLXpNqwRWchXwWrwKIxKVYvblceHMnnmcFqFTHGrZ14FO2TOP0yKMSBxqCuqUeumdeJQ3bDNiD5E5c+Y460vEz9XV1c5jweLjZUT4O2zzHpZ0+uVw4UyfsYoWoJMKiunHgE7pM1bRAoyICooRY8iP7\/LeIfInzNMvXs25NzSbO3fuuB1aYUQiCqWhOC6cGqDHaBI6xYCmoQp00gA9RpMwIjGgJa2ShhEJk5MwIvzYrtjineuJvURu+\/P30mfOx6ZmYVimVQYXzrTIqo0LndTyTCsadEqLrNq4MCJqeYaOVmpqJs4+ImEaDjIi2NQsDMV0y+DCmS5fVdGhkyqS6caBTunyVRUdRkQVyRhxvPYR4ZffuadrYoT2rOJnRObe8ig98ORLdPHpUxNtanb11t\/SuTXH0aJL87EhjSruUeLgwhmFlr6y0Ekf+ygtQ6cotPSVhRHRxz7zlv2MyLp7++nr\/\/a0s9OqPGUTJUGx4JXrJIkTpc08lsWF0w5VoRN0soOAHVnCiNihk5IshRFxj3w89dwwXbjqIacNsb9IlAbn3foo3f\/ES44B4X1J+POx906jbV8+N0oYlCUi3ODs6AbQCTrZQcCOLGFEMtKJF6iuXLmSVqxY4ftSOncqog7vOKfi42dEkm5qJkZD\/vO6C+nQ4VG6\/O8fjm1qVBynzTFwg7NDPegEnewgYEeWMCIZ6iRvalZqLYh4bwzvA9Ld3V3YGTVpqmkYkTcPHqaq1v8qMh7CmHzp4um09rNnJk17QtXHDc4OuaETdLKDgB1Zwoho0onfBbNx40bP1uO++C7oUNIwIl4LXTf8bA+t6HkSoyJBgnh8jxtcDGgaqkAnDdBjNAmdYkDTUAVGRAN0XU36GRHOJ+7uqqKee22J3+91Hbst7eLCaYdS0Ak62UHAjixhROzQSUmWwoh47Rei2oiITdKwN0k06XCDi8ZLV2nopIt8tHahUzReukrDiOgir6FdYUS+MPsU+kbD2UUZCOPAazp4bUeYz\/zuX9OPf7Xf83HdZ18eofet7MP0TBiQUhlcOCMC01QcOmkCH7FZ6BQRmKbiMCKawKfRrFjkyrG91pkII3L1R2bQ1+ad4WlEooxgCPNy6RnH04+uOm\/cIamYnuG1Jj\/a8Xsndtw9TtJgnVZMXDjTIqs2LnRSyzOtaNApLbJq48KIqOWpLdquXbuotbWVOjs7nRzEv+vq6go5CSPCpoHNg\/zhXVG3\/nwo0u6qQUYj6fSMvEmayDXvm6XhwqntFIrUMHSKhEtbYeikDX2khmFEIuFSV5iNQ0tLCw0ODo4LOnPmTOrq6gq93wgH4NGQvr6+wht3+amc2tpaamhoGGdE7rrqfLrkjKlF7Xbc\/TR13t3v\/C7spmZBRuT7j+6jK\/\/xfyLFFEmJ2Gw8Pnv+yfSvv36OHt\/3eiHnsDmqUyybSLhwZsM5aSvQKSnBbOpDp2w4J20FRiQpwRj1h4eHqa2tjXifkKVLl8aIML4KGw\/+iHjun\/k7MSLiZUTkTc3C3OQPHh6lk67\/z0CTEWRWvA5ejKSwCeFc+f\/dBiWKYZLb4OPk0R9+t474cPxzqo6hrQbsBIsLp5LTIfUg0Cl1xEoagE5KMKYeBEYkdcTjGxAbm7FpUPWCO\/cICI+Q9Pf3FxkdYUR+\/MUZhZt7VVWVkyDfoC\/s+Lnz71+0XVR08\/dC9OmNv3Ju5tXvKi+5duOk1vuc6p+\/8CT6u8+dFUj7yecO0Ic6x\/L4feelnuVFzFJl3BV\/O\/QGffjmsR1fgz7vOaGCHmq9MKgY8db4i7\/\/RJGp8askzNSM46fQhacdRxedepzDuKyMaODFEXps4DV64KmXaXSU6On9r1F5eXlhu\/ygRGSj5ldWbL0fFAvfgwAIgIAuAr+8ro5qavLx0tSy0VG+nJv7ESMiTU1NmRuRebc+RsfeP7aOhD\/z58+nBQsW0OArB2nupgHndz0LahyDUerDZbnOp993HN34h9N8i9760IvU9fOXne8fvrY2UJRZG8amhy6smUIbPz1mkrw+olyYuCJXEYePjY9RfO78zat0038879mO4HDKceX07KsHnWPGBwRAAARAQD0BGBH1TEtG5NEJHsWIuhbEL2jYqZnm5mZas2YNTZ8+9oguj4jwf\/wXc\/3aR53fPXR98XSIV5vVyx90fj246kOB5MKWbez6NfU++aozUsA5BH1EXL88eNfXh\/eOvYSPP2HiDr3yJl3QEW7khOPxCEfbx2bQrBnHlkz3V4Nv0Kq79xBPaT3z4js5uSux4ak5row+MfMUuvys4+nI8kkl4x546zDtfflNemL\/Aef\/Xx4+6LRRVlZGUyZPomnHlNOpU4+iGccfSSceO5mmlJc534X9jFn6URLOXtSMEiNsWzaV4z8m9u3b5\/z1xqNX+JhJADqZqQtnNTQ05PzHn+3btxO\/U623txcjIllKlsZiVXkqxm+xKhsRP7GjbGoWZe2HKLvof9VQ+6feeYrHzVuU+3\/XnE8fek\/xYlo\/beQna9gY8H9883SvAYn76O9vn32d\/u99z9DTzw3TudOPo7\/+k\/fQUQHmIEk\/wpx2EnrZ1YVO2bFO0hJ0SkIvu7pYI5Id60JLYmpmzpw5RU+1JEkl7OO7YYzI\/UsuoveeUvov\/ChGpP0nT9Oae0o\/kSPeWRPn8VyxuNXNj2P9x19dSJXHTE6CNtO6uHBmijt2Y9ApNrpMK0KnTHHHbgxGJDa6+BXTWKzK2YTZ0KyUERE39M9\/8BTa0Fi886p8tM1dv6Kf\/OY5zx1Vg0Yu\/J7IEcZm\/9qP0BGTwk8dyO3Nu\/VRZzSEP7c0nRO44Da+gunVxIUzPbYqI0MnlTTTiwWd0mOrMjKMiEqaIWOlsVg1TNNBYnu9Sdcrrijnt6OqVx1hci4+fSr1XF28\/iPJaEiY47apDC6cdqgFnaCTHQTsyDLo3mTHURRnafxTM5wuT6WsWrWK1q1bF2njsiSCBInN26lv+NmewJEOMXqxb81HaPIR4Ucv8KbeYPVwgwtmZEIJ6GSCCsE5QKdgRiaUCLo3mZBj1ByMNyJiambHjh2exxZnZ9UwkILE3v38MJ3\/9YecUKU2NYuyPkTOS94tlRePypuoxVkbEuaYbSuDC6cdikEn6GQHATuyDLo32XEUFo6I6AAbJLZsDNgo+G2UFdeI8DHLZkRssgUT8k5vwA1Ox5kRvU3oFJ2ZjhrQSQf16G0G3ZuiR9Rfw\/gREVPXiIQxIq+\/eYhmtPUGTt\/4dYO\/\/tETdMt\/PVP4GiakmBQunPovIGEygE5hKOkvA530axAmAxiRMJQUl0nrqZmgNMOIHbSXiKqFpRzntGkV9M0ST+cEHU8ev8eF0w5VoRN0soOAHVmGuTfZcSTvZGn8iAin6n5bbhaQw4gdZETE0y+feP8J9N0vfSCLtCdUG7jB2SE3dIJOdhCwI8sw9yY7jsQiI2LqYlVGKIzGdX90Gt34ifeM0z7J+hDbOpKOfHGD00E9epvQKTozHTWgkw7q0duEEYnOzNoaYcQWRqTpoipnUzD3B0YkXflx4UyXr6ro0EkVyXTjQKd0+aqKHubepKqtrOJYMTVTCsaTTz5Jxx9\/vPL9RcKIvfhfHqfuvkEnPa9HeGFE0u3GuHCmy1dVdOikimS6caBTunxVRQ9zb1LVVlZxrDQi4kmanp4e0rWPCAskPznjNiLr7t1NX\/+3p2I\/MZNVB7C5HVw47VAPOkEnOwjYkSWMiGad5PfDcCqLFi2ipUuXppJVGLFLPcIbdgv4VJKfIEFxg7NDaOgEnewgYEeWYe5NdhzJO1kaPyLitVg1qQGRR1QECnfMMGKXMiJiWubxlRfTiccdaVu\/sCJf3OCskImgE3Syg4AdWYa5N9lxJBYYEXn0o7q6mrq7u6muro5Wr17tZJ9kJITNzeLFi2n58uVOTK9PWLH9HuHF+pD0TwXc4NJnrKIF6KSCYvoxoFP6jFW0EPbepKKtrGIYOSJSahMzFUYkzEv0wootnpxp\/uApRRuOwYik34Vx4UyfsYoWoJMKiunHgE7pM1bRQth7k4q2sophpBHhg2ez0NLSQoODY0+lbNmyherr65WMiLCQbGi6urp8n7YRYnO7NTU1Tg5VVVXjdFn8\/SfoH7c\/S9XvKid+5wx\/\/s+\/7KIt\/z1U9LusBJ1I7eDCaYfa0Ak62UHA3CyHhoYKyQ0MDFBzczP19vYW7k3mZh4uM2ONiJw+m4aNGzcWfpV0jYh70avXkzfCiMh5zJ8\/nxYsWFBEdvCVgzR304Dzu4evrXX+\/y9+MEQP7z1As6ZPoW99Zrx5CScNSgURGBkZof379zsGsby8PKg4vtdEADppAh+xWegUEViGxTdt2kSbN28uahFGJEMB5KbcoyRxDQkbGx5p6ejooIqKCmd0RP6Z2xRGZM2aNTR9+nQnDb7huUdFeMFq\/dpHne8HV42NiFQvf7DoZ024ct9sf38\/8Qm6cOHC3PxlkEfRoJMdqkInc3XiERExKrJ9+3Zav349RkRMkEuMagTtI+I3xeM2OK2trdTZ2VlYvBplHs69YBXrQ7LpIVE0yiYjtOJFADrZ0S+gE3TSRcCKqZm04XgtXo1yUooFqxefPpXKyojuf+IlbGSWtmjSqFWehigzwJZ5E1HOpcyTQ4MFAtDJjs6QR50mnBERe4jMmTOHGhoaSPzMjwjLjwR7LVYt1U3PvXlX0dc\/+dKpVD31KDt6tqVZikVb8oJiSw8l12lDJzvkhU526ZSnP8AmnBHhrube0Gzu3LmF9SKiK\/JJuWTJEuL5uDCflz7VVSg26Y3n6F33pLPja5hcUAYEQAAEQCC\/BGbPnk1bt27NzQFOSCMSVj02I\/wfPiAAAiAAAiBgCgHeUkJsK2FKTknygBFJQg91QQAEQAAEQAAEEhGAEUmED5VBAARAAARAAASSEIARSUIPdUEABEAABEAABBIRgBFJhA+VQQAEQAAEQAAEkhCAEfGgJ28pL95xkwQy6qonIF6MuGPHjkLw9vZ255FsfMwgwOdRbW1tkSaybkGbEZpxFPnPwksn9ysu5Deg55+IOUfovs65n\/DMy\/kEI+Lqc\/IL8Xbu3Bn4cjxzuuzEyiTMG5QnFhGzjlaYebc5lN+ereJN2mYdtX3Z+OnEO1fzlu\/y3kr2HZ3dGYfZ8yov5xOMiKuvysKKjtDU1OS8+RcfcwiwYeTn6MX7gszJbGJnIv5Cmzp1qgPiiiuuKIyIiO\/45sbnE8ykvr5SSifOymuURF+2aFkQYIPY19fnXPf4\/sTv2crD+QQjIvVxPwcqdmHF6WAOAfmE5BcX4mMGAb7Bvfjii8RD+W1tbSSfO2w85Hc6uX824wgmRhaldHJfBycGETuOUr7u8R5XeTmfYEQ8jIg8AoK\/DMw8QeV1PJyh1+64ZmY+MbLyupm5R0D4Zrh48WJavnx54WWTE4OOOUfppRPWX5mjj5yJ0KWxsdEZZczT+QQjAiNi5llXIiv3+4H83hdk3YHlKGEYETvE9NOppaWF1q5dW5hCk3+248jylaXQiY9KTEfDiORL48LRYGrGXmHlRcaVlZX2HkhOMve7weVlKDknMhXeuxU0\/YyFxfoU9zIhnE2epjoxIuLqX\/JUDBar6jv5oraMxatRiaVb3m\/IX56KwWLVdDUIEz3sehBMUYehqb5MqdFe99SmzecTjIir7+DxXfUnk+qI7qcv3HOnqttDvOgE\/G5weXncMDoRM2t46eQeXeSfr7\/+euru7sZanoxl5PNlcHDQ9+nAvJxPMCIeHQsbmmV8tsVozr2gbtGiRdjzIAbHtKr4GZG8bMCUFres4\/rp5N7QDBs7Zq0MkdeiYc5C3ggwL+cTjEj2\/QstggAIgAAIgAAIvE0ARgRdAQRAAARAAARAQBsBGBFt6NEwCIAACIAACIAAjAj6AAiAAAiAAAiAgDYCMCLa0KNhEAABEAABEAABGBH0ARAAARAAARAAAW0EYES0oUfDIAACIAACIAACMCLoAyAAAiAAAiAAAtoIwIhoQ4+GQQAEQAAEQAAEYETQB0AABEAABEAABLQRgBHRhh4NgwAIgAAIgAAIwIigD4AACIAACIAACGgjACNSAv3AwACdcOhQZHGeO+II3zpx4nEwxPRGCp6Ru6cVfSnr\/s4U4\/Ql5Onf\/8Az2rlZqi+5++eU006LFtzw0sYZkTvuuIOWLVvmia29vZ0aGhoyQcomZMmSJXTlXXdFbu\/LJ5\/sW+e2ffsix+MKiOmNDTyjdycb+lLWOTLFOH0Jefr3P\/CMdm6W6kvu\/rnv8svp0ltvpZqammiNGFraCCMiv8q4lNkQJqW6upq6u7uprq4uEKt4zXVTUxPV19cXysuGx6tN8Rrsu77+dZoeUezHJ0\/2zeust94KzNmrAGKOp7J9+3b6yZo1tGbNGmgUoVdl3Zdeuu8+Wr9+fSSdss6R8cU5N\/OU5\/aHHoqkU6ljB88IJ+TbRcPyZJ3++pvfpDsfeABGJDpm7xpsQlauXEkrVqygysrKUGFFHb64lfoIE9LT00NbtmwpGJFdu3ZRa2srdXZ2OtXFv2VjI4xIb29vbsQOBdeiQtDIDrGgE3Syg4AdWebxfDJiRCQN+dlstLS00KxZs2jPnj20dOnSghHh0ZC+vj7q6OigiooKWr16NdXW1hZN++RR7DQ464wJjXTSD982dArPSmdJ6KSTfvi286hTbo3I3r17HWXZaCxcuLDIiLDx4A+bE\/64f+bfCbF5JEXMw1VVVYXvLSiZOoHdu3fT7bffTjfccAOVl5en3h4aiEcAOsXjlnUt6JQ18fDtDQ0NFQrz+sXm5mbK02i9diMirw9ZtGhRwRyEl6h0SRFfHhFxj4DwCEl\/f39R28KIyNHnz59PCxYsUJUa4iQkMDIyQvv37yc2iDAiCWGmWB06pQhXYWjopBCm4lCbNm2izZs3F0WFEVEMWYxKbNy40YkcZTFqUCpJjYizEHL6dKcZvuFhVCSIeHbf8xqgffv2OSNWMCLZcY\/aEnSKSkxPeeikh3uYVnlERIyK8CJ9Xh8JIxKGXMwy8ggJh0g6SuJnRDh2mKmZPIkdUxJjqx04cICeffZZmjFjBoyIsSoRQSeDxZFSg0526IQ1IhnrJBacDg4Oxh4l8TIi7qkYLFbNWFhFzeHCqQhkymGgU8qAFYWHTopAphwGRiRlwKXCM3w2DF1dXaEf8+V4XkYEj+9qFFJh07hwKoSZYijolCJchaGhk0KYKYaCEUkRrldoeUSEv5f3AgmbipcR4bphNzTD1ExY0tmXw4Uze+ZxWoROcahlXwc6Zc88ToswInGoRawjb0LGVefOnVvY7yNiqETF8yh2IiAGVsaF00BRPFKCTtDJDgJ2ZJnHe5P2x3eF9DztIp6aiTv6obIb5VFslXxMiIUbnAkqBOcAnYIZmVACOpmgQnAOebw3aTci8lMyukY\/vKTPo9jBXdyuErhw2qEXdIJOdhCwI8s83pu0G5EnnniCVq1aRWvXrg29CDXsu2aSdKs8ip2Eh4l1cYMzUZXxOUEn6GQHATuyzOO9SbsRYenlUZFSC1LjvH03btfKo9hxWZhaDzc4U5Upzgs6QSc7CNiRZR7vTUYYEVl+91oR+bv29vaiF9Ol2W3yKHaavHTExg1OB\/XobUKn6Mx01IBOOqhHbzOP9ybjjEh0WdKpwWJ\/4nvD9NiNH6JTK6ek0wiiJiKAC2cifJlVhk6ZoU7UEHRKhC+zyjAimaHW3xCMiH4NgjLAhTOIkBnfQyczdAjKAjoFETLjexgRM3TIJAsYkUwwJ2oEF85E+DKrDJ0yQ52oIeiUCF9mlWFEMkOtvyEYEf0aBGWAC2cQITO+h05m6BCUBXQKImTG9zAiZuiQSRbCiNzSdA41XVSVSZtoJBoBXDij8dJVGjrpIh+tXegUjZeu0jAiushraBdGRAP0iE3iwhkRmKbi0EkT+IjNQqeIwDQVhxHRBF5Hs8KI3L7g\/TRv5ok6UkCbAQRw4bSji0An6GQHATuyhBHJSCf5zbi8wdnu3bupr68v05ffCSNy5aU1tPrTdRkdOZqJQgA3uCi09JWFTvrYR2kZOkWhpa8sjEgG7HlDs8HBQWptbaVrrrmGli5dSjNnzqS2tjaqrq52fs7iI4zI5z94Cm1oPDuLJtFGRAK4cEYEpqk4dNIEPmKz0CkiME3FYURSBi+2emezceaZZ9LChQsd41FfX08Mn01KV1dX6HfSJElXGBFeqMoLVvExjwAunOZp4pURdIJOdhCwI0sYkZR1MtGIXHz6VOq5+vyUjxzh4xDADS4OtezrQKfsmcdpETrFoZZ9HRiRDJjz+hBeDyJPzYjRkcbGxkzfNcNbvMOIZCB6zCZw4YwJLuNq0Clj4DGbg04xwWVcDUYkI+ACtNxcli+843bF1Ay\/Z4bfN4OPeQRw4TRPE0zN2KEJdLJXJxgRe7Ubl7n8ZI6XyYERMV9sGBHzNeIMoRN0soOAHVnCiNihU2CWu3btcqZ+Ojs7nbLi33V17zymK4wIf\/\/CzZcFxkSB7AngBpc98zgtQqc41LKvA52yZx6nRRiRONQi1BGLVXfs2FGy1qJFixI9xivWoXR0dFBFRYXzNE5tbW3R+hMYkQjCaSqKC6cm8BGbhU4RgWkqDp00gY\/YLIxIRGBxirNJ2LZtW9FjusKg8GLVefPmJd5ThI0Hf8SeJO6f+TvZiPAaEV4rgo9ZBHDhNEsPv2ygE3Syg4AdWcKIpJ39oqAAAA7BSURBVKyT\/Pgu7x0if+R9RHbu3OmMYtx5552xMnKPgLD56e\/vLxplkY3Ij784wzEiVVXeL79r++FT9J2+vaFy4TifeN80av3YqXTsUeWedV4bOUTfun+Q7nviJef7Z148QHteODCurGyOZhw\/ZpTOqTqGTjy2nE44djIdecQkGjl4mF4+cJBeeP0gvXzgED393PC4OBxf\/ohYfgdURkSjoY42\/UJ8k5syBSYxfdLJWoBOyfhlVRs6ZUU6WTvbt2+nR1Z9kmpqapIFMqR22ejoqCn3FDLViLzrnqX02iVLHCPSs6CG7t31Ov3zr16lh\/eONweG6Io0QAAEQAAEckzgl9fVwYikpW\/Q1ExDQwOJNR7r16+PlUbUqZmgRnhk4pMfOJFu\/Hhpdzr81mFa8I+PO6MbXiMcoh0x0sEjE7XTKuj91UfTx86eSicdO5kmlY2NR7zx5mH67e+H6YGnXqWHnnqZDh4e85Pu0Q137vJoB4f6g2kVVFZWRpPKiDgE+9Knnx8mc+ypP\/2DBw8S\/4cRkaAeqvd76KSXf9jWoVNYUnrL7d07QAMDezEikrYMXvuI8MvveLqGTciGDRuou7ub5KdcouTknooJWqzKsYU5YAPB\/+YbOnZcjUJdfVmsPVDPNI2I0CkNqupjQif1TNOIiDUiaVDVEDPs47ufvP0ZOnz0CU6GT950CR1\/9GQN2aJJPwK4cNrRN6ATdLKDgB1ZwojYoVOoLMNsaNb0hT+nl+d9yxkBwe6qobBmWgg3uExxx24MOsVGl2lF6JQp7tiNwYjERhe+Io9WtLS00ODg4LhKM2fOzPTtu83NzdTb25ubBUHhVbCjJC6c0MkOAnZkifPJDp1gRFLWaXh42NkjZM6cOYX9Qpqamki89I73\/XA\/1ptWSnkUOy1WuuLiwqmLfLR2oVM0XrpKQydd5KO1m8d7k9GP78qLSBn+1q1bSeyGGk266KXzKHZ0CmbXwIXTbH1EdtAJOtlBwI4s83hvMtqIyE+3yBuaVVZWpt5j8ih26tAybgA3uIyBx2wOOsUEl3E16JQx8JjN5fHeZJQRYV3kPT5k83HvvfdSX18fRkRidt48VsOF0w5VoRN0soOAHVnCiGSgk7xOhDcvY2OyceNGqq6uTrR3SNTU8yh2VAaml8cNznSFxvKDTtDJDgJ2ZJnHe5NxIyKmdIU8im0KW1V54AanimS6caBTunxVRYdOqkimGyeP9yajjEjYd81gjUi6Hd2W6Lhw2qEUdIJOdhCwI0sYkZR1ghFJGXDOwuMGZ4eg0Ak62UHAjixhRFLSSd7ltFQTixYtIt5LJItPHsXOgluWbeAGlyXt+G1Bp\/jssqwJnbKkHb+tPN6brJmaiS9bvJp5FDseCXNr4cJprjZyZtAJOtlBwI4s83hvMsqImNQN8ii2SXxV5IIbnAqK6ceATukzVtECdFJBMf0Yebw3aTciYl3Ijh07AhXEu2YCEU2oArhw2iE3dIJOdhCwI0sYETt0UpJlHsVWAsagILjBGSRGiVSgE3Syg4AdWebx3qR9RMRU6fMotqms4+aFG1xcctnWg07Z8o7bGnSKSy7benm8NxlpRLyeomlvbyfeaTWrTx7FzopdVu3gwpkV6WTtQKdk\/LKqDZ2yIp2snTzem4wzImxCtm3bRl1dXSQ2LhPrSBobGzMzI3kUO1n3N682LpzmaeKVEXSCTnYQsCPLPN6bjDIi2NDMjhPBlCxxgzNFidJ5QCfoZAcBO7KEEUlZJxiRlAHnLDxucHYICp2gkx0E7MgSRiQDnTA1kwHknDSBG5wdQkIn6GQHATuyhBHJSCeVi1WHh4epra2NmpqaqL6+vnAEchteC2HzKHZG8mXWDG5wmaFO1BB0SoQvs8rQKTPUiRrK473JqDUiidTxqCxMSE9PD23ZsqVgRHbt2kWtra3U2dnp1BL\/rqurK0TJo9iq+eqOhwunbgXCtQ+dwnHSXQo66VYgXPt5vDdpNyLyzqoqX2rHZqOlpYVmzZpFe\/bscV6WJ0ZEeDSkr6+POjo6qKKiglavXk21tbVFT+TkUexw3dyeUrhw2qEVdIJOdhCwI8s83pu0GxEhPZuBjRs3Oj9WV1dTd3c3ySMUUbvI3r17nSpsNBYuXFhkRLgt\/og3+bp\/5u\/yKHZUhqaXxw3OdIXG8oNO0MkOAnZkmcd7kzFGRHQB97tnko6SeD2J4x4B4RGS\/v7+gjGRjQhP6dTU1DjpVVVV2dFTJ0iWuMHZITR0gk52EDA3y6GhoUJyAwMD1NzcTL29vYV7k7mZh8vMOCMipy2mVwYHB2OPkiQ1InI+8+fPpwULFoQji1KpExgZGaH9+\/c7BrG8vDz19tBAPALQKR63rGtBp6yJh29v06ZNtHnz5qIKMCLh+SkrycNRPJIh77gqgsvTOnPnzi2s\/eDv\/YwIfxdmambNmjU0ffr0wogIRkWUSZo4EI9i8QnKU29i1CpxUARQTgA6KUeaSkDolApWJUF5RESMimzfvp3Wr1+PERElZEMEkUdEuLj85EuI6k4RLyPinorBYtWwNM0ql8e5UrMIq8kGOqnhmHYU6JQ2YTXx86iTcVMz8iO3LJt7hCOqlF5GBI\/vRqVoZvk8npBmkk6WFXRKxi+r2tApK9LJ2smjTsYYEXl6Je7oh5e8ftvGh93Q7J7vfpdq3p6aCdt9njviCN+iJxw6FDZMUTnEHI+NF21d29BAW7duhUYRelXWfenAnj3OhoJRdMo6R8YX59zMU54De\/dG0qnUsYNnhBPy7aJhebJOH\/vCFzA1Ex2xfw35KZmkox8q8+Kb3JIlS+jKu+6KHPbLJ5\/sW+e2ffsix+MKiOmNDTyjdycb+lLWOTLFOH0Jefr3P\/CMdm6W6kvu\/rnv8supKca9KVpG2ZXWPiLCRuTFF1+k008\/PbujDtkSm5Fjnn46ZOl3ij0+ebJvnbPeeityPK6AmN7YwDN6d7KhL2WdI1OM05eQp3\/\/A89o52apvuTunxWnnkpTTjstWgMGl9ZuRAxmg9RAAARAAARAAARSJgAjkjJghAcBEAABEAABEPAnACOC3gECIAACIAACIKCNAIyINvRoGARAAARAAARAAEbEow\/IjxLH2UQN3Sp9Au53EnGL7e3tRW9QTj8LtFCKgNdGgbJuM2fO9NwpGVSzJVBqQ0eRiYoXkWZ7VPlozX2d89s5fMeOHWTz+QQj4uqv8lbyO3fu9N1WPh\/d3N6j4E3pVq1aRevWraPKykp7DySnmQsz7zaH8puuvd56nVMcxh6Wn05eLwI19iBympjY3HPOnDnOH1jiZzaFXq8nsfl8ghFxdWJZTCE8b8ZUX1+f0+5u52GxYeQNsjo6OqiiosLOg8hh1uIvuKlTpzpHd8UVVxRGqdybC8JM6usApXTirLxGSfRli5YFATaIfX19znWP70\/8ni02JXx\/svl8ghGR+rifAxWOFKeDOQTkExJGxBxdxL5A\/FdbW1sbyeeO\/GqFuro658LZ2tpKnZ2dxD\/jkx2BUjq5r4PZZYWWggjI1z3e50o+f2w+n2BEPIyIPAKCvwyCTg0937tfCWDSrrx6iJjVqtfNzP0XG98MFy9eTMuXL4cR0SSfl05Yf6VJjIBmhS6NjY3OKGOezicYERgRM8+6Elm550q95k6tO6icJQwjYoegfjq1tLTQ2rVrC0P+8s92HFm+shQ68VGJ6WgYkXxpXDgaTM3YK6y8yBiLV\/Xr6HeDy8tQsn7CajIIOw1j80JINaT0RfEyIZxNnqY6MSLi6l\/yVAwWq+o7+aK2jMWrUYmlW95vyF+eirF5cV269LKLHsWI1NbW4vH47KRxWio12uue2rT5fIIRcXUsPL6b8ZkWozn30xfuudMYIVFFMQG\/Gxwe31UMOmE4L53co4v88\/XXX0\/d3d1Yy5OQd9TqfL4MDg76Ph2Yl\/MJRsSjZ2BDs6inS\/bl3QvqFi1aVHi2Pvts0KKbgJ8RwYZmZvUVP53YfDQ3NxeSxcaO2evmtWiYs5A3LsvL+QQjkn3\/QosgAAIgAAIgAAJvE4ARQVcAARAAARAAARDQRgBGRBt6NAwCIAACIAACIAAjgj4AAiAAAiAAAiCgjQCMiDb0aBgEQAAEQAAEQABGBH0ABCYwAd57gHfN5EcE\/T5r1qyh7373u5m\/Eybs3jA2758wgbseDh0ECgRgRNAZQAAECgRM2UEz6nto8Np6dGIQsJcAjIi92iFzEFBOwBQjEtVYRDUuysEhIAiAQGwCMCKx0aEiCOSPgJcRkd9pMW3aNFq4cCHNmzePurq6nCmd6upqZ9fNRx55hJYtW+ZAcb8N2b1BVnt7u+924e6dczme2Hirp6fHiS\/arKurK4gQ1bzkTz0cEQjYSQBGxE7dkDUIpEIgrBHhxtmI8AsGxU7Ewly4t9xng7Bt27ZC+aAt+b1eYOjOi2P29fUVbX2NFx+m0iUQFARSJwAjkjpiNAAC9hAIa0QaGxsLIxpuAyBvG84jJ21tbdTU1OS8Ul58SpkGt8ko9eIvmaz7baT2UEemIDCxCcCITGz9cfQgUEQgrBFZunRpwViUMiIf\/ehHnamcHTt2jCMtvzND\/tJvtEO8+8RrWobre03pQF4QAAHzCcCImK8RMgSBzAioNiIXXHCB83jw2rVri0ZESh2QlxER5eW1Im5DAiOSWTdBQyCglACMiFKcCAYCdhNQbUTEiIg8lRNEqJQRcRuSOXPmFKaIMDUTRBbfg4CZBGBEzNQFWYGAFgKqjUhDQwOxsdiwYYPzZI14yoXb4SduOjo6qKKiouhY3RuUea0R8TIdWKyqpcugURBITABGJDFCBACB\/BBIw4gwHTYj4tFe\/tn9eK9MUBgPeYGrmHaR15ps2bKlaLrHlD1Q8tMbcCQgkA0BGJFsOKMVEACBCASi7gmCDc0iwEVREDCMAIyIYYIgHRAAgbEnYBYvXkzLly8vTOeU4hLVuIAxCICAOQRgRMzRApmAAAhIBPDSO3QHEJgYBGBEJobOOEoQAAEQAAEQMJIAjIiRsiApEAABEAABEJgYBP4\/dfkrBP7RGRkAAAAASUVORK5CYII=","height":263,"width":437}}
%---
