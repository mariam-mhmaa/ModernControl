
function J = pid5_cost(K,A,Bv,Btorque)

% K = [Kp0 Kd0 Kp1 Kd1 Ki0]

% Controller gains
K_PD = K(1:4);
Ki = K(5);

% Arm angle selector
C_arm = [1 0 0 0];

% Augmented closed-loop system
Acl = [
    A - Bv*K_PD, -Bv*Ki;
    C_arm, 0
    ];

% Reject unstable controllers
p = eig(Acl);

if any(real(p) >= -0.001)
    J = 1e5 + 1e5*max(0,max(real(p))+0.001)^2;
    return;
end

% Simulation settings
dt = 0.01;
t = (0:dt:20)';

x0 = [0; 0; deg2rad(5); 0; 0];

% State-output model for initial response
sys_initial = ss(Acl,zeros(5,1), ...
    eye(5),zeros(5,1));

[x_initial,~] = initial(sys_initial,x0,t);

if any(~isfinite(x_initial(:)))
    J = 1e10;
    return;
end

% Initial-condition errors
arm_i = x_initial(:,1);
pend_i = x_initial(:,3);

% Commanded voltage
V_i = -x_initial(:,1:4)*K_PD' ...
    -Ki*x_initial(:,5);

% Initial-condition cost
J_initial = trapz(t, ...
    10*pend_i.^2 + arm_i.^2 ...
    + 0.01*V_i.^2);

%% Pendulum settling-time objective

Ts_target = 1.2;
tol_pend = deg2rad(0.5);

% Find the last sample outside the settling band
idx_last = find(abs(pend_i) > tol_pend,1,'last');

if isempty(idx_last)
    Ts_pend = 0;
elseif idx_last >= length(t)
    % Pendulum did not settle within simulation time
    Ts_pend = t(end) + dt;
else
    Ts_pend = t(idx_last+1);
end

% Penalize deviation from the target settling time
w_settle = 10;

J_settling = w_settle * ...
    ((Ts_pend-Ts_target)/Ts_target)^2;

% Constant torque disturbance
dist = 0.001*double(t >= 1);

% Disturbance input enters mechanical plant
Bdist = [Btorque; 0];

sys_dist = ss(Acl,Bdist,eye(5),zeros(5,1));

[x_dist,~] = lsim(sys_dist,dist,t,zeros(5,1));

if any(~isfinite(x_dist(:)))
    J = 1e10;
    return;
end

arm_d = x_dist(:,1);
pend_d = x_dist(:,3);

V_d = -x_dist(:,1:4)*K_PD' ...
    -Ki*x_dist(:,5);

% Disturbance-rejection cost
J_dist = trapz(t, ...
    10*arm_d.^2 + 10*pend_d.^2 ...
    + 0.001*V_d.^2);

% Voltage limit penalty
V_limit = 12;

excess_i = max(0,abs(V_i)-V_limit);
excess_d = max(0,abs(V_d)-V_limit);

J_penalty = 100*( ...
    trapz(t,excess_i.^2) + ...
    trapz(t,excess_d.^2));

% Total cost
J = J_initial + J_dist + J_penalty + J_settling;

% Reject nonfinite numerical results
if ~isfinite(J)
    J = 1e10;
end

end


%[appendix]{"version":"1.0"}
%---
