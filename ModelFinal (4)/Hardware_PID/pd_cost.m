
function J = pd_cost(K,A,B,x0,t,w_pend,w_arm,w_voltage)

% Closed-loop matrix
Acl = A - B*K;

% Reject unstable controllers
if any(real(eig(Acl)) >= 0)
    J = 1e10;
    return;
end

% Simulate initial-condition response
sys = ss(Acl,zeros(4,1),eye(4),zeros(4,1));
[x,~] = initial(sys,x0,t);

% State errors in radians
theta0 = x(:,1);
theta1 = x(:,3);

% Motor voltage
V = -x*K';

% Weighted performance cost
integrand = w_pend*theta1.^2 ...
    + w_arm*theta0.^2 ...
    + w_voltage*V.^2;

J = trapz(t,integrand);

end


%[appendix]{"version":"1.0"}
%---
