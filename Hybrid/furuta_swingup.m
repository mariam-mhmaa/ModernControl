function [u,E,e] = furuta_swingup(x)
% Simulation-only candidate. x=[theta0;omega0;theta1;omega1]. u in volts.
% Reduced plant dynamics from supplied FurutaNonlinear MATLAB Function.
% J1 is CoM inertia; Jp is inertia about the pivot.
m=0.015; L=0.05644; l=0.0464; J1=0.000011718;
I=0.00006924+m*L^2; Jp=J1+m*l^2; b=m*L*l; k=m*9.81*l;
B=0.0011089; R=5.1; Kt=0.013802; Ke=0.00767;
q=x(1); w=x(2); t=mod(x(3)+pi,2*pi)-pi; z=x(4);
E=0.5*Jp*z^2+k*(1+cos(t));
% 10% energy headroom is a tuned simulation choice, not the physical target.
e=1.1*2*k-E;
if ~all(isfinite(x)), u=0; return; end
% Desired arm angular acceleration, including centering and damping.
a=-2000*e*sign(z*cos(t))-70*q-15*w;
% Small bounded startup acceleration near stationary downward equilibrium.
if abs(z)<0.8 && abs(abs(t)-pi)<0.10 && abs(q)<0.15 && abs(w)<4
    a=35;
end
a=min(max(a,-140),140);
% Inverse of reduced coupled dynamics: M*qdd = F.
zdd=(k*sin(t)-b*cos(t)*a)/Jp;
tau=I*a+b*cos(t)*zdd+B*w-b*sin(t)*z^2;
u=min(max(R/Kt*tau+Ke*w,-12),12);
end
