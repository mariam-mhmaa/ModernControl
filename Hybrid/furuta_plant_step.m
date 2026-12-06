function xn = furuta_plant_step(x,u)
% Zero-order-held voltage, RK4, 5 ms. Reduced analytical model (not Simscape).
h=0.005;
k1=f(x,u); k2=f(x+h*k1/2,u); k3=f(x+h*k2/2,u); k4=f(x+h*k3,u);
xn=x+h*(k1+2*k2+2*k3+k4)/6;
end
function dx=f(x,u)
m=0.015; L=0.05644; l=0.0464;
I=0.00006924+m*L^2; Jp=0.000011718+m*l^2; b=m*L*l; k=m*9.81*l;
q=x(3); w=x(2); z=x(4); B=0.0011089;
tau=0.013802/5.1*(u-0.00767*w);
F=[tau-B*w+b*sin(q)*z^2; k*sin(q)];
M=[I b*cos(q); b*cos(q) Jp];
a=M\F;
dx=[w;a(1);z;a(2)];
end
