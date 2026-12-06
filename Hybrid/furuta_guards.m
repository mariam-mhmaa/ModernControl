function [safe,capture,lost] = furuta_guards(x,estop,fault)
% Simulation thresholds ONLY. Verify physical limits before deployment.
q=x(1); w=x(2); t=mod(x(3)+pi,2*pi)-pi; z=x(4);
safe=all(isfinite(x)) && ~estop && ~fault && abs(q)<pi/2 && abs(w)<35 && abs(z)<65;
capture=safe && abs(t)<10*pi/180 && abs(z)<2 && abs(q)<25*pi/180 && abs(w)<3;
lost=abs(t)>20*pi/180 || abs(z)>8;
end
