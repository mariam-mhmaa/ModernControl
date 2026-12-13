function [T,V]=extractTrace(out,meta)
D=out.logsout;t=D.get('theta0').Values.Time(:);
assert(numel(t)==6001 && max(abs(diff(t)-.005))<1e-8 && abs(t(end)-30)<1e-8)
T=table(t);ids=strsplit('theta0 omega0 theta1 omega1 wrappedAngle qArm wArm qPend wPend energy targetEnergy safe capture lost faultCode mode activeState motorEnable controllerSelect uSwing uLQR uPID uPP uSAC uSelected uFinal uLimited vPreSat vLimited vApplied pwm disturbance start estop stopSignal resetSignal externalFault enablePID gate vLQRraw aPrev aPrev2');
for j=1:numel(ids)
 sig=D.get(ids{j});v=sig.Values;z=double(v.Data(:));
 [ts,ii]=unique(round(v.Time(:),10),'last');
 if numel(ts)==1,T.(ids{j})=repmat(z(1),size(t));elseif isequal(round(t,10),ts),T.(ids{j})=z(ii);else,T.(ids{j})=interp1(ts,z(ii),round(t,10),'previous','extrap');end
 if meta.k==1 && meta.sel==1
  locations(j,:)=[string(ids{j}),string(strrep(sig.BlockPath.getBlock(1),newline,' ')),string(sig.PortIndex),string(numel(z)),string(numel(z)-numel(ts))];
 end
end
if exist('locations','var'),writetable(array2table(locations,'VariableNames',{'Log','Block','Port','Samples','RepeatedTimes'}),'Evidence/Parameter_Snapshots/signals.csv');end
T.arm_deg=rad2deg(T.theta0);T.pend_deg=rad2deg(T.wrappedAngle);T.joint_deg=rad2deg(T.qArm);
T.outward=sign(T.theta0).*T.omega0;
T.predicted_deg=rad2deg(abs(T.theta0)+max(0,T.outward).^2/120);
T.armRisk=T.outward>0 & abs(T.theta0)+T.outward.^2/120>=pi/2;
T.pendLost=abs(T.wrappedAngle)>deg2rad(20)|abs(T.omega1)>8;
T.request_V=T.uFinal*12;
T.pwmInput_V=sign(T.vLimited).*(abs(T.vLimited)+15*12/255);
T.saturated=abs(T.pwmInput_V)>12 | abs(T.request_V)>12;
T.rail=abs(T.pwm)==255;
T.swingCap=T.mode==1 & abs(T.request_V)>=8-1e-10;
T.controllerRail=T.mode>1 & abs(T.uFinal)>=1-1e-10;
T.pwmDuty=T.pwm/255;
T.u_hybrid=T.uFinal;
q=round(t,10);u=[zeros(size(t)) T.uSwing T.uPID T.uPP T.uLQR T.uSAC];
idx=sub2ind(size(u),(1:height(T))',T.mode+1);
assert(all(isfinite(T{:,:}),'all') && all(T.controllerSelect==meta.sel))
assert(all(T.start==(q>=1&q<2)) && ~any(T.estop|T.externalFault|T.resetSignal|T.stopSignal))
assert(max(abs(T.disturbance-meta.Nm*(q>=10&q<10.1)))<1e-12)
assert(max(abs(T.wrappedAngle-(mod(T.theta1+pi,2*pi)-pi)))<1e-9)
assert(all(T.lost==(T.pendLost|T.armRisk)))
assert(all(T.safe==(T.faultCode==0)) && all(T.activeState(~T.safe)==3))
assert(all(T.enablePID==(T.mode==2 & T.gate)) && all(T.gate==(T.safe&T.motorEnable)))
assert(all(T.mode(T.activeState==2)==meta.sel+1) && all(T.motorEnable==(T.mode>0)))
assert(max(abs(T.uSelected-u(idx)))<1e-9 && max(abs(T.uFinal-T.gate.*T.uSelected))<1e-9)
assert(max(abs(T.uLimited-min(1,max(-1,T.uFinal))))<1e-9 && max(abs(T.uLimited*12-T.vPreSat))<1e-9)
assert(max(abs(T.vLimited-max(-12,min(12,T.vPreSat))))<1e-9)
assert(max(abs(T.vApplied-T.pwm*12/255))<1e-8 && ~any(T.vApplied(~T.gate)))
assert(max(abs(T.aPrev-[0;T.vApplied(1:end-1)/12]))<1e-8 && max(abs(T.aPrev2-[0;0;T.vApplied(1:end-2)/12]))<1e-8)
expected=round(min(12,max(-12,T.pwmInput_V))*255/12);
V=table(meta.id,numel(t),max(abs(diff(t)-.005)),max(abs(T.pwm-expected)),T.qArm(1),T.qPend(1),T.wArm(1),T.wPend(1),T.omega0(1),T.omega1(1),sum(T.disturbance~=0), ...
 'VariableNames',strsplit('Run Samples MaxTimeError_s PWMCountDifference Arm0_rad Pend0_rad ArmRate0 PendRate0 FilteredArm0 FilteredPend0 PulseSamples'));
end
