function [R,H,A]=Calculate_Performance_Metrics(T,meta)
% Input is the synchronized trace in extractTrace units. Reuse for equivalent experimental channels.
t=T.t;q=round(t,10);ctrl=meta.sel+1;arm=abs(T.joint_deg);p=T.pend_deg;
sw=T.activeState==1;st=T.activeState==2;off=T.activeState==3;
enter=sw & [false;~sw(1:end-1)];cap=st & [false;sw(1:end-1)];
j=find(cap,1);first=@(ix)firstTime(t,ix);
idx=find([true;diff(T.mode)~=0|diff(T.activeState)~=0]);
base=struct('Run',meta.id,'Controller',meta.config.controllers(meta.sel),'Torque_Nm',meta.Nm);
R=base;R.Start_s=first(enter);R.Capture_s=first(cap);R.Swing_s=R.Capture_s-R.Start_s;
R.Trip_s=first(off);R.Fault=0;if any(off),R.Fault=T.faultCode(find(off,1));end
R.ModeSequence=string(strjoin(compose('%d',T.mode(idx)),'-'));R.ModeTimes_s=string(strjoin(compose('%.3f',t(idx)),' / '));
R.ArmPeak_deg=max(arm);R.Margin_deg=90-R.ArmPeak_deg;
R.SwingOK=~isempty(j) && T.capture(j) && T.safe(j);
R.BalancedBeforePulse=R.SwingOK && all(st(q>=9 & q<10)) && all(abs(p(q>=9&q<10))<=1+1e-9);
R.FinalBalance=all(st(q>=25)) && all(abs(p(q>=25))<=1+1e-9);
R.Passed=R.BalancedBeforePulse && R.FinalBalance && ~any(off);
R.StopCause="None";
if any(off)
 reasons=["Timeout" "Nonfinite state" "Emergency stop" "External fault" "Arm angle" "Arm rate" "Pendulum rate"];R.StopCause=reasons(R.Fault+1);
end
R.Event= "Direct";if meta.Nm==0,R.Event="Nominal";end
if any(enter&q>=10),R.Event="Re-swing";end
if ~R.Passed
 if any(off),R.Event="SAFE_STOP";elseif ~R.BalancedBeforePulse,R.Event="Not ready";else,R.Event="Unsettled";end
end
d=q>=10 & q<=20;post=q>=10;tail=q>=25;
R.Risk_s=first(post&T.armRisk);R.Lost_s=first(post&logical(T.lost));R.PendLoss_s=first(post&T.pendLost);
R.Reswing_s=first(enter&post);R.Recapture_s=first(cap&post&t>R.Reswing_s);
R.ReswingDuration_s=R.Recapture_s-R.Reswing_s;R.Reentries=sum(enter&post);
R.StayedActive=all(T.mode(d)==ctrl);
R.ArmAfter_deg=max(arm(post));R.MarginAfter_deg=90-R.ArmAfter_deg;
R.Arm10to20_deg=max(arm(d));
R.TripArm_deg=at(T.arm_deg,find(off,1));R.TripRate_rad_s=at(T.omega0,find(off,1));
R.TripPend_deg=at(p,find(off,1));R.TripPendRate_rad_s=at(T.omega1,find(off,1));
R.FirstClip_s=first(post&T.saturated);
R.ClipBeforeTrip_s=sum(T.saturated(post & t<R.Trip_s))*.005;if ~any(off),R.ClipBeforeTrip_s=NaN;end
R.PrePend_deg=mean(p(q>=9.5&q<10));
[R.Peak_deg,h]=max(abs(p(d)));tt=t(d);R.PeakTime_s=tt(h)-10;R.RelativePeak_deg=max(abs(p(d)-R.PrePend_deg));
R.Recovery_s=NaN;R.SettleFromOnset_s=NaN;R.FullCycles=NaN;
if R.BalancedBeforePulse && all(st(q==20)) && ~any(off(d))
 R.Recovery_s=settle(t,p,q>=10.1 & q<=20,10.1,st);
 R.SettleFromOnset_s=settle(t,p,d,10,st);
 if R.StayedActive
  side=sign(p(d & abs(p)>1+1e-9));R.FullCycles=floor(nnz(diff(side)~=0)/2);
 end
end
R.WithinThroughout=all(abs(p(d))<=1+1e-9) && R.StayedActive;
R.DistRMS_deg=sqrt(trapz(t(d),p(d).^2)/10);
[R.IAE_rad_s,R.ISE_rad2_s,R.ITAE_rad_s2]=integ(t(d),-T.wrappedAngle(d),10);
for key=["Pend" "Arm"]
 if key=="Pend",z=-p(tail);else,z=-T.arm_deg(tail);end
 if ~all(st(tail)),z(:)=NaN;end
 R.(key+"Mean_deg")=mean(z);R.(key+"MAE_deg")=mean(abs(z));R.(key+"RMS_deg")=sqrt(mean(z.^2));R.(key+"P2P_deg")=max(z)-min(z);
end
R.FullPeak_V=max(abs(T.vApplied));R.FullRMS_V=sqrt(trapz(t,T.vApplied.^2)/30);R.FullClip_s=sum(diff(t).*T.saturated(1:end-1));
R.Peak_V=max(abs(T.vApplied(d)));R.RMS_V=sqrt(trapz(t(d),T.vApplied(d).^2)/10);R.Clip_s=sum(diff(tt).*T.saturated(find(d,1):find(d,1,'last')-1));
A=table;H=struct;
if ~isempty(j) && t(j)<10
 s=q>=round(R.Start_s,10)&t<t(j);
 H=base;H.Start_s=R.Start_s;H.Capture_s=t(j);H.Duration_s=R.Swing_s;H.Success=R.SwingOK;
 H.ArmJointPeak_deg=max(arm(s));H.EncoderPeak_deg=max(abs(T.arm_deg(s)));H.ArmRate_rad_s=max(abs(T.omega0(s)));H.JointRate_rad_s=max(abs(T.wArm(s)));
 H.Pend_deg=p(j);H.PendRate_rad_s=T.omega1(j);H.Arm_deg=T.arm_deg(j);H.ArmCaptureRate_rad_s=T.omega0(j);H.Energy_J=T.energy(j);H.Target_J=T.targetEnergy(j);
 H.Peak_V=max(abs(T.vApplied(s)));
 f=t>=t(j)&q<=10;dt=t(f)-t(j);z=p(f);H.Initial_deg=z(1);
 H.Rise_s=NaN;H.Overshoot_pct=NaN;H.PeakTime_s=NaN;
 if abs(z(1))>.09 && all(st(f))
  correction=1-z/z(1);H.Rise_s=firstTime(dt,correction>=.9)-firstTime(dt,correction>=.1);
  [ex,r]=max(-sign(z(1))*z);H.Overshoot_pct=100*max(0,ex)/abs(z(1));if ex>0,H.PeakTime_s=dt(r);end
 end
 H.Settling_s=settle(t,p,f,t(j),st);[H.MaxPend_deg,r]=max(abs(z));H.AbsPeakTime_s=dt(r);H.MaxArm_deg=max(arm(f));
 [H.IAE_rad_s,H.ISE_rad2_s,H.ITAE_rad_s2]=integ(t(f),-T.wrappedAngle(f),t(j));
 A=[effort(T,R.Start_s,t(j),"Swing",base,true);effort(T,t(j),10,"Capture",base,false)];
end
A=[A;effort(T,10,20,"Pulse",base,false);effort(T,0,30,"Full",base,false)];
R=struct2table(R);if isempty(fieldnames(H)),H=table;else,H=struct2table(H);end
end
function v=firstTime(t,mask)
v=at(t,find(mask,1));
end
function v=at(z,k)
if isempty(k),v=NaN;else,v=z(k);end
end
function v=settle(t,p,mask,t0,state)
z=find(mask);j=find(abs(p(z))>1+1e-9 | ~state(z),1,'last');
if isempty(j),v=0;elseif j==numel(z),v=NaN;else,v=t(z(j+1))-t0;end
end
function [a,b,c]=integ(t,e,t0)
a=trapz(t,abs(e));b=trapz(t,e.^2);c=trapz(t,(t-t0).*abs(e));
end
function A=effort(T,a,b,window,A,left)
i=find(round(T.t,10)>=round(a,10)&round(T.t,10)<=round(b,10));
t=T.t(i);v=T.vApplied(i);u=T.uFinal(i);y=T.request_V(i);
if left,v(end)=v(end-1);u(end)=u(end-1);y(end)=y(end-1);end
A.Window=window;A.Begin_s=a;A.End_s=b;A.Peak_V=max(abs(v));A.RMS_V=sqrt(trapz(t,v.^2)/(b-a));A.MeanAbs_V=trapz(t,abs(v))/(b-a);
A.PeakU=max(abs(u));A.RmsU=sqrt(trapz(t,u.^2)/(b-a));A.RequestPeak_V=max(abs(y));
ii=i(1:end-1);h=T.saturated(ii);A.Clip_s=sum(diff(t).*h);A.Clip_pct=100*A.Clip_s/(b-a);A.ClipEvents=sum(diff([false;h])==1);
A.Rail_s=sum(diff(t).*T.rail(ii));A.SwingCap_s=sum(diff(t).*T.swingCap(ii));A.ControllerRail_s=sum(diff(t).*T.controllerRail(ii));A=struct2table(A);
end
