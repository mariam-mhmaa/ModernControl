function analyseBenchmarks
load('Evidence/Parameter_Snapshots/reference.mat','c','params')
R=table;A=table;H=table;V=table;F=table;traces=cell(16,4);
for k=1:numel(c.labels)
 for j=1:4
  name=c.labels(k)+"_"+c.controllers(j);file=fullfile('Results',c.groups(k),name);
  load(file+".mat",'meta','out')
  assert(strcmp(meta.config.hash,c.hash) && strcmp(meta.id,name) && meta.sel==j && meta.k==k)
  assert(isequal(meta.chartPeriod,[.005 0]))
  [T,v]=extractTrace(out,meta);[r,h,a]=Calculate_Performance_Metrics(T,meta);
  p=meta.plant;r.Mass_kg=p.mass;r.Jxx_kgm2=p.J(1);r.Jyy_kgm2=p.J(2);r.Jzz_kgm2=p.J(3);r.Damping_Nms=p.B0;r.Arm0_deg=rad2deg(p.arm);r.Pend0_deg=rad2deg(p.pend);
  r.MaxJoint_deg=max(abs(rad2deg(out.logsout.get('qArm').Values.Data(:))));
  assert(abs(r.MaxJoint_deg-r.ArmPeak_deg)<.1)
  pre=T.t<min([2.74,r.Capture_s],[],'omitnan');pre=pre&T.t<2.74;
  if j==1,reference=T;end
  fields={'qArm','qPend','wArm','wPend','vApplied','uSwing','energy','mode'};
  delta=abs(T{pre,fields}-reference{pre,fields});v.MaxPreHandoverDifference=max(delta,[],'all');
  refSig=[T.qArm T.qPend T.vApplied T.mode T.faultCode T.omega0 T.omega1];
  if k==1 && j==1,baseSig=refSig;end
  v.MaxDifferenceFromNominalStart=max(abs(refSig(pre,1:2)-baseSig(pre,1:2)),[],'all');
  if k>=7,assert(v.MaxDifferenceFromNominalStart>1e-8),end
  if k<=2,rep{k,j}=T{:,:};end
  if ismember(k,[3 4]),v.MaxRepeatDifference=max(abs(T{:,:}-rep{k-2,j}),[],'all');else,v.MaxRepeatDifference=NaN;end
  ix=find([true;diff(T.mode)~=0|diff(T.activeState)~=0|diff(T.faultCode)~=0]);writetable(T(ix,:),"Evidence/Mode_Transitions/"+name+".csv");
  if ~ismember(k,[3 4]),writetable(T,file+".csv");end
  traces{k,j}=T(:,{'t','pend_deg','arm_deg','joint_deg','qPend','omega0','omega1','vApplied','vLimited','request_V','pwmInput_V','mode','energy','targetEnergy','activeState','faultCode','safe','armRisk','predicted_deg','lost','disturbance','uFinal','saturated'});
  V=[V;v];R=[R;r];H=[H;h];A=[A;a];
  fprintf('Analysed %s. %s\n',name,r.Event)
 end
end
writetable(V,'Evidence/Verification/checks.csv');writetable(R,'Tables/All_Runs.csv');writetable(A,'Tables/All_Effort.csv');
S=H(1:4,1:18);writetable(S,'Tables/SwingUp_Performance.csv')
steady={'PendMean_deg','PendMAE_deg','PendRMS_deg','PendP2P_deg','ArmMean_deg','ArmMAE_deg','ArmRMS_deg','ArmP2P_deg'};
B=[H(1:4,[1:3 19:width(H)]),R(1:4,steady)];writetable(B,'Tables/Stabilization_Performance.csv')
C=R(5:8,[{'Run','Controller','Torque_Nm','Event','Peak_deg','RelativePeak_deg','Arm10to20_deg','PeakTime_s','Recovery_s','SettleFromOnset_s','FullCycles','WithinThroughout','PrePend_deg','StayedActive','Reentries','IAE_rad_s','ISE_rad2_s','ITAE_rad_s2','Fault'},steady]);
writetable(C,'Tables/Disturbance_Performance.csv')
D=A((startsWith(A.Run,'A1') & ismember(A.Window,["Swing" "Capture"])) | ((startsWith(A.Run,'B1')|startsWith(A.Run,'C')) & A.Window=="Pulse"),:);writetable(D,'Tables/Control_Effort.csv');
E=R(17:24,strsplit('Run Controller Torque_Nm Event Passed Risk_s Lost_s PendLoss_s Reswing_s Recapture_s ReswingDuration_s Reentries Recovery_s ArmAfter_deg MarginAfter_deg Trip_s Fault StopCause TripArm_deg TripRate_rad_s TripPend_deg TripPendRate_rad_s FirstClip_s ClipBeforeTrip_s ModeSequence ModeTimes_s'));writetable(E,'Tables/Strong_Disturbance_Results.csv')
for j=1:8
 idx=[j j+8];X=R(idx,strsplit('Capture_s Swing_s ArmPeak_deg PendRMS_deg FullPeak_V FullRMS_V FullClip_s') );
 if j<=4,X=[X H(idx,strsplit('Rise_s Settling_s Overshoot_pct PeakTime_s IAE_rad_s ISE_rad2_s ITAE_rad_s2'))];else,X=[X R(idx,strsplit('Peak_deg Recovery_s IAE_rad_s ISE_rad2_s ITAE_rad_s2 RMS_V'))];end
 for ix=1:width(X)
 z=X{:,ix};F=[F;table(c.controllers(mod(j-1,4)+1),c.groups(1+(j>4)),string(X.Properties.VariableNames{ix}),z(1),z(2),mean(z),std(z),V.MaxRepeatDifference(j+8),'VariableNames',strsplit('Controller Scenario Metric Run1 Run2 Mean SampleSD MaxTraceDelta'))];
 end
end
writetable(F,'Tables/Repeatability_Results.csv')
G=R(25:end,strsplit('Run Controller Mass_kg Jxx_kgm2 Jyy_kgm2 Jzz_kgm2 Damping_Nms Arm0_deg Pend0_deg SwingOK Capture_s MaxJoint_deg BalancedBeforePulse FinalBalance Passed Event Peak_deg Recovery_s DistRMS_deg PendRMS_deg Peak_V RMS_V Clip_s FullPeak_V FullRMS_V FullClip_s Reentries Fault Trip_s StopCause'));
for fld=["MaxJoint_deg" "Peak_deg" "Recovery_s" "DistRMS_deg" "PendRMS_deg" "RMS_V"]
 ref=repmat(R.(fld)(5:8),10,1);z=100*(G.(fld)./ref-1);z(~G.Passed | ref==0)=NaN;G.("ChangePct_"+fld)=z;
end
writetable(G,'Tables/Sensitivity_Results.csv')
save('Tables/metrics.mat','R','V','S','B','C','D','E','F','G','A','H','c')
save('Evidence/Verification/traces.mat','traces')
disp('TABLES COMPLETE')
end
