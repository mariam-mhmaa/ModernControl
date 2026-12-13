function supplement
load('Tables/metrics.mat');data=load('Evidence/Verification/traces.mat')
assert(all(V.MaxPreHandoverDifference==0) && all(V.MaxRepeatDifference(9:16)==0) && all(V.PWMCountDifference==0))
assert(all(F.SampleSD==0));assert(all(V.PulseSamples==(R.Torque_Nm~=0)*20))
G.PrePulseRetries=zeros(height(G),1);G.Baseline=strings(height(G),1);G.PulseResult=strings(height(G),1);
for k=7:16
 for j=1:4
  i=(k-7)*4+j;z=data.traces{k,j};G.PrePulseRetries(i)=sum(z.t(2:end)<10 & z.mode(1:end-1)>1 & z.mode(2:end)==1);
  G.Baseline(i)=R.Run(j+4);G.PulseResult(i)="Unavailable";
  if G.BalancedBeforePulse(i),G.PulseResult(i)=G.Event(i);end
 end
end
G.Change=repelem(["-10%";"+10%";"-10%";"+10%";"-10%";"+10%";"-5 deg";"+5 deg";"-5 deg";"+5 deg"],4);
G.NominalMass_kg=repmat(c.mass,height(G),1);G.NominalJxx_kgm2=repmat(c.J(1),height(G),1);G.NominalJyy_kgm2=repmat(c.J(2),height(G),1);
G.NominalJzz_kgm2=G.NominalJxx_kgm2;G.NominalDamping_Nms=repmat(c.B0,height(G),1);
G.NominalArm_deg=repmat(rad2deg(c.a),height(G),1);G.NominalPend_deg=repmat(rad2deg(c.p),height(G),1);
for fld=["MaxJoint_deg" "Peak_deg" "Recovery_s" "DistRMS_deg" "PendRMS_deg" "RMS_V"]
 G.("Base_"+fld)=repmat(R.(fld)(5:8),10,1);
end
writetable(G,'Tables/Sensitivity_Results.csv')
writetable(R(~R.Passed,strsplit('Run Event StopCause Trip_s Fault IAE_rad_s ISE_rad2_s ITAE_rad_s2 DistRMS_deg FullClip_s ModeSequence ModeTimes_s')),'Tables/Failed_Windows.csv')
writetable(H,'Tables/All_Captures.csv')
save('Tables/metrics.mat','G','-append')
disp('SUMMARY VERIFICATION COMPLETE')
end
