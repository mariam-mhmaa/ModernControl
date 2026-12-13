function c=Benchmark_Config
c.root=fileparts(mfilename('fullpath'));
c.m='Furuta_SwingUp_Simulation';
c.path=fullfile(fileparts(c.root),'FinalHardwareAndSimulation (2)','Hybrid_Stateflow',[c.m '.slx']);
c.controllers=["PID","PP","LQR","SAC"];c.Ts=.005;c.stop=30;c.on=10;c.off=10.1;
c.projectHash='4015CD237844E1F4196DED4E67BF5BBE87FCA3858057386FC988FF9CB35D464D';
c.labels=["A1" "B1" "A2" "B2" "C35" "C40" "MassLo" "MassHi" "InertiaLo" "InertiaHi" "FrictionLo" "FrictionHi" "PendLo" "PendHi" "ArmLo" "ArmHi"];
c.amplitudes=[0 .001 0 .001 .0035 .004 .001*ones(1,10)];
c.groups=["Nominal","Disturbance","Repeatability","Repeatability","Strong_Disturbance","Strong_Disturbance",repmat("Sensitivity",1,10)];
for f=["Tables" "Reports" "Figures/PNG" "Figures/PDF" "Figures/FIG" "Evidence/Verification" "Evidence/Parameter_Snapshots" "Evidence/Mode_Transitions" "Results/"+unique(c.groups)]
 if ~isfolder(f),mkdir(f);end
end
end
