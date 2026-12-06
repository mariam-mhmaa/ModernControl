%% Step 20D/E: revised reward and guarded 5-episode SAC pilot (R2025b)
% Simulation only. Never loads or deploys a hardware model.
% Run from the RL folder, as for previous benchmark scripts.
RL_Environment_Setup;
rootHA=pwd;
sourceHA='Furuta_RL_SAC_HardwareAware';
assert(isfile(fullfile(rootHA,[sourceHA '.slx'])),'Missing updated simulation model.');
[fHA,pHA]=uigetfile('SAC_BC_CriticWarm.mat','Select the successfully warmed BC agent',fullfile(rootHA,'SAC_BC_CriticWarmup_Runs'));
assert(~isequal(fHA,0),'Selection cancelled.');
warmFileHA=fullfile(pHA,fHA);
S_HA=load(warmFileHA,'agentWarm','SACArmBias','Summary','w','actionWeight','deltaWeight');
assert(S_HA.Summary.MaxActorParameterChange==0 && S_HA.Summary.MaxHoldoutActionChange<=1e-7 && S_HA.Summary.HoldoutVoltageRMSE_V<.1);
assert(S_HA.actionWeight==.5 && S_HA.deltaWeight==1,'Warm-up reward mismatch.');
agentCal=S_HA.agentWarm;
agentCal.UseExplorationPolicy=false;
SACArmBias=double(S_HA.SACArmBias(:));
assert(isequal(size(SACArmBias),[5 1]) && abs(SACArmBias(1)+.020334491)<1e-7);
assert(abs(Ts_RL-.005)<1e-12 && MaxStepsPerEpisode==1000 && Vmax_RL==12);
assert(isequal(Q_reward_RL,diag([.5 .1 2 .2])) && P_fail_RL==25 && R_max_RL==1);
assert(abs(theta0_max_RL-pi/6)<1e-10 && abs(theta1_max_RL-pi/9)<1e-10);
obsHA=getObservationInfo(agentCal); actHA=getActionInfo(agentCal);
assert(isscalar(obsHA)&&isequal(obsHA.Dimension,[5 1])&&isscalar(actHA)&&prod(actHA.Dimension)==1);
assert(actHA.LowerLimit==-1 && actHA.UpperLimit==1 && abs(agentCal.AgentOptions.SampleTime-Ts_RL)<1e-12);
D_HA=load(fullfile(rootHA,'Furuta_PP_Hardware_Dataset_V1.mat'),'ObservationRaw','Action','HoldoutMask');
maskHA=logical(reshape(D_HA.HoldoutMask,1,[])); assert(nnz(maskHA)==2000);
OholdHA=double(D_HA.ObservationRaw(:,maskHA))+SACArmBias;
AholdHA=reshape(double(D_HA.Action),1,[]); AholdHA=AholdHA(maskHA);
baseHA=pilotActions(agentCal,OholdHA);
assert(sqrt(mean((12*(baseHA-AholdHA)).^2))<.1 && abs(12*pilotActions(agentCal,SACArmBias))<1e-5);
load_system(sourceHA);
assert(strcmp(get_param(sourceHA,'Dirty'),'off'),'Save simulation model changes first.');
if isfolder(fullfile(rootHA,'Furuta_Pendulum_URDF_Files')), addpath(genpath(fullfile(rootHA,'Furuta_Pendulum_URDF_Files'))); end
stampHA=char(datetime('now','Format','yyyyMMdd_HHmmss_SSS'));
runHA=fullfile(rootHA,'SAC_BC_Pilot_Runs',stampHA); assert(~isfolder(runHA)); mkdir(runHA);
checkpointHA=fullfile(runHA,'Checkpoints'); mkdir(checkpointHA);
mdlHA=['Furuta_BC_Pilot_' stampHA]; modelHA=fullfile(runHA,[mdlHA '.slx']);
copyfile(fullfile(rootHA,[sourceHA '.slx']),modelHA); load_system(modelHA);
blkHA=[mdlHA '/RL Agent']; set_param(blkHA,'Agent','agentCal');
assert(strcmp(get_param([mdlHA '/Constant1'],'Value'),'theta0_max_RL') && strcmp(get_param([mdlHA '/Constant2'],'Value'),'theta1_max_RL'));
% Change reward constants in the COPY only. Literal values make the new reward
% independent of RL_Environment_Setup defaults on subsequent runs.
assert(strcmp(get_param([mdlHA '/Constant4'],'Value'),'w_u_RL') && strcmp(get_param([mdlHA '/Constant5'],'Value'),'w_du_RL'),'Unexpected reward block configuration.');
set_param([mdlHA '/Constant4'],'Value','0.5');
set_param([mdlHA '/Constant5'],'Value','1.0');
mwHA=get_param(mdlHA,'ModelWorkspace'); localX0HA=hasVariable(mwHA,'x0_RL');
assert(~hasVariable(mwHA,'agentCal') && ~hasVariable(mwHA,'SACArmBias'));
plantHA=get_param([mdlHA '/Nonlinear_Furuta_Plant'],'PortHandles'); histHA=get_param([mdlHA '/action_history'],'PortHandles');
finalHA=haSource(plantHA.Inport(1)); assert(haSource(histHA.Inport(1))==finalHA,'Applied action history mismatch.');
set_param(finalHA,'DataLogging','on','DataLoggingNameMode','Custom','DataLoggingName','HA_final_voltage','DataLoggingDecimateData','off','DataLoggingLimitDataPoints','off');
set_param(mdlHA,'SignalLogging','on','SignalLoggingName','logsout','StopTime','5','LoadInitialState','off','FastRestart','off');
assignin('base','x0_RL',zeros(4,1));
assert(getSimulinkBlockHandle([mdlHA '/Nonlinear_Furuta_Plant/Arm_Encoder_Quantizer'])>0 && getSimulinkBlockHandle([mdlHA '/Nonlinear_Furuta_Plant/Pendulum_Encoder_Quantizer'])>0,'Encoder quantizers missing.');
save_system(mdlHA);
envHA=rlSimulinkEnv(mdlHA,blkHA,obsHA,actHA,'UseFastRestart','off');

%% Deterministic preflight: verify observation/reset/PWM contracts, not policy success.
% A failed stabilization episode is valid; a malformed experience is not.
preflightHA=rlSimulationOptions(MaxSteps=1000,SimulationStorageType="memory",UseParallel=false);
X0checkHA=[0 0 0;0 0 0;0 deg2rad(2) -deg2rad(2);0 0 0];
PreflightHA=table();
for jHA=1:size(X0checkHA,2)
    xHA=X0checkHA(:,jHA);
    envHA.ResetFcn=@(in)haReset(in,mdlHA,xHA,localX0HA);
    rng(84,'twister');
    exHA=sim(envHA,agentCal,preflightHA);
    namesHA=fieldnames(exHA.Observation); assert(numel(namesHA)==1);
    oTS=exHA.Observation.(namesHA{1}); tHA=oTS.Time(:);
    rHA=double(exHA.Reward.Data(:)); nHA=numel(rHA);
    assert(nHA>=1 && nHA<=1000 && numel(tHA)==nHA+1,'Unexpected experience length.');
    assert(abs(tHA(1))<1e-8 && all(abs(diff(tHA)-Ts_RL)<1e-8),'Observation time grid mismatch.');
    OHA=haRead(oTS,tHA,5);
    qHA=[2*pi/1500;2*pi/4000];
    thHA=qHA.*round(xHA([1 3])./qHA);
    expectedHA=[thHA(1)/(pi/6);0;thHA(2)/(pi/9);0;0]+SACArmBias;
    assert(max(abs(OHA(:,1)-expectedHA))<1e-5,'Initial policy observation mismatch. Check derivative IC, quantization and bias.');
    LHA=exHA.SimulationInfo(1).logsout;
    VHA=haRead(LHA.getElement('HA_final_voltage').Values,tHA(1:end-1),1);
    DHA=haRead(LHA.getElement('isDone').Values,tHA,1);
    actionNamesHA=fieldnames(exHA.Action); assert(numel(actionNamesHA)==1);
    aHA=haRead(exHA.Action.(actionNamesHA{1}),tHA(1:end-1),1);
    assert(all(isfinite([OHA(:);rHA(:);VHA(:);aHA(:)])),'Nonfinite experience.');
    assert(all(abs(aHA)<=1+1e-6),'Action out of bounds.');
    pwmHA=floor(max(-255,min(255,255*aHA+15*sign(aHA)))+.5);
    assert(max(abs(VHA-pwmHA*12/255))<1e-6,'PWM model mismatch in SAC preflight.');
    assert(max(abs(OHA(5,2:end)-SACArmBias(5)-VHA/12))<1e-5,'Previous applied action mismatch.');
    assert(~any(DHA(1:end-1)) && (DHA(end)||nHA==1000),'Unexpected episode termination.');
    % Reward at t(k+1) uses uncalibrated measured state and applied action k.
    zHA=OHA(:,2:end)-SACArmBias;
    JHA=sum([.5;.1;2;.2].*zHA(1:4,:).^2,1)+.5*zHA(5,:).^2+ ...
        1.0*(zHA(5,:)-(OHA(5,1:end-1)-SACArmBias(5))).^2;
    expectedRHA=1./(1+JHA); expectedRHA(logical(DHA(2:end)))=-25;
    assert(max(abs(rHA(:)-expectedRHA(:)))<1e-5,'Reward timing or formula mismatch.');
    assert(nHA==1000 && ~any(DHA),'Cloned baseline did not survive a preflight case. No training.');
    PreflightHA=[PreflightHA;table(jHA,rad2deg(xHA(3)),tHA(end),sum(rHA), ...
        max(abs(rad2deg((OHA(3,:)-SACArmBias(3))*pi/9))),max(abs(VHA)), ...
        'VariableNames',{'Case','InitialPend_deg','Duration_s','Reward','PeakMeasuredPend_deg','PeakVoltage_V'})]; %#ok<AGROW>
end
disp(PreflightHA); save(fullfile(runHA,'Preflight.mat'),'PreflightHA','X0checkHA','SACArmBias');
fprintf('Preflight passed: %s\n',runHA);
if ~strcmpi(strtrim(input('Start 5-episode SIMULATION fine-tuning? Type YES: ','s')),'YES')
    fprintf('Validation only. No training or hardware deployment.\n'); return;
end


%% Conservative online pilot. Preserve warm replay and optimizer/target states.
optsHA=agentCal.AgentOptions;
optsHA.ResetExperienceBufferBeforeTraining=false;
optsHA.BatchDataRegularizerOptions=[]; % CQL is for offline training
optsHA.ActorOptimizerOptions.LearnRate=1e-6;
for cHA=1:numel(optsHA.CriticOptimizerOptions), optsHA.CriticOptimizerOptions(cHA).LearnRate=1e-4; end
optsHA.EntropyWeightOptions.EntropyWeight=.01; optsHA.EntropyWeightOptions.LearnRate=0;
optsHA.PolicyUpdateFrequency=20;
optsHA.MiniBatchSize=256; optsHA.NumWarmStartSteps=256;
optsHA.LearningFrequency=4; optsHA.NumEpoch=1; optsHA.MaxMiniBatchPerEpoch=1;
optsHA.NumStepsToLookAhead=1; optsHA.DiscountFactor=.9975;
optsHA.InfoToSave=struct('Optimizer',true,'PolicyState',true,'Target',true,'ExperienceBuffer',true);
agentCal.AgentOptions=optsHA;
agentCal.UseExplorationPolicy=true;
envHA.ResetFcn=@(in)haRandomReset(in,mdlHA,localX0HA);
trainOptsHA=rlTrainingOptions(MaxEpisodes=5,MaxStepsPerEpisode=1000,ScoreAveragingWindowLength=5,StopTrainingCriteria="None", ...
    SaveAgentCriteria="EpisodeFrequency",SaveAgentValue=1,SaveAgentDirectory=checkpointHA,UseParallel=false,StopOnError="on",SimulationStorageType="none",Verbose=true,Plots="training-progress");
rng(86,'twister');
save(fullfile(runHA,'InitialConfiguration.mat'),'agentCal','optsHA','trainOptsHA','SACArmBias','warmFileHA','modelHA','-v7.3');
trainingStatsHA=train(agentCal,envHA,trainOptsHA);
agentCal.UseExplorationPolicy=false;
agentPilot=agentCal;
save(fullfile(runHA,'SAC_BC_Pilot_Final.mat'),'agentPilot','trainingStatsHA','SACArmBias','warmFileHA','modelHA','-v7.3');
TrainingSummary=table(trainingStatsHA.EpisodeIndex(:),trainingStatsHA.EpisodeReward(:),trainingStatsHA.EpisodeSteps(:), ...
    'VariableNames',{'Episode','Reward','Steps'});
writetable(TrainingSummary,fullfile(runHA,'TrainingSummary.csv'));
%% Screen each saved checkpoint on the same held-out hardware observations.
% Replay is a screening test, not a closed-loop safety certificate.
ReplaySummary=table();
for epHA=1:height(TrainingSummary)
    fileHA=fullfile(checkpointHA,sprintf('Agent%d.mat',TrainingSummary.Episode(epHA)));
    assert(isfile(fileHA),'Expected checkpoint missing: %s',fileHA);
    C_HA=load(fileHA,'saved_agent');
    candHA=C_HA.saved_agent; candHA.UseExplorationPolicy=false;
    a=pilotActions(candHA,OholdHA); v=12*a;
    rmse=sqrt(mean((v-12*AholdHA).^2)); rmsV=sqrt(mean(v.^2)); drift=max(abs(v-12*baseHA));
    origin=12*pilotActions(candHA,SACArmBias);
    pwm=floor(max(-255,min(255,255*a+15*sign(a)))+.5); sat=100*mean(abs(pwm)==255);
    pass=rmse<=.1 && rmsV<=3 && drift<=.25 && abs(origin)<=.05 && sat==0;
    ReplaySummary=[ReplaySummary;table(TrainingSummary.Episode(epHA),rmse,rmsV,drift,origin,sat,pass, ...
        'VariableNames',{'Episode','HoldoutRMSE_V','RequestedRMS_V','MaxChangeFromBC_V','Origin_V','EstimatedSat_pct','ReplayGate'})]; %#ok<AGROW>
end
disp(TrainingSummary); disp(ReplaySummary);
writetable(ReplaySummary,fullfile(runHA,'ReplaySummary.csv'));
fprintf('Results: %s\nReplay screening only. NOT approved for hardware deployment.\n',runHA);

function p=haSource(inPort)
    l=get_param(inPort,'Line'); assert(l>0,'Disconnected input.');
    p=get_param(l,'SrcPortHandle'); assert(isscalar(p)&&p>0,'Cannot resolve source.');
end
function in=haReset(in,mdl,x,localX0)
    assignin('base','x0_RL',x);
    in=in.setVariable('x0_RL',x);
    if localX0, in=in.setVariable('x0_RL',x,'Workspace',mdl); end
end
function in=haRandomReset(in,mdl,localX0)
    x=[deg2rad(4*rand-2);0;deg2rad(4*rand-2);0];
    in=haReset(in,mdl,x,localX0);
end
function X=haRead(ts,t,n)
    X=zeros(n,numel(t));
    for j=1:numel(t)
        idx=find(abs(ts.Time(:)-t(j))<=1e-8,1,'last');
        assert(~isempty(idx),'Missing sample at %.9f s.',t(j));
        v=double(getdatasamples(ts,idx)); assert(numel(v)==n,'Unexpected signal width.');
        X(:,j)=v(:);
    end
end

function a=pilotActions(agent,O)
    P=getGreedyPolicy(agent); a=zeros(1,size(O,2));
    for i=1:size(O,2), y=getAction(P,{O(:,i)}); a(i)=double(y{1}); end
    assert(all(isfinite(a)) && all(abs(a)<=1+1e-6));
end
