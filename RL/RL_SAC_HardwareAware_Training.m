%% Step 16: online SIMULATION fine-tuning of SAC on the hardware-aware plant
% Run in the RL project folder. No ESP32 communication or deployment.
% A separate model copy is used; source model and checkpoint are not overwritten.
RL_Environment_Setup; % May clear workspace; load the checkpoint AFTER this.
rootHA = pwd;
sourceHA = 'Furuta_RL_SAC_HardwareAware';
assert(isfile(fullfile(rootHA,[sourceHA '.slx'])), 'Save the updated hardware-aware model in this folder.');
assert(isfile(fullfile(rootHA,'Furuta_SAC_V1_Episode225.mat')), 'Missing original SAC checkpoint.');
load_system(sourceHA);
assert(strcmp(get_param(sourceHA,'Dirty'),'off'),'Save the latest model edits first.');
assert(abs(Ts_RL-.005)<1e-12 && MaxStepsPerEpisode==1000 && Vmax_RL==12);
assert(isequal(Q_reward_RL,diag([.5 .1 2 .2])) && abs(w_u_RL-.1)<1e-12 && ...
    abs(w_du_RL-.1)<1e-12 && P_fail_RL==25 && R_max_RL==1,'Original reward configuration changed.');
assert(abs(theta0_max_RL-pi/6)<1e-10 && abs(theta1_max_RL-pi/9)<1e-10, ...
    'Pilot retains original simulation termination thresholds.');
if isfolder(fullfile(rootHA,'Furuta_Pendulum_URDF_Files'))
    addpath(genpath(fullfile(rootHA,'Furuta_Pendulum_URDF_Files')));
end
S_HA=load(fullfile(rootHA,'Furuta_SAC_V1_Episode225.mat'),'agentBest');
agentCal=S_HA.agentBest;
agentCal.UseExplorationPolicy=false;
obsHA=getObservationInfo(agentCal); actHA=getActionInfo(agentCal);
assert(isscalar(obsHA)&&isequal(obsHA.Dimension,[5 1])&&isscalar(actHA)&&prod(actHA.Dimension)==1);
assert(actHA.LowerLimit==-1 && actHA.UpperLimit==1 && abs(agentCal.AgentOptions.SampleTime-Ts_RL)<1e-12);
P_HA=getGreedyPolicy(agentCal);
voltageHA=@(d)12*double(cell2mat(getAction(P_HA,{[d/30;0;0;0;0]})));
eqHA=fzero(voltageHA,[-1 0]);
assert(abs(eqHA+.61003)<.01,'Unexpected baseline equilibrium.');
SACArmBias=[eqHA/30;0;0;0;0];

%% Create a new, self-contained training run (geometry remains externally referenced).
stampHA=char(datetime('now','Format','yyyyMMdd_HHmmss_SSS'));
runHA=fullfile(rootHA,'SAC_HardwareAware_Runs',['Pilot_' stampHA]);
assert(~isfolder(runHA),'Run folder collision.'); mkdir(runHA);
checkpointHA=fullfile(runHA,'Checkpoints'); mkdir(checkpointHA);
mdlHA=['Furuta_SAC_HA_' stampHA];
modelHA=fullfile(runHA,[mdlHA '.slx']);
copyfile(fullfile(rootHA,[sourceHA '.slx']),modelHA);
load_system(modelHA);
blkHA=[mdlHA '/RL Agent']; set_param(blkHA,'Agent','agentCal');
assert(strcmp(get_param([mdlHA '/Constant1'],'Value'),'theta0_max_RL') && ...
    strcmp(get_param([mdlHA '/Constant2'],'Value'),'theta1_max_RL'), ...
    'Termination limit wiring changed. Inspect the model before training.');
mwHA=get_param(mdlHA,'ModelWorkspace'); localX0HA=hasVariable(mwHA,'x0_RL');
assert(~hasVariable(mwHA,'agentCal') && ~hasVariable(mwHA,'SACArmBias'), ...
    'Agent or calibration is shadowed by model workspace. Resolve before training.');
% Reuse the final voltage connection checked in the PP validation script.
plantHA=get_param([mdlHA '/Nonlinear_Furuta_Plant'],'PortHandles');
histHA=get_param([mdlHA '/action_history'],'PortHandles');
finalHA=haSource(plantHA.Inport(1));
assert(haSource(histHA.Inport(1))==finalHA,'Applied action history is not fed from final motor voltage.');
set_param(finalHA,'DataLogging','on','DataLoggingNameMode','Custom', ...
    'DataLoggingName','HA_final_voltage','DataLoggingDecimateData','off','DataLoggingLimitDataPoints','off');
set_param(mdlHA,'SignalLogging','on','SignalLoggingName','logsout', ...
    'StopTime','5','LoadInitialState','off','FastRestart','off');
assignin('base','x0_RL',zeros(4,1));
% Check edited encoder subsystem exists before running any learning.
assert(getSimulinkBlockHandle([mdlHA '/Nonlinear_Furuta_Plant/Arm_Encoder_Quantizer'])>0 && ...
    getSimulinkBlockHandle([mdlHA '/Nonlinear_Furuta_Plant/Pendulum_Encoder_Quantizer'])>0, ...
    'Expected encoder quantizers from RL_HardwareAware_Encoder_Fix not found.');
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
    JHA=sum([.5;.1;2;.2].*zHA(1:4,:).^2,1)+.1*zHA(5,:).^2+ ...
        .1*(zHA(5,:)-(OHA(5,1:end-1)-SACArmBias(5))).^2;
    expectedRHA=1./(1+JHA); expectedRHA(logical(DHA(2:end)))=-25;
    assert(max(abs(rHA(:)-expectedRHA(:)))<1e-5,'Reward timing or formula mismatch.');
    PreflightHA=[PreflightHA;table(jHA,rad2deg(xHA(3)),tHA(end),sum(rHA), ...
        max(abs(rad2deg((OHA(3,:)-SACArmBias(3))*pi/9))),max(abs(VHA)), ...
        'VariableNames',{'Case','InitialPend_deg','Duration_s','Reward','PeakMeasuredPend_deg','PeakVoltage_V'})]; %#ok<AGROW>
end
disp(PreflightHA); save(fullfile(runHA,'Preflight.mat'),'PreflightHA','X0checkHA','SACArmBias','eqHA');
fprintf('Preflight passed: %s\n',runHA);
if ~strcmpi(strtrim(input('Start 50-episode SIMULATION fine-tuning? Type YES: ','s')),'YES')
    fprintf('Validation only. No training or hardware deployment.\n'); return;
end

%% Fine-tune a fresh replay buffer with the original pretrained networks.
optsHA=agentCal.AgentOptions;
optsHA.ResetExperienceBufferBeforeTraining=true;
optsHA.BatchDataRegularizerOptions=[];
optsHA.ActorOptimizerOptions.LearnRate=3e-5;
for cHA=1:numel(optsHA.CriticOptimizerOptions)
    optsHA.CriticOptimizerOptions(cHA).LearnRate=1e-4;
end
optsHA.EntropyWeightOptions.LearnRate=1e-4;
optsHA.ExperienceBufferLength=100000;
optsHA.MiniBatchSize=256; optsHA.NumWarmStartSteps=2048;
optsHA.LearningFrequency=4; optsHA.NumEpoch=1; optsHA.MaxMiniBatchPerEpoch=4;
optsHA.NumStepsToLookAhead=1; optsHA.DiscountFactor=.9975;
optsHA.InfoToSave=struct('Optimizer',true,'PolicyState',true,'Target',true,'ExperienceBuffer',true);
agentCal.AgentOptions=optsHA;
agentCal.UseExplorationPolicy=true;
envHA.ResetFcn=@(in)haRandomReset(in,mdlHA,localX0HA);
trainOptsHA=rlTrainingOptions(MaxEpisodes=50,MaxStepsPerEpisode=1000, ...
    ScoreAveragingWindowLength=10,StopTrainingCriteria="None", ...
    SaveAgentCriteria="EpisodeFrequency",SaveAgentValue=10,SaveAgentDirectory=checkpointHA, ...
    UseParallel=false,StopOnError="on",SimulationStorageType="none",Verbose=true,Plots="training-progress");
evalHA=rlEvaluator(EvaluationFrequency=10,NumEpisodes=10,MaxStepsPerEpisode=1000, ...
    RandomSeeds=101:110,EvaluationStatisticType="MeanEpisodeReward",UseExplorationPolicy=false);
trainingSeedHA=85; rng(trainingSeedHA,'twister');
save(fullfile(runHA,'InitialConfiguration.mat'),'agentCal','optsHA','trainOptsHA','evalHA', ...
    'SACArmBias','trainingSeedHA','sourceHA','modelHA','-v7.3');
trainingTimerHA=tic;
trainingStatsHA=train(agentCal,envHA,trainOptsHA,Evaluator=evalHA);
TrainingWallTime_s=toc(trainingTimerHA);
agentCal.UseExplorationPolicy=false;
agentCal.AgentOptions.ResetExperienceBufferBeforeTraining=false;
agentHardwareAware=agentCal;
save(fullfile(runHA,'SAC_HardwareAware_Pilot_Final.mat'),'agentHardwareAware','trainingStatsHA', ...
    'SACArmBias','optsHA','trainOptsHA','evalHA','TrainingWallTime_s','-v7.3');
TrainingSummaryHA=table(trainingStatsHA.EpisodeIndex(:),trainingStatsHA.EpisodeReward(:), ...
    trainingStatsHA.EpisodeSteps(:),trainingStatsHA.AverageReward(:), ...
    'VariableNames',{'Episode','Reward','Steps','AverageReward'});
if isprop(trainingStatsHA,'EvaluationStatistic')
    eHA=trainingStatsHA.EvaluationStatistic;
elseif isprop(trainingStatsHA,'EvaluationStatistics')
    eHA=trainingStatsHA.EvaluationStatistics;
else
    eHA=[];
end
if isnumeric(eHA)&&numel(eHA)==height(TrainingSummaryHA)
    TrainingSummaryHA.EvaluationReward=eHA(:);
    maskHA=mod(TrainingSummaryHA.Episode,10)==0 & isfinite(eHA(:));
    disp(TrainingSummaryHA(maskHA,:));
end
writetable(TrainingSummaryHA,fullfile(runHA,'TrainingSummary.csv'));
fprintf('Results: %s\nNOT approved for hardware deployment.\n',runHA);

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
    x=[deg2rad(10*rand-5);0;deg2rad(10*rand-5);0];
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
