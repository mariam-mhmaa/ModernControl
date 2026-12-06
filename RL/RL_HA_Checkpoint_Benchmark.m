%% Step 17: deterministic checkpoint comparison on the hardware-aware plant.
% Run from RL project directory; no learning, policy export or deployment.
RL_Environment_Setup; % May clear workspace, so run before loading agents.
root17 = pwd;
assert(isfile(fullfile(root17,'Furuta_SAC_V1_Episode225.mat')));
assert(isfile(fullfile(root17,'RL_Classical_Benchmark_01.mat')));
checkpointDir17 = uigetdir(fullfile(root17,'SAC_HardwareAware_Runs'), ...
    'Select the Checkpoints folder containing Agent10.mat through Agent50.mat');
assert(~isequal(checkpointDir17,0),'Checkpoint folder selection cancelled.');
[HASelectionSummary,HACaseResults,HACheckpointFolder] = runHASelection(root17,checkpointDir17);
disp(HASelectionSummary);
fprintf('Results: %s\nNo policy exported or approved for hardware deployment.\n',HACheckpointFolder);

function [Summary,CaseResults,outDir] = runHASelection(root,checkpointDir)
episodes=[0 10 20 30 40 50];
labels=["Original ep225" "HA ep10" "HA ep20" "HA ep30" "HA ep40" "HA ep50"];
baseFile=fullfile(root,'Furuta_SAC_V1_Episode225.mat');
S=load(baseFile,'agentBest'); agents=cell(1,6); agents{1}=S.agentBest;
files=strings(1,6); files(1)=string(baseFile);
EvalReward=nan(5,1); TrainingReward=nan(5,1); TrainingSteps=nan(5,1); AverageReward=nan(5,1);
for c=2:6
    files(c)=string(fullfile(checkpointDir,sprintf('Agent%d.mat',episodes(c))));
    assert(isfile(files(c)),'Missing %s',files(c));
    C=load(files(c),'saved_agent','savedAgentResult');
    assert(isfield(C,'saved_agent') && isscalar(C.saved_agent),'Unexpected saved agent format.');
    agents{c}=C.saved_agent;
    if isfield(C,'savedAgentResult')
        R=C.savedAgentResult;
        ix=find(R.EpisodeIndex(:)==episodes(c),1,'last');
        if ~isempty(ix)
            TrainingReward(c-1)=R.EpisodeReward(ix); TrainingSteps(c-1)=R.EpisodeSteps(ix);
            AverageReward(c-1)=R.AverageReward(ix);
            if isprop(R,'EvaluationStatistic') && isnumeric(R.EvaluationStatistic) && numel(R.EvaluationStatistic)>=ix
                EvalReward(c-1)=R.EvaluationStatistic(ix);
            end
        end
    end
end
CheckpointStats=table(episodes(2:end).',TrainingReward,TrainingSteps,AverageReward,EvalReward, ...
    'VariableNames',{'Episode','TrainingReward','TrainingSteps','AverageReward','EvaluationReward'});
disp(CheckpointStats);
for c=1:6
    assert(isa(agents{c},'rl.agent.rlSACAgent') || endsWith(class(agents{c}),'rlSACAgent'));
    agents{c}.UseExplorationPolicy=false;
    assert(abs(agents{c}.AgentOptions.SampleTime-.005)<1e-12);
    ob=getObservationInfo(agents{c}); ac=getActionInfo(agents{c});
    assert(isscalar(ob)&&isequal(ob.Dimension,[5 1])&&isscalar(ac)&&prod(ac.Dimension)==1);
    assert(ac.LowerLimit==-1&&ac.UpperLimit==1);
end
P=getGreedyPolicy(agents{1});
Vfun=@(d)12*double(cell2mat(getAction(P,{[d/30;0;0;0;0]})));
bias=[fzero(Vfun,[-1 0])/30;0;0;0;0];
assert(abs(bias(1)+.020334491)<1e-7,'Baseline bias mismatch.');
runDir=fileparts(checkpointDir);
preflightFile=fullfile(runDir,'Preflight.mat');
if isfile(preflightFile)
    F=load(preflightFile,'SACArmBias');
    assert(max(abs(F.SACArmBias(:)-bias))<1e-7,'Training calibration mismatch.');
end
B=load(fullfile(root,'RL_Classical_Benchmark_01.mat'),'X0_bench');
assert(isequal(size(B.X0_bench),[4 20])&&all(abs(B.X0_bench([2 4],:))<1e-10,'all'), ...
    'Expected 20 stationary archived initial conditions.');
X0=[zeros(4,1) B.X0_bench];
if isfolder(fullfile(root,'Furuta_Pendulum_URDF_Files'))
    addpath(genpath(fullfile(root,'Furuta_Pendulum_URDF_Files')));
end
% Prefer the exact frozen copy used by training, not a subsequently edited model.
frozen=dir(fullfile(runDir,'Furuta_SAC_HA_*.slx'));
if numel(frozen)==1
    source=fullfile(frozen.folder,frozen.name);
else
    source=fullfile(root,'Furuta_RL_SAC_HardwareAware.slx');
    warning('Exact training snapshot not uniquely found. Using saved hardware-aware source model: %s',source);
end
assert(isfile(source),'Missing hardware-aware model.');
stamp=char(datetime('now','Format','yyyyMMdd_HHmmss_SSS'));
outDir=fullfile(root,['HA_Checkpoint_Benchmark_' stamp]); mkdir(outDir);
writetable(CheckpointStats,fullfile(outDir,'CheckpointStats.csv'));
mdl=['HA_Check_' stamp]; target=fullfile(outDir,[mdl '.slx']);
copyfile(source,target); load_system(target);
blk=[mdl '/RL Agent']; set_param(blk,'Agent','agentCal');
mw=get_param(mdl,'ModelWorkspace'); localX0=hasVariable(mw,'x0_RL');
assert(~hasVariable(mw,'agentCal')&&~hasVariable(mw,'SACArmBias'),'Model workspace shadows agent or bias.');
assert(strcmp(get_param([mdl '/Constant1'],'Value'),'theta0_max_RL')&& ...
    strcmp(get_param([mdl '/Constant2'],'Value'),'theta1_max_RL'),'Termination configuration changed.');
assert(abs(evalin('base','theta0_max_RL')-pi/6)<1e-10 && abs(evalin('base','theta1_max_RL')-pi/9)<1e-10);
plant=get_param([mdl '/Nonlinear_Furuta_Plant'],'PortHandles');
history=get_param([mdl '/action_history'],'PortHandles');
p=sourcePort(plant.Inport(1)); assert(p==sourcePort(history.Inport(1)),'Action history is not fed by final motor voltage.');
set_param(p,'DataLogging','on','DataLoggingNameMode','Custom','DataLoggingName','HA_final_voltage', ...
    'DataLoggingDecimateData','off','DataLoggingLimitDataPoints','off');
set_param(mdl,'SignalLogging','on','SignalLoggingName','logsout','StopTime','5', ...
    'LoadInitialState','off','FastRestart','off');
assignin('base','SACArmBias',bias); assignin('base','agentCal',agents{1});
assignin('base','x0_RL',zeros(4,1));
save_system(mdl);
opts=rlSimulationOptions(MaxSteps=1000,SimulationStorageType="memory",UseParallel=false);
CaseResults=table(); Trajectories=cell(21,6); OriginVoltage=nan(6,1);
for c=1:6
    a=agents{c}; P=getGreedyPolicy(a); OriginVoltage(c)=12*double(cell2mat(getAction(P,{bias})));
    assignin('base','agentCal',a);
    env=rlSimulinkEnv(mdl,blk,getObservationInfo(a),getActionInfo(a),'UseFastRestart','off');
    for k=1:21
        x=X0(:,k); env.ResetFcn=@(in)resetHA(in,mdl,x,localX0);
        fprintf('Controller %d/6 | %s | case %02d/20\n',c,char(labels(c)),k-1);
        rng(54,'twister'); ex=sim(env,a,opts);
        r=double(ex.Reward.Data(:)); N=numel(r); fn=fieldnames(ex.Observation); assert(numel(fn)==1);
        obsTS=ex.Observation.(fn{1}); t=obsTS.Time(:);
        assert(N>=1&&N<=1000&&numel(t)==N+1&&abs(t(1))<1e-8&&all(abs(diff(t)-.005)<1e-8),'Invalid time grid.');
        O=readHA(obsTS,t,5); Z=O-bias;
        q=[2*pi/1500;2*pi/4000]; th=q.*round(x([1 3])./q);
        expected=[th(1)/(pi/6);0;th(2)/(pi/9);0;0]+bias;
        assert(max(abs(O(:,1)-expected))<1e-5,'Initial measured observation mismatch.');
        L=ex.SimulationInfo(1).logsout;
        V=readHA(L.getElement('HA_final_voltage').Values,t(1:N),1);
        D=logical(readHA(L.getElement('isDone').Values,t,1));
        fn=fieldnames(ex.Action); assert(numel(fn)==1); A=readHA(ex.Action.(fn{1}),t(1:N),1);
        assert(all(isfinite([O(:);V(:);A(:);r(:)])) && all(abs(A)<=1+1e-6));
        expectedPWM=floor(max(-255,min(255,255*A+15*sign(A)))+.5);
        assert(max(abs(V-expectedPWM*12/255))<1e-6,'PWM mismatch.');
        assert(max(abs(Z(5,2:end)-V/12))<1e-5,'Applied history mismatch.');
        assert(~any(D(1:end-1))&&(D(end)||N==1000),'Unexpected terminal flag.');
        J=sum([.5;.1;2;.2].*Z(1:4,2:end).^2,1)+.1*Z(5,2:end).^2+.1*diff(Z(5,:)).^2;
        expectedR=1./(1+J); expectedR(D(2:end))=-25;
        assert(max(abs(r(:)-expectedR(:)))<1e-5,'Reward mismatch.');
        X=Z(1:4,:).*[pi/6;5;pi/9;5]; % measured states, not ideal mechanical states
        pend=rad2deg(X(3,:)); arm=rad2deg(X(1,:));
        survived=N==1000 && ~any(D); tail=t>=t(end)-.5-1e-8;
        stable=survived && all(abs(pend(tail))<=.2) && all(abs(X(4,tail))<=.1);
        row=table(labels(c),episodes(c),k-1,N,t(end),survived,stable, ...
            sqrt(mean(pend.^2)),max(abs(pend)),sqrt(mean(pend(tail).^2)),max(abs(arm)), ...
            sqrt(mean(V.^2)),sqrt(mean(diff([0 V]).^2)),100*mean(abs(expectedPWM)==255),sum(r), ...
            'VariableNames',{'Controller','FineTuneEpisode','Case','Transitions','Duration_s','Survived', ...
            'StrictMeasuredPendStable','RMSMeasuredPend_deg','PeakMeasuredPend_deg','TailRMSMeasuredPend_deg', ...
            'PeakMeasuredArm_deg','RMSVoltage_V','RMSDeltaVoltage_V','Saturation_pct','Reward'});
        if isempty(CaseResults), CaseResults=row; else, CaseResults=[CaseResults;row]; end %#ok<AGROW>
        Trajectories{k,c}=struct('Time',t,'MeasuredState',X,'Observation',O,'Action',A,'Voltage',V,'Reward',r,'IsDone',D);
        save(fullfile(outDir,'PartialResults.mat'),'CaseResults','Trajectories','CheckpointStats','X0','bias','source','files','-v7.3');
    end
end
Summary=table();
archive=CaseResults(CaseResults.Case>0,:);
common=true(20,1);
for c=1:6
    ac=archive(archive.Controller==labels(c),:); common=common & ac.Survived;
end
for c=1:6
    ac=archive(archive.Controller==labels(c),:); paired=ac(common,:);
    row=table(labels(c),episodes(c),100*mean(ac.Survived),mean(ac.Duration_s), ...
        100*mean(ac.StrictMeasuredPendStable),sum(common),mean(paired.RMSMeasuredPend_deg), ...
        mean(paired.TailRMSMeasuredPend_deg),mean(ac.PeakMeasuredPend_deg),mean(ac.PeakMeasuredArm_deg), ...
        mean(paired.RMSVoltage_V),mean(paired.RMSDeltaVoltage_V),mean(ac.Saturation_pct),mean(ac.Reward),OriginVoltage(c), ...
        'VariableNames',{'Controller','FineTuneEpisode','Survival_pct','MeanDuration_s','StrictMeasuredPendStable_pct', ...
        'CommonSurvivingCases','PairedRMSMeasuredPend_deg','PairedTailRMSMeasuredPend_deg','MeanPeakMeasuredPend_deg', ...
        'MeanPeakMeasuredArm_deg','PairedRMSVoltage_V','PairedRMSDeltaVoltage_V','MeanSaturation_pct','MeanReward','OriginRequestedVoltage_V'});
    if isempty(Summary), Summary=row; else, Summary=[Summary;row]; end %#ok<AGROW>
end
EquilibriumResults=CaseResults(CaseResults.Case==0,:);
writetable(Summary,fullfile(outDir,'Summary.csv')); writetable(CaseResults,fullfile(outDir,'CaseResults.csv'));
writetable(EquilibriumResults,fullfile(outDir,'EquilibriumResults.csv'));
save(fullfile(outDir,'HA_Checkpoint_Benchmark.mat'),'Summary','CaseResults','EquilibriumResults','Trajectories', ...
    'CheckpointStats','X0','bias','source','files','-v7.3');
disp(EquilibriumResults);
end
function p=sourcePort(inport)
l=get_param(inport,'Line'); assert(l>0); p=get_param(l,'SrcPortHandle'); assert(isscalar(p)&&p>0);
end
function in=resetHA(in,mdl,x,localX0)
assignin('base','x0_RL',x); in=in.setVariable('x0_RL',x);
if localX0, in=in.setVariable('x0_RL',x,'Workspace',mdl); end
end
function X=readHA(ts,t,n)
X=zeros(n,numel(t));
for j=1:numel(t)
    ix=find(abs(ts.Time(:)-t(j))<=1e-8,1,'last'); assert(~isempty(ix),'Missing sample at %.9f s.',t(j));
    v=double(getdatasamples(ts,ix)); assert(numel(v)==n); X(:,j)=v(:);
end
end
