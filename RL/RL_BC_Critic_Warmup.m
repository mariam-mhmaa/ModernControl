function [Summary,runDir] = RL_BC_Critic_Warmup
% R2025b: offline critic initialization from already saved BC simulations.
% No physical experiments, no model edits, no actor learning intended.
root=fileparts(mfilename('fullpath'));
[f,p]=uigetfile('BC_ClosedLoop_Results.mat','Select completed BC benchmark results',root);
assert(~isequal(f,0),'Selection cancelled.'); benchFile=fullfile(p,f);
B=load(benchFile,'Trajectories','CaseResults','bcFile','bias');
assert(isequal(size(B.Trajectories),[13 2]),'Expected 13 BC and PP trajectories.');
ck=B.bcFile;
if ~isfile(ck)
    [f,p]=uigetfile('SAC_BC_Initial.mat','Select the SAME initial BC checkpoint used in benchmark',root);
    assert(~isequal(f,0),'Selection cancelled.'); ck=fullfile(p,f);
end
S=load(ck,'agentBC','SACArmBias','w'); agentWarm=S.agentBC;
SACArmBias=double(S.SACArmBias(:)); w=double(S.w(:).');
assert(isequal(size(SACArmBias),[5 1]) && max(abs(SACArmBias-B.bias(:)))<1e-10 && numel(w)==5);
assert(abs(agentWarm.AgentOptions.SampleTime-.005)<1e-12);
agentWarm.UseExplorationPolicy=false;
P=getGreedyPolicy(agentWarm);
% Use eight simulated BC trajectories, excluding two hardware-start holdouts
% (003 and 008) and all three sanity starts. Do not mix physical transitions
% into the simulation critic's initial dynamics model.
trainTrials=[1 2 4 5 6 7 9 10]; holdoutTrials=[3 8];
scales=[pi/6;5;pi/9;5]; stateWeights=[.5;.1;2;.2]; actionWeight=.5; deltaWeight=1;
proto=struct('Observation',{{zeros(5,1)}},'Action',{{0}},'Reward',0,'NextObservation',{{zeros(5,1)}},'IsDone',0);
E=repmat(proto,8000,1); n=0; oldR=zeros(1,8000); newR=oldR;
for trial=trainTrials
    tr=B.Trajectories{trial+3,1};
    X=double(tr.State); A=reshape(double(tr.Action),1,[]); V=reshape(double(tr.AppliedV),1,[]);
    assert(isequal(size(X),[4 1001]) && numel(A)==1000 && numel(V)==1000 && ~any(tr.Done(:)));
    assert(numel(tr.Time)==1001 && all(abs(diff(tr.Time(:))-.005)<1e-8));
    Z=[X./scales;0 V/12]; O=Z+SACArmBias;
    assert(all(isfinite([O; [A 0]]),'all') && all(abs(A)<=1+1e-7));
    assert(max(abs(A-tanh(w*Z(:,1:1000))))<1e-5,'Trajectory does not match selected BC checkpoint.');
    assert(max(abs(V-12/255*floor(max(-255,min(255,255*A+15*sign(A)))+.5)))<1e-6,'PWM mismatch.');
    stateCost=sum(stateWeights.*Z(1:4,2:end).^2,1);
    a=Z(5,2:end); da=diff(Z(5,:));
    r=1./(1+stateCost+actionWeight*a.^2+deltaWeight*da.^2);
    rOld=1./(1+stateCost+.1*a.^2+.1*da.^2);
    for j=1:1000
        n=n+1; E(n).Observation={O(:,j)}; E(n).Action={A(j)};
        E(n).Reward=r(j); E(n).NextObservation={O(:,j+1)};
        E(n).IsDone=2*double(j==1000); % time-limit truncation, not physical failure
        oldR(n)=rOld(j); newR(n)=r(j);
    end
end
assert(n==8000 && nnz([E.IsDone]==2)==8);
% Independent held-out physical replay (not used for critic optimization).
D=load(fullfile(root,'Furuta_PP_Hardware_Dataset_V1.mat'),'ObservationRaw','Action','HoldoutMask');
H=logical(reshape(D.HoldoutMask,1,[])); assert(nnz(H)==2000);
Ohold=double(D.ObservationRaw(:,H))+SACArmBias; Ahold=reshape(double(D.Action),1,[]); Ahold=Ahold(H);
base=actions(P,Ohold); assert(sqrt(mean((12*(base-Ahold)).^2))<.1,'Initial clone replay gate failed.');
actorBefore=parameters(getActor(agentWarm)); C=getCritic(agentWarm); assert(numel(C)==2);
cBefore={parameters(C(1)),parameters(C(2))};
opts=agentWarm.AgentOptions; opts.PolicyUpdateFrequency=1000000;
opts.NumEpoch=1; opts.MaxMiniBatchPerEpoch=1; opts.MiniBatchSize=256;
opts.NumStepsToLookAhead=1; opts.ResetExperienceBufferBeforeTraining=false;
for k=1:2, opts.CriticOptimizerOptions(k).LearnRate=1e-4; end
% Fixed modest entropy weight for this pilot; no entropy tuning.
opts.EntropyWeightOptions.EntropyWeight=.01; opts.EntropyWeightOptions.LearnRate=0;
opts.BatchDataRegularizerOptions=rlConservativeQLearningOptions(MinQValueWeight=.5);
% Preserve target networks, optimizer state and replay for subsequent training.
info=opts.InfoToSave; info.Optimizer=true; info.Target=true; info.ExperienceBuffer=true; opts.InfoToSave=info;
agentWarm.AgentOptions=opts;
reset(agentWarm.ExperienceBuffer); validateExperience(agentWarm.ExperienceBuffer,E); append(agentWarm.ExperienceBuffer,E);
rng(74,'twister');
tfdOpts=rlTrainingFromDataOptions(MaxEpochs=1,NumStepsPerEpoch=500,Verbose=true,Plots="training-progress");
fprintf('Training critics on %d simulated transitions. Mean old/new reward %.8f / %.8f\n',n,mean(oldR),mean(newR));
trainingStatsWarm=trainFromData(agentWarm,tfdOpts);
agentWarm.UseExplorationPolicy=false;
actorAfter=parameters(getActor(agentWarm)); C=getCritic(agentWarm);
actorDelta=maxDelta(actorBefore,actorAfter); c1=maxDelta(cBefore{1},parameters(C(1))); c2=maxDelta(cBefore{2},parameters(C(2)));
post=actions(getGreedyPolicy(agentWarm),Ohold); replayDelta=max(abs(post-base));
origin=12*actions(getGreedyPolicy(agentWarm),SACArmBias);
Summary=table(n,nnz(H),mean(oldR),mean(newR),actorDelta,c1,c2,replayDelta,sqrt(mean((12*(post-Ahold)).^2)),origin,...
    'VariableNames',{'SimTrainingTransitions','PhysicalHoldoutSamples','MeanOldReward','MeanRevisedReward','MaxActorParameterChange','MaxCritic1ParameterChange','MaxCritic2ParameterChange','MaxHoldoutActionChange','HoldoutVoltageRMSE_V','OriginRequested_V'});
disp(Summary);
assert(actorDelta==0 && replayDelta<=1e-7,'Actor changed during warm-up. Reject this run.');
assert(isfinite(c1)&&isfinite(c2)&&c1>0&&c2>0,'Critics did not both update.');
assert(Summary.HoldoutVoltageRMSE_V<.1 && abs(origin)<1e-5,'Replay gate failed.');
runDir=fullfile(root,'SAC_BC_CriticWarmup_Runs',char(datetime('now','Format','yyyyMMdd_HHmmss_SSS')));
assert(~isfolder(runDir)); mkdir(runDir);
writetable(Summary,fullfile(runDir,'Summary.csv'));
% Keep actor update frequency large until the subsequent supervised setup
% deliberately configures policy updates. Do not train online with old reward.
save(fullfile(runDir,'SAC_BC_CriticWarm.mat'),'agentWarm','SACArmBias','w','Summary','trainingStatsWarm','opts','tfdOpts','stateWeights','actionWeight','deltaWeight','trainTrials','holdoutTrials','benchFile','ck','-v7.3');
fprintf('Saved: %s\nActor preservation gate passed. Critics are initialized, not validated for policy improvement.\nNOT approved for hardware deployment.\n',runDir);
end
function p=parameters(obj)
p=getLearnableParameters(obj);
for k=1:numel(p)
    x=p{k}; if isa(x,'dlarray'), x=extractdata(x); end
    p{k}=double(gather(x)); assert(all(isfinite(p{k}(:))),'Nonfinite learnables.');
end
end
function d=maxDelta(a,b)
assert(numel(a)==numel(b)); d=0;
for k=1:numel(a), assert(isequal(size(a{k}),size(b{k}))); d=max(d,max(abs(a{k}(:)-b{k}(:)))); end
end
function a=actions(P,O)
a=zeros(1,size(O,2));
for k=1:size(O,2), y=getAction(P,{O(:,k)}); a(k)=double(y{1}); end
assert(all(isfinite(a))&&all(abs(a)<=1+1e-6));
end
