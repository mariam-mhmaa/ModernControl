function [Summary,agentCandidate] = RL_PP_Offline_Finetune(doTrain)
% R2025b pilot. No hardware communication or deployment.
% false (default): validate replay data and report baseline held-out actions.
% true: one conservative offline SAC pilot, starting from episode 225.
if nargin==0, doTrain=false; end
assert(islogical(doTrain)&&isscalar(doTrain),'Pass true or false.');
root=fileparts(mfilename('fullpath'));
D=load(fullfile(root,'Furuta_PP_Hardware_Dataset_V1.mat'));
checkpoint=fullfile(root,'Furuta_SAC_V1_Episode225.mat');
assert(isfile(checkpoint),'Place the original checkpoint beside this script.');
S=load(checkpoint,'agentBest');
agentCandidate=S.agentBest; agentCandidate.UseExplorationPolicy=false;
assert(abs(agentCandidate.AgentOptions.SampleTime-D.Ts)<1e-12,'Sample time mismatch.');
obs=getObservationInfo(agentCandidate); act=getActionInfo(agentCandidate);
assert(isscalar(obs)&&isequal(obs.Dimension,[5 1])&&isscalar(act)&&prod(act.Dimension)==1,'Unexpected agent interface.');
assert(act.LowerLimit==-1 && act.UpperLimit==1,'Unexpected action bounds.');
P=getGreedyPolicy(agentCandidate);
% Retain exactly the calibration derived from the original checkpoint.
voltage=@(deg)12*double(cell2mat(getAction(P,{[deg/30;0;0;0;0]})));
eq=fzero(voltage,[-1 0]); bias=[eq/30;0;0;0;0];
assert(abs(eq+0.61003)<0.01,'Unexpected equilibrium; confirm correct checkpoint.');
O=double(D.ObservationRaw)+bias; N=double(D.NextObservationRaw)+bias;
A=double(D.Action); R=double(D.Reward); terminal=double(D.IsDone);
H=logical(D.HoldoutMask); T=double(D.TrialID);
assert(isequal(size(O),[5 10000])&&isequal(size(N),size(O))&&numel(A)==10000,'Unexpected data size.');
assert(all(isfinite([O;N;A;R]),'all')&&all(abs(A)<=1),'Invalid experiences.');
assert(all(ismember(terminal,[0 2]))&&nnz(terminal==2)==10,'Unexpected termination flags.');
assert(isequal(unique(T(H)),[3 8])&&nnz(H)==2000,'Unexpected holdout split.');
% Check action history and reward independently.
assert(max(abs(D.NextObservationRaw(5,:)-D.AppliedAction))<1e-12,'History mismatch.');
J=sum([.5;.1;2;.2].*D.NextObservationRaw(1:4,:).^2,1)+ ...
    .1*D.AppliedAction.^2+.1*(D.AppliedAction-D.ObservationRaw(5,:)).^2;
assert(max(abs(R-1./(1+J)))<1e-12,'Reward mismatch.');
% All 10 episodes have a time-limit truncation, IsDone=2 (not failure).
proto=struct('Observation',{{zeros(5,1)}},'Action',{{0}},'Reward',0, ...
    'NextObservation',{{zeros(5,1)}},'IsDone',0);
idx=find(~H); E=repmat(proto,numel(idx),1);
for j=1:numel(idx)
    k=idx(j); E(j).Observation={O(:,k)}; E(j).Action={A(k)};
    E(j).Reward=R(k); E(j).NextObservation={N(:,k)}; E(j).IsDone=terminal(k);
end
validateExperience(agentCandidate.ExperienceBuffer,E);
base=policyActions(P,O(:,H)); ref=A(H);
Summary=table(numel(idx),nnz(H),nnz(terminal(~H)==2), ...
    nnz(max(abs(D.ObservationRaw(1,~H)),abs(D.NextObservationRaw(1,~H)))>1), ...
    sqrt(mean((base-ref).^2)),max(abs(base)), ...
    'VariableNames',{'TrainingTransitions','HoldoutTransitions','TrainTruncations', ...
    'TrainOutsideOriginalArmRegion','BaselineHoldoutActionRMSE','BaselineMaxAbsAction'});
disp(Summary); fprintf('Original equilibrium %.8f deg; bias %.9f\n',eq,bias(1));
fprintf('Held-out trials 003 and 008. Action RMSE is not closed-loop performance.\n');
if ~doTrain
    fprintf('Validation only. No training, no saved agent, no deployment.\n'); return;
end
% Original reward retained, no new arm failure label. Large-arm observations
% are genuine but out of original simulation domain. No failure coverage.
warning('Pilot only: single behavior policy, no failures, arm observations outside original domain.');
rng(53,'twister');
opts=agentCandidate.AgentOptions;
opts.ActorOptimizerOptions.LearnRate=3e-5;
for c=1:numel(opts.CriticOptimizerOptions)
    opts.CriticOptimizerOptions(c).LearnRate=1e-4;
end
opts.EntropyWeightOptions.LearnRate=1e-4;
opts.BatchDataRegularizerOptions=rlConservativeQLearningOptions(MinQValueWeight=0.5);
opts.MiniBatchSize=256; opts.NumStepsToLookAhead=1;
opts.ResetExperienceBufferBeforeTraining=false;
agentCandidate.AgentOptions=opts;
reset(agentCandidate.ExperienceBuffer);
append(agentCandidate.ExperienceBuffer,E);
tfdOpts=rlTrainingFromDataOptions(MaxEpochs=1,NumStepsPerEpoch=200,Verbose=true,Plots="training-progress");
trainingStatsHW=trainFromData(agentCandidate,tfdOpts);
agentCandidate.UseExplorationPolicy=false;
new=policyActions(getGreedyPolicy(agentCandidate),O(:,H));
Summary.CandidateHoldoutActionRMSE=sqrt(mean((new-ref).^2));
Summary.CandidateMaxAbsAction=max(abs(new));
Summary.HoldoutPolicyChangeRMSE=sqrt(mean((new-base).^2));
Summary.OriginCandidateVoltage=12*double(cell2mat(getAction(getGreedyPolicy(agentCandidate),{bias})));
disp(Summary);
runDir=fullfile(root,'SAC_PP_Offline_Runs',char(datetime('now','Format','yyyyMMdd_HHmmss_SSS')));
assert(~isfolder(runDir),'Run folder collision.'); mkdir(runDir);
SACArmBias=bias; holdout=[3 8]; %#ok<NASGU>
save(fullfile(runDir,'SAC_HW_Candidate.mat'),'agentCandidate','bias','SACArmBias','trainingStatsHW','Summary','opts','tfdOpts','holdout','-v7.3');
fprintf('Candidate saved to %s\nNOT approved for hardware deployment.\n',runDir);
end
function a=policyActions(policy,O)
a=zeros(1,size(O,2));
for k=1:size(O,2)
    y=getAction(policy,{O(:,k)}); a(k)=double(y{1});
end
assert(all(isfinite(a))&&all(abs(a)<=1+1e-6),'Invalid policy outputs.');
end
