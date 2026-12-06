function [Summary,ProbeTable,runDir] = RL_PP_Behavior_Cloning
% R2025b: supervised actor initialization from successful PP hardware trials.
% No simulation, online/offline RL updates, policy export, or hardware deployment.
root = fileparts(mfilename('fullpath'));
D = load(fullfile(root,'Furuta_PP_Hardware_Dataset_V1.mat'));
O = double(D.ObservationRaw); A = reshape(double(D.Action),1,[]);
H = logical(reshape(D.HoldoutMask,1,[])); T = reshape(double(D.TrialID),1,[]);
assert(isequal(size(O),[5 10000]) && numel(A)==10000 && numel(T)==10000);
assert(nnz(H)==2000 && isequal(unique(T(H)),[3 8]) && nnz(~H)==8000);
assert(all(isfinite([O;A]),'all') && all(abs(A)<1),'Expected finite, unsaturated demonstrations.');
assert(abs(D.Ts-.005)<1e-12 && D.NominalVoltage==12);
scales = [pi/6;5;pi/9;5;1]; K=double(D.Kv(:).');
expert = max(-1,min(1,-K*(O(1:4,:).*scales(1:4))/12));
assert(max(abs(expert-A))<1e-6,'Recorded commands inconsistent with PP control law.');
% Split by complete trial. Fit atanh(action) with no intercept and no action
% history dependence. The retained calibration is canceled in the first mean layer.
w = [(O(1:4,~H).' \ atanh(A(~H).')).' 0];
SACArmBias = [-0.020334491;0;0;0;0];
expected = tanh(w*O);
fprintf('Fitted mean coefficients: %s\n',mat2str(w,9));
fprintf('Analytical clone holdout voltage RMSE: %.8f V\n',sqrt(mean((12*(expected(H)-A(H))).^2)));
% Get the same observation/action specifications as the original agent.
ck = fullfile(root,'Furuta_SAC_V1_Episode225.mat');
if ~isfile(ck)
    [f,p] = uigetfile('*.mat','Select original Furuta_SAC_V1_Episode225.mat',root);
    assert(~isequal(f,0),'Checkpoint selection cancelled.'); ck=fullfile(p,f);
end
S = load(ck,'agentBest'); assert(isfield(S,'agentBest'),'Expected agentBest.');
obsInfo=getObservationInfo(S.agentBest); actInfo=getActionInfo(S.agentBest);
assert(isscalar(obsInfo)&&isequal(obsInfo.Dimension,[5 1]) && isscalar(actInfo) && ...
    prod(actInfo.Dimension)==1 && actInfo.LowerLimit==-1 && actInfo.UpperLimit==1);
% Trainable nonlinear mean network: ReLU(x)-ReLU(-x)=x exactly.
% The first 10 units reproduce the fitted linear mean; additional units have
% zero output weights initially, but can acquire nonlinear features in SAC.
rng(73,'twister'); nHidden=32;
W1=single([eye(5);-eye(5);.1*randn(nHidden-10,5)]);
b1=single([-SACArmBias;SACArmBias;.05*randn(nHidden-10,1)]);
W2=single([w -w zeros(1,nHidden-10)]);
b2=single(0);
sigma0=.03; % std of pre-squash Gaussian, experimental initialization only
net=dlnetwork;
net=addLayers(net,featureInputLayer(5,Normalization='none',Name='obs'));
net=addLayers(net,[fullyConnectedLayer(nHidden,Name='meanHidden',Weights=W1,Bias=b1); ...
    reluLayer(Name='meanReLU'); fullyConnectedLayer(1,Name='meanOut',Weights=W2,Bias=b2)]);
net=addLayers(net,[fullyConnectedLayer(1,Name='stdFC',Weights=zeros(1,5,'single'), ...
    Bias=single(log(expm1(sigma0)))); softplusLayer(Name='stdOut')]);
net=connectLayers(net,'obs','meanHidden'); net=connectLayers(net,'obs','stdFC');
net=initialize(net);
actor=rlContinuousGaussianActor(net,obsInfo,actInfo,ObservationInputNames='obs', ...
    ActionMeanOutputNames='meanOut',ActionStandardDeviationOutputNames='stdOut');
% Fresh critics: do not import aggressive HA40 Q estimates, optimizer state,
% or experiences from an incompatible environment. No critic training here.
opts=rlSACAgentOptions(SampleTime=.005,DiscountFactor=.9975, ...
    ExperienceBufferLength=100000,MiniBatchSize=256);
opts.ActorOptimizerOptions.LearnRate=3e-5;
for j=1:numel(opts.CriticOptimizerOptions)
    opts.CriticOptimizerOptions(j).LearnRate=1e-4;
end
opts.EntropyWeightOptions.LearnRate=1e-4;
seedAgent=rlSACAgent(obsInfo,actInfo,rlAgentInitializationOptions(NumHiddenUnit=64),opts);
critics=getCritic(seedAgent);
critics=reshape(critics,1,[]);
assert(numel(critics)==2,'Expected two freshly initialized critics.');
agentBC=rlSACAgent(actor,critics,opts);
agentBC.UseExplorationPolicy=false;
P=getGreedyPolicy(agentBC);
% Verify actual greedy agent semantics, not only the analytic fit. Fail
% before saving if internal squashing/normalization differs from expectation.
actual=zeros(1,numel(A));
for j=1:numel(A)
    actual(j)=double(cell2mat(getAction(P,{O(:,j)+SACArmBias})));
end
assert(all(isfinite(actual)) && max(abs(actual-expected))<1e-5, ...
    'Greedy policy does not reproduce fitted tanh mean. Inspect actor squashing/normalization.');
% Replay and report requested, not measured motor voltage.
Split=["Train";"Holdout"];
Summary=table(Split,[nnz(~H);nnz(H)],'VariableNames',{'Split','Samples'});
Summary.RequestedRMSE_V=nan(2,1); Summary.BCRequestedRMS_V=nan(2,1);
Summary.PPRequestedRMS_V=nan(2,1); Summary.BCPeakRequested_V=nan(2,1);
Summary.EstimatedSat_pct=nan(2,1);
for j=1:2
    if j==1, m=~H; else, m=H; end
    a=actual(m); ref=A(m); pwm=roundPWM(a);
    Summary.RequestedRMSE_V(j,1)=sqrt(mean((12*(a-ref)).^2));
    Summary.BCRequestedRMS_V(j,1)=sqrt(mean((12*a).^2));
    Summary.PPRequestedRMS_V(j,1)=sqrt(mean((12*ref).^2));
    Summary.BCPeakRequested_V(j,1)=12*max(abs(a));
    Summary.EstimatedSat_pct(j,1)=100*mean(abs(pwm)==255);
end
% Same probes as HA40 diagnostic. Input is raw physical state and history.
q0=2*pi/1500; q1=2*pi/4000; Ts=.005;
steps=[q0;.2*q0/Ts;q1;.2*q1/Ts;.1];
% Explicit pairs remove ambiguity in order and dimensions.
X=zeros(5,13);
for j=1:5, X(j,2*j)=steps(j); X(j,2*j+1)=-steps(j); end
X(3,12:13)=deg2rad([2 -2]);
labels=["Origin";"Arm +1 count";"Arm -1 count";"Arm velocity +1 filtered count"; ...
    "Arm velocity -1 filtered count";"Pendulum +1 count";"Pendulum -1 count"; ...
    "Pendulum velocity +1 filtered count";"Pendulum velocity -1 filtered count"; ...
    "Previous action +0.1";"Previous action -0.1";"Pendulum +2 deg";"Pendulum -2 deg"];
pa=zeros(1,13);
for j=1:13, pa(j)=double(cell2mat(getAction(P,{X(:,j)./scales+SACArmBias}))); end
pv=12*pa; ppv=max(-12,min(12,-K*X(1:4,:)));
ProbeTable=table(labels,pv.',ppv.',(roundPWM(pa)*12/255).', ...
    'VariableNames',{'Probe','BCRequested_V','PPRequested_V','BCEstimatedApplied_V'});
disp(Summary); disp(ProbeTable);
assert(Summary.RequestedRMSE_V(2)<.1 && Summary.BCRequestedRMS_V(2)<=3 && ...
    Summary.EstimatedSat_pct(2)==0 && abs(pv(1))<1e-5,'Behavior-clone replay gate failed.');
% Tiny floating-point residuals near zero can trigger the sign-based boost.
% Do not claim zero PWM at equilibrium from a near-zero network voltage.
if roundPWM(pa(1))~=0
    warning('Nonzero PWM at origin due to numerical residual and discontinuous dead-zone compensation. Inspect before closed-loop test.');
end
runDir=fullfile(root,'SAC_BehaviorCloning_Runs',char(datetime('now','Format','yyyyMMdd_HHmmss_SSS')));
assert(~isfolder(runDir)); mkdir(runDir);
writetable(Summary,fullfile(runDir,'BC_Summary.csv'));
writetable(ProbeTable,fullfile(runDir,'BC_ProbeTable.csv'));
SACCheckpointFile=ck; holdoutTrials=[3 8]; %#ok<NASGU>
save(fullfile(runDir,'SAC_BC_Initial.mat'),'agentBC','SACArmBias','w','sigma0', ...
    'Summary','ProbeTable','holdoutTrials','SACCheckpointFile','-v7.3');
fprintf('Saved: %s\nReplay gate passed. NOT approved for hardware deployment.\n',runDir);
end
function pwm=roundPWM(a)
pwm=floor(max(-255,min(255,255*a+15*sign(a)))+.5);
end
