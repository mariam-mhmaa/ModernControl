%% Step 20E: deterministic comparison of conservative pilot checkpoints.
% Simulation only. Run from RL folder; never deploys or changes source models.
RL_Environment_Setup;
[Summary,CaseResults,runDir] = comparePilot(pwd);
disp(Summary); fprintf('Saved: %s\n',runDir);

function [Summary,CaseResults,runDir]=comparePilot(root)
[f,p]=uigetfile('SAC_BC_Pilot_Final.mat','Select final file from the five-episode conservative pilot',fullfile(root,'SAC_BC_Pilot_Runs'));
assert(~isequal(f,0),'Selection cancelled.');
S=load(fullfile(p,f),'SACArmBias','modelHA');
I=load(fullfile(p,'InitialConfiguration.mat'),'agentCal','SACArmBias');
bias=double(S.SACArmBias(:)); assert(isequal(bias,double(I.SACArmBias(:))) && numel(bias)==5);
C4=load(fullfile(p,'Checkpoints','Agent4.mat'),'saved_agent');
C5=load(fullfile(p,'Checkpoints','Agent5.mat'),'saved_agent');
agents={I.agentCal,C4.saved_agent,C5.saved_agent}; labels=["BC";"Pilot4";"Pilot5"];
[~,srcName,ext]=fileparts(S.modelHA); source=fullfile(p,[srcName ext]);
assert(isfile(source),'Exact training snapshot missing.');
D=load(fullfile(root,'Furuta_PP_Hardware_Dataset_V1.mat'),'States','Ts','NominalVoltage');
assert(isequal(size(D.States),[4 1001 10]) && abs(D.Ts-.005)<1e-12 && D.NominalVoltage==12);
assert(all(abs(D.States([2 4],1,:))<1e-3,'all'));
scales=[pi/6;5;pi/9;5;1];
assert(abs(evalin('base','theta0_max_RL')-pi/6)<1e-10 && abs(evalin('base','theta1_max_RL')-pi/9)<1e-10);
if isfolder(fullfile(root,'Furuta_Pendulum_URDF_Files')), addpath(genpath(fullfile(root,'Furuta_Pendulum_URDF_Files'))); end
stamp=char(datetime('now','Format','yyyyMMdd_HHmmss_SSS'));
runDir=fullfile(root,['BC_Pilot_Benchmark_' stamp]); mkdir(runDir);
mdl=['BC_PilotEval_' stamp]; target=fullfile(runDir,[mdl '.slx']); copyfile(source,target); load_system(target);
blk=[mdl '/RL Agent']; set_param(blk,'Agent','agentCal');
mw=get_param(mdl,'ModelWorkspace'); localX0=hasVariable(mw,'x0_RL');
assert(~hasVariable(mw,'agentCal') && ~hasVariable(mw,'SACArmBias'));
assert(strcmp(get_param([mdl '/Constant1'],'Value'),'theta0_max_RL') && strcmp(get_param([mdl '/Constant2'],'Value'),'theta1_max_RL'));
assert(strcmp(get_param([mdl '/Constant4'],'Value'),'0.5') && strcmp(get_param([mdl '/Constant5'],'Value'),'1.0'),'Revised reward missing.');
plant=get_param([mdl '/Nonlinear_Furuta_Plant'],'PortHandles'); hist=get_param([mdl '/action_history'],'PortHandles');
finalV=srcOf(plant.Inport(1)); assert(finalV==srcOf(hist.Inport(1))); mark(finalV,'BC_final_voltage');
set_param(mdl,'SignalLogging','on','SignalLoggingName','logsout','StopTime','5','LoadInitialState','off','FastRestart','off','ReturnWorkspaceOutputs','on');
assignin('base','SACArmBias',bias); assignin('base','x0_RL',zeros(4,1)); assignin('base','agentCal',agents{1}); save_system(mdl);
% Three sanity starts, ten recorded hardware starts, eight larger angle starts.
angles=[5 0;-5 0;0 5;0 -5;5 5;5 -5;-5 5;-5 -5].';
stress=zeros(4,8); stress([1 3],:)=deg2rad(angles);
X0=[zeros(4,1) [0;0;deg2rad(2);0] [0;0;-deg2rad(2);0] reshape(double(D.States(:,1,:)),4,10) stress]; X0([2 4],:)=0;
CaseID=["Origin";"Pend+2deg";"Pend-2deg";compose("Trial%03d",(1:10).');compose("Stress%02d",(1:8).')];
CaseResults=table(); Trajectories=cell(21,3);
opts=rlSimulationOptions(MaxSteps=1000,SimulationStorageType="memory",UseParallel=false);
for c=1:3
    agent=agents{c}; agent.UseExplorationPolicy=false;
    assert(abs(agent.AgentOptions.SampleTime-.005)<1e-12);
    obs=getObservationInfo(agent); act=getActionInfo(agent);
    assert(isscalar(obs)&&isequal(obs.Dimension,[5 1])&&isscalar(act)&&prod(act.Dimension)==1&&act.LowerLimit==-1&&act.UpperLimit==1);
    assignin('base','agentCal',agent);
    env=rlSimulinkEnv(mdl,blk,obs,act,'UseFastRestart','off');
    for k=1:21
        x=X0(:,k); env.ResetFcn=@(in)resetBC(in,mdl,x,localX0);
        fprintf('%s | %s (%d/21)\n',labels(c),CaseID(k),k);
        rng(54,'twister'); ex=sim(env,agent,opts);
        r=double(ex.Reward.Data(:)); N=numel(r);
        fn=fieldnames(ex.Observation); assert(numel(fn)==1); o=ex.Observation.(fn{1}); t=o.Time(:);
        assert(N>=1 && N<=1000 && numel(t)==N+1);
        O=readAt(o,t,5); Z=O-bias; X=Z(1:4,:).*scales(1:4);
        fn=fieldnames(ex.Action); assert(numel(fn)==1); A=readAt(ex.Action.(fn{1}),t(1:N),1);
        L=ex.SimulationInfo(1).logsout; V=readAt(L.getElement('BC_final_voltage').Values,t(1:N),1);
        done=logical(readAt(L.getElement('isDone').Values,t,1));
        assert(max(abs(Z(5,2:end)-V/12))<1e-5,'Applied history mismatch.');
        J=sum([.5;.1;2;.2].*Z(1:4,2:end).^2,1)+.5*Z(5,2:end).^2+diff(Z(5,:)).^2;
        er=1./(1+J); er(done(2:end))=-25;
        assert(max(abs(r(:)-er(:)))<1e-5,'Revised reward mismatch.');
        [row,tr]=measure(labels(c),CaseID(k),k,x,t,X,A,V,done,sum(r));
        if isempty(CaseResults), CaseResults=row; else, CaseResults=[CaseResults;row]; end
        Trajectories{k,c}=tr; disp(row);
        writetable(CaseResults,fullfile(runDir,'CaseResults.csv'));
        save(fullfile(runDir,'PartialResults.mat'),'CaseResults','Trajectories','X0','source','-v7.3');
    end
    clear env
end
% Separate survival from conditional metrics. Compare only paired successful cases
% for each candidate vs baseline, never discard cases due to a third candidate.
Summary=table(); Paired=table();
for g=1:3
    if g==1, ids=1:3; group="Sanity"; elseif g==2, ids=4:13; group="HardwareStarts"; else, ids=14:21; group="LargeAngleStarts"; end
    B=CaseResults(CaseResults.Controller=="BC" & ismember(CaseResults.CaseIndex,ids),:);
    for c=1:3
        T=CaseResults(CaseResults.Controller==labels(c) & ismember(CaseResults.CaseIndex,ids),:);
        U=T(T.Survived,:);
        row=table(group,labels(c),height(T),100*mean(T.Survived),100*mean(T.StrictPendStable),mean(U.RMSPend_deg),mean(U.TailRMSPend_deg),mean(U.RMSRequested_V),mean(U.RMSApplied_V),mean(U.RMSDeltaApplied_V),mean(U.PeakArm_deg),mean(T.Sat_pct),mean(T.Reward), ...
            'VariableNames',{'Group','Controller','Cases','Survival_pct','StrictPendStable_pct','SurvivorRMSPend_deg','SurvivorTailRMSPend_deg','SurvivorRMSRequested_V','SurvivorRMSApplied_V','SurvivorRMSDeltaApplied_V','SurvivorPeakArm_deg','MeanSat_pct','MeanReward'});
        if isempty(Summary), Summary=row; else, Summary=[Summary;row]; end
        if c>1
            assert(isequal(B.CaseIndex,T.CaseIndex)); common=B.Survived&T.Survived;
            row=table(group,labels(c),nnz(common),mean(T.RMSPend_deg(common)-B.RMSPend_deg(common)),mean(T.TailRMSPend_deg(common)-B.TailRMSPend_deg(common)),mean(T.RMSApplied_V(common)-B.RMSApplied_V(common)),mean(T.RMSDeltaApplied_V(common)-B.RMSDeltaApplied_V(common)), ...
                'VariableNames',{'Group','Controller','CommonSurvivors','DeltaRMSPend_deg','DeltaTailRMSPend_deg','DeltaRMSApplied_V','DeltaRMSDeltaApplied_V'});
            if isempty(Paired), Paired=row; else, Paired=[Paired;row]; end
        end
    end
end
writetable(Summary,fullfile(runDir,'Summary.csv')); writetable(Paired,fullfile(runDir,'Paired.csv'));
save(fullfile(runDir,'Pilot_Benchmark_Results.mat'),'Summary','Paired','CaseResults','Trajectories','X0','source','bias','-v7.3');
fprintf('Simulation benchmark only. No hardware approval.\n');
end

function [row,tr]=measure(label,id,k,x,t,X,A,V,done,reward)
N=numel(A); assert(numel(t)==N+1 && N>=1 && N<=1000 && abs(t(1))<1e-8 && all(abs(diff(t)-.005)<1e-8),'Invalid sample grid.');
assert(all(isfinite([X(:);A(:);V(:)])) && all(abs(A)<=1+1e-6));
assert(all(abs(X(:,1)-x)<=[pi/1500+1e-5;1e-3;pi/4000+1e-5;1e-3]),'Initial measured state mismatch.');
pwm=floor(max(-255,min(255,255*A+15*sign(A)))+.5);
assert(max(abs(V-pwm*12/255))<1e-6,'PWM mismatch.');
assert(~any(done(1:end-1)) && (done(end)||N==1000),'Unexpected termination.');
pend=rad2deg(X(3,:)); arm=rad2deg(X(1,:)); survived=N==1000 && ~any(done);
tail=t>=t(end)-.5-1e-8; strict=survived && all(abs(pend(tail))<=.2) && all(abs(X(4,tail))<=.1);
row=table(label,id,k,t(end),N,survived,strict,sqrt(mean(pend.^2)),sqrt(mean(pend(tail).^2)),max(abs(pend)),max(abs(arm)),sqrt(mean((12*A).^2)),sqrt(mean(V.^2)),sqrt(mean(diff([0 V]).^2)),100*mean(abs(pwm)==255),reward, ...
    'VariableNames',{'Controller','Case','CaseIndex','Duration_s','Transitions','Survived','StrictPendStable','RMSPend_deg','TailRMSPend_deg','PeakPend_deg','PeakArm_deg','RMSRequested_V','RMSApplied_V','RMSDeltaApplied_V','Sat_pct','Reward'});
tr=struct('Time',t,'State',X,'Action',A,'AppliedV',V,'Done',done,'InitialState',x);
end
function in=resetBC(in,mdl,x,localX0)
assignin('base','x0_RL',x); in=in.setVariable('x0_RL',x);
if localX0, in=in.setVariable('x0_RL',x,'Workspace',mdl); end
end
function p=srcOf(inPort)
l=get_param(inPort,'Line'); assert(l>0,'Disconnected input.'); p=get_param(l,'SrcPortHandle'); assert(isscalar(p)&&p>0,'Cannot resolve source.');
end
function mark(p,name)
set_param(p,'DataLogging','on','DataLoggingNameMode','Custom','DataLoggingName',name,'DataLoggingDecimateData','off','DataLoggingLimitDataPoints','off');
end
function X=readAt(ts,t,n)
X=zeros(n,numel(t));
for j=1:numel(t)
    idx=find(abs(ts.Time(:)-t(j))<=1e-8,1,'last'); assert(~isempty(idx),'Missing sample at %.9f s.',t(j));
    v=double(getdatasamples(ts,idx)); assert(numel(v)==n,'Unexpected signal width.'); X(:,j)=v(:);
end
end
