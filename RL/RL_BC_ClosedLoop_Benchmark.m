%% Step 20B: Compare actual cloned SAC agent and PP on the same nonlinear model.
% Run in RL folder, simulation only. Existing models and agents are not overwritten.
RL_Environment_Setup; % This script may clear workspace.
rootBC = pwd;
[BCSummary,BCCaseResults,BCBenchmarkFolder] = runBCBenchmark(rootBC);
disp(BCSummary);
fprintf('Saved: %s\nNo training or deployment performed.\n',BCBenchmarkFolder);

function [Summary,CaseResults,outDir] = runBCBenchmark(root)
Ts=.005; Vnom=12; scales=[pi/6;5;pi/9;5;1];
D=load(fullfile(root,'Furuta_PP_Hardware_Dataset_V1.mat'));
K=double(D.Kv(:).');
assert(isequal(size(D.States),[4 1001 10]) && abs(D.Ts-Ts)<1e-12 && D.NominalVoltage==Vnom);
assert(all(abs(D.States([2 4],1,:))<1e-3,'all'),'Expected stationary hardware starts.');
assert(max(abs(K-[-.40030781 -.66100879 -18.28896360 -1.29089811]))<1e-9);
% Pick the actual saved BC checkpoint, not an HA40 or original SAC checkpoint.
[f,p]=uigetfile('SAC_BC_Initial.mat','Select the saved behavior-cloning agent',fullfile(root,'SAC_BehaviorCloning_Runs'));
assert(~isequal(f,0),'Selection cancelled.'); bcFile=fullfile(p,f);
S=load(bcFile,'agentBC','SACArmBias','w');
agent=S.agentBC; bias=double(S.SACArmBias(:)); w=double(S.w(:).');
assert(isequal(size(bias),[5 1]) && numel(w)==5 && abs(bias(1)+.020334491)<1e-7);
assert(abs(agent.AgentOptions.SampleTime-Ts)<1e-12);
agent.UseExplorationPolicy=false;
obs=getObservationInfo(agent); act=getActionInfo(agent);
assert(isscalar(obs)&&isequal(obs.Dimension,[5 1])&&isscalar(act)&&prod(act.Dimension)==1&&act.LowerLimit==-1&&act.UpperLimit==1);
assert(abs(evalin('base','theta0_max_RL')-pi/6)<1e-10 && abs(evalin('base','theta1_max_RL')-pi/9)<1e-10);
source=fullfile(root,'Furuta_RL_SAC_HardwareAware.slx'); assert(isfile(source),'Missing saved hardware-aware model.');
load_system(source); [~,srcName]=fileparts(source);
assert(strcmp(get_param(srcName,'Dirty'),'off'),'Save model changes before running.');
if isfolder(fullfile(root,'Furuta_Pendulum_URDF_Files')), addpath(genpath(fullfile(root,'Furuta_Pendulum_URDF_Files'))); end
stamp=char(datetime('now','Format','yyyyMMdd_HHmmss_SSS'));
outDir=fullfile(root,['BC_ClosedLoop_Benchmark_' stamp]); mkdir(outDir);
mdl=['BC_HA_' stamp]; target=fullfile(outDir,[mdl '.slx']); copyfile(source,target); load_system(target);
blk=[mdl '/RL Agent']; set_param(blk,'Agent','agentCal');
mw=get_param(mdl,'ModelWorkspace'); localX0=hasVariable(mw,'x0_RL');
assert(~hasVariable(mw,'agentCal')&&~hasVariable(mw,'SACArmBias'),'Model workspace shadows the agent or bias.');
assert(getSimulinkBlockHandle([mdl '/Nonlinear_Furuta_Plant/Arm_Encoder_Quantizer'])>0 && getSimulinkBlockHandle([mdl '/Nonlinear_Furuta_Plant/Pendulum_Encoder_Quantizer'])>0,'Encoder quantizers missing.');
assert(strcmp(get_param([mdl '/Constant1'],'Value'),'theta0_max_RL') && strcmp(get_param([mdl '/Constant2'],'Value'),'theta1_max_RL'),'Expected original termination settings.');
% Keep BOTH original training bounds (arm 30 deg, pendulum 20 deg) for both controllers.
% This is a simulation training-envelope benchmark, not the physical no-arm-limit trial.
plant=get_param([mdl '/Nonlinear_Furuta_Plant'],'PortHandles'); hist=get_param([mdl '/action_history'],'PortHandles');
finalV=srcOf(plant.Inport(1)); assert(finalV==srcOf(hist.Inport(1)),'Final applied voltage history mismatch.');
mark(finalV,'BC_final_voltage');
set_param(mdl,'SignalLogging','on','SignalLoggingName','logsout','StopTime','5','LoadInitialState','off','FastRestart','off','ReturnWorkspaceOutputs','on');
assignin('base','agentCal',agent); assignin('base','SACArmBias',bias); assignin('base','x0_RL',zeros(4,1));
save_system(mdl);
% 3 sanity checks and 10 matched hardware initial states, including holdouts.
X0=[zeros(4,1) [0;0;deg2rad(2);0] [0;0;-deg2rad(2);0] reshape(double(D.States(:,1,:)),4,10)];
X0([2 4],:)=0;
CaseID=["Origin";"Pend+2deg";"Pend-2deg";compose("Trial%03d",(1:10).')];
CaseResults=table(); Trajectories=cell(13,2);
opts=rlSimulationOptions(MaxSteps=1000,SimulationStorageType="memory",UseParallel=false);
env=rlSimulinkEnv(mdl,blk,obs,act,'UseFastRestart','off');
for k=1:13
    x=X0(:,k); env.ResetFcn=@(in)resetBC(in,mdl,x,localX0);
    fprintf('BC | %s (%d/13)\n',CaseID(k),k);
    rng(54,'twister'); ex=sim(env,agent,opts);
    r=double(ex.Reward.Data(:)); N=numel(r);
    fn=fieldnames(ex.Observation); assert(numel(fn)==1); o=ex.Observation.(fn{1}); t=o.Time(:);
    assert(N>=1 && N<=1000 && numel(t)==N+1,'Unexpected experience length.');
    O=readAt(o,t,5); Z=O-bias; X=Z(1:4,:).*scales(1:4);
    fn=fieldnames(ex.Action); assert(numel(fn)==1); A=readAt(ex.Action.(fn{1}),t(1:N),1);
    L=ex.SimulationInfo(1).logsout; V=readAt(L.getElement('BC_final_voltage').Values,t(1:N),1);
    done=logical(readAt(L.getElement('isDone').Values,t,1));
    assert(max(abs(A-tanh(w*Z(:,1:N))))<1e-5,'Actual agent does not match cloned mean.');
    assert(max(abs(Z(5,2:end)-V/12))<1e-5,'Applied history mismatch.');
    J=sum([.5;.1;2;.2].*Z(1:4,2:end).^2,1)+.1*Z(5,2:end).^2+.1*diff(Z(5,:)).^2;
    er=1./(1+J); er(done(2:end))=-25;
    assert(max(abs(r(:)-er(:)))<1e-5,'Original reward mismatch.');
    [row,tr]=measure("BC",CaseID(k),k,x,t,X,A,V,done,sum(r));
    if isempty(CaseResults), CaseResults=row; else, CaseResults=[CaseResults;row]; end
    Trajectories{k,1}=tr; disp(row);
    savePartial(outDir,CaseResults,Trajectories,X0,source,bcFile);
end
% Make separate PP copy from the same verified snapshot, retaining the exact sensor,
% actuator and termination connections. No arm limit is removed.
clear env;
pp=['PP_BC_HA_' stamp]; ppPath=fullfile(outDir,[pp '.slx']); copyfile(target,ppPath); load_system(ppPath);
ob=get_param([pp '/Observation Processing'],'PortHandles'); assert(numel(ob.Inport)==5);
stateSrc=arrayfun(@srcOf,ob.Inport(1:4));
ag=get_param([pp '/RL Agent'],'PortHandles'); actP=get_param([pp '/Subsystem'],'PortHandles');
assert(numel(ag.Outport)==1 && srcOf(actP.Inport(1))==ag.Outport(1));
lineH=get_param(ag.Outport(1),'Line'); dests=get_param(lineH,'DstPortHandle'); dests=dests(dests>0);
assert(any(dests==actP.Inport(1))); delete_line(lineH);
for j=1:numel(ag.Inport)
    h=get_param(ag.Inport(j),'Line'); if h>0, delete_line(pp,srcOf(ag.Inport(j)),ag.Inport(j)); end
end
delete_block([pp '/RL Agent']);
add_block('simulink/Signal Routing/Mux',[pp '/PP state mux'],'Inputs','4','Position',[1810 270 1830 400]);
add_block('simulink/Discrete/Zero-Order Hold',[pp '/PP sample'],'SampleTime','0.005','Position',[1870 310 1925 350]);
add_block('simulink/Math Operations/Gain',[pp '/PP normalized action'],'Gain',mat2str(-K/Vnom,17),'Multiplication','Matrix(K*u)','Position',[1965 310 2060 350]);
add_block('simulink/Discontinuities/Saturation',[pp '/PP action limit'],'UpperLimit','1','LowerLimit','-1','Position',[2100 310 2150 350]);
m=get_param([pp '/PP state mux'],'PortHandles'); z=get_param([pp '/PP sample'],'PortHandles'); g=get_param([pp '/PP normalized action'],'PortHandles'); a=get_param([pp '/PP action limit'],'PortHandles');
for j=1:4, add_line(pp,stateSrc(j),m.Inport(j),'autorouting','on'); end
add_line(pp,m.Outport,z.Inport,'autorouting','on'); add_line(pp,z.Outport,g.Inport,'autorouting','on'); add_line(pp,g.Outport,a.Inport,'autorouting','on');
for j=1:numel(dests), add_line(pp,a.Outport,dests(j),'autorouting','on'); end
od=get_param([pp '/OR'],'PortHandles');
add_block('simulink/Sinks/Stop Simulation',[pp '/PP stop'],'Position',[1630 1110 1680 1140]); st=get_param([pp '/PP stop'],'PortHandles'); add_line(pp,od.Outport,st.Inport,'autorouting','on');
mark(z.Outport,'PP_states'); mark(a.Outport,'PP_action'); mark(od.Outport,'PP_done');
pl=get_param([pp '/Nonlinear_Furuta_Plant'],'PortHandles'); mark(srcOf(pl.Inport(1)),'BC_final_voltage');
set_param(pp,'ReturnWorkspaceOutputs','on','SignalLogging','on','SignalLoggingName','logsout','FastRestart','off');
localPP=hasVariable(get_param(pp,'ModelWorkspace'),'x0_RL'); save_system(pp);
for k=1:13
    x=X0(:,k); fprintf('PP | %s (%d/13)\n',CaseID(k),k);
    in=resetBC(Simulink.SimulationInput(pp),pp,x,localPP); in=in.setModelParameter('StopTime','5');
    out=sim(in); L=out.logsout; st=L.getElement('PP_states').Values;
    t=(0:Ts:5).'; t=t(t<=st.Time(end)+1e-8); N=numel(t)-1; assert(N>=1,'No complete transition.');
    X=readAt(st,t,4); A=readAt(L.getElement('PP_action').Values,t(1:N),1);
    V=readAt(L.getElement('BC_final_voltage').Values,t(1:N),1); done=logical(readAt(L.getElement('PP_done').Values,t,1));
    assert(max(abs(A-max(-1,min(1,-K*X(:,1:N)/12))))<1e-6,'PP command mismatch.');
    J=sum([.5;.1;2;.2].*(X(:,2:end)./scales(1:4)).^2,1)+.1*(V/12).^2+.1*diff([0 V/12]).^2;
    r=1./(1+J); r(done(2:end))=-25;
    [row,tr]=measure("PP",CaseID(k),k,x,t,X,A,V,done,sum(r));
    if isempty(CaseResults), CaseResults=row; else, CaseResults=[CaseResults;row]; end
    Trajectories{k,2}=tr; disp(row);
    savePartial(outDir,CaseResults,Trajectories,X0,source,bcFile);
end
% Summarize surviving matched physical-start cases only; report sanity cases separately.
BC=CaseResults(CaseResults.Controller=="BC" & CaseResults.CaseIndex>=4,:);
PP=CaseResults(CaseResults.Controller=="PP" & CaseResults.CaseIndex>=4,:);
assert(isequal(BC.CaseIndex,PP.CaseIndex)); common=BC.Survived & PP.Survived;
Summary=table();
for c=1:2
    if c==1, T=BC; else, T=PP; end
    U=T(common,:);
    row=table(T.Controller(1),height(T),100*mean(T.Survived),100*mean(T.StrictPendStable),nnz(common),mean(U.RMSPend_deg),mean(U.TailRMSPend_deg),mean(U.PeakPend_deg),mean(U.RMSRequested_V),mean(U.RMSApplied_V),mean(U.RMSDeltaApplied_V),mean(U.PeakArm_deg),mean(T.Sat_pct),mean(T.Reward), ...
        'VariableNames',{'Controller','Cases','Survival_pct','StrictPendStable_pct','CommonSurvivingCases','PairedRMSPend_deg','PairedTailRMSPend_deg','PairedPeakPend_deg','PairedRMSRequested_V','PairedRMSApplied_V','PairedRMSDeltaApplied_V','PairedPeakArm_deg','MeanSat_pct','MeanReward'});
    if isempty(Summary), Summary=row; else, Summary=[Summary;row]; end
end
Sanity=CaseResults(CaseResults.CaseIndex<=3,:); disp(Sanity);
writetable(Summary,fullfile(outDir,'Summary.csv')); writetable(Sanity,fullfile(outDir,'Sanity.csv'));
save(fullfile(outDir,'BC_ClosedLoop_Results.mat'),'Summary','CaseResults','Sanity','Trajectories','X0','source','bcFile','bias','K','common','-v7.3');
fig=figure('Color','w','Name','BC vs PP matched closed-loop simulation'); tiledlayout(13,2,'TileSpacing','compact');
for k=1:13
    b=Trajectories{k,1}; p=Trajectories{k,2};
    nexttile; plot(p.Time,rad2deg(p.State(3,:))); hold on; plot(b.Time,rad2deg(b.State(3,:))); grid on; ylabel('deg'); title(CaseID(k)); if k==1, legend('PP','BC'); end
    nexttile; stairs(p.Time(1:end-1),p.AppliedV); hold on; stairs(b.Time(1:end-1),b.AppliedV); grid on; ylabel('V');
end
savefig(fig,fullfile(outDir,'Comparison.fig'));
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
function savePartial(outDir,CaseResults,Trajectories,X0,source,bcFile)
writetable(CaseResults,fullfile(outDir,'CaseResults.csv'));
save(fullfile(outDir,'PartialResults.mat'),'CaseResults','Trajectories','X0','source','bcFile','-v7.3');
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
