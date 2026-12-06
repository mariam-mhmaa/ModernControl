%% Furuta RL - Step 01J.3: Fixed-action exploratory solver convergence
% Run from the RL project folder. Requires the commissioned benchmark model
% and its completed archive. Creates a separate replay model; no training.
RL_Environment_Setup;

%% 1. Load the archived exploration actions and verify configuration
outDir = fileparts(mfilename('fullpath'));
if isempty(outDir), outDir=pwd; end
B = load(fullfile(outDir,'RL_Classical_Benchmark_01.mat'));
assert(abs(B.Ts_RL-Ts_RL)<1e-12 && B.Vmax_RL==Vmax_RL && ...
    B.MaxStepsPerEpisode==MaxStepsPerEpisode && ...
    isequal(B.Q_reward_RL,Q_reward_RL) && B.w_u_RL==w_u_RL && ...
    B.w_du_RL==w_du_RL && B.P_fail_RL==P_fail_RL && B.R_max_RL==R_max_RL, ...
    'Current action, horizon or reward configuration differs from archive.');
assert(abs(Ts_RL-0.005)<1e-12 && Vmax_RL==12,'Unexpected sample time or voltage limit.');
cSAC=find(string(B.ControllerNames)=="Untrained SAC");
assert(isscalar(cSAC),'Untrained SAC column not found uniquely.');
caseIDs=[7 20 16];
assert(size(B.X0_bench,2)>=max(caseIDs),'Missing archived reset cases.');
ProfileNames=["SAC replay 7";"SAC replay 20";"SAC replay 16"; ...
    "Low alternating";"Full alternating";"Random held"];
Actions=cell(6,1); X0_replay=zeros(4,6);
for p=1:3
    tr=B.Trajectories{caseIDs(p),cSAC};
    a=double(tr.Action(:));
    assert(~isempty(a) && all(isfinite(a)) && all(abs(a)<=1+1e-8));
    assert(max(abs(a*Vmax_RL-double(tr.Voltage(:))))<=1e-8, ...
        'Archived action/voltage mismatch.');
    % Preserve every archived action. Append up to five zero commands so a
    % small failure-time shift can be observed, not masked by a short horizon.
    Actions{p}=[a; zeros(min(5,MaxStepsPerEpisode-numel(a)),1)];
    X0_replay(:,p)=B.X0_bench(:,caseIDs(p));
end
Nsynthetic=min(100,MaxStepsPerEpisode); % 0.5 s at 200 Hz
j=(0:Nsynthetic-1)';
Actions{4}=0.1*(-1).^j;
Actions{5}=(-1).^j;
rs=RandStream('mt19937ar','Seed',52);
held=2*rand(rs,ceil(Nsynthetic/5),1)-1;
a=repelem(held,5); Actions{6}=a(1:Nsynthetic);
% Alternating tests start at equilibrium; held commands start at case 7.
X0_replay(:,6)=B.X0_bench(:,7);
assert(all(cellfun(@(a) all(isfinite(a)) && all(abs(a)<=1+1e-8),Actions)));
ProfileSummary=table(ProfileNames,rad2deg(X0_replay(1,:))', ...
    rad2deg(X0_replay(3,:))',cellfun(@numel,Actions), ...
    'VariableNames',{'Profile','Arm_deg','Pendulum_deg','MaxTransitions'});
disp(ProfileSummary);

%% 2. Build a separate replay model (original models are not edited)
mdlSource='Furuta_RL_Benchmark'; mdlReplay='Furuta_RL_Exploration_Test';
load_system(mdlSource);
assert(strcmp(get_param(mdlSource,'Dirty'),'off'), ...
    'Save the benchmark model before running this study.');
sourceFile=get_param(mdlSource,'FileName');
assert(isfile(sourceFile),'Cannot find saved benchmark model.');
replayFile=fullfile(outDir,[mdlReplay '.slx']);
if ~isfile(replayFile)
    assert(~bdIsLoaded(mdlReplay),'Close the unsaved replay model first.');
    [ok,msg]=copyfile(sourceFile,replayFile);
    assert(ok,'Could not copy benchmark model: %s',msg);
end
load_system(replayFile);
assert(strcmp(get_param(mdlReplay,'SolverType'),'Variable-step') && ...
    strcmp(get_param(mdlReplay,'Solver'),'ode15s'),'Unexpected replay solver.');
sub=[mdlReplay '/Benchmark_Controller'];
replayBlock=[sub '/Replay_Action'];
if getSimulinkBlockHandle(replayBlock)==-1
    % Preserve the top-level controller output and all existing signal logs.
    % Replace only the internal connection feeding its single Outport.
    out=find_system(sub,'SearchDepth',1,'BlockType','Outport');
    assert(numel(out)==1,'Expected exactly one Benchmark_Controller output.');
    ph=get_param(out{1},'PortHandles');
    oldLine=get_param(ph.Inport,'Line');
    assert(oldLine~=-1,'Benchmark controller output is disconnected.');
    oldSrc=get_param(oldLine,'SrcPortHandle');
    assert(oldSrc~=-1,'Cannot identify original controller output source.');
    dst=get_param(oldLine,'DstPortHandle');
    assert(isscalar(dst) && dst==ph.Inport, ...
        'Unexpected branched internal output. Rewire replay manually.');
    delete_line(oldLine);
    add_block('simulink/Sources/From Workspace',replayBlock, ...
        'VariableName','ReplayActionData','SampleTime','Ts_RL', ...
        'Interpolate','off','OutputAfterFinalValue','Holding final value', ...
        'Position',[80 300 235 330]);
    pReplay=get_param(replayBlock,'PortHandles');
    add_line(sub,pReplay.Outport,ph.Inport,'autorouting','on');
    % Terminate the original internal controller output to avoid dangling lines.
    term=[sub '/Unused_Feedback_Command'];
    add_block('simulink/Sinks/Terminator',term,'Position',[340 350 360 370]);
    pTerm=get_param(term,'PortHandles');
    add_line(sub,oldSrc,pTerm.Inport,'autorouting','on');
    save_system(mdlReplay);
end
% Recheck replay settings every run; do not modify either original model.
assert(strcmp(get_param(replayBlock,'BlockType'),'FromWorkspace'), ...
    'Unexpected replay source block type.');
set_param(replayBlock,'VariableName','ReplayActionData','SampleTime','Ts_RL', ...
    'Interpolate','off','OutputAfterFinalValue','Holding final value');
set_param(mdlReplay,'FastRestart','off');
agentBlock=[mdlReplay '/RL Agent'];
set_param(agentBlock,'Agent','agentObj');
% Defaults allow model inspection; each simulation overrides these variables.
ReplayActionData=[(0:numel(Actions{1}))'*Ts_RL,[Actions{1};0]];
K_bench=zeros(1,4); useExternalBench=true;
envReplay=rlSimulinkEnv(mdlReplay,agentBlock,obsInfo,actInfo,'UseFastRestart','off');
agentObj.UseExplorationPolicy=false;

%% 3. Run the fixed-action experiments
Settings=table(["Nominal";"Fine";"Finest"], ...
    [0.001;0.0005;0.00025],[1e-5;1e-6;1e-7], ...
    'VariableNames',{'Level','MaxStep_s','RelTol'});
Limits=struct('Angle_deg',0.05,'Velocity_rad_s',0.05, ...
    'VoltageRMSTol_V',0.05,'RewardTol',1,'CommandTol_V',1e-8, ...
    'ResetTol',[1e-5;1e-4;1e-5;1e-4],'TimeTol',1e-9);
Runs=cell(6,3); runRows=cell(18,1); row=0;
stateNames={'theta0_raw','omega0_raw','theta1_raw','omega1_raw'};
required=[stateNames,{'a_external','a_agent','V_applied','isDone'}];
for p=1:6
    aRef=Actions{p}; x0=X0_replay(:,p); H=numel(aRef);
    inputData=[(0:H)'*Ts_RL,[aRef;0]];
    opts=rlSimulationOptions('MaxSteps',H,'SimulationStorageType','memory', ...
        'UseParallel',false);
    for s=1:3
        h=Settings.MaxStep_s(s); rt=Settings.RelTol(s);
        envReplay.ResetFcn=@(in) ReplayReset(in,x0,inputData,h,rt);
        timer=tic;
        ex=sim(envReplay,agentObj,opts);
        wall=toc(timer);
        logs=ex.SimulationInfo(1).logsout;
        missing=setdiff(required,logs.getElementNames);
        assert(isempty(missing),'Missing logged signals: %s',strjoin(missing,', '));
        r=double(ex.Reward.Data(:)); N=numel(r);
        fields=fieldnames(ex.Observation);
        assert(numel(fields)==1,'Expected one observation channel.');
        obs=ex.Observation.(fields{1}); t=obs.Time(:);
        assert(N>=1 && N<=H && numel(t)==N+1,'Unexpected episode length.');
        assert(abs(t(1))<=Limits.TimeTol && all(abs(diff(t)-Ts_RL)<=Limits.TimeTol));
        X=zeros(4,N+1);
        for q=1:4
            X(q,:)=ReplayRead(logs.getElement(stateNames{q}).Values,t,Limits.TimeTol)';
        end
        V=ReplayRead(logs.getElement('V_applied').Values,t(1:N),Limits.TimeTol);
        a=ReplayRead(logs.getElement('a_agent').Values,t(1:N),Limits.TimeTol);
        ext=ReplayRead(logs.getElement('a_external').Values,t(1:N),Limits.TimeTol);
        D=logical(ReplayRead(logs.getElement('isDone').Values,t,Limits.TimeTol));
        assert(all(isfinite([X(:);V;a;ext;r])),'Nonfinite state, action or reward.');
        assert(all(abs(X(:,1)-x0)<=Limits.ResetTol),'Reset mismatch.');
        commandError=max(abs(V-Vmax_RL*aRef(1:N)));
        assert(max(abs(ext-aRef(1:N)))<=1e-8 && max(abs(a-ext))<=1e-8 && ...
            max(abs(V-Vmax_RL*a))<=1e-8 && commandError<=Limits.CommandTol_V, ...
            'Replay action mismatch: check the From Workspace block and its connection.');
        assert(all(abs(V)<=Vmax_RL+1e-8),'Voltage limit exceeded.');
        assert(~any(D(1:end-1)) && (D(end) || N==H),'Unexpected termination.');
        if D(end), assert(abs(r(end)+P_fail_RL)<=1e-8,'Invalid terminal reward.'); end
        assert(all(r(~D(2:end))>0 & r(~D(2:end))<=R_max_RL+1e-8), ...
            'Invalid nonterminal reward.');
        Runs{p,s}=struct('Time',t,'State',X,'Action',a,'Voltage',V, ...
            'Reward',r,'IsDone',D,'Steps',N,'Failed',D(end), ...
            'TotalReward',sum(r),'CommandError_V',commandError,'WallTime_s',wall);
        row=row+1;
        runRows{row}=table(ProfileNames(p),Settings.Level(s),N,t(end),D(end), ...
            sum(r),max(abs(V)),commandError,wall,'VariableNames', ...
            {'Profile','Level','Steps','Duration_s','Failed','TotalReward', ...
            'PeakVoltage_V','CommandError_V','WallTime_s'});
        fprintf('%s | %s | steps=%d | failed=%d | reward=%.6f | %.2fs wall\n', ...
            ProfileNames(p),Settings.Level(s),N,D(end),sum(r),wall);
    end
end
ExploratoryRunSummary=vertcat(runRows{:});

%% 4. Compare trajectories to finest reference
% Different termination times fail strict equivalence; still report errors
% on the shared time interval to help diagnose such failures.
compareRows=cell(12,1); row=0;
for p=1:6
    ref=Runs{p,3};
    for s=1:2
        v=Runs{p,s}; M=min(v.Steps,ref.Steps);
        commonTime=all(abs(v.Time(1:M+1)-ref.Time(1:M+1))<=Limits.TimeTol);
        sameTime=commonTime && v.Steps==ref.Steps;
        sameOutcome=v.Failed==ref.Failed;
        if commonTime
            err=v.State(:,1:M+1)-ref.State(:,1:M+1);
            arm=max(abs(rad2deg(err(1,:)))); pend=max(abs(rad2deg(err(3,:))));
            vel=max(abs(err([2 4],:)),[],'all');
            volt=sqrt(mean((v.Voltage(1:M)-ref.Voltage(1:M)).^2));
            rewardCommon=abs(sum(v.Reward(1:M))-sum(ref.Reward(1:M)));
        else
            arm=NaN; pend=NaN; vel=NaN; volt=NaN; rewardCommon=NaN;
        end
        reward=abs(v.TotalReward-ref.TotalReward);
        passed=sameTime && sameOutcome && arm<=Limits.Angle_deg && ...
            pend<=Limits.Angle_deg && vel<=Limits.Velocity_rad_s && ...
            volt<=Limits.VoltageRMSTol_V && reward<=Limits.RewardTol;
        row=row+1;
        compareRows{row}=table(ProfileNames(p),Settings.Level(s),sameTime,sameOutcome, ...
            abs(v.Time(end)-ref.Time(end)),arm,pend,vel,volt,rewardCommon,reward,passed, ...
            'VariableNames',{'Profile','Level','SameTime','SameOutcome', ...
            'DurationDifference_s','MaxArmError_deg','MaxPendError_deg', ...
            'MaxVelocityError_rad_s','RMSVoltageDifference_V', ...
            'CommonRewardDifference','RewardDifference','Passed'});
    end
end
ExploratoryComparison=vertcat(compareRows{:});
ExploratoryNominalPassed=all(ExploratoryComparison.Passed(ExploratoryComparison.Level=="Nominal"));
ExploratoryFinePassed=all(ExploratoryComparison.Passed(ExploratoryComparison.Level=="Fine"));
disp(ExploratoryComparison); disp(ExploratoryRunSummary);
fprintf('Exploratory nominal vs finest: %d\n',ExploratoryNominalPassed);
fprintf('Exploratory fine vs finest: %d\n',ExploratoryFinePassed);

%% 5. Archive and plot
save(fullfile(outDir,'RL_Exploratory_Convergence_01.mat'), ...
    'ProfileNames','ProfileSummary','Actions','X0_replay','caseIDs','Settings', ...
    'Limits','Runs','ExploratoryComparison','ExploratoryRunSummary', ...
    'ExploratoryNominalPassed','ExploratoryFinePassed','Ts_RL','Vmax_RL');
fig=figure('Name','Exploratory Solver Convergence','Color','w','Position',[80 60 1350 800]);
tiledlayout(3,2,'TileSpacing','compact','Padding','compact');
for p=1:6
    nexttile; hold on;
    for s=1:3
        v=Runs{p,s};
        plot(v.Time,rad2deg(v.State(3,:)),'DisplayName',Settings.Level(s));
    end
    title(ProfileNames(p)); xlabel('Time [s]'); ylabel('Pendulum [deg]');
    legend('Location','best'); grid on;
end
sgtitle('Fixed-action exploratory trajectory convergence');
savefig(fig,fullfile(outDir,'RL_Exploratory_Convergence_01.fig'));
exportgraphics(fig,fullfile(outDir,'RL_Exploratory_Convergence_01.png'),'Resolution',180);
disp('EXPLORATORY CONVERGENCE COMPLETE - REVIEW RESULTS BEFORE FREEZING');

%% Local functions
function in=ReplayReset(in,x0,inputData,h,rt)
    in=setVariable(in,'x0_RL',x0);
    in=setVariable(in,'K_bench',zeros(1,4));
    in=setVariable(in,'useExternalBench',true);
    in=setVariable(in,'ReplayActionData',inputData);
    in=setModelParameter(in,'MaxStep',sprintf('%.17g',h), ...
        'RelTol',sprintf('%.17g',rt));
end
function values=ReplayRead(ts,t,tol)
    values=zeros(numel(t),1);
    for n=1:numel(t)
        idx=find(abs(ts.Time-t(n))<=tol,1,'last');
        assert(~isempty(idx),'Missing logged sample at %.9f s.',t(n));
        v=getdatasamples(ts,idx);
        assert(isscalar(v),'Expected scalar logged signal.');
        values(n)=double(v);
    end
end
