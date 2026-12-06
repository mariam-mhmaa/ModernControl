%% Step 11: calibrated original SAC vs hardware-fine-tuned SAC, no training
% Reset diagnostic revision. Run from the active RL folder.
% No persistent model changes; original reset tolerances are retained.
% RL_Environment_Setup may clear the workspace; load agents after it.
RL_Environment_Setup;
rootHW = pwd;
baseFileHW = fullfile(rootHW,'Furuta_SAC_V1_Episode225.mat');
candidateFileHW = fullfile(rootHW,'SAC_PP_Offline_Runs', ...
    '20261129_180633_972','SAC_HW_Candidate.mat');
if ~isfile(candidateFileHW)
    [f,p] = uigetfile('*.mat','Select the SAC_HW_Candidate.mat from the 200-step run');
    assert(~isequal(f,0),'Candidate selection cancelled.');
    candidateFileHW = fullfile(p,f);
end
assert(isfile(baseFileHW),'Original checkpoint not found.');
C0 = load(baseFileHW,'agentBest');
C1 = load(candidateFileHW,'agentCandidate','bias','Summary');
assert(isfield(C1,'agentCandidate') && isfield(C1,'bias'),'Incorrect candidate file.');
assert(isfield(C1,'Summary') && abs(C1.Summary.OriginCandidateVoltage-1.06559881567955)<1e-4, ...
    'Select the original 200-step hardware candidate, not a different run.');
SACArmBias = double(C1.bias(:));
assert(numel(SACArmBias)==5 && abs(SACArmBias(1)+0.020334491)<1e-7 && all(SACArmBias(2:end)==0));
agentCal = C0.agentBest;
agentCal.UseExplorationPolicy = false;
C1.agentCandidate.UseExplorationPolicy = false;
BHW = load(fullfile(rootHW,'RL_Classical_Benchmark_01.mat'));
assert(isequal(size(BHW.X0_bench),[4 20]),'Unexpected archived benchmark cases.');
assert(abs(Ts_RL-0.005)<1e-12 && MaxStepsPerEpisode==1000 && Vmax_RL==12);
assert(abs(BHW.Ts_RL-Ts_RL)<1e-12 && BHW.MaxStepsPerEpisode==MaxStepsPerEpisode);
assert(BHW.Vmax_RL==Vmax_RL && BHW.P_fail_RL==P_fail_RL && BHW.R_max_RL==R_max_RL);
assert(isequal(BHW.Q_reward_RL,Q_reward_RL) && BHW.w_u_RL==w_u_RL && BHW.w_du_RL==w_du_RL);
assert(abs(agentCal.AgentOptions.SampleTime-Ts_RL)<1e-12 && ...
    abs(C1.agentCandidate.AgentOptions.SampleTime-Ts_RL)<1e-12);
mdlHWBench = 'Furuta_RL_SAC_Calibrated';
load_system(mdlHWBench);
% Existing geometry must be repaired first if necessary (no geometry edits here).
if isfolder(fullfile(rootHW,'Furuta_Pendulum_URDF_Files'))
    addpath(genpath(fullfile(rootHW,'Furuta_Pendulum_URDF_Files')));
end
[HWBenchmarkSummary,HWCaseResults,HWBenchmarkFolder] = runMatched( ...
    mdlHWBench,agentCal,C1.agentCandidate,SACArmBias,BHW, ...
    baseFileHW,candidateFileHW,rootHW);
disp(HWBenchmarkSummary);
fprintf('Saved results: %s\n',HWBenchmarkFolder);

function [Summary,CaseResults,outDir] = runMatched(mdl,base,candidate,bias,B,baseFile,candidateFile,root)
blk=[mdl '/RL Agent'];
oldAgent=get_param(blk,'Agent');
restore=onCleanup(@()restoreAgent(blk,oldAgent,base)); %#ok<NASGU>
set_param(blk,'Agent','agentCal');
assignin('base','agentCal',base);
assignin('base','SACArmBias',bias);
% Keep the base-workspace value available for initialization callbacks.
baseHadX0 = evalin('base','exist(''x0_RL'',''var'') == 1');
baseOldX0 = [];
if baseHadX0, baseOldX0 = evalin('base','x0_RL'); end
restoreX0 = onCleanup(@()restoreBaseX0(baseHadX0,baseOldX0)); %#ok<NASGU>
mw = get_param(mdl,'ModelWorkspace');
localX0 = hasVariable(mw,'x0_RL');
fprintf('Reset variable in model workspace: %d\n',localX0);
fprintf('LoadInitialState: %s\n',get_param(mdl,'LoadInitialState'));
set_param(mdl,'SimulationCommand','update');
obsInfo=getObservationInfo(base); actInfo=getActionInfo(base);
obs2=getObservationInfo(candidate); act2=getActionInfo(candidate);
assert(isequal(obsInfo.Dimension,[5 1]) && isequal(obs2.Dimension,[5 1]));
assert(prod(actInfo.Dimension)==1 && prod(act2.Dimension)==1 && ...
    actInfo.LowerLimit==-1 && actInfo.UpperLimit==1 && act2.LowerLimit==-1 && act2.UpperLimit==1);
opts=rlSimulationOptions('MaxSteps',B.MaxStepsPerEpisode, ...
    'SimulationStorageType','memory','UseParallel',false);
X0=[zeros(4,1) B.X0_bench]; CaseID=(0:20).';
controllers=["Original SAC ep225";"SAC-HW-V1 (200 steps)"];
agents={base,candidate};
stateNames={'theta0_raw','omega0_raw','theta1_raw','omega1_raw'};
required=[stateNames {'V_applied','isDone'}];
T=B.StabilityTolerance; H=B.StabilityHoldTime; tol=B.tolTime;
outDir=fullfile(root,['SAC_HW_Matched_' char(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))]);
assert(~isfolder(outDir)); mkdir(outDir);
Trajectories=cell(21,2); CaseResults=table();
start=tic;
for k=1:21
    xTest=X0(:,k);
    for c=1:2
        a=agents{c}; a.UseExplorationPolicy=false;
        assignin('base','agentCal',a);
        env=rlSimulinkEnv(mdl,blk,obsInfo,actInfo,'UseFastRestart','off');
        assignin('base','x0_RL',xTest);
        env.ResetFcn=@(in)matchedReset(in,mdl,xTest,localX0);
        fprintf('Starting case %02d | %s | requested x0: %s\n', ...
            CaseID(k),char(controllers(c)),mat2str(xTest.',10));
        rng(54,'twister');
        ex=sim(env,a,opts);
        logs=ex.SimulationInfo(1).logsout;
        missing=setdiff(required,logs.getElementNames);
        assert(isempty(missing),'Missing logs: %s',strjoin(missing,', '));
        r=double(ex.Reward.Data(:)); N=numel(r);
        f=fieldnames(ex.Observation); assert(numel(f)==1);
        oTS=ex.Observation.(f{1}); t=oTS.Time(:);
        assert(N>=1 && N<=B.MaxStepsPerEpisode && numel(t)==N+1);
        assert(abs(t(1))<=tol && all(abs(diff(t)-B.Ts_RL)<=tol),'Time grid mismatch.');
        X=zeros(4,N+1);
        for j=1:4
            X(j,:)=readSamples(logs.getElement(stateNames{j}).Values,t,tol).';
        end
        V=readSamples(logs.getElement('V_applied').Values,t(1:N),tol);
        D=logical(readSamples(logs.getElement('isDone').Values,t,tol));
        assert(all(isfinite([X(:);V;r])),'Nonfinite trajectory.');
        initialError = X(:,1)-xTest;
        resetTol = B.resetTolerance(:);
        assert(numel(resetTol)==4,'Unexpected reset tolerance dimensions.');
        if any(abs(initialError)>resetTol)
            fprintf(2,'\nInitial state mismatch in case %02d | %s\n', ...
                CaseID(k),char(controllers(c)));
            ResetDiagnostic=table(string(stateNames(:)),xTest,X(:,1), ...
                initialError,resetTol,abs(initialError)<=resetTol, ...
                'VariableNames',{'State','Requested','Measured','Error','Tolerance','Pass'});
            disp(ResetDiagnostic);
            InitFcn = get_param(mdl,'InitFcn');
            LoadInitialState = get_param(mdl,'LoadInitialState');
            baseX0After = evalin('base','x0_RL');
            save(fullfile(outDir,'ResetDiagnostic.mat'),'ResetDiagnostic', ...
                'xTest','X','t','InitFcn','LoadInitialState','baseX0After','localX0');
            fprintf('Diagnostic saved to %s\n',fullfile(outDir,'ResetDiagnostic.mat'));
            error('Initial state mismatch. Benchmark stopped; do not relax reset tolerance.');
        end
        assert(all(abs(V)<=B.Vmax_RL+B.tolVoltage),'Voltage ceiling violated.');
        assert(~any(D(1:end-1)) && (D(end)||N==B.MaxStepsPerEpisode),'Unexpected termination.');
        % Check actual observation delivered to agent at reset, including bias.
        o0=double(getdatasamples(oTS,1)); o0=o0(:);
        expected=[X(1,1)/deg2rad(30);X(2,1)/5;X(3,1)/deg2rad(20);X(4,1)/5;0]+bias;
        assert(numel(o0)==5 && max(abs(o0-expected))<1e-5, ...
            'Initial policy observation mismatch: check calibrated Bias block and observation order.');
        survived=N==B.MaxStepsPerEpisode && ~any(D);
        if D(end)
            reason="Other/invalid";
            arm=abs(X(1,end))>=deg2rad(30)-1e-6;
            pend=abs(X(3,end))>=deg2rad(20)-1e-6;
            if arm && pend, reason="Arm + pendulum"; elseif arm, reason="Arm"; elseif pend, reason="Pendulum"; end
        else
            reason="Time limit";
        end
        insidePend=abs(X(3,:))<=T(3) & abs(X(4,:))<=T(4);
        insideAll=all(abs(X)<=T,1);
        win=t>=t(end)-H-tol;
        pendStable=survived && all(insidePend(win));
        fullStable=survived && all(insideAll(win));
        settle=NaN;
        if pendStable
            j=find(~insidePend,1,'last');
            if isempty(j),settle=0;else,settle=t(j+1)-t(1);end
        end
        pd=rad2deg(X(3,:)); ar=rad2deg(X(1,:));
        row=table(controllers(c),CaseID(k),rad2deg(xTest(1)),rad2deg(xTest(3)), ...
            survived,reason,t(end)-t(1),pendStable,fullStable,settle, ...
            sqrt(mean(pd.^2)),max(abs(pd)),max(abs(ar)),ar(end), ...
            max(abs(V)),sqrt(mean(V.^2)),sqrt(mean(diff([0;V]).^2)), ...
            100*mean(abs(V)>=B.Vmax_RL-B.SaturationTolerance),sum(r), ...
            'VariableNames',{'Controller','Case','InitialArm_deg','InitialPend_deg', ...
            'Survived','StopReason','Duration_s','PendStabilized','FullStabilized','PendSettling_s', ...
            'RMSPend_deg','PeakPend_deg','PeakArm_deg','FinalArm_deg','PeakVoltage_V', ...
            'RMSVoltage_V','RMSDeltaVoltage_V','Saturation_pct','Reward'});
        if isempty(CaseResults), CaseResults=row; else, CaseResults=[CaseResults;row]; end %#ok<AGROW>
        Trajectories{k,c}=struct('Time',t,'State',X,'Voltage',V,'Reward',r,'IsDone',D);
        fprintf('Case %02d | %s | %.3f s | RMS pend %.4f deg | %s\n', ...
            CaseID(k),char(controllers(c)),row.Duration_s,row.RMSPend_deg,char(reason));
    end
    % Preserve each completed pair even if a later simulation fails.
    save(fullfile(outDir,'PartialResults.mat'),'CaseResults','Trajectories','X0','CaseID','bias','baseFile','candidateFile');
end
Summary=table();
% Compare RMS over common surviving pairs as well as per-agent full-horizon successes.
common=CaseResults.Case(CaseResults.Controller==controllers(1)&CaseResults.Survived);
common=intersect(common,CaseResults.Case(CaseResults.Controller==controllers(2)&CaseResults.Survived));
for c=1:2
    q=CaseResults(CaseResults.Controller==controllers(c),:);
    archive=q(q.Case~=0,:); s=archive(archive.Survived,:);
    paired=archive(ismember(archive.Case,common),:);
    row=table(controllers(c),height(archive),100*mean(archive.Survived), ...
        mean(archive.Duration_s),100*mean(archive.PendStabilized),100*mean(archive.FullStabilized), ...
        mean(archive.PendSettling_s,'omitnan'),mean(archive.RMSPend_deg), ...
        height(s),mean(s.RMSPend_deg),height(paired),mean(paired.RMSPend_deg), ...
        mean(paired.RMSVoltage_V),mean(paired.RMSDeltaVoltage_V),mean(archive.PeakPend_deg), ...
        mean(archive.PeakArm_deg),mean(archive.Saturation_pct),mean(archive.Reward), ...
        'VariableNames',{'Controller','ArchivedCases','Survival_pct','MeanDuration_s', ...
        'PendStabilization_pct','FullStabilization_pct','MeanPendSettling_s','MeanRMSPendAll_deg', ...
        'SurvivingCases','MeanRMSPendSurvivors_deg','CommonSurvivingCases','PairedRMSPend_deg', ...
        'PairedRMSVoltage_V','PairedRMSDeltaVoltage_V','MeanPeakPend_deg','MeanPeakArm_deg', ...
        'MeanSaturation_pct','MeanReward'});
    if isempty(Summary), Summary=row; else, Summary=[Summary;row]; end %#ok<AGROW>
end
EquilibriumResults=CaseResults(CaseResults.Case==0,:);
Elapsed_s=toc(start);
save(fullfile(outDir,'HW_Matched_Benchmark.mat'),'Summary','CaseResults','EquilibriumResults', ...
    'Trajectories','X0','CaseID','bias','baseFile','candidateFile','Elapsed_s');
writetable(Summary,fullfile(outDir,'Summary.csv'));
writetable(CaseResults,fullfile(outDir,'CaseResults.csv'));
disp(EquilibriumResults); fprintf('Completed 42 simulations in %.2f s.\n',Elapsed_s);
try
    fig=figure('Name','Matched hardware SAC benchmark','Color','w');
    tiledlayout(3,2,'TileSpacing','compact');
    for k=[1 21]
        for j=1:3
            nexttile; hold on;
            for c=1:2
                tr=Trajectories{k,c};
                if j==1, plot(tr.Time,rad2deg(tr.State(3,:)),'LineWidth',1.1);
                elseif j==2, plot(tr.Time,rad2deg(tr.State(1,:)),'LineWidth',1.1);
                else, stairs(tr.Time(1:end-1),tr.Voltage,'LineWidth',1.1); end
            end
            yl={'Pendulum [deg]','Arm [deg]','Voltage [V]'};
            xlabel('Time [s]');ylabel(yl{j});grid on;title(sprintf('Case %02d',CaseID(k)));
            legend(controllers,'Location','best');
        end
    end
    savefig(fig,fullfile(outDir,'Comparison.fig'));
    exportgraphics(fig,fullfile(outDir,'Comparison.png'),'Resolution',180);
catch ME
    warning('Results saved; plotting failed: %s',ME.message);
end
end

function y=readSamples(ts,t,tol)
y=zeros(numel(t),1);
for n=1:numel(t)
    idx=find(abs(ts.Time-t(n))<=tol,1,'last');
    assert(~isempty(idx),'Missing log sample at %.9f s.',t(n));
    v=getdatasamples(ts,idx); assert(isscalar(v),'Expected scalar log.');
    y(n)=double(v);
end
end

function restoreAgent(blk,oldAgent,base)
assignin('base','agentCal',base);
set_param(blk,'Agent',oldAgent);
end


function in=matchedReset(in,mdl,x0,localX0)
% Global SimulationInput override for base workspace/data dictionary.
in=setVariable(in,'x0_RL',x0);
% A model workspace variable shadows the global override if it exists.
if localX0
    in=setVariable(in,'x0_RL',x0,'Workspace',mdl);
end
end

function restoreBaseX0(hadValue,value)
if hadValue
    assignin('base','x0_RL',value);
else
    evalin('base','clear x0_RL');
end
end
