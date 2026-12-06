%% DODO Furuta - Step 02J.4: deterministic SAC checkpoint 225 benchmark
% Run from active RL folder. No training. Original classical archive untouched.
% Setup may clear workspace, so load the saved agent AFTER setup.
RL_Environment_Setup;
checkpointFile = 'Furuta_SAC_V1_Episode225.mat';
assert(isfile(checkpointFile),'Save episode 225 as Furuta_SAC_V1_Episode225.mat first.');
C = load(checkpointFile,'agentBest');
agentObj = C.agentBest;
agentObj.UseExplorationPolicy = false;
assert(abs(agentObj.AgentOptions.SampleTime-Ts_RL)<1e-12);
set_param('Furuta_RL_Stabilization/RL Agent','Agent','agentObj');
assert(strcmp(env.UseFastRestart,'off'));
B = load('RL_Classical_Benchmark_01.mat');
assert(isequal(size(B.X0_bench),[4 20]));
assert(abs(B.Ts_RL-Ts_RL)<1e-12 && B.MaxStepsPerEpisode==MaxStepsPerEpisode);
assert(B.Vmax_RL==Vmax_RL && B.P_fail_RL==P_fail_RL && B.R_max_RL==R_max_RL);
assert(isequal(B.Q_reward_RL,Q_reward_RL) && B.w_u_RL==w_u_RL && B.w_du_RL==w_du_RL);
assert(isequal(B.StabilityTolerance,[deg2rad(0.5);0.1;deg2rad(0.2);0.1]));
assert(B.StabilityHoldTime==0.5);
opts = rlSimulationOptions('MaxSteps',MaxStepsPerEpisode, ...
    'SimulationStorageType','memory','UseParallel',false);
nCases = size(B.X0_bench,2);
stateNames = {'theta0_raw','omega0_raw','theta1_raw','omega1_raw'};
required = [stateNames,{'V_applied','isDone'}];
T = B.StabilityTolerance;
H = B.StabilityHoldTime;
tol = B.tolTime;
originalResetFcn = env.ResetFcn;
% Metric order matches the per-case table below.
M = nan(nCases,15);
SAC_Trajectories = cell(nCases,1);
clockStart = tic;
try
    for k = 1:nCases
        xTest = B.X0_bench(:,k);
        env.ResetFcn = @(in)setVariable(in,'x0_RL',xTest);
        ex = sim(env,agentObj,opts);
        logs = ex.SimulationInfo(1).logsout;
        missing = setdiff(required,logs.getElementNames);
        assert(isempty(missing),'Missing logged signals: %s',strjoin(missing,', '));
        r = double(ex.Reward.Data(:));
        f = fieldnames(ex.Observation);
        assert(numel(f)==1);
        t = ex.Observation.(f{1}).Time(:);
        N = numel(r);
        assert(N>=1 && N<=MaxStepsPerEpisode && numel(t)==N+1);
        assert(abs(t(1))<=tol && all(abs(diff(t)-Ts_RL)<=tol));
        X = zeros(4,N+1);
        for j=1:4
            X(j,:) = readSamples(logs.getElement(stateNames{j}).Values,t,tol).';
        end
        V = readSamples(logs.getElement('V_applied').Values,t(1:N),tol);
        D = logical(readSamples(logs.getElement('isDone').Values,t,tol));
        assert(all(isfinite([X(:);V;r])));
        assert(all(abs(X(:,1)-xTest)<=B.resetTolerance),'Reset mismatch in case %d.',k);
        assert(all(abs(V)<=Vmax_RL+B.tolVoltage),'Voltage limit exceeded.');
        assert(~any(D(1:end-1)) && (D(end) || N==MaxStepsPerEpisode));
        assert(all(r>=-P_fail_RL-1e-8 & r<=R_max_RL+1e-8));
        if D(end), assert(abs(r(end)+P_fail_RL)<=1e-8); end
        assert(all(r(~D(2:end))>0));
        survived = N==MaxStepsPerEpisode && ~any(D);
        inside = all(abs(X)<=T,1);
        win = t>=t(end)-H-tol;
        stable = survived && all(inside(win));
        settle = NaN;
        if stable
            jLast = find(~inside,1,'last');
            if isempty(jLast), settle=0; else, settle=t(jLast+1)-t(1); end
        end
        arm = X(1,:).'; pend = X(3,:).';
        M(k,:) = [survived,stable,t(end)-t(1),sum(r),settle, ...
            max(abs(rad2deg(arm))),max(abs(rad2deg(pend))), ...
            max(abs(V)),sqrt(mean(V.^2)),sqrt(mean(diff([0;V]).^2)), ...
            trapz(t,abs(pend)),trapz(t,pend.^2), ...
            100*mean(abs(V)>=Vmax_RL-B.SaturationTolerance), ...
            rad2deg(arm(end)),rad2deg(pend(end))];
        SAC_Trajectories{k} = struct('Time',t,'State',X,'Voltage',V, ...
            'Reward',r,'IsDone',D,'InsideStabilityTolerance',inside);
        fprintf('Case %02d: R=%.4f | survived=%d | stabilized=%d | final arm=%+.4f deg\n', ...
            k,M(k,4),survived,stable,M(k,14));
    end
catch ME
    env.ResetFcn = originalResetFcn;
    rethrow(ME);
end
env.ResetFcn = originalResetFcn;
SACBenchmarkTime_s = toc(clockStart);
SACCaseResults = array2table([(1:nCases).' M], 'VariableNames', ...
    {'Case','Survived','Stabilized','Duration_s','Reward','Settling_s', ...
     'PeakArm_deg','PeakPend_deg','PeakVoltage_V','RMSVoltage_V', ...
     'RMSDeltaVoltage_V','PendIAE_rad_s','PendISE_rad2_s', ...
     'Saturation_pct','FinalArm_deg','FinalPend_deg'});
SACCaseResults.Survived = logical(SACCaseResults.Survived);
SACCaseResults.Stabilized = logical(SACCaseResults.Stabilized);
% Identical metrics and aggregation to original classical benchmark.
row = table("SAC ep225",100*mean(M(:,1)),mean(M(:,3)),mean(M(:,4)),std(M(:,4)), ...
    mean(M(:,6)),mean(M(:,7)),mean(M(:,8)),mean(M(:,9)),mean(M(:,10)), ...
    mean(M(:,11)),mean(M(:,12)),100*mean(M(:,2)),mean(M(:,5),'omitnan'),mean(M(:,13)), ...
    'VariableNames',B.BenchmarkSummary.Properties.VariableNames);
keep = ismember(string(B.BenchmarkSummary.Controller),["Pole Placement","Discrete LQR"]);
assert(nnz(keep)==2,'Missing classical reference rows.');
SACComparison = [B.BenchmarkSummary(keep,:);row];
% Diagnose arm steady-state regulation using the entire final holding window.
FinalWindowArmMax_deg = nan(nCases,1);
FinalWindowPendMax_deg = nan(nCases,1);
for k=1:nCases
    if SACCaseResults.Survived(k)
        tr = SAC_Trajectories{k};
        w = tr.Time>=tr.Time(end)-H-tol;
        FinalWindowArmMax_deg(k)=max(abs(rad2deg(tr.State(1,w))));
        FinalWindowPendMax_deg(k)=max(abs(rad2deg(tr.State(3,w))));
    end
end
SACCaseResults.FinalWindowArmMax_deg = FinalWindowArmMax_deg;
SACCaseResults.FinalWindowPendMax_deg = FinalWindowPendMax_deg;
disp(SACComparison); disp(SACCaseResults);
fprintf('Evaluation time %.3f s\n',SACBenchmarkTime_s);
% Non-overwriting output folder.
outDir = fullfile(pwd,['SAC_Matched_Ep225_' char(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))]);
assert(~isfolder(outDir)); mkdir(outDir);
X0_bench=B.X0_bench; StabilityTolerance=T; StabilityHoldTime=H;
save(fullfile(outDir,'SAC_Matched_Benchmark_01.mat'),'SACComparison', ...
    'SACCaseResults','SAC_Trajectories','SACBenchmarkTime_s','X0_bench', ...
    'StabilityTolerance','StabilityHoldTime','checkpointFile','Ts_RL','MaxStepsPerEpisode');
writetable(SACComparison,fullfile(outDir,'SACComparison.csv'));
writetable(SACCaseResults,fullfile(outDir,'SACCaseResults.csv'));
fig=figure('Name','SAC matched benchmark','Color','w','Position',[80 80 1300 850]);
tiledlayout(3,2,'TileSpacing','compact');
% Matched case 20 responses for all three primary controllers.
idxPP=find(string(B.ControllerNames)=="Pole Placement",1);
idxDL=find(string(B.ControllerNames)=="Discrete LQR",1);
traces={B.Trajectories{20,idxPP},B.Trajectories{20,idxDL},SAC_Trajectories{20}};
labels={'Pole Placement','Discrete LQR','SAC ep225'};
for j=1:3
    nexttile; hold on;
    for c=1:3
        tr=traces{c};
        if j==1, plot(tr.Time,rad2deg(tr.State(1,:)));
        elseif j==2, plot(tr.Time,rad2deg(tr.State(3,:)));
        else, stairs(tr.Time(1:end-1),tr.Voltage); end
    end
    grid on; xlabel('Time [s]');
    yl={'Arm [deg]','Pendulum [deg]','Voltage [V]'}; ylabel(yl{j});
    title('Matched case 20'); legend(labels,'Location','best');
end
nexttile; bar(1:nCases,SACCaseResults.Reward); grid on; xlabel('Case'); ylabel('Reward');
nexttile; bar(1:nCases,SACCaseResults.FinalArm_deg); hold on; yline(0.5,'--'); yline(-0.5,'--'); grid on; xlabel('Case'); ylabel('Final arm [deg]');
nexttile; bar(1:nCases,double(SACCaseResults.Stabilized)); ylim([0 1.1]); grid on; xlabel('Case'); ylabel('Full-state stabilization');
sgtitle('Episode 225 SAC - matched evaluation');
savefig(fig,fullfile(outDir,'SAC_Matched_Benchmark_01.fig'));
exportgraphics(fig,fullfile(outDir,'SAC_Matched_Benchmark_01.png'),'Resolution',200);
fprintf('Saved results: %s\n',outDir);

function y=readSamples(ts,t,tol)
    y=zeros(numel(t),1);
    for n=1:numel(t)
        idx=find(abs(ts.Time-t(n))<=tol,1,'last');
        assert(~isempty(idx),'Missing logged sample at %.9f s.',t(n));
        v=getdatasamples(ts,idx);
        assert(isscalar(v),'Expected scalar signal.');
        y(n)=double(v);
    end
end
