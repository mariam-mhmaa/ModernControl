%% Furuta Pendulum RL - Step 01I.7
% Compare zero voltage, untrained SAC, pole placement, continuous LQR,
% and discrete LQR using matched initial conditions (100 episodes).
% Requires the commissioned Furuta_RL_Benchmark.slx model.
% Run from the RL project folder. No training is performed.

%% 1. Environment initialization
RL_Environment_Setup;

mdlBench = 'Furuta_RL_Benchmark';
load_system(mdlBench);
agentBlockBench = [mdlBench '/RL Agent'];
set_param(agentBlockBench,'Agent','agentObj');

envBench = rlSimulinkEnv(mdlBench,agentBlockBench, ...
    obsInfo,actInfo,'UseFastRestart','off');

assert(isequal(size(K_PP_bench),[1 4]),'K_PP_bench must be 1-by-4.');
assert(isequal(size(K_LQR_bench),[1 4]),'K_LQR_bench must be 1-by-4.');
assert(Vmax_RL>0 && Ts_RL>0,'Invalid voltage or sample time.');

% Keep the agreed discrete LQR design available even if SystemParameters.mlx
% has not yet been updated. Use an existing configured gain when available.
if ~exist('K_DLQR_bench','var')
    Q_Bryson = diag([3.6476;0.1111;32.8281;0.25]);
    R_Bryson = 0.0069444;
    assert(exist('A_v','var')==1 && exist('B_v','var')==1, ...
        'Define the voltage-input matrices A_v and B_v in SystemParameters.mlx.');
    sys_d_bench = c2d(ss(A_v,B_v,eye(4),zeros(4,1)),Ts_RL,'zoh');
    [K_DLQR_bench,~,Poles_DLQR] = dlqr( ...
        sys_d_bench.A,sys_d_bench.B,Q_Bryson,R_Bryson);
    DLQRSource = 'Calculated in benchmark using agreed Bryson weights';
else
    DLQRSource = 'Existing K_DLQR_bench from environment setup';
end
assert(isequal(size(K_DLQR_bench),[1 4]),'K_DLQR_bench must be 1-by-4.');
assert(all(isfinite([K_PP_bench K_LQR_bench K_DLQR_bench])), ...
    'Invalid controller gain.');
assert(exist('A_v','var')==1 && exist('B_v','var')==1, ...
    'Voltage-input matrices A_v and B_v are required for stability checks.');
sys_d_bench = c2d(ss(A_v,B_v,eye(4),zeros(4,1)),Ts_RL,'zoh');
Poles_DLQR = eig(sys_d_bench.A-sys_d_bench.B*K_DLQR_bench);
assert(all(abs(Poles_DLQR)<1),'Discrete LQR fails nominal sampled stability check.');
fprintf('Discrete LQR source: %s\n',DLQRSource);
disp(K_DLQR_bench);
disp(Poles_DLQR);

%% 2. Matched initial conditions
rng(48,'twister');
N_bench = 20;
X0_bench = x0_min_RL + (x0_max_RL-x0_min_RL).*rand(4,N_bench);

%% 3. Controller definitions

ControllerNames = [
    "Zero Voltage"
    "Untrained SAC"
    "Pole Placement"
    "Continuous LQR"
    "Discrete LQR"
];

K_values = [
    zeros(1,4);
    zeros(1,4);
    K_PP_bench;
    K_LQR_bench;
    K_DLQR_bench
];

UseExternal = [
    true;
    false;
    true;
    true;
    true
];

N_controllers = numel(ControllerNames);

%% 4. Simulation configuration
agentObj.UseExplorationPolicy = true;
simOptsBench = rlSimulationOptions( ...
    'MaxSteps',MaxStepsPerEpisode, ...
    'SimulationStorageType','memory','UseParallel',false);

stateNames = {'theta0_raw','omega0_raw','theta1_raw','omega1_raw'};
requiredSignals = [stateNames, {'V_applied','isDone','a_agent','a_external'}];
resetTolerance = [1e-5;1e-4;1e-5;1e-4];
tolTime = 1e-9;
tolVoltage = 1e-8; % Keep strict action-to-voltage and bounds checks.
tolControllerCommand = 1e-5; % 10 microvolts: state-based command reconstruction only.

% Full-state stabilization criteria, evaluated at the agent sample instants.
StabilityTolerance = [deg2rad(0.5);0.1;deg2rad(0.2);0.1];
StabilityHoldTime = 0.5; % seconds
SaturationTolerance = 1e-6; % V, for counting near-limit commands
assert(MaxStepsPerEpisode*Ts_RL >= StabilityHoldTime, ...
    'Episode horizon must cover the stabilization hold window.');

%% 5. Preallocate results
sz = [N_bench,N_controllers];
TotalReward = nan(sz);
SurvivalTime = nan(sz);
Transitions = nan(sz);
Success = false(sz); % Full-horizon survival, not a settling-time criterion
StabilizationSuccess = false(sz);
SettlingTime = nan(sz); % Undefined for episodes that do not stabilize.
SaturationRate = nan(sz); % Percent of completed transitions near voltage limits.
PeakArm = nan(sz);
PeakPend = nan(sz);
PeakVoltage = nan(sz);
RMSVoltage = nan(sz);
RMSDeltaVoltage = nan(sz);
IAE_Pend = nan(sz);
ISE_Pend = nan(sz);
CommandError = nan(sz); % Not applicable to internal SAC policy
FinalArm = nan(sz);
FinalPend = nan(sz);
FinalDone = false(sz);
% Store sampled trajectories for subsequent matched-case analysis.
Trajectories = cell(sz);

%% 6. Run benchmark episodes
benchTimer = tic;
for c = 1:N_controllers
    fprintf('\n========================================\n');
    fprintf('Controller: %s\n',ControllerNames(c));
    fprintf('========================================\n');
    Ktest = K_values(c,:);
    useExternal = UseExternal(c);
    rng(49,'twister');

    for k = 1:N_bench
        xTest = X0_bench(:,k);
        envBench.ResetFcn = @(in) BenchmarkReset(in,xTest,Ktest,useExternal);
        expBench = sim(envBench,agentObj,simOptsBench);
        simOut = expBench.SimulationInfo(1);
        logs = simOut.logsout;

        missing = setdiff(requiredSignals,logs.getElementNames);
        assert(isempty(missing),'Missing logged signals: %s',strjoin(missing,', '));

        % N rewards correspond to N transitions and N+1 observations.
        r = double(expBench.Reward.Data(:));
        obsFields = fieldnames(expBench.Observation);
        assert(numel(obsFields)==1,'Expected one observation channel.');
        obsTS = expBench.Observation.(obsFields{1});
        t = obsTS.Time(:);
        N = numel(r);
        assert(N>=1 && N<=MaxStepsPerEpisode,'Unexpected episode length.');
        assert(numel(t)==N+1,'Observation/reward length mismatch.');
        assert(abs(t(1))<=tolTime,'Episode did not start at t=0.');
        assert(all(abs(diff(t)-Ts_RL)<=tolTime),'Sample time mismatch.');
        assert(all(isfinite(r)),'Invalid reward.');
        assert(all(r>=-P_fail_RL-1e-8 & r<=R_max_RL+1e-8),'Reward outside bounds.');

        % Recover the raw physical states at each agent sample instant.
        X = zeros(4,N+1);
        for j = 1:4
            ts = logs.getElement(stateNames{j}).Values;
            for n = 1:N+1
                X(j,n) = BenchRead(ts,t(n),tolTime);
            end
        end
        assert(all(isfinite(X),'all'),'Invalid physical state.');
        assert(all(abs(X(:,1)-xTest)<=resetTolerance),'Initial condition mismatch.');

        % Commands only exist for the N completed transitions.
        vTS = logs.getElement('V_applied').Values;
        dTS = logs.getElement('isDone').Values;
        aTS = logs.getElement('a_agent').Values;
        extTS = logs.getElement('a_external').Values;
        V = zeros(N,1);
        a = zeros(N,1);
        aExt = zeros(N,1);
        D = false(N+1,1);
        for n = 1:N
            V(n) = BenchRead(vTS,t(n),tolTime);
            a(n) = BenchRead(aTS,t(n),tolTime);
            aExt(n) = BenchRead(extTS,t(n),tolTime);
        end
        for n = 1:N+1
            D(n) = logical(BenchRead(dTS,t(n),tolTime));
        end
        assert(all(isfinite([V;a;aExt])),'Invalid action or voltage.');
        assert(all(abs(a)<=1+1e-8),'Action bound exceeded.');
        assert(all(abs(V)<=Vmax_RL+tolVoltage),'Voltage bound exceeded.');
        assert(all(abs(V-Vmax_RL*a)<=tolVoltage),'Agent-to-voltage mismatch.');
        assert(~any(D(1:end-1)),'Episode continued after a sampled failure.');
        assert(D(end) || N==MaxStepsPerEpisode,'Episode ended before failure or horizon.');
        if D(end)
            assert(abs(r(end)+P_fail_RL)<=1e-8,'Incorrect terminal reward.');
        end
        assert(all(r(~D(2:end))>0),'Incorrect nonterminal reward.');

        % Verify the actual external controller command, not just selection.
        if useExternal
            Vexpected = (-Ktest*X(:,1:N))';
            Vexpected = min(max(Vexpected,-Vmax_RL),Vmax_RL);
            CommandError(k,c) = max(abs(V-Vexpected));
            assert(CommandError(k,c)<=tolControllerCommand, ...
                'External controller voltage mismatch: %s, episode %d, error %.12g V (limit %.12g V).', ...
                char(ControllerNames(c)),k,CommandError(k,c),tolControllerCommand);
            assert(max(abs(a-aExt))<=1e-8,'External action pass-through mismatch.');
        end

        % Physical control metrics over the actual episode duration.
        arm = X(1,:)';
        pend = X(3,:)';
        TotalReward(k,c) = sum(r);
        Transitions(k,c) = N;
        SurvivalTime(k,c) = t(end)-t(1);
        Success(k,c) = N==MaxStepsPerEpisode && ~any(D);

        % Require all four states to remain within their individual limits
        % throughout the final 0.5 s (including the terminal observation).
        insideTolerance = all(abs(X)<=StabilityTolerance,1);
        finalWindow = t >= (t(end)-StabilityHoldTime-tolTime);
        StabilizationSuccess(k,c) = Success(k,c) && ...
            all(insideTolerance(finalWindow));

        % Earliest sampled time after the last tolerance violation, provided
        % the episode subsequently remains settled through the full horizon.
        if StabilizationSuccess(k,c)
            lastViolation = find(~insideTolerance,1,'last');
            if isempty(lastViolation)
                SettlingTime(k,c) = 0;
            else
                SettlingTime(k,c) = t(lastViolation+1)-t(1);
            end
        end
        SaturationRate(k,c) = ...
            100*mean(abs(V)>=Vmax_RL-SaturationTolerance);
        PeakArm(k,c) = max(abs(rad2deg(arm)));
        PeakPend(k,c) = max(abs(rad2deg(pend)));
        PeakVoltage(k,c) = max(abs(V));
        RMSVoltage(k,c) = sqrt(mean(V.^2));
        RMSDeltaVoltage(k,c) = sqrt(mean(diff([0;V]).^2));
        IAE_Pend(k,c) = trapz(t,abs(pend));
        ISE_Pend(k,c) = trapz(t,pend.^2);
        FinalArm(k,c) = rad2deg(arm(end));
        FinalPend(k,c) = rad2deg(pend(end));
        FinalDone(k,c) = D(end);
        Trajectories{k,c} = struct('Time',t,'State',X, ...
            'Voltage',V,'Action',a,'ExternalAction',aExt,'Reward',r,'IsDone',D, ...
            'InsideStabilityTolerance',insideTolerance, ...
            'Stabilized',StabilizationSuccess(k,c), ...
            'SettlingTime',SettlingTime(k,c),'SaturationRate_pct',SaturationRate(k,c));

        fprintf(['Episode %02d/%02d: Reward = %9.3f | Duration = %.3f s | ' ...
            'Survived = %d | Stabilized = %d | Saturation = %.1f%%\n'], ...
            k,N_bench,TotalReward(k,c),SurvivalTime(k,c),Success(k,c), ...
            StabilizationSuccess(k,c),SaturationRate(k,c));
    end
    if ~useExternal
        % In this run the external gain is zero. Ensure the internal policy
        % actually produced a nonzero command in at least one episode.
        assert(any(RMSVoltage(:,c)>tolVoltage), ...
            'Internal SAC produced only zero voltage; verify controller selection.');
    end
end
BenchmarkTime = toc(benchTimer);

%% 7. Summarize results
BenchmarkSummary = table(ControllerNames,100*mean(Success,1)', ...
    mean(SurvivalTime,1)',mean(TotalReward,1)',std(TotalReward,0,1)', ...
    mean(PeakArm,1)',mean(PeakPend,1)',mean(PeakVoltage,1)', ...
    mean(RMSVoltage,1)',mean(RMSDeltaVoltage,1)', ...
    mean(IAE_Pend,1)',mean(ISE_Pend,1)', ...
    'VariableNames',{'Controller','SuccessRate_pct','MeanDuration_s', ...
    'MeanReward','StdReward','MeanPeakArm_deg','MeanPeakPend_deg', ...
    'MeanPeakVoltage_V','MeanRMSVoltage_V','MeanRMSDeltaVoltage_V', ...
    'MeanPendIAE_rad_s','MeanPendISE_rad2_s'});

BenchmarkSummary.StabilizationRate_pct = 100*mean(StabilizationSuccess,1)';
BenchmarkSummary.MeanSettlingTime_s = mean(SettlingTime,1,'omitnan')';
BenchmarkSummary.MeanSaturationRate_pct = mean(SaturationRate,1)';

disp(BenchmarkSummary);
fprintf('SuccessRate_pct = full-horizon survival; settling means use stabilized episodes only.\n');
fprintf('Other means cover actual episode durations; compare failed vs surviving cases with care.\n');
disp('Maximum command error [V] (NaN = internal SAC, not applicable):');
disp(max(CommandError,[],1,'omitnan'));
fprintf('Total simulation/analysis time: %.3f s\n',BenchmarkTime);

%% 8. Save results before plotting
outputDir = fileparts(mfilename('fullpath'));
if isempty(outputDir), outputDir = pwd; end
resultsFile = fullfile(outputDir,'RL_Classical_Benchmark_01.mat');
save(resultsFile,'ControllerNames','K_values','UseExternal','X0_bench', ...
    'Ts_RL','MaxStepsPerEpisode','Q_reward_RL','w_u_RL','w_du_RL', ...
    'P_fail_RL','R_max_RL','TotalReward','SurvivalTime','Transitions', ...
    'Success','PeakArm','PeakPend','PeakVoltage','RMSVoltage', ...
    'RMSDeltaVoltage','IAE_Pend','ISE_Pend','CommandError', ...
    'FinalArm','FinalPend','FinalDone','Trajectories','BenchmarkTime', ...
    'StabilizationSuccess','SettlingTime','SaturationRate', ...
    'StabilityTolerance','StabilityHoldTime','SaturationTolerance', ...
    'tolControllerCommand','tolVoltage','tolTime','resetTolerance','Vmax_RL', ...
    'K_DLQR_bench','Poles_DLQR','DLQRSource','BenchmarkSummary');
fprintf('Results saved to: %s\n',resultsFile);

%% 9. Plot benchmark performance
fig = figure('Name','Furuta Classical Benchmark','Color','w');
set(fig,'Position',[80 60 1500 900]);
tiledlayout(4,3,'TileSpacing','compact','Padding','compact');
labels = categorical(ControllerNames);
labels = reordercats(labels,cellstr(ControllerNames));
values = {100*mean(Success,1)',mean(TotalReward,1)', ...
    mean(SurvivalTime,1)',mean(PeakArm,1)',mean(PeakPend,1)', ...
    mean(PeakVoltage,1)',mean(RMSVoltage,1)', ...
    mean(RMSDeltaVoltage,1)',mean(IAE_Pend,1)', ...
    100*mean(StabilizationSuccess,1)',mean(SettlingTime,1,'omitnan')', ...
    mean(SaturationRate,1)'};
plotTitles = {'Survival Success','Mean Reward','Survival Duration', ...
    'Peak Arm Angle','Peak Pendulum Angle','Peak Voltage', ...
    'RMS Voltage','Control Smoothness','Pendulum IAE', ...
    'Full-State Stabilization','Settling Time (Stabilized Only)','Voltage Saturation'};
yLabels = {'Success [%]','Cumulative Reward','Duration [s]', ...
    'Angle [deg]','Angle [deg]','Voltage [V]','Voltage [V]', ...
    'Voltage Change [V]','IAE [rad s]','Stabilization [%]', ...
    'Settling Time [s]','Saturated Transitions [%]'};
for j = 1:numel(values)
    nexttile;
    bar(labels,values{j});
    title(plotTitles{j});
    ylabel(yLabels{j});
    xtickangle(20);
    grid on;
    if ismember(j,[1 10 12]), ylim([0 105]); end
    if j==11
        ylim([0 MaxStepsPerEpisode*Ts_RL]);
        if all(isnan(values{j}))
            text(0.5,0.5,'No stabilized episodes','Units','normalized', ...
                'HorizontalAlignment','center');
        end
    end
end
sgtitle('Furuta RL - Classical Controller Benchmark');
savefig(fig,fullfile(outputDir,'RL_Classical_Benchmark_01.fig'));
exportgraphics(fig,fullfile(outputDir,'RL_Classical_Benchmark_01.png'),'Resolution',200);

disp('CLASSICAL CONTROLLER BENCHMARK COMPLETED');

%% Local functions
function in = BenchmarkReset(in,x0,Ktest,useExternal)
    in = setVariable(in,'x0_RL',x0);
    in = setVariable(in,'K_bench',Ktest);
    in = setVariable(in,'useExternalBench',useExternal);
end

function value = BenchRead(ts,tQuery,tol)
    idx = find(abs(ts.Time-tQuery)<=tol,1,'last');
    assert(~isempty(idx),'Missing sample at t = %.9f s.',tQuery);
    value = getdatasamples(ts,idx);
    value = value(:);
    assert(isscalar(value),'Expected scalar logged signal.');
end
