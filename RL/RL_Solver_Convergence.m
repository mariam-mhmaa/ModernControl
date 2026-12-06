%% Furuta RL - Step 01I.8: Solver convergence study
% Requires the completed RL_Classical_Benchmark_01.mat archive and the
% commissioned Furuta_RL_Benchmark model. No controller retuning or training.
% The finest setting is a numerical reference, not exact ground truth.
RL_Environment_Setup;

%% 1. Load the matched benchmark cases and exact archived gains
outputDir = fileparts(mfilename('fullpath'));
if isempty(outputDir), outputDir = pwd; end
archive = fullfile(outputDir,'RL_Classical_Benchmark_01.mat');
assert(isfile(archive),'Missing benchmark archive: %s',archive);
ArchiveData = load(archive);
assert(abs(ArchiveData.Ts_RL-Ts_RL)<1e-12 && ArchiveData.MaxStepsPerEpisode==MaxStepsPerEpisode, ...
    'Current sampling period or horizon differs from archived benchmark.');
assert(ArchiveData.Vmax_RL==Vmax_RL && isequal(ArchiveData.Q_reward_RL,Q_reward_RL) && ...
    ArchiveData.w_u_RL==w_u_RL && ArchiveData.w_du_RL==w_du_RL && ...
    ArchiveData.P_fail_RL==P_fail_RL && ArchiveData.R_max_RL==R_max_RL, ...
    'Current action or reward parameters differ from archived benchmark.');
ControllerNames = ["Pole Placement";"Continuous LQR";"Discrete LQR"];
[found,columns] = ismember(ControllerNames,string(ArchiveData.ControllerNames));
assert(all(found),'Required controllers are missing from benchmark archive.');
K_values = ArchiveData.K_values(columns,:);
assert(size(ArchiveData.X0_bench,2)>=3,'At least three archived cases are required.');
[~,pendOrder] = sort(abs(ArchiveData.X0_bench(3,:)),'descend');
[~,armOrder] = sort(abs(ArchiveData.X0_bench(1,:)),'descend');
% Case 7 reproduced the sustained CLQR oscillation; add distinct high-angle cases.
assert(size(ArchiveData.X0_bench,2)>=7,'Expected at least seven archived cases.');
CaseIDs = 7;
for order = {pendOrder,armOrder}
    candidates = order{1};
    CaseIDs(end+1) = candidates(find(~ismember(candidates,CaseIDs),1)); %#ok<SAGROW>
end
X0_cases = ArchiveData.X0_bench(:,CaseIDs);
CaseSummary = table(CaseIDs',rad2deg(X0_cases(1,:))',rad2deg(X0_cases(3,:))', ...
    'VariableNames',{'BenchmarkCase','Arm_deg','Pendulum_deg'});
disp(CaseSummary);

%% 2. Solver settings (same controller sample time for every run)
mdlBench = 'Furuta_RL_Benchmark';
load_system(mdlBench);
agentBlockBench = [mdlBench '/RL Agent'];
set_param(agentBlockBench,'Agent','agentObj');
assert(strcmp(get_param(mdlBench,'SolverType'),'Variable-step'), ...
    'This study assumes a variable-step solver.');
SolverName = get_param(mdlBench,'Solver');
assert(strcmp(SolverName,'ode15s'),'Expected ode15s; current solver is %s.',SolverName);
fprintf('Benchmark configuration: Solver=%s, MaxStep=%s, RelTol=%s, AbsTol=%s\n', ...
    SolverName,get_param(mdlBench,'MaxStep'),get_param(mdlBench,'RelTol'), ...
    get_param(mdlBench,'AbsTol'));
% Numeric parameters are applied temporarily through each SimulationInput.
% Confirm baseline values agree with the model settings printed above.
Settings = table(["Nominal";"Fine";"Finest"], ...
    [Ts_RL/5;Ts_RL/10;Ts_RL/20],[1e-5;1e-6;1e-7], ...
    'VariableNames',{'Level','MaxStep_s','RelTol'});
disp(Settings);

envBench = rlSimulinkEnv(mdlBench,agentBlockBench,obsInfo,actInfo, ...
    'UseFastRestart','off');
opts = rlSimulationOptions('MaxSteps',MaxStepsPerEpisode, ...
    'SimulationStorageType','memory','UseParallel',false);
agentObj.UseExplorationPolicy = false;

%% 3. Run deterministic paired simulations
nC = numel(ControllerNames); nX = numel(CaseIDs); nS = height(Settings);
Runs = cell(nC,nX,nS);
StateNames = {'theta0_raw','omega0_raw','theta1_raw','omega1_raw'};
StabilityTolerance = ArchiveData.StabilityTolerance(:);
StabilityHoldTime = ArchiveData.StabilityHoldTime;
SaturationTolerance = ArchiveData.SaturationTolerance;
tolTime = 1e-9;
for c = 1:nC
    for k = 1:nX
        for s = 1:nS
            x0 = X0_cases(:,k); K = K_values(c,:);
            h = Settings.MaxStep_s(s); rt = Settings.RelTol(s);
            envBench.ResetFcn = @(in) SolverReset(in,x0,K,h,rt);
            timer = tic;
            experience = sim(envBench,agentObj,opts);
            wallTime = toc(timer);
            out = experience.SimulationInfo(1);
            logs = out.logsout;
            r = double(experience.Reward.Data(:));
            fields = fieldnames(experience.Observation);
            assert(numel(fields)==1,'Expected one observation channel.');
            obs = experience.Observation.(fields{1});
            t = obs.Time(:); N = numel(r);
            assert(N>=1 && N<=MaxStepsPerEpisode && numel(t)==N+1);
            assert(abs(t(1))<=tolTime && all(abs(diff(t)-Ts_RL)<=tolTime));
            X = zeros(4,N+1);
            for j = 1:4
                ts = logs.getElement(StateNames{j}).Values;
                X(j,:) = SolverRead(ts,t,tolTime)';
            end
            V = SolverRead(logs.getElement('V_applied').Values,t(1:N),tolTime);
            D = logical(SolverRead(logs.getElement('isDone').Values,t,tolTime));
            a = SolverRead(logs.getElement('a_agent').Values,t(1:N),tolTime);
            aExt = SolverRead(logs.getElement('a_external').Values,t(1:N),tolTime);
            assert(all(isfinite([X(:);V;a;aExt;r])),'Nonfinite signal.');
            assert(all(abs(X(:,1)-x0)<=[1e-5;1e-4;1e-5;1e-4]),'Reset mismatch.');
            assert(all(abs(V)<=Vmax_RL+1e-8),'Voltage limit exceeded.');
            assert(max(abs(a-aExt))<=1e-8 && max(abs(V-Vmax_RL*a))<=1e-8, ...
                'External action path mismatch.');
            Vexpected = min(max((-K*X(:,1:N))',-Vmax_RL),Vmax_RL);
            commandError = max(abs(V-Vexpected));
            assert(~any(D(1:end-1)) && (D(end) || N==MaxStepsPerEpisode), ...
                'Unexpected termination timing.');
            if D(end), assert(abs(r(end)+P_fail_RL)<=1e-8); end
            assert(all(r(~D(2:end))>0 & r(~D(2:end))<=R_max_RL+1e-8));
            survive = N==MaxStepsPerEpisode && ~any(D);
            inside = all(abs(X)<=StabilityTolerance,1);
            window = t>=t(end)-StabilityHoldTime-tolTime;
            stable = survive && all(inside(window));
            settling = NaN;
            if stable
                last = find(~inside,1,'last');
                if isempty(last), settling=0; else, settling=t(last+1); end
            end
            Runs{c,k,s} = struct('Time',t,'State',X,'Voltage',V,'Reward',r, ...
                'Done',D,'Survived',survive,'Stabilized',stable,'Settling_s',settling, ...
                'TotalReward',sum(r),'RMSVoltage',sqrt(mean(V.^2)), ...
                'RMSDeltaVoltage',sqrt(mean(diff([0;V]).^2)), ...
                'Saturation_pct',100*mean(abs(V)>=Vmax_RL-SaturationTolerance), ...
                'CommandError_V',commandError,'WallTime_s',wallTime);
            fprintf('%s | case %d | %s | R=%.3f | stable=%d | sat=%.2f%% | %.2fs wall\n', ...
                ControllerNames(c),CaseIDs(k),Settings.Level(s),sum(r),stable, ...
                Runs{c,k,s}.Saturation_pct,wallTime);
        end
    end
end

%% 4. Compare nominal and fine trajectories against the finest run
% Provisional engineering tolerances; not formal error bounds.
Limits = struct('Angle_deg',0.05,'Velocity_rad_s',0.05, ...
    'VoltageRMSDifference_V',0.05,'RewardDifference',1, ...
    'SaturationDifference_pp',1,'SettlingDifference_s',0.025, ...
    'CommandError_V',1e-5);
rows = cell(nC*nX*(nS-1),1); i=0;
for c=1:nC
    for k=1:nX
        ref=Runs{c,k,nS};
        for s=1:nS-1
            v=Runs{c,k,s}; i=i+1;
            sameTime=numel(v.Time)==numel(ref.Time) && ...
                all(abs(v.Time-ref.Time)<=tolTime);
            sameOutcome=v.Survived==ref.Survived && v.Stabilized==ref.Stabilized && ...
                v.Done(end)==ref.Done(end);
            if sameTime
                err=v.State-ref.State;
                armErr=max(abs(rad2deg(err(1,:))));
                pendErr=max(abs(rad2deg(err(3,:))));
                velErr=max(abs(err([2,4],:)),[],'all');
                voltErr=sqrt(mean((v.Voltage-ref.Voltage).^2));
            else
                armErr=NaN; pendErr=NaN; velErr=NaN; voltErr=NaN;
            end
            rewardErr=abs(v.TotalReward-ref.TotalReward);
            satErr=abs(v.Saturation_pct-ref.Saturation_pct);
            if v.Stabilized && ref.Stabilized
                settleErr=abs(v.Settling_s-ref.Settling_s);
            elseif ~v.Stabilized && ~ref.Stabilized
                settleErr=0; % Not applicable; do not penalize identical failure classifications.
            else
                settleErr=Inf;
            end
            maxCommandError=max(v.CommandError_V,ref.CommandError_V);
            passed=sameTime && sameOutcome && armErr<=Limits.Angle_deg && ...
                pendErr<=Limits.Angle_deg && velErr<=Limits.Velocity_rad_s && ...
                voltErr<=Limits.VoltageRMSDifference_V && rewardErr<=Limits.RewardDifference && ...
                satErr<=Limits.SaturationDifference_pp && settleErr<=Limits.SettlingDifference_s && ...
                maxCommandError<=Limits.CommandError_V;
            rows{i}=table(ControllerNames(c),CaseIDs(k),Settings.Level(s), ...
                sameTime,sameOutcome,armErr,pendErr,velErr,voltErr,rewardErr,satErr, ...
                settleErr,maxCommandError,passed,'VariableNames', ...
                {'Controller','Case','Level','SameTime','SameOutcome','MaxArmError_deg', ...
                'MaxPendError_deg','MaxVelocityError_rad_s','RMSVoltageDifference_V', ...
                'RewardDifference','SaturationDifference_pp','SettlingDifference_s', ...
                'MaxCommandError_V','Passed'});
        end
    end
end
SolverComparison=vertcat(rows{:});
disp(SolverComparison);
Primary=SolverComparison.Controller~="Continuous LQR";
PrimaryNominalPassed=all(SolverComparison.Passed(Primary & SolverComparison.Level=="Nominal"));
PrimaryFinePassed=all(SolverComparison.Passed(Primary & SolverComparison.Level=="Fine"));
StressPassed=all(SolverComparison.Passed(~Primary));
fprintf('Primary nominal vs finest: %d\n',PrimaryNominalPassed);
fprintf('Primary fine vs finest: %d\n',PrimaryFinePassed);
fprintf('Oscillating CLQR stress comparisons: %d\n',StressPassed);
% A failed stress comparison requires investigation, not automatic exclusion.

%% 5. Summarize actual run metrics and archive before plotting
rows=cell(nC*nX*nS,1); i=0;
for c=1:nC
    for k=1:nX
        for s=1:nS
            v=Runs{c,k,s}; i=i+1;
            rows{i}=table(ControllerNames(c),CaseIDs(k),Settings.Level(s), ...
                v.Survived,v.Stabilized,v.Settling_s,v.TotalReward,v.RMSVoltage, ...
                v.RMSDeltaVoltage,v.Saturation_pct,v.CommandError_V,v.WallTime_s, ...
                'VariableNames',{'Controller','Case','Level','Survived','Stabilized', ...
                'Settling_s','TotalReward','RMSVoltage_V','RMSDeltaVoltage_V', ...
                'Saturation_pct','CommandError_V','WallTime_s'});
        end
    end
end
SolverRunSummary=vertcat(rows{:});
disp(SolverRunSummary);
save(fullfile(outputDir,'RL_Solver_Convergence_01.mat'), ...
    'Runs','Settings','SolverName','CaseIDs','X0_cases','CaseSummary','K_values', ...
    'ControllerNames','SolverComparison','SolverRunSummary','Limits','Ts_RL', ...
    'PrimaryNominalPassed','PrimaryFinePassed','StressPassed');

%% 6. Plot the original diagnostic case, with all three solver levels
fig=figure('Name','Furuta Solver Convergence','Color','w','Position',[80 60 1450 850]);
tiledlayout(3,3,'TileSpacing','compact','Padding','compact');
for c=1:nC
    for j=1:3
        nexttile((j-1)*nC+c); hold on;
        for s=1:nS
            v=Runs{c,1,s};
            if j==1
                plot(v.Time,rad2deg(v.State(1,:)),'DisplayName',Settings.Level(s));
            elseif j==2
                plot(v.Time,rad2deg(v.State(3,:)),'DisplayName',Settings.Level(s));
            else
                stairs(v.Time(1:end-1),v.Voltage,'DisplayName',Settings.Level(s));
            end
        end
        if j==1, title(ControllerNames(c)); ylabel('Arm [deg]'); legend('Location','best');
        elseif j==2, ylabel('Pendulum [deg]');
        else, ylabel('Voltage [V]'); xlabel('Time [s]'); end
        grid on;
    end
end
sgtitle('Solver convergence: matched diagnostic case 7');
savefig(fig,fullfile(outputDir,'RL_Solver_Convergence_01.fig'));
exportgraphics(fig,fullfile(outputDir,'RL_Solver_Convergence_01.png'),'Resolution',180);
disp('SOLVER CONVERGENCE STUDY COMPLETED - REVIEW COMPARISONS BEFORE SELECTING SETTINGS');

%% Local functions
function in=SolverReset(in,x0,K,h,rt)
    in=setVariable(in,'x0_RL',x0);
    in=setVariable(in,'K_bench',K);
    in=setVariable(in,'useExternalBench',true);
    in=setModelParameter(in,'MaxStep',sprintf('%.17g',h),'RelTol',sprintf('%.17g',rt));
end
function values=SolverRead(ts,t,tol)
    values=zeros(numel(t),1);
    for n=1:numel(t)
        idx=find(abs(ts.Time-t(n))<=tol,1,'last');
        assert(~isempty(idx),'Missing logged sample at %.9f s.',t(n));
        v=getdatasamples(ts,idx);
        assert(isscalar(v),'Expected scalar logged signal.');
        values(n)=double(v);
    end
end
