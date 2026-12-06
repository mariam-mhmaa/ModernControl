%% Furuta Pendulum RL
% Step 01I.1 - Interface and Numerical Validation

%% Environment initialization

RL_Environment_Setup;

%% Reproducibility

rng(seed_RL, 'twister');

%% Test 01 - Environment interface

validateEnvironment(env);

disp('TEST 01: Environment interface PASSED');

%% Test 02 - Multiple untrained agent simulations

N_test = 10;

agentObj.UseExplorationPolicy = true;

simOpts = rlSimulationOptions( ...
    'MaxSteps', MaxStepsPerEpisode);

EpisodeSteps = zeros(N_test,1);
EpisodeReward = zeros(N_test,1);
TerminalFlag = false(N_test,1);

tic;

for k = 1:N_test

    experience = sim(env, agentObj, simOpts);

    rewards = experience.Reward.Data;
    done = experience.IsDone.Data;

    % Numerical reward validation
    assert(~isempty(rewards), ...
        'Empty reward signal.');

    assert(all(isfinite(rewards(:))), ...
        'Invalid reward detected.');

    % Reward bounds
    assert(all(rewards(:) <= R_max_RL + 1e-8), ...
        'Reward exceeds upper bound.');

    assert(all(rewards(:) >= -P_fail_RL - 1e-8), ...
        'Reward exceeds lower bound.');

    % Record episode results
    EpisodeSteps(k) = numel(rewards);
    EpisodeReward(k) = sum(rewards(:));
    TerminalFlag(k) = logical(done(end));

    fprintf('Episode %02d completed.\n', k);

end

ValidationTime = toc;

%% Display validation results

ValidationResults = table( ...
    (1:N_test)', ...
    EpisodeSteps, ...
    EpisodeReward, ...
    TerminalFlag, ...
    'VariableNames', ...
    {'Episode','Steps','TotalReward','Terminated'});

disp(ValidationResults);

fprintf('Total validation time: %.3f s\n', ...
    ValidationTime);

disp('TEST 02: Numerical reward validation PASSED');

%% Step 01I.2 - Initial Condition Validation

rng(43, 'twister');

% Preserve the original environment reset function
originalResetFcn = env.ResetFcn;

% Deterministic test cases
X_det = [
    deg2rad(0),    0,    deg2rad(0),    0;
    deg2rad(5),    0,    deg2rad(0),    0;
    deg2rad(0),    0,    deg2rad(5),    0;
    deg2rad(-5),   0,    deg2rad(-5),   0;
    deg2rad(3),    0.2,  deg2rad(-4),  -0.3;
    deg2rad(-3),  -0.2,  deg2rad(4),    0.3
]';

N_det = size(X_det,2);
N_rand = 20;
N_total = N_det + N_rand;

% Normalization scales
scale = [
    theta0_scale;
    omega0_scale;
    theta1_scale;
    omega1_scale
];

% Proposed numerical acceptance tolerances
tol = [
    1e-5;   % Arm angle [rad]
    1e-4;   % Arm velocity [rad/s]
    1e-5;   % Pendulum angle [rad]
    1e-4    % Pendulum velocity [rad/s]
];

% Preallocate results
X_requested = zeros(4,N_total);
X_measured = zeros(4,N_total);
X_error = zeros(4,N_total);

A_initial = zeros(N_total,1);
Passed = false(N_total,1);

simOptsReset = rlSimulationOptions( ...
    'MaxSteps', 2, ...
    'SimulationStorageType', 'memory', ...
    'UseParallel', false);

try

    for k = 1:N_total

        % Select deterministic or randomized reset
        if k <= N_det

            xTest = X_det(:,k);

            env.ResetFcn = @(in) LoggedFurutaReset( ...
                in, xTest, xTest);

        else

            env.ResetFcn = @(in) LoggedFurutaReset( ...
                in, x0_min_RL, x0_max_RL);

        end

        % Clear previous diagnostic value
        clear x0_requested_check

        % Execute short simulation
        expReset = sim(env, agentObj, simOptsReset);

        % Read requested initial conditions
        X_requested(:,k) = x0_requested_check(:);

        % Retrieve original logged observation
        simOut = expReset.SimulationInfo(1);

        obsSignal = simOut.logsout.getElement('obs_raw');

        obsTS = obsSignal.Values;

        % Confirm initial sample is at time zero
        assert(abs(obsTS.Time(1)) < 1e-9, ...
            'Initial observation is not at t = 0.');

        % Extract first observation
        obs0 = getdatasamples(obsTS,1);
        obs0 = obs0(:);

        assert(numel(obs0) == 5, ...
            'Incorrect observation dimension.');

        assert(all(isfinite(obs0)), ...
            'Invalid initial observation.');

        % Convert normalized observations to physical states
        X_measured(:,k) = obs0(1:4).*scale;

        % Initial previous action
        A_initial(k) = obs0(5);

        % Calculate initial state error
        X_error(:,k) = ...
            X_measured(:,k) - X_requested(:,k);

        % Evaluate acceptance criteria
        Passed(k) = ...
            all(abs(X_error(:,k)) <= tol) && ...
            abs(A_initial(k)) <= 1e-8;

        fprintf('Reset test %02d/%02d: Passed = %d\n', ...
            k, N_total, Passed(k));

    end

catch ME

    % Restore original reset even if an error occurs
    env.ResetFcn = originalResetFcn;
    rethrow(ME);

end

% Restore original randomized reset function
env.ResetFcn = originalResetFcn;

%% Display individual test results

ResetResults = table( ...
    (1:N_total)', ...
    rad2deg(X_requested(1,:))', ...
    rad2deg(X_measured(1,:))', ...
    rad2deg(X_requested(3,:))', ...
    rad2deg(X_measured(3,:))', ...
    A_initial, ...
    Passed, ...
    'VariableNames', { ...
    'Test', ...
    'ArmRequested_deg', ...
    'ArmMeasured_deg', ...
    'PendRequested_deg', ...
    'PendMeasured_deg', ...
    'InitialAction', ...
    'Passed'});

disp(ResetResults);

%% Summarize maximum initialization errors

MaxError = max(abs(X_error),[],2);

ErrorSummary = table( ...
    MaxError, ...
    tol, ...
    MaxError <= tol, ...
    'VariableNames', ...
    {'MaximumError','Tolerance','Passed'}, ...
    'RowNames', ...
    {'Theta0','Omega0','Theta1','Omega1'});

disp(ErrorSummary);

%% Check randomized initial conditions

X_random = X_requested(:,N_det+1:end);

assert(all(X_random >= x0_min_RL,'all'));
assert(all(X_random <= x0_max_RL,'all'));

assert(size(unique(X_random','rows'),1) == N_rand, ...
    'Repeated randomized initial conditions detected.');

%% Overall test result

fprintf('\nReset tests passed: %d/%d\n', ...
    sum(Passed), N_total);

assert(all(Passed), ...
    'Initial condition validation FAILED.');

disp('TEST 03: Initial condition validation PASSED');

%% Initial Condition Validation Plots

figure('Name','Furuta RL - Reset Accuracy', ...
       'Color','w');

names = {
    'Arm Angle'
    'Arm Velocity'
    'Pendulum Angle'
    'Pendulum Velocity'
};

units = {'rad','rad/s','rad','rad/s'};

tiledlayout(2,2);

for i = 1:4

    nexttile;

    scatter(X_requested(i,:), ...
            X_measured(i,:), 35, 'filled');

    hold on;

    vmin = min(X_requested(i,:));
    vmax = max(X_requested(i,:));

    plot([vmin vmax], [vmin vmax], ...
         'k--','LineWidth',1.5);

    xlabel(['Requested [' units{i} ']']);
    ylabel(['Measured [' units{i} ']']);

    title(names{i});

    grid on;
    axis equal;

end

sgtitle('Requested vs. Measured Initial States');

%% Step 01I.3 - Observation Accuracy Validation

rng(44,'twister');

N_obs_test = 10;
tol_obs = 1e-8;
tol_time = 1e-9;

% Independent normalization vector
scale = [
    theta0_scale;
    omega0_scale;
    theta1_scale;
    omega1_scale;
    1
];

signalNames = {
    'theta0_raw'
    'omega0_raw'
    'theta1_raw'
    'omega1_raw'
    'a_prev'
};

% Preallocate results
MaxObsError = zeros(N_obs_test,5);
MaxSafeError = zeros(N_obs_test,1);
NumSamples = zeros(N_obs_test,1);
PassedObs = false(N_obs_test,1);

AllObsExpected = [];
AllObsActual = [];
AllObsError = [];

agentObj.UseExplorationPolicy = true;

simOptsObs = rlSimulationOptions( ...
    'MaxSteps', MaxStepsPerEpisode, ...
    'SimulationStorageType','memory', ...
    'UseParallel',false);

for k = 1:N_obs_test

    %% Simulate one episode

    expObs = sim(env,agentObj,simOptsObs);

    simOut = expObs.SimulationInfo(1);
    logs = simOut.logsout;

    %% Retrieve actual agent observations

    obsFields = fieldnames(expObs.Observation);

    assert(numel(obsFields) == 1, ...
        'Expected one observation channel.');

    obsTS = expObs.Observation.(obsFields{1});

    t = obsTS.Time(:);
    N = numel(t);

    assert(N >= 2, ...
        'Insufficient observation samples.');

    assert(abs(t(1)) <= tol_time, ...
        'Initial observation is not at t = 0.');

    assert(all(abs(diff(t)-Ts_RL) <= tol_time), ...
        'Observation sample time mismatch.');

    %% Retrieve independently logged signals

    rawTS = cell(5,1);

    for j = 1:5
        sig = logs.getElement(signalNames{j});
        rawTS{j} = sig.Values;
    end

    safeSig = logs.getElement('obs_safe');
    safeTS = safeSig.Values;

    obsExpected = zeros(5,N);
    obsActual = zeros(5,N);
    obsSafe = zeros(5,N);

    %% Validate at each agent sample instant

    for n = 1:N

        raw = zeros(5,1);

        for j = 1:5

            raw(j) = ReadLoggedSample( ...
                rawTS{j},t(n),tol_time);

        end

        obsExpected(:,n) = raw./scale;

        sample = getdatasamples(obsTS,n);
        obsActual(:,n) = sample(:);

        sampleSafe = ReadLoggedSample( ...
            safeTS,t(n),tol_time);

        obsSafe(:,n) = sampleSafe(:);

    end

    %% Numerical checks

    assert(all(isfinite(obsExpected),'all'), ...
        'Invalid raw signal detected.');

    assert(all(isfinite(obsActual),'all'), ...
        'Invalid agent observation detected.');

    assert(all(isfinite(obsSafe),'all'), ...
        'Invalid safe observation detected.');

    %% Calculate observation errors

    obsError = obsActual - obsExpected;

    MaxObsError(k,:) = ...
        max(abs(obsError),[],2)';

    MaxSafeError(k) = ...
        max(abs(obsActual-obsSafe),[],'all');

    NumSamples(k) = N;

    PassedObs(k) = ...
        all(MaxObsError(k,:) <= tol_obs) && ...
        MaxSafeError(k) <= tol_obs;

    %% Archive samples

    AllObsExpected = ...
        [AllObsExpected, obsExpected];

    AllObsActual = ...
        [AllObsActual, obsActual];

    AllObsError = ...
        [AllObsError, obsError];

    fprintf(['Observation test %02d/%02d: ' ...
        '%d samples, error = %.3e, Passed = %d\n'], ...
        k,N_obs_test,N, ...
        max(MaxObsError(k,:)),PassedObs(k));

end

%% Display episode results

ObservationResults = table( ...
    (1:N_obs_test)', ...
    NumSamples, ...
    max(MaxObsError,[],2), ...
    MaxSafeError, ...
    PassedObs, ...
    'VariableNames', {
    'Episode'
    'Samples'
    'MaximumError'
    'SafeSignalError'
    'Passed'
    });

disp(ObservationResults);

%% Individual observation accuracy

OverallMaxError = max(MaxObsError,[],1)';

ObservationErrorSummary = table( ...
    OverallMaxError, ...
    repmat(tol_obs,5,1), ...
    OverallMaxError <= tol_obs, ...
    'VariableNames', {
    'MaximumError'
    'Tolerance'
    'Passed'
    }, ...
    'RowNames', {
    'Theta0'
    'Omega0'
    'Theta1'
    'Omega1'
    'PreviousAction'
    });

disp(ObservationErrorSummary);

fprintf('Total observation samples: %d\n', ...
    sum(NumSamples));

fprintf('Observation tests passed: %d/%d\n', ...
    sum(PassedObs),N_obs_test);

assert(all(PassedObs), ...
    'Observation validation FAILED.');

disp('TEST 04: Observation validation PASSED');

%% Observation Accuracy Visualization

figure('Name','RL Observation Validation', ...
       'Color','w');

tiledlayout(2,3);

obsNames = {
    'Normalized Arm Angle'
    'Normalized Arm Velocity'
    'Normalized Pendulum Angle'
    'Normalized Pendulum Velocity'
    'Previous Action'
};

for j = 1:5

    nexttile;

    scatter(AllObsExpected(j,:), ...
            AllObsActual(j,:), ...
            12,'filled');

    hold on;

    lo = min(AllObsExpected(j,:));
    hi = max(AllObsExpected(j,:));

    plot([lo hi],[lo hi], ...
        'k--','LineWidth',1.5);

    xlabel('Expected');
    ylabel('Actual');

    title(obsNames{j});

    grid on;
    axis equal;

end

nexttile;

bar(OverallMaxError);

xticklabels({
    'Theta0'
    'Omega0'
    'Theta1'
    'Omega1'
    'aPrev'
});

ylabel('Maximum Absolute Error');

title('Observation Errors');

yline(tol_obs,'r--','Tolerance');

grid on;

sgtitle('Furuta RL - Observation Accuracy');


%% Step 01I.4 - Action Saturation and Timing Validation

rng(45,'twister');

N_action_test = 10;

tol_action = 1e-8;
tol_voltage = 1e-8;
tol_time = 1e-9;

agentObj.UseExplorationPolicy = true;

simOptsAction = rlSimulationOptions( ...
    'MaxSteps',MaxStepsPerEpisode, ...
    'SimulationStorageType','memory', ...
    'UseParallel',false);

%% Preallocate results

MaxActionViolation = zeros(N_action_test,1);
MaxGainError = zeros(N_action_test,1);
MaxSaturationError = zeros(N_action_test,1);
MaxVoltageViolation = zeros(N_action_test,1);

MaxPrevError = zeros(N_action_test,1);
MaxPrev2Error = zeros(N_action_test,1);

ActionSamples = zeros(N_action_test,1);
ActionChanges = zeros(N_action_test,1);

PassedAction = false(N_action_test,1);

%% Run validation episodes

for k = 1:N_action_test

    expAction = sim(env,agentObj,simOptsAction);

    simOut = expAction.SimulationInfo(1);
    logs = simOut.logsout;

    %% Retrieve logged signals

    actionTS = logs.getElement('a_agent').Values;
    VreqTS = logs.getElement('V_req').Values;
    VappTS = logs.getElement('V_applied').Values;

    prevTS = logs.getElement('a_prev').Values;
    prev2TS = logs.getElement('a_prev2').Values;

    %% Obtain agent execution timestamps

    obsFields = fieldnames(expAction.Observation);

    obsTS = expAction.Observation.(obsFields{1});

    t = obsTS.Time(:);
    N = numel(t);

    assert(N >= 2, ...
        'Insufficient observation samples.');

    assert(abs(t(1)) <= tol_time);

    assert(all(abs(diff(t)-Ts_RL) <= tol_time), ...
        'Agent sample time mismatch.');

    %% Preallocate episode signals

    % N observations correspond to N-1 transitions.
    a = zeros(N-1,1);
    Vreq = zeros(N-1,1);
    Vapp = zeros(N-1,1);

    aPrev = zeros(N,1);
    aPrev2 = zeros(N,1);

    %% Extract action and voltage signals

    for n = 1:N-1

        a(n) = ReadLoggedSample( ...
            actionTS,t(n),tol_time);

        Vreq(n) = ReadLoggedSample( ...
            VreqTS,t(n),tol_time);

        Vapp(n) = ReadLoggedSample( ...
            VappTS,t(n),tol_time);

    end

    %% Extract action history

    for n = 1:N

        aPrev(n) = ReadLoggedSample( ...
            prevTS,t(n),tol_time);

        aPrev2(n) = ReadLoggedSample( ...
            prev2TS,t(n),tol_time);

    end

    %% Check numerical validity

    assert(all(isfinite( ...
        [a; Vreq; Vapp; aPrev; aPrev2])), ...
        'Invalid action or voltage detected.');

    %% Independently calculate expected voltages

    Vreq_expected = Vmax_RL*a;

    Vapp_expected = min( ...
        max(Vreq_expected,-Vmax_RL), ...
        Vmax_RL);

    %% Independently reconstruct action history

    aApplied = Vapp/Vmax_RL;

    aPrev_expected = [0; aApplied];

    aPrev2_expected = [
        0;
        0;
        aApplied(1:end-1)
    ];

    %% Calculate errors

    MaxActionViolation(k) = ...
        max([0; abs(a)-1]);

    MaxGainError(k) = ...
        max(abs(Vreq-Vreq_expected));

    MaxSaturationError(k) = ...
        max(abs(Vapp-Vapp_expected));

    MaxVoltageViolation(k) = ...
        max([0; abs(Vapp)-Vmax_RL]);

    MaxPrevError(k) = ...
        max(abs(aPrev-aPrev_expected));

    MaxPrev2Error(k) = ...
        max(abs(aPrev2-aPrev2_expected));

    %% Verify all logged voltage samples

    assert(all(isfinite(VappTS.Data(:))), ...
        'Invalid applied voltage.');

    assert(all(abs(VappTS.Data(:)) <= ...
        Vmax_RL + tol_voltage), ...
        'Applied voltage limit exceeded.');

    %% Record episode statistics

    ActionSamples(k) = N-1;

    ActionChanges(k) = ...
        nnz(abs(diff(a)) > tol_action);

    PassedAction(k) = ...
        MaxActionViolation(k) <= tol_action && ...
        MaxGainError(k) <= tol_voltage && ...
        MaxSaturationError(k) <= tol_voltage && ...
        MaxVoltageViolation(k) <= tol_voltage && ...
        MaxPrevError(k) <= tol_action && ...
        MaxPrev2Error(k) <= tol_action;

    fprintf(['Action test %02d/%02d: ' ...
        '%d transitions, Passed = %d\n'], ...
        k,N_action_test,N-1,PassedAction(k));

end

%% Display individual episode results

ActionResults = table( ...
    (1:N_action_test)', ...
    ActionSamples, ...
    MaxActionViolation, ...
    MaxGainError, ...
    MaxSaturationError, ...
    MaxVoltageViolation, ...
    MaxPrevError, ...
    MaxPrev2Error, ...
    PassedAction, ...
    'VariableNames', {
    'Episode'
    'Transitions'
    'ActionViolation'
    'GainError'
    'SaturationError'
    'VoltageViolation'
    'PrevActionError'
    'Prev2ActionError'
    'Passed'
    });

disp(ActionResults);

%% Overall error summary

ActionMaxErrors = [
    max(MaxActionViolation);
    max(MaxGainError);
    max(MaxSaturationError);
    max(MaxVoltageViolation);
    max(MaxPrevError);
    max(MaxPrev2Error)
];

ActionTolerances = [
    tol_action;
    tol_voltage;
    tol_voltage;
    tol_voltage;
    tol_action;
    tol_action
];

ActionErrorSummary = table( ...
    ActionMaxErrors, ...
    ActionTolerances, ...
    ActionMaxErrors <= ActionTolerances, ...
    'VariableNames', {
    'MaximumError'
    'Tolerance'
    'Passed'
    }, ...
    'RowNames', {
    'ActionBounds'
    'VoltageGain'
    'VoltageSaturation'
    'VoltageBounds'
    'PreviousAction'
    'SecondPreviousAction'
    });

disp(ActionErrorSummary);

%% Overall acceptance checks

fprintf('Total action transitions: %d\n', ...
    sum(ActionSamples));

fprintf('Total action changes: %d\n', ...
    sum(ActionChanges));

fprintf('Action tests passed: %d/%d\n', ...
    sum(PassedAction),N_action_test);

assert(sum(ActionChanges) > 0, ...
    'Insufficient action variation for timing validation.');

assert(all(PassedAction), ...
    'Action and timing validation FAILED.');

disp('TEST 05A: Closed-loop action validation PASSED');

%% Action Timing Visualization

figure('Name','RL Action Validation', ...
       'Color','w');

tiledlayout(3,1);

%% Agent action

nexttile;

stairs(t(1:end-1),a,'LineWidth',1.5);

hold on;

yline(1,'r--');
yline(-1,'r--');

ylabel('Action');
title('Normalized Agent Action');

grid on;

%% Motor voltage

nexttile;

stairs(t(1:end-1),Vreq, ...
    'LineWidth',1.5);

hold on;

stairs(t(1:end-1),Vapp,'--', ...
    'LineWidth',1.5);

yline(Vmax_RL,'r--');
yline(-Vmax_RL,'r--');

ylabel('Voltage [V]');

legend('Requested','Applied');

title('Motor Voltage Verification');

grid on;

%% Action history

nexttile;

stairs(t,aPrev,'LineWidth',1.5);

hold on;

stairs(t,aPrev_expected,'--', ...
    'LineWidth',1.5);

stairs(t,aPrev2,'LineWidth',1.5);

stairs(t,aPrev2_expected,'--', ...
    'LineWidth',1.5);

xlabel('Time [s]');
ylabel('Normalized Action');

legend( ...
    'Previous Actual', ...
    'Previous Expected', ...
    'Second Previous Actual', ...
    'Second Previous Expected');

title('Action History Verification');

grid on;

sgtitle('Furuta RL - Action Validation');


%% Step 01I.5 - Reward Function Accuracy Validation

rng(46,'twister');

N_reward_test = 10;

tol_reward = 1e-8;
tol_cost = 1e-8;
tol_time = 1e-9;

agentObj.UseExplorationPolicy = true;

simOptsReward = rlSimulationOptions( ...
    'MaxSteps',MaxStepsPerEpisode, ...
    'SimulationStorageType','memory', ...
    'UseParallel',false);

%% Preallocate results

MaxCostError = zeros(N_reward_test,6);

MaxRewardBlockError = zeros(N_reward_test,1);
MaxAgentRewardError = zeros(N_reward_test,1);

RewardSamples = zeros(N_reward_test,1);

NonterminalSamples = zeros(N_reward_test,1);
TerminalSamples = zeros(N_reward_test,1);

PassedReward = false(N_reward_test,1);

AllCostExpected = [];
AllCostActual = [];

AllRewardExpected = [];
AllRewardActual = [];

%% Independent normalization parameters

scale = [
    theta0_scale;
    omega0_scale;
    theta1_scale;
    omega1_scale
];

stateNames = {
    'theta0_raw'
    'omega0_raw'
    'theta1_raw'
    'omega1_raw'
};

%% Run validation episodes

for k = 1:N_reward_test

    expReward = sim(env,agentObj,simOptsReward);

    simOut = expReward.SimulationInfo(1);
    logs = simOut.logsout;

    %% Retrieve observation timestamps

    obsFields = fieldnames(expReward.Observation);
    obsTS = expReward.Observation.(obsFields{1});

    t = obsTS.Time(:);
    N = numel(t);

    assert(N >= 2);

    assert(abs(t(1)) <= tol_time);

    assert(all(abs(diff(t)-Ts_RL) <= tol_time));

    %% Retrieve independent physical signals

    stateTS = cell(4,1);

    for j = 1:4
        stateTS{j} = ...
            logs.getElement(stateNames{j}).Values;
    end

    voltageTS = ...
        logs.getElement('V_applied').Values;

    rewardTS = ...
        logs.getElement('reward').Values;

    costTS = ...
        logs.getElement('costTerms').Values;

    doneTS = ...
        logs.getElement('isDone').Values;

    %% Allocate episode arrays

    X = zeros(4,N);
    V = zeros(N-1,1);

    C_expected = zeros(6,N);
    C_actual = zeros(6,N);

    R_expected = zeros(N,1);
    R_actual = zeros(N,1);

    D = false(N,1);

    %% Extract raw physical states

    for n = 1:N

        for j = 1:4

            X(j,n) = ReadLoggedSample( ...
                stateTS{j},t(n),tol_time);

        end

    end

    %% Extract applied motor voltage

    for n = 1:N-1

        V(n) = ReadLoggedSample( ...
            voltageTS,t(n),tol_time);

    end

    %% Independently reconstruct action history

    aApplied = V/Vmax_RL;

    aPrevious = [0; aApplied];

    aPrevious2 = [
        0;
        0;
        aApplied(1:end-1)
    ];

    %% Independently reconstruct reward

    for n = 1:N

        z = X(:,n)./scale;

        % State costs
        C_expected(1:4,n) = ...
            diag(Q_reward_RL).*z.^2;

        % Control effort
        C_expected(5,n) = ...
            w_u_RL*aPrevious(n)^2;

        % Control smoothness
        C_expected(6,n) = ...
            w_du_RL* ...
            (aPrevious(n)-aPrevious2(n))^2;

        % Total quadratic cost
        J = sum(C_expected(:,n));

        % Final termination flag
        D(n) = logical(ReadLoggedSample( ...
            doneTS,t(n),tol_time));

        % Expected reward
        if D(n)
            R_expected(n) = -P_fail_RL;
        else
            R_expected(n) = R_max_RL/(1+J);
        end

        %% Retrieve actual Simulink outputs

        C_actual(:,n) = ReadLoggedSample( ...
            costTS,t(n),tol_time);

        R_actual(n) = ReadLoggedSample( ...
            rewardTS,t(n),tol_time);

    end

    %% Retrieve rewards recorded by RL agent

    R_agent = expReward.Reward.Data;
    R_agent = R_agent(:);

    assert(numel(R_agent) == N-1, ...
        'Unexpected number of agent rewards.');

    % Exclude initialization reward at t = 0
    R_expected_transition = R_expected(2:end);

    %% Numerical validity checks

    assert(all(isfinite(X),'all'));

    assert(all(isfinite(V)));

    assert(all(isfinite(C_expected),'all'));

    assert(all(isfinite(C_actual),'all'));

    assert(all(isfinite(R_actual)));

    assert(all(isfinite(R_agent)));

    %% Calculate individual cost errors

    MaxCostError(k,:) = ...
        max(abs(C_actual-C_expected),[],2)';

    %% Calculate reward errors

    MaxRewardBlockError(k) = ...
        max(abs(R_actual-R_expected));

    MaxAgentRewardError(k) = ...
        max(abs(R_agent-R_expected_transition));

    %% Check terminal reward

    if any(D)

        assert(all(abs(R_actual(D)+P_fail_RL) ...
            <= tol_reward), ...
            'Incorrect terminal reward.');

    end

    %% Check nonterminal reward bounds

    assert(all(R_actual(~D) > 0));

    assert(all(R_actual(~D) <= ...
        R_max_RL + tol_reward));

    %% Record episode statistics

    RewardSamples(k) = N-1;

    NonterminalSamples(k) = nnz(~D(2:end));
    TerminalSamples(k) = nnz(D(2:end));

    PassedReward(k) = ...
        all(MaxCostError(k,:) <= tol_cost) && ...
        MaxRewardBlockError(k) <= tol_reward && ...
        MaxAgentRewardError(k) <= tol_reward;

    %% Archive transition samples

    AllCostExpected = ...
        [AllCostExpected, C_expected(:,2:end)];

    AllCostActual = ...
        [AllCostActual, C_actual(:,2:end)];

    AllRewardExpected = ...
        [AllRewardExpected; R_expected_transition];

    AllRewardActual = ...
        [AllRewardActual; R_agent];

    fprintf(['Reward test %02d/%02d: ' ...
        '%d transitions, Passed = %d\n'], ...
        k,N_reward_test,N-1,PassedReward(k));

end

%% Display episode validation results

RewardResults = table( ...
    (1:N_reward_test)', ...
    RewardSamples, ...
    NonterminalSamples, ...
    TerminalSamples, ...
    max(MaxCostError,[],2), ...
    MaxRewardBlockError, ...
    MaxAgentRewardError, ...
    PassedReward, ...
    'VariableNames', {
    'Episode'
    'Transitions'
    'Nonterminal'
    'Terminal'
    'MaximumCostError'
    'RewardBlockError'
    'AgentRewardError'
    'Passed'
    });

disp(RewardResults);

%% Individual cost and reward summary

RewardMaxErrors = [
    max(MaxCostError,[],1)';
    max(MaxRewardBlockError);
    max(MaxAgentRewardError)
];

RewardTolerances = [
    repmat(tol_cost,6,1);
    tol_reward;
    tol_reward
];

RewardErrorSummary = table( ...
    RewardMaxErrors, ...
    RewardTolerances, ...
    RewardMaxErrors <= RewardTolerances, ...
    'VariableNames', {
    'MaximumError'
    'Tolerance'
    'Passed'
    }, ...
    'RowNames', {
    'ArmAngleCost'
    'ArmVelocityCost'
    'PendulumAngleCost'
    'PendulumVelocityCost'
    'ControlEffortCost'
    'ControlSmoothnessCost'
    'RewardBlock'
    'AgentReward'
    });

disp(RewardErrorSummary);

%% Verify adequate test coverage

assert(sum(TerminalSamples) > 0, ...
    'No terminal rewards were tested.');

assert(sum(NonterminalSamples) > 0, ...
    'No nonterminal rewards were tested.');

assert(any(AllCostExpected(5,:) > tol_cost), ...
    'Control effort penalty was not exercised.');

assert(any(AllCostExpected(6,:) > tol_cost), ...
    'Smoothness penalty was not exercised.');

%% Overall acceptance

fprintf('Total reward transitions: %d\n', ...
    sum(RewardSamples));

fprintf('Nonterminal transitions: %d\n', ...
    sum(NonterminalSamples));

fprintf('Terminal transitions: %d\n', ...
    sum(TerminalSamples));

fprintf('Reward tests passed: %d/%d\n', ...
    sum(PassedReward),N_reward_test);

assert(all(PassedReward), ...
    'Reward validation FAILED.');

disp('TEST 06: Reward function validation PASSED');

%% Reward Accuracy Visualization

figure('Name','Furuta RL - Reward Validation', ...
       'Color','w');

tiledlayout(2,2);

%% Expected versus actual rewards

nexttile;

scatter(AllRewardExpected, ...
        AllRewardActual,15,'filled');

hold on;

plot([-P_fail_RL R_max_RL], ...
     [-P_fail_RL R_max_RL], ...
     'k--','LineWidth',1.5);

xlabel('Expected Reward');
ylabel('Agent Reward');

title('Overall Reward Accuracy');

grid on;
axis equal;

%% Nonterminal reward accuracy

nexttile;

idx = AllRewardExpected > 0;

scatter(AllRewardExpected(idx), ...
        AllRewardActual(idx),15,'filled');

hold on;

plot([0 1],[0 1], ...
    'k--','LineWidth',1.5);

xlabel('Expected Reward');
ylabel('Agent Reward');

title('Nonterminal Reward Accuracy');

grid on;
axis equal;

%% Average cost contributions

nexttile;

bar(mean(AllCostActual,2));

xticklabels({
    'Theta0'
    'Omega0'
    'Theta1'
    'Omega1'
    'Action'
    'DeltaAction'
});

xtickangle(30);

ylabel('Mean Cost Contribution');

title('Reward Cost Decomposition');

grid on;

%% Last episode reward comparison

nexttile;

stairs(t,R_expected,'LineWidth',1.5);

hold on;

stairs(t,R_actual,'--','LineWidth',1.5);

xlabel('Time [s]');
ylabel('Reward');

legend('Expected','Actual');

title('Reward Evolution');

grid on;

sgtitle('Furuta RL - Reward Function Validation');


%% Step 01I.6 - Termination Behaviour Validation

rng(47,'twister');

N_term_test = 20;

tol_time = 1e-9;
tol_reward = 1e-8;

agentObj.UseExplorationPolicy = true;

simOptsTerm = rlSimulationOptions( ...
    'MaxSteps',MaxStepsPerEpisode, ...
    'SimulationStorageType','memory', ...
    'UseParallel',false);

%% Preallocate results

TermSteps = zeros(N_term_test,1);
TermTime = zeros(N_term_test,1);

FinalArmAngle = zeros(N_term_test,1);
FinalPendAngle = zeros(N_term_test,1);

FinalFailureCode = zeros(N_term_test,1);
FinalReward = zeros(N_term_test,1);

FailureCodeMismatch = zeros(N_term_test,1);
InvalidObsMismatch = zeros(N_term_test,1);
DoneMismatch = zeros(N_term_test,1);
AgentDoneMismatch = zeros(N_term_test,1);

PrematureTermination = false(N_term_test,1);
TimeLimitReached = false(N_term_test,1);

PassedTermination = false(N_term_test,1);

stateNames = {
    'theta0_raw'
    'omega0_raw'
    'theta1_raw'
    'omega1_raw'
};

%% Run validation episodes

for k = 1:N_term_test

    expTerm = sim(env,agentObj,simOptsTerm);

    simOut = expTerm.SimulationInfo(1);
    logs = simOut.logsout;

    %% Retrieve agent timestamps

    obsFields = fieldnames(expTerm.Observation);
    obsTS = expTerm.Observation.(obsFields{1});

    t = obsTS.Time(:);
    N = numel(t);

    assert(N >= 2);
    assert(abs(t(1)) <= tol_time);

    assert(all(abs(diff(t)-Ts_RL) <= tol_time));

    %% Retrieve logged signals

    stateTS = cell(4,1);

    for j = 1:4

        stateTS{j} = ...
            logs.getElement(stateNames{j}).Values;

    end

    codeTS = logs.getElement('failureCode').Values;
    doneTS = logs.getElement('isDone').Values;
    rewardTS = logs.getElement('reward').Values;

    rawObsTS = logs.getElement('obs_raw').Values;

    invalidTS = ...
        logs.getElement('invalidObs').Values;

    %% Allocate episode arrays

    X = zeros(4,N);

    codeExpected = zeros(N,1);
    codeActual = zeros(N,1);

    doneExpected = false(N,1);
    doneActual = false(N,1);

    invalidExpected = false(N,1);
    invalidActual = false(N,1);

    rewards = zeros(N,1);

    %% Independently reconstruct termination logic

    for n = 1:N

        for j = 1:4

            X(j,n) = ReadLoggedSample( ...
                stateTS{j},t(n),tol_time);

        end

        % Independent angular constraint checks
        armFailure = ...
            abs(X(1,n)) >= theta0_max_RL;

        pendFailure = ...
            abs(X(3,n)) >= theta1_max_RL;

        invalidState = ...
            any(~isfinite(X(:,n)));

        % Independent diagnostic code
        codeExpected(n) = ...
            double(armFailure) + ...
            2*double(pendFailure) + ...
            4*double(invalidState);

        % Independent observation validity check
        obsRaw = ReadLoggedSample( ...
            rawObsTS,t(n),tol_time);

        invalidExpected(n) = ...
            any(~isfinite(obsRaw));

        % Independent final termination flag
        doneExpected(n) = ...
            codeExpected(n) ~= 0 || ...
            invalidExpected(n);

        %% Retrieve actual outputs

        codeActual(n) = double( ...
            ReadLoggedSample(codeTS,t(n),tol_time));

        doneActual(n) = logical( ...
            ReadLoggedSample(doneTS,t(n),tol_time));

        invalidActual(n) = logical( ...
            ReadLoggedSample(invalidTS,t(n),tol_time));

        rewards(n) = ReadLoggedSample( ...
            rewardTS,t(n),tol_time);

    end

    %% Retrieve agent termination experience

    doneAgent = logical(expTerm.IsDone.Data(:));

    assert(numel(doneAgent) == N-1, ...
        'Unexpected IsDone dimension.');

    %% Compare expected and actual termination

    FailureCodeMismatch(k) = ...
        nnz(codeExpected ~= codeActual);

    InvalidObsMismatch(k) = ...
        nnz(invalidExpected ~= invalidActual);

    DoneMismatch(k) = ...
        nnz(doneExpected ~= doneActual);

    AgentDoneMismatch(k) = ...
        nnz(doneAgent ~= doneExpected(2:end));

    %% Check first terminal event

    firstTerminal = find(doneExpected,1,'first');

    if isempty(firstTerminal)

        TimeLimitReached(k) = ...
            (N-1 == MaxStepsPerEpisode);

        PrematureTermination(k) = ...
            ~TimeLimitReached(k);

    else

        % Episode must end at first sampled failure
        PrematureTermination(k) = ...
            firstTerminal ~= N;

    end

    %% Validate terminal and nonterminal rewards

    if doneExpected(end)

        rewardCorrect = ...
            abs(rewards(end)+P_fail_RL) ...
            <= tol_reward;

    else

        rewardCorrect = ...
            rewards(end) > 0 && ...
            rewards(end) <= R_max_RL+tol_reward;

    end

    %% Record episode statistics

    TermSteps(k) = N-1;
    TermTime(k) = t(end);

    FinalArmAngle(k) = rad2deg(X(1,end));
    FinalPendAngle(k) = rad2deg(X(3,end));

    FinalFailureCode(k) = codeActual(end);
    FinalReward(k) = rewards(end);

    %% Overall episode acceptance

    PassedTermination(k) = ...
        FailureCodeMismatch(k) == 0 && ...
        InvalidObsMismatch(k) == 0 && ...
        DoneMismatch(k) == 0 && ...
        AgentDoneMismatch(k) == 0 && ...
        ~PrematureTermination(k) && ...
        rewardCorrect;

    fprintf(['Termination test %02d/%02d: ' ...
        'Code = %d, Time = %.3f s, Passed = %d\n'], ...
        k,N_term_test, ...
        FinalFailureCode(k), ...
        TermTime(k), ...
        PassedTermination(k));

end

%% Display individual episode results

TerminationResults = table( ...
    (1:N_term_test)', ...
    TermSteps, ...
    TermTime, ...
    FinalArmAngle, ...
    FinalPendAngle, ...
    FinalFailureCode, ...
    FinalReward, ...
    PassedTermination, ...
    'VariableNames', {
    'Episode'
    'Transitions'
    'Duration_s'
    'ArmAngle_deg'
    'PendAngle_deg'
    'FailureCode'
    'FinalReward'
    'Passed'
    });

disp(TerminationResults);

%% Summarize validation errors

TerminationErrors = [
    sum(FailureCodeMismatch);
    sum(InvalidObsMismatch);
    sum(DoneMismatch);
    sum(AgentDoneMismatch);
    nnz(PrematureTermination)
];

TerminationErrorSummary = table( ...
    TerminationErrors, ...
    TerminationErrors == 0, ...
    'VariableNames',{'MismatchCount','Passed'}, ...
    'RowNames',{
    'FailureCode'
    'ObservationValidity'
    'TerminationFlag'
    'AgentTermination'
    'TerminationTiming'
    });

disp(TerminationErrorSummary);

%% Failure distribution

FailureCounts = arrayfun( ...
    @(c) nnz(FinalFailureCode == c), ...
    (0:7)');

FailureDistribution = table( ...
    (0:7)', ...
    FailureCounts, ...
    'VariableNames', ...
    {'FailureCode','Episodes'});

disp(FailureDistribution);

%% Overall acceptance

fprintf('Validated transitions: %d\n', ...
    sum(TermSteps));

fprintf('Termination tests passed: %d/%d\n', ...
    sum(PassedTermination),N_term_test);

assert(all(PassedTermination), ...
    'Termination validation FAILED.');

disp('TEST 07A: Closed-loop termination validation PASSED');

%% Termination Behaviour Visualization

figure('Name','Furuta RL - Termination Validation', ...
       'Color','w');

tiledlayout(2,2);

%% Episode survival duration

nexttile;

bar(TermTime);

xlabel('Episode');
ylabel('Duration [s]');
title('Episode Survival Duration');

grid on;

%% Failure distribution

nexttile;

bar(0:7,FailureCounts);

xlabel('Failure Code');
ylabel('Number of Episodes');
title('Failure Distribution');

xticks(0:7);

grid on;

%% Final state distribution

nexttile;

scatter(FinalArmAngle,FinalPendAngle, ...
        45,FinalFailureCode,'filled');

hold on;

xline(rad2deg(theta0_max_RL),'r--');
xline(-rad2deg(theta0_max_RL),'r--');

yline(rad2deg(theta1_max_RL),'r--');
yline(-rad2deg(theta1_max_RL),'r--');

xlabel('Final Arm Angle [deg]');
ylabel('Final Pendulum Angle [deg]');

title('Terminal State Distribution');

colorbar;
grid on;

%% Last episode termination

nexttile;

stairs(t,double(doneExpected), ...
       'LineWidth',1.5);

hold on;

stairs(t,double(doneActual),'--', ...
       'LineWidth',1.5);

xlabel('Time [s]');
ylabel('Termination Flag');

legend('Expected','Actual');

ylim([-0.1 1.1]);

title('Termination Timing');

grid on;

sgtitle('Furuta RL - Termination Validation');
%% Local Functions

function in = LoggedFurutaReset(in, xMin, xMax)

    % Execute our original reset function
    in = FurutaResetFcn(in, xMin, xMax);

    % Retrieve the requested initial state
    x0 = getVariable(in, 'x0_RL');

    % Store it temporarily for validation
    assignin('base', 'x0_requested_check', x0);

end

function value = ReadLoggedSample(ts,tQuery,tol)

    % Find the logged sample at the requested time
    idx = find(abs(ts.Time-tQuery) <= tol, ...
               1,'last');

    assert(~isempty(idx), ...
        'No logged sample at t = %.9f s.',tQuery);

    % Extract sample independently of data orientation
    value = getdatasamples(ts,idx);
    value = value(:);

end