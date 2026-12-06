
%% Furuta RL - Benchmark Controller Commissioning

%% 1. Initialize workspace

RL_Environment_Setup;

mdlBench = 'Furuta_RL_Benchmark';

load_system(mdlBench);

agentBlockBench = [mdlBench '/RL Agent'];

set_param(agentBlockBench,'Agent','agentObj');

%% 2. Create benchmarking environment

envBench = rlSimulinkEnv( ...
    mdlBench,agentBlockBench, ...
    obsInfo,actInfo, ...
    'UseFastRestart','off');

%% 3. Define deterministic test cases

TestNames = [
    "Zero Voltage"
    "Pole Placement"
    "Bryson LQR"
    "LQR Saturation"
];

K_tests = [
    zeros(1,4);
    K_PP_bench;
    K_LQR_bench;
    K_LQR_bench
];

X_tests = [
    0, 0, deg2rad(2), 0;
    0, 0, deg2rad(2), 0;
    0, 0, deg2rad(2), 0;
    0, 0, deg2rad(5), 0
]';

N_tests = numel(TestNames);

%% 4. Configure short simulations

simOpts = rlSimulationOptions( ...
    'MaxSteps',10, ...
    'SimulationStorageType','memory', ...
    'UseParallel',false);

tol = 1e-8;

%% 5. Preallocate results

V_Requested = zeros(N_tests,1);
V_Expected = zeros(N_tests,1);
V_Measured = zeros(N_tests,1);

MaxExternalError = zeros(N_tests,1);
MaxAgentError = zeros(N_tests,1);
MaxVoltageError = zeros(N_tests,1);

Passed = false(N_tests,1);

stateNames = {
    'theta0_raw'
    'omega0_raw'
    'theta1_raw'
    'omega1_raw'
};

%% 6. Execute tests

for k = 1:N_tests

    Ktest = K_tests(k,:);
    xTest = X_tests(:,k);

    envBench.ResetFcn = @(in) ...
        CommissionReset(in,xTest,Ktest);

    %% Simulate

    experience = sim(envBench,agentObj,simOpts);

    simOut = experience.SimulationInfo(1);

    logs = simOut.logsout;

    %% Retrieve observation timestamps

    obsFields = fieldnames(experience.Observation);

    obsTS = experience.Observation.(obsFields{1});

    t = obsTS.Time(:);

    N = numel(experience.Reward.Data);

    assert(N >= 1);

    assert(numel(t) == N+1);

    assert(abs(t(1)) <= 1e-9);

    assert(all(abs(diff(t)-Ts_RL)<=1e-9));

    %% Retrieve physical states

    X = zeros(4,N);

    for j = 1:4

        stateTS = logs.getElement( ...
            stateNames{j}).Values;

        for n = 1:N

            X(j,n) = CommissionRead( ...
                stateTS,t(n));

        end

    end

    %% Verify initial state

    assert(all(abs(X(:,1)-xTest)<=1e-5), ...
        'Initial condition mismatch.');

    %% Retrieve logged controller signals

    externalTS = ...
        logs.getElement('a_external').Values;

    agentTS = ...
        logs.getElement('a_agent').Values;

    voltageTS = ...
        logs.getElement('V_applied').Values;

    aExternal = zeros(N,1);
    aAgent = zeros(N,1);
    Vactual = zeros(N,1);

    for n = 1:N

        aExternal(n) = CommissionRead( ...
            externalTS,t(n));

        aAgent(n) = CommissionRead( ...
            agentTS,t(n));

        Vactual(n) = CommissionRead( ...
            voltageTS,t(n));

    end

    %% Independently calculate expected commands

    Vrequested = (-Ktest*X)';

    Vexpected = min( ...
        max(Vrequested,-Vmax_RL), ...
        Vmax_RL);

    aExpected = Vexpected/Vmax_RL;

    %% Numerical validity

    assert(all(isfinite( ...
        [X(:);aExternal;aAgent;Vactual])));

    %% Record initial voltage

    V_Requested(k) = Vrequested(1);
    V_Expected(k) = Vexpected(1);
    V_Measured(k) = Vactual(1);

    %% Calculate maximum errors

    MaxExternalError(k) = ...
        max(abs(aExternal-aExpected));

    MaxAgentError(k) = ...
        max(abs(aAgent-aExternal));

    MaxVoltageError(k) = ...
        max(abs(Vactual-Vexpected));

    %% Acceptance criteria

    Passed(k) = ...
        MaxExternalError(k)<=tol && ...
        MaxAgentError(k)<=tol && ...
        MaxVoltageError(k)<=tol;

    fprintf('%s: Passed = %d\n', ...
        TestNames(k),Passed(k));

end

%% 7. Display results

CommissioningResults = table( ...
    TestNames, ...
    V_Requested, ...
    V_Expected, ...
    V_Measured, ...
    MaxExternalError, ...
    MaxAgentError, ...
    MaxVoltageError, ...
    Passed, ...
    'VariableNames',{
    'Controller'
    'InitialRequested_V'
    'InitialExpected_V'
    'InitialMeasured_V'
    'ExternalActionError'
    'AgentPassThroughError'
    'AppliedVoltageError'
    'Passed'
    });

disp(CommissioningResults);

assert(all(Passed), ...
    'Benchmark commissioning FAILED.');

disp('BENCHMARK COMMISSIONING PASSED');

%% Local functions

function in = CommissionReset(in,x0,Ktest)

    in = setVariable(in,'x0_RL',x0);

    in = setVariable(in,'K_bench',Ktest);

    in = setVariable(in,'useExternalBench',true);

end

function value = CommissionRead(ts,tQuery)

    idx = find(abs(ts.Time-tQuery)<=1e-9, ...
        1,'last');

    assert(~isempty(idx), ...
        'Missing sample at t = %.9f s.',tQuery);

    value = getdatasamples(ts,idx);

    value = value(:);

end
