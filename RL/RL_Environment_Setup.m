%% Furuta Pendulum RL
% Step 01H - Environment Integration

%% Project initialization

projectDir = fileparts(mfilename('fullpath'));

addpath(projectDir);

addpath(genpath(fullfile(projectDir, ...
    'Furuta_Pendulum_URDF_Files')));

% Run physical parameters and RL configuration
run(fullfile(projectDir, 'SystemParameters.mlx'));

%% Reproducibility

rng(seed_RL, 'twister');

%% Model configuration

mdl = 'Furuta_RL_Stabilization';

agentBlock = [mdl '/RL Agent'];

load_system(mdl);

%% Verify observation and action specifications

assert(isequal(obsInfo.Dimension,[5 1]), ...
    'Incorrect observation dimension.');

assert(isequal(actInfo.Dimension,[1 1]), ...
    'Incorrect action dimension.');

assert(actInfo.LowerLimit == -1);
assert(actInfo.UpperLimit == 1);

%% Temporary agent for environment validation

testAgentOptions = rlSACAgentOptions;

testAgentOptions.SampleTime = Ts_RL;

agentObj = rlSACAgent( ...
    obsInfo, actInfo, testAgentOptions);

%% Configure RL Agent block

set_param(agentBlock, 'Agent', 'agentObj');

%% Create reinforcement learning environment

env = rlSimulinkEnv( ...
    mdl, ...
    agentBlock, ...
    obsInfo, ...
    actInfo, ...
    'UseFastRestart', 'off');

%% Configure episode reset function

env.ResetFcn = @(in) FurutaResetFcn( ...
    in, x0_min_RL, x0_max_RL);

%% Display environment information

disp('====================================');
disp('Furuta RL Environment Created');
disp('====================================');

disp(env);

disp('Observation Specification:');
disp(getObservationInfo(env));

disp('Action Specification:');
disp(getActionInfo(env));

%% Open Simulink model

open_system(mdl);

save_system(mdl);
