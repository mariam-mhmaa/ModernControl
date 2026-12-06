%% DODO Furuta pendulum - SAC hardware startup
% Run this script from the MATLAB Command Window before building or testing
% Furuta_Hardware_SAC.slx. Place it in the active RL project folder.
% No training, simulation, build, deployment or motor enable is performed.
% SystemParameters.mlx may clear the base workspace. Save any unsaved work.

%% 1. Locate the active project and load the existing system parameters
cd(fileparts(mfilename('fullpath')));
addpath(pwd);
assert(isfile('SystemParameters.mlx'), ...
    'SystemParameters.mlx must be in the same folder as this script.');
run('SystemParameters.mlx');

% Recreate startup variables AFTER the parameter script (which may clear).
cd(fileparts(mfilename('fullpath')));
SACProjectDir = pwd;
addpath(SACProjectDir);

%% 2. Check the frozen timing and voltage scales
assert(exist('Ts_RL','var') == 1 && exist('Vmax_RL','var') == 1, ...
    'SystemParameters.mlx must define Ts_RL and Vmax_RL.');
assert(isscalar(Ts_RL) && abs(Ts_RL-0.005)<1e-12, ...
    'SAC checkpoint 225 requires a 5 ms controller sample time.');
assert(isscalar(Vmax_RL) && abs(Vmax_RL-12)<1e-12, ...
    'SAC checkpoint 225 requires a 12 V normalization scale.');
if ~exist('Ts','var'), Ts = Ts_RL; end
if ~exist('V_max','var'), V_max = Vmax_RL; end
assert(isscalar(Ts) && abs(Ts-Ts_RL)<1e-12, ...
    'Ts differs from Ts_RL. Verify the hardware sample time.');
assert(isscalar(V_max) && abs(V_max-Vmax_RL)<1e-12, ...
    'V_max differs from Vmax_RL. Verify the nominal supply scale.');

%% 3. Load the trained deterministic SAC controller (never retrain)
SACCheckpointFile = fullfile(SACProjectDir,'Furuta_SAC_V1_Episode225.mat');
SACPolicyFile = fullfile(SACProjectDir,'Furuta_SAC_Policy225.mat');
assert(isfile(SACCheckpointFile), ...
    'Missing Furuta_SAC_V1_Episode225.mat in the active RL folder.');
SACCheckpointData = load(SACCheckpointFile,'agentBest');
assert(isfield(SACCheckpointData,'agentBest'), ...
    'Checkpoint must contain the variable agentBest.');
agentDeploy = SACCheckpointData.agentBest;
assert(endsWith(class(agentDeploy),'rlSACAgent'), ...
    'The checkpoint does not contain a SAC agent.');
agentDeploy.UseExplorationPolicy = false;
assert(abs(agentDeploy.AgentOptions.SampleTime-Ts_RL)<1e-12, ...
    'Saved SAC agent sample time does not match Ts_RL.');
obsInfo = getObservationInfo(agentDeploy);
actInfo = getActionInfo(agentDeploy);
assert(isequal(obsInfo.Dimension,[5 1]) && isequal(actInfo.Dimension,[1 1]), ...
    'Unexpected SAC observation or action dimensions.');
assert(actInfo.LowerLimit == -1 && actInfo.UpperLimit == 1, ...
    'Unexpected SAC action bounds.');
policyRef = getGreedyPolicy(agentDeploy);

%% 4. Derive the equilibrium calibration (not automatically applied)
% The existing hardware Bias block, if present, may reference SACArmBias.
% This vector is for the calibrated controller only. Keep the original
% controller unmodified when testing the original checkpoint.
voltageFcn = @(angle) Vmax_RL*double(cell2mat( ...
    getAction(policyRef,{[angle/30;0;0;0;0]})));
assert(voltageFcn(-1)*voltageFcn(0)<=0, ...
    'Expected checkpoint 225 equilibrium was not bracketed in [-1,0] deg.');
LearnedEquilibrium_deg = fzero(voltageFcn,[-1,0]);
SACArmBias = [LearnedEquilibrium_deg/30;0;0;0;0];
V_at_zero = voltageFcn(0);
V_corrected_zero = voltageFcn(LearnedEquilibrium_deg);
assert(abs(LearnedEquilibrium_deg+0.61003)<0.01 && ...
       abs(V_at_zero-1.7053)<0.02, ...
    'Checkpoint does not reproduce the previously measured policy equilibrium.');
assert(abs(V_corrected_zero)<1e-4, ...
    'Equilibrium calibration residual exceeds 100 microvolts.');
% Alias for the separate calibrated simulation model, if needed.
agentCal = agentDeploy;
policyCal = policyRef;

%% 5. Define named gains for use in hardware blocks
% These variables are available in the base workspace. They do not change
% existing block settings. Encoder scaling, signs, filter coefficients,
% dead-zone compensation and safety settings remain as defined in the model
% and SystemParameters.mlx; they are not guessed or overwritten here.
SAC_ArmNorm = 1/deg2rad(30);
SAC_PendNorm = 1/deg2rad(20);
SAC_VelNorm = 1/5;
SAC_ActionToVoltage = Vmax_RL;
SAC_VoltageToPWM = 255/Vmax_RL;
SAC_PWMToAction = 1/255;
SAC_ActionDelayIC = 0;
SAC_ActionDelayTs = Ts_RL;
% Proposed commissioning constants only. They do not enforce any limits
% unless explicitly referenced by validated safety/limiter blocks.
SAC_CommissionVoltageLimit = 3;
SAC_CommissionPWMLimit = floor(255*SAC_CommissionVoltageLimit/Vmax_RL);
SAC_CommissionArmTrip_rad = deg2rad(15);
SAC_CommissionPendTrip_rad = deg2rad(10);
SAC_CommissionPendArmWindow_rad = deg2rad(1); % pendulum manual arming window

%% 6. Ensure the generated policy data file is present
% Preserve the existing policy MAT file; do not overwrite it each startup.
if ~isfile(SACPolicyFile)
    fprintf('Policy data missing; regenerating from deterministic checkpoint 225.\n');
    generatePolicyBlock(agentDeploy,MATFileName="Furuta_SAC_Policy225.mat");
    assert(isfile(SACPolicyFile),'Policy MAT file was not generated.');
else
    fprintf('Existing policy MAT file found: %s\n',SACPolicyFile);
end

%% 7. Check the support package reported by the previous build error
% Advisory check only: the installedAddons list may not report every
% installation type. The actual code-generation build is decisive.
try
    SACAddons = matlab.addons.installedAddons;
    SACDeepLearningAddons = SACAddons(contains(string(SACAddons.Name), ...
        'MATLAB Coder Interface for Deep Learning Libraries', ...
        'IgnoreCase',true),:);
    if isempty(SACDeepLearningAddons)
        warning(['Deep learning code-generation support package was not found ', ...
            'in installedAddons. Verify it in Add-On Manager before building.']);
    else
        disp(SACDeepLearningAddons);
    end
catch SACAddonError
    warning('Could not check installed add-ons: %s',SACAddonError.message);
end

%% 8. Open the hardware model (no build or simulation)
mdlHW = 'Furuta_Hardware_SAC';
assert(isfile(fullfile(SACProjectDir,[mdlHW '.slx'])), ...
    'Missing Furuta_Hardware_SAC.slx in the active RL folder.');
load_system(fullfile(SACProjectDir,[mdlHW '.slx']));
open_system(mdlHW);

fprintf('\n========================================\n');
fprintf('DODO SAC hardware workspace initialized\n');
fprintf('========================================\n');
fprintf('Model: %s\n',mdlHW);
fprintf('Sample time: %.3f s\n',Ts_RL);
fprintf('Nominal voltage normalization: %.1f V\n',Vmax_RL);
fprintf('Learned equilibrium: %.8f deg\n',LearnedEquilibrium_deg);
fprintf('Normalized arm bias: %.10f\n',SACArmBias(1));
fprintf('Original voltage at origin: %.6f V\n',V_at_zero);
fprintf('Calibrated policy residual: %.9g V\n',V_corrected_zero);
fprintf('Policy file present. Existing file contents not revalidated.\n');
fprintf('No model settings changed, no training or deployment started.\n');
fprintf('Keep motor supply disconnected; update diagram and build manually.\n');
