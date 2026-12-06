function [Summary,ProbeTable] = RL_HA40_Policy_Diagnostic
% Host-only test of the actual saved hardware Policy block against Agent40.
% No hardware connection, code deployment, training or source model changes.
root = fileparts(mfilename('fullpath'));
addpath(root);
hw = 'Furuta_Hardware_SAC_HA40';
assert(isfile(fullfile(root,[hw '.slx'])),'Put script in RL folder with HA40 hardware model.');
load_system(fullfile(root,[hw '.slx']));
assert(strcmp(get_param(hw,'Dirty'),'off'),'Save hardware model first.');
blk = [hw '/Policy'];
policyName = char(get_param(blk,'MATFile'));
[~,policyStem,policyExt] = fileparts(policyName);
expectedName = [policyStem policyExt];
fprintf('Diagnostic script folder: %s\n',root);
fprintf('Hardware policy reference: %s\n',policyName);
% First honor an absolute reference; otherwise prefer the model directory.
if ~isempty(regexp(policyName,'^(?:[A-Za-z]:[\\/]|[\\/])','once'))
    policyFile = policyName;
else
    policyFile = fullfile(root,policyName);
end
if ~isfile(policyFile)
    fprintf('Referenced file not found: %s\n',policyFile);
    fprintf('Select the existing policy MAT file. No policy will be regenerated.\n');
    [pf,pp] = uigetfile('*.mat', ['Locate ' expectedName],root);
    assert(~isequal(pf,0),'Policy selection cancelled.');
    assert(strcmp(pf,expectedName),'Selected filename differs from the hardware Policy block reference.');
    policyFile = fullfile(pp,pf);
end
assert(isfile(policyFile),'Selected policy file does not exist.');
fprintf('Testing policy file: %s\n',policyFile);
config = fullfile(root,'SAC_HA40_Deployment_Config.mat');
ck = '';
if isfile(config)
    C = load(config,'SACCheckpointFile');
    if isfield(C,'SACCheckpointFile'), ck = C.SACCheckpointFile; end
end
if ~isfile(ck)
    [f,p] = uigetfile('*.mat','Select the benchmarked Agent40.mat',root);
    assert(~isequal(f,0)&&strcmp(f,'Agent40.mat'),'Select Agent40.mat.');
    ck = fullfile(p,f);
end
S = load(ck,'saved_agent');
assert(isfield(S,'saved_agent'),'Checkpoint does not contain saved_agent.');
agent = S.saved_agent; agent.UseExplorationPolicy = false;
P = getGreedyPolicy(agent);
bias = [-0.020334491;0;0;0;0];
origin = 12*double(cell2mat(getAction(P,{bias})));
assert(abs(origin-.251665256917477)<1e-3,'Wrong checkpoint or calibration.');
if evalin('base','exist(''SACArmBias'',''var'')')
    b = evalin('base','SACArmBias');
    assert(isequal(size(b),[5 1])&&max(abs(double(b)-bias))<1e-8,'Current workspace calibration differs.');
    fprintf('Base workspace bias matches benchmark.\n');
else
    fprintf('Workspace bias absent: testing benchmark bias only.\n');
end
mw = get_param(hw,'ModelWorkspace');
assert(~hasVariable(mw,'SACArmBias'),'Model workspace shadows calibration; inspect before continuing.');
D = load(fullfile(root,'Furuta_PP_Hardware_Dataset_V1.mat'),'ObservationRaw','Action','HoldoutMask');
mask = logical(D.HoldoutMask(:).');
O = double(D.ObservationRaw(:,mask));
PP = double(D.Action(mask)); PP = PP(:).';
assert(size(O,1)==5&&size(O,2)==numel(PP)&&all(isfinite(O),'all'));
% Probe small changes around equilibrium, including previous applied action.
% All values below are physical units: rad, rad/s, rad, rad/s, normalized action.
probes = [zeros(5,1), [2*pi/1500;0;0;0;0],[-2*pi/1500;0;0;0;0], ...
    [0;.2*(2*pi/1500)/.005;0;0;0],[0;-.2*(2*pi/1500)/.005;0;0;0], ...
    [0;0;2*pi/4000;0;0],[0;0;-2*pi/4000;0;0], ...
    [0;0;0;.2*(2*pi/4000)/.005;0],[0;0;0;-.2*(2*pi/4000)/.005;0], ...
    [0;0;0;0;.1],[0;0;0;0;-.1], ...
    [0;0;deg2rad(2);0;0],[0;0;deg2rad(-2);0;0]];
labels = ["Origin";"Arm +1 count";"Arm -1 count";"Arm velocity +1 filtered count"; ...
    "Arm velocity -1 filtered count";"Pendulum +1 count";"Pendulum -1 count"; ...
    "Pendulum velocity +1 filtered count";"Pendulum velocity -1 filtered count"; ...
    "Previous action +0.1";"Previous action -0.1";"Pendulum +2 deg";"Pendulum -2 deg"];
scales = [pi/6;5;pi/9;5;1];
Z = [probes./scales O]+bias;
aRef = zeros(1,size(Z,2));
for k = 1:size(Z,2)
    aRef(k) = double(cell2mat(getAction(P,{Z(:,k)})));
end
assert(all(isfinite(aRef))&&all(abs(aRef)<=1+1e-6),'Invalid checkpoint actions.');
% Clone ONLY the actual Policy block into a host model, no Arduino blocks.
mdl = ['HA40_HostReplay_' char(datetime('now','Format','HHmmssSSS'))];
new_system(mdl); cleanup = onCleanup(@()close_system(mdl,0)); %#ok<NASGU>
add_block('simulink/Sources/From Workspace',[mdl '/Observations'], ...
    'VariableName','ReplayInput','SampleTime','0.005','Interpolate','off', ...
    'OutputAfterFinalValue','Holding final value','Position',[40 50 150 90]);
add_block(blk,[mdl '/Policy'],'Position',[220 40 320 100]);
set_param([mdl '/Policy'],'MATFile',policyFile,'SimUsingCodegen','off');
add_block('simulink/Sinks/To Workspace',[mdl '/Actions'],'VariableName','ReplayActions', ...
    'SaveFormat','Timeseries','Position',[390 50 490 90]);
add_line(mdl,'Observations/1','Policy/1'); add_line(mdl,'Policy/1','Actions/1');
t = (0:size(Z,2)-1)'*.005;
in = Simulink.SimulationInput(mdl);
in = in.setVariable('ReplayInput',[t Z.']);
in = in.setModelParameter('SolverType','Fixed-step','Solver','FixedStepDiscrete', ...
    'FixedStep','0.005','StartTime','0','StopTime',sprintf('%.15g',t(end)), ...
    'ReturnWorkspaceOutputs','on');
out = sim(in);
Y = out.get('ReplayActions');
aBlock = double(Y.Data(:).');
assert(numel(aBlock)==numel(aRef)&&numel(Y.Time)==numel(t)&&max(abs(Y.Time(:)-t))<1e-8, ...
    'Unexpected host replay time grid.');
assert(all(isfinite(aBlock)),'Nonfinite block output.');
n = size(probes,2); act = aRef(n+1:end);
% Compare requested commands; PWM formula exactly matches the hardware's
% signed compensation, saturation and Nearest integer rounding.
volts = @(a)floor(max(-255,min(255,255*a+15*sign(a)))+.5)*12/255;
ProbeTable = table(labels,12*aRef(1:n).',12*aBlock(1:n).',volts(aBlock(1:n)).', ...
    'VariableNames',{'Probe','CheckpointRequested_V','PolicyBlockRequested_V','EstimatedApplied_V'});
Summary = table(numel(PP),max(abs(aRef-aBlock)),sqrt(mean((12*(act-PP)).^2)), ...
    sqrt(mean((12*act).^2)),sqrt(mean((12*PP).^2)),max(abs(act)), ...
    100*mean(abs(volts(act))>=12-1e-9),100*mean(abs(volts(PP))>=12-1e-9), ...
    'VariableNames',{'HoldoutSamples','MaxPolicyBlockActionError','RequestedVoltageRMSE_vsPP', ...
    'HA40RequestedRMS_V','PPRequestedRMS_V','HA40MaxAbsAction','HA40EstimatedSat_pct','PPEstimatedSat_pct'});
disp(ProbeTable); disp(Summary);
if Summary.MaxPolicyBlockActionError>1e-5
    warning('Policy block does not match checkpoint on host. Do not deploy.');
else
    fprintf('Host policy equivalence passed (normalized tolerance 1e-5).\n');
end
fprintf('Replay is open-loop on pole-placement states, NOT a closed-loop test or ESP32 timing verification.\n');
end
