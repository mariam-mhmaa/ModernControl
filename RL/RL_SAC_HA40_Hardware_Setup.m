%% DODO — hardware-aware SAC episode 40, deployment PREPARATION only.
% Run from the Command Window. Keep motor supply disconnected.
% First run creates a separate SLX and policy file. Later runs restore workspace.
% No automatic build, deployment, simulation, arming or safety modification.
% SystemParameters.mlx may clear the base workspace.
cd(fileparts(mfilename('fullpath')));
assert(isfile('SystemParameters.mlx'),'Place script in RL project folder.');
run('SystemParameters.mlx');
cd(fileparts(mfilename('fullpath')));
SACProjectDir = pwd;
addpath(SACProjectDir);
assert(exist('Ts_RL','var')==1 && exist('Vmax_RL','var')==1);
assert(abs(Ts_RL-.005)<1e-12 && abs(Vmax_RL-12)<1e-12, ...
    'Unexpected controller time or voltage scale.');
if ~exist('Ts','var'), Ts=Ts_RL; end
if ~exist('V_max','var'), V_max=Vmax_RL; end
assert(abs(Ts-Ts_RL)<1e-12 && abs(V_max-Vmax_RL)<1e-12);

SACConfigFile=fullfile(SACProjectDir,'SAC_HA40_Deployment_Config.mat');
mdlHW='Furuta_Hardware_SAC_HA40';
SACModelFile=fullfile(SACProjectDir,[mdlHW '.slx']);
SACPolicyName='Furuta_SAC_HA40_Policy.mat';
SACPolicyFile=fullfile(SACProjectDir,SACPolicyName);
SACFirstSetup=~isfile(SACConfigFile);
if SACFirstSetup
    assert(~isfile(SACModelFile) && ~isfile(SACPolicyFile) && ~bdIsLoaded(mdlHW), ...
        'Existing HA40 artifacts without config. Preserve them and inspect before proceeding.');
    [f,p]=uigetfile('*.mat','Select Agent40.mat from the hardware-aware training run',SACProjectDir);
    assert(~isequal(f,0) && strcmp(f,'Agent40.mat'),'Select the benchmarked Agent40.mat.');
    SACCheckpointFile=fullfile(p,f);
else
    C=load(SACConfigFile,'SACCheckpointFile','SACPolicyName','mdlHW');
    assert(strcmp(C.mdlHW,mdlHW)&&strcmp(C.SACPolicyName,SACPolicyName));
    SACCheckpointFile=C.SACCheckpointFile;
    assert(isfile(SACModelFile)&&isfile(SACPolicyFile),'Candidate model or policy is missing.');
end
assert(isfile(SACCheckpointFile),'Selected checkpoint is missing.');
SACCheckpointData=load(SACCheckpointFile,'saved_agent');
assert(isfield(SACCheckpointData,'saved_agent'),'Missing saved_agent.');
agentDeploy=SACCheckpointData.saved_agent;
assert(endsWith(class(agentDeploy),'rlSACAgent') && isscalar(agentDeploy));
agentDeploy.UseExplorationPolicy=false;
assert(abs(agentDeploy.AgentOptions.SampleTime-Ts_RL)<1e-12);
obsInfo=getObservationInfo(agentDeploy); actInfo=getActionInfo(agentDeploy);
assert(isscalar(obsInfo)&&isequal(obsInfo.Dimension,[5 1]));
assert(isscalar(actInfo)&&prod(actInfo.Dimension)==1&&actInfo.LowerLimit==-1&&actInfo.UpperLimit==1);
policyRef=getGreedyPolicy(agentDeploy);

% Preserve the EXACT calibration used in the matched benchmark.
SACArmBias=[-0.020334491;0;0;0;0];
V_at_zero=12*double(cell2mat(getAction(policyRef,{SACArmBias})));
assert(abs(V_at_zero-0.251665256917477)<1e-3, ...
    'Checkpoint/bias does not reproduce HA40 benchmark origin voltage.');
% Diagnostic only: estimate nearest zero-voltage root. DO NOT apply new bias.
voltageFcn=@(d)12*double(cell2mat(getAction(policyRef,{[d/30;0;0;0;0]})));
SACGrid=linspace(-5,5,201); SACGridV=arrayfun(voltageFcn,SACGrid);
ix=find(SACGridV(1:end-1).*SACGridV(2:end)<=0);
ProposedEquilibrium_deg=NaN;
if ~isempty(ix)
    [~,ii]=min(abs((SACGrid(ix)+SACGrid(ix+1))/2-30*SACArmBias(1)));
    j=ix(ii);
    ProposedEquilibrium_deg=fzero(voltageFcn,[SACGrid(j),SACGrid(j+1)]);
end
agentCal=agentDeploy; policyCal=policyRef;
% Compatibility with existing hardware workspace variables.
SAC_ArmNorm=1/deg2rad(30); SAC_PendNorm=1/deg2rad(20); SAC_VelNorm=1/5;
SAC_ActionToVoltage=Vmax_RL; SAC_VoltageToPWM=255/Vmax_RL;
SAC_PWMToAction=1/255; SAC_ActionDelayIC=0; SAC_ActionDelayTs=Ts_RL;
% These are proposed commissioning constants, NOT implemented safety limits.
SAC_CommissionVoltageLimit=3;
SAC_CommissionPWMLimit=floor(255*SAC_CommissionVoltageLimit/Vmax_RL);
SAC_CommissionArmTrip_rad=deg2rad(15);
SAC_CommissionPendTrip_rad=deg2rad(10);
SAC_CommissionPendArmWindow_rad=deg2rad(1);

if SACFirstSetup
    [f,p]=uigetfile('*.slx','Select latest saved SAC HARDWARE model (not Simscape or PP)',SACProjectDir);
    assert(~isequal(f,0),'Source selection cancelled.');
    SACSourceFile=fullfile(p,f);
    [~,src]=fileparts(SACSourceFile);
    assert(startsWith(src,'Furuta_Hardware_SAC')&&~strcmp(src,mdlHW),'Select existing SAC hardware model.');
    if bdIsLoaded(src)
        assert(strcmp(get_param(src,'Dirty'),'off'),'Save source model edits first.');
    end
    % Generate new deterministic policy file, never overwrite old policy.
    generatePolicyBlock(agentDeploy,MATFileName=string(SACPolicyName));
    assert(isfile(SACPolicyFile),'Expected generated MAT file not found.');
    copyfile(SACSourceFile,SACModelFile);
    load_system(SACModelFile);
    policyBlock=[mdlHW '/Policy'];
    biasBlock=[mdlHW '/Bias1'];
    assert(strcmp(get_param(biasBlock,'BlockType'),'Bias'),'Expected Bias1 block missing.');
    assert(strcmp(get_param(biasBlock,'Bias'),'SACArmBias'),'Existing calibration block uses a different parameter.');
    assert(isfield(get_param(policyBlock,'DialogParameters'),'MATFile'),'Expected Policy MATFile mask parameter missing.');
    set_param(policyBlock,'MATFile',SACPolicyName);
    % No live streaming for standalone motor-off code-generation test.
    set_param(mdlHW,'SignalLogging','off');
    save_system(mdlHW);
    save(SACConfigFile,'SACCheckpointFile','SACPolicyName','mdlHW','SACSourceFile');
else
    load_system(SACModelFile);
end
assert(strcmp(get_param([mdlHW '/Policy'],'MATFile'),SACPolicyName),'Policy filename mismatch.');
assert(strcmp(get_param([mdlHW '/Bias1'],'Bias'),'SACArmBias'),'Calibration parameter mismatch.');
open_system(mdlHW);
fprintf('\nHA40 hardware preparation (motor supply disconnected)\n');
fprintf('Agent: %s\nPolicy: %s\nModel: %s\n',SACCheckpointFile,SACPolicyFile,SACModelFile);
fprintf('Benchmark arm bias: %.10f\nOrigin requested voltage: %.9f V\n',SACArmBias(1),V_at_zero);
fprintf('Candidate zero-voltage equilibrium (diagnostic only): %.8f deg\n',ProposedEquilibrium_deg);
fprintf('No new calibration applied. No build, deployment or arming performed.\n');
fprintf('Verify policy equivalence, final PWM path, independent cutoff, mechanical travel protection, one-shot arming and RAM timing before any powered trial.\n');
