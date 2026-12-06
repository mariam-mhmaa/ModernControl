%% DODO — behavior-cloned SAC reference, deployment PREPARATION only.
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

SACConfigFile=fullfile(SACProjectDir,'SAC_BC_Deployment_Config.mat');
mdlHW='Furuta_Hardware_SAC_BC';
SACModelFile=fullfile(SACProjectDir,[mdlHW '.slx']);
SACPolicyName='Furuta_SAC_BC_Policy.mat';
SACPolicyFile=fullfile(SACProjectDir,SACPolicyName);
SACFirstSetup=~isfile(SACConfigFile);
if SACFirstSetup
    assert(~isfile(SACModelFile) && ~isfile(SACPolicyFile) && ~bdIsLoaded(mdlHW), ...
        'Existing BC artifacts without config. Preserve them and inspect before proceeding.');
    [f,p]=uigetfile('SAC_BC_Initial.mat','Select original behavior-cloned agent',SACProjectDir);
    assert(~isequal(f,0) && strcmp(f,'SAC_BC_Initial.mat'),'Select the benchmarked SAC_BC_Initial.mat.');
    SACCheckpointFile=fullfile(p,f);
else
    C=load(SACConfigFile,'SACPolicyName','mdlHW');

    assert(strcmp(C.mdlHW,mdlHW) && ...
           strcmp(C.SACPolicyName,SACPolicyName));

    SACCheckpointFile = fullfile(SACProjectDir, ...
        'SAC_BC_Initial.mat');

    assert(isfile(SACModelFile) && isfile(SACPolicyFile), ...
        'Candidate model or policy is missing.');
end
assert(isfile(SACCheckpointFile),'Selected checkpoint is missing.');
SACCheckpointData=load(SACCheckpointFile,'agentBC','SACArmBias','Summary');
assert(isfield(SACCheckpointData,'agentBC'),'Missing agentBC.');
agentDeploy=SACCheckpointData.agentBC;
assert(endsWith(class(agentDeploy),'rlSACAgent') && isscalar(agentDeploy));
agentDeploy.UseExplorationPolicy=false;
assert(abs(agentDeploy.AgentOptions.SampleTime-Ts_RL)<1e-12);
obsInfo=getObservationInfo(agentDeploy); actInfo=getActionInfo(agentDeploy);
assert(isscalar(obsInfo)&&isequal(obsInfo.Dimension,[5 1]));
assert(isscalar(actInfo)&&prod(actInfo.Dimension)==1&&actInfo.LowerLimit==-1&&actInfo.UpperLimit==1);
policyRef=getGreedyPolicy(agentDeploy);

% Preserve the EXACT calibration used in the matched benchmark.
SACArmBias=double(SACCheckpointData.SACArmBias(:));
assert(isequal(size(SACArmBias),[5 1]) && max(abs(SACArmBias-[-0.020334491;0;0;0;0]))<1e-9);
assert(SACCheckpointData.Summary.RequestedRMSE_V(2)<.1 && SACCheckpointData.Summary.EstimatedSat_pct(2)==0);
V_at_zero=12*double(cell2mat(getAction(policyRef,{SACArmBias})));
assert(abs(V_at_zero)<1e-5, 'Checkpoint/bias does not reproduce BC origin voltage.');
assert(floor(max(-255,min(255,255*V_at_zero/12+15*sign(V_at_zero)))+.5)==0, ...
    'Nonzero origin PWM: investigate numerical residual before proceeding.');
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
    set_param(policyBlock,'MATFile',SACPolicyFile);
    % No live streaming for standalone motor-off code-generation test.
    set_param(mdlHW,'SignalLogging','off');
    save_system(mdlHW);
    save(SACConfigFile,'SACCheckpointFile','SACPolicyName','mdlHW','SACSourceFile');
else
    load_system(SACModelFile);

    % Update policy path after relocating the project.
    policyBlock = [mdlHW '/Policy'];

    if ~strcmp(get_param(policyBlock,'MATFile'), ...
            SACPolicyFile)

        set_param(policyBlock,'MATFile',SACPolicyFile);

        fprintf('Policy path updated successfully.\n');
    end
end

assert(strcmp(get_param([mdlHW '/Policy'],'MATFile'), ...
    SACPolicyFile),'Policy filename mismatch.');
assert(strcmp(get_param([mdlHW '/Bias1'],'Bias'),'SACArmBias'),'Calibration parameter mismatch.');
open_system(mdlHW);
fprintf('\nBC hardware preparation (motor supply disconnected)\n');
fprintf('Agent: %s\nPolicy: %s\nModel: %s\n',SACCheckpointFile,SACPolicyFile,SACModelFile);
fprintf('Benchmark arm bias: %.10f\nOrigin requested voltage: %.9f V\n',SACArmBias(1),V_at_zero);
fprintf('No new calibration applied. No build, deployment or arming performed.\n');
fprintf('Verify policy equivalence, final PWM path, independent cutoff, mechanical travel protection, one-shot arming and RAM timing before any powered trial. This script does not implement the logger or safety protections.\n');
