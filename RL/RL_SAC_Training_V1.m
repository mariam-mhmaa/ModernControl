%% Furuta pendulum - Steps 02H and 02I: SAC pilot training
% Run from the active RL project folder, not the frozen archive.
% This starts a NEW run from the saved untrained agent, not a resume.

%% 1. Restore environment FIRST (SystemParameters may clear the workspace)
RL_Environment_Setup;
assert(isfile('Furuta_SAC_Config_V1.mat'), ...
    'Missing Furuta_SAC_Config_V1.mat. Complete Step 02G first.');
load('Furuta_SAC_Config_V1.mat','agentSAC','initOpts');
assert(exist('agentSAC','var')==1,'Configured SAC agent not loaded.');
assert(strcmp(env.UseFastRestart,'off'),'Fast Restart must remain off.');
assert(isequal(obsInfo.Dimension,[5 1]) && isequal(actInfo.Dimension,[1 1]));
assert(actInfo.LowerLimit==-1 && actInfo.UpperLimit==1);
assert(abs(Ts_RL-0.005)<1e-12 && MaxStepsPerEpisode==1000);

%% 2. Verify saved learning configuration
sacOpts = agentSAC.AgentOptions;
assert(abs(sacOpts.SampleTime-Ts_RL)<1e-12);
assert(abs(sacOpts.DiscountFactor-0.9975)<1e-12);
assert(abs(sacOpts.EntropyWeightOptions.EntropyWeight-0.1)<1e-12);
assert(sacOpts.EntropyWeightOptions.TargetEntropy==-1);
assert(abs(sacOpts.EntropyWeightOptions.LearnRate-3e-4)<1e-12);
assert(abs(sacOpts.ActorOptimizerOptions.LearnRate-3e-4)<1e-12);
assert(sacOpts.ActorOptimizerOptions.GradientThreshold==10);
assert(strcmp(sacOpts.ActorOptimizerOptions.GradientThresholdMethod,'global-l2norm'));
for i=1:2
    assert(abs(sacOpts.CriticOptimizerOptions(i).LearnRate-3e-4)<1e-12);
    assert(sacOpts.CriticOptimizerOptions(i).GradientThreshold==10);
    assert(strcmp(sacOpts.CriticOptimizerOptions(i).GradientThresholdMethod,'global-l2norm'));
end
assert(sacOpts.ExperienceBufferLength==100000);
assert(sacOpts.MiniBatchSize==256 && sacOpts.NumWarmStartSteps==2048);
assert(sacOpts.LearningFrequency==4 && sacOpts.NumEpoch==1);
assert(sacOpts.MaxMiniBatchPerEpoch==4 && sacOpts.NumStepsToLookAhead==1);
assert(abs(sacOpts.TargetSmoothFactor-0.005)<1e-12);
assert(sacOpts.PolicyUpdateFrequency==1 && sacOpts.TargetUpdateFrequency==1);
assert(sacOpts.UseCriticTargetEntropy);
% Preserve training state in checkpoints; fresh pilot starts with empty replay.
sacOpts.InfoToSave = struct('Optimizer',true,'PolicyState',true, ...
    'Target',true,'ExperienceBuffer',true);
sacOpts.ResetExperienceBufferBeforeTraining = true;
agentSAC.AgentOptions = sacOpts;
agentSAC.UseExplorationPolicy = true;

%% 3. Bind the configured agent to the actual training model
% Keep the existing block variable name; do not alter the frozen model.
agentObj = agentSAC;
mdl = 'Furuta_RL_Stabilization';
agentBlock = [mdl '/RL Agent'];
set_param(agentBlock,'Agent','agentObj');
assert(strcmp(get_param(agentBlock,'Agent'),'agentObj'));

%% 4. Separate, non-overwriting output directory
runID = char(datetime('now','Format','yyyyMMdd_HHmmss_SSS'));
runDir = fullfile(pwd,'SAC_Training_Runs',['V1_Pilot_' runID]);
assert(~isfolder(runDir),'Run directory already exists.');
mkdir(runDir);
checkpointDir = fullfile(runDir,'Checkpoints');
mkdir(checkpointDir);

%% 5. Training and periodic deterministic evaluation
trainOpts = rlTrainingOptions( ...
    MaxEpisodes=300, ...
    MaxStepsPerEpisode=MaxStepsPerEpisode, ...
    ScoreAveragingWindowLength=20, ...
    StopTrainingCriteria="None", ...
    SaveAgentCriteria="EpisodeFrequency", ...
    SaveAgentValue=25, ...
    SaveAgentDirectory=checkpointDir, ...
    UseParallel=false, ...
    StopOnError="on", ...
    SimulationStorageType="none", ...
    Verbose=true, ...
    Plots="training-progress");

evaluator = rlEvaluator( ...
    EvaluationFrequency=25, ...
    NumEpisodes=10, ...
    MaxStepsPerEpisode=MaxStepsPerEpisode, ...
    RandomSeeds=101:110, ...
    EvaluationStatisticType="MeanEpisodeReward", ...
    UseExplorationPolicy=false);

trainingSeed=52;
rng(trainingSeed,'twister');
initialRng=rng;
save(fullfile(runDir,'InitialConfiguration.mat'), ...
    'agentSAC','sacOpts','initOpts','trainOpts','evaluator', ...
    'trainingSeed','initialRng','Ts_RL','MaxStepsPerEpisode', ...
    'x0_min_RL','x0_max_RL','-v7.3');

disp(trainOpts);
disp(evaluator);
fprintf('\nRun output: %s\n',runDir);

%% 6. Start training (use Stop Training in monitor for orderly interruption)
trainingTimer=tic;
trainingStats=train(agentObj,env,trainOpts,Evaluator=evaluator);
TrainingWallTime_s=toc(trainingTimer);

%% 7. Preserve final agent and training history
agentSAC=agentObj;
finalRng=rng;
% Make a later manual continuation from this saved agent possible.
agentSAC.AgentOptions.ResetExperienceBufferBeforeTraining=false;
save(fullfile(runDir,'SAC_V1_Pilot_Final.mat'), ...
    'agentSAC','trainingStats','trainOpts','evaluator', ...
    'TrainingWallTime_s','finalRng','-v7.3');

%% 8. Summarize results (training rewards are stochastic)
Episode=trainingStats.EpisodeIndex(:);
Reward=trainingStats.EpisodeReward(:);
Steps=trainingStats.EpisodeSteps(:);
AverageReward=trainingStats.AverageReward(:);
TrainingSummary=table(Episode,Reward,Steps,AverageReward);
EvaluationStatistics=trainingStats.EvaluationStatistics(:);
assert(numel(EvaluationStatistics)==numel(Episode), ...
    'Unexpected evaluator output dimensions; raw results already saved.');
TrainingSummary.EvaluationReward=EvaluationStatistics;
writetable(TrainingSummary,fullfile(runDir,'TrainingSummary.csv'));
lastRows=max(1,height(TrainingSummary)-19):height(TrainingSummary);
disp(TrainingSummary(lastRows,:));
% Scheduled evaluations only (avoid interpreting unevaluated entries as data).
evalRows=mod(Episode,25)==0 & isfinite(EvaluationStatistics);
EvaluationSummary=table(Episode(evalRows),EvaluationStatistics(evalRows), ...
    'VariableNames',{'Episode','MeanEvaluationReward'});
disp(EvaluationSummary);
TotalTrainingSteps=sum(Steps);
fprintf('Total training transitions: %d\n',TotalTrainingSteps);
fprintf('Training wall time: %.2f s\n',TrainingWallTime_s);

fig=figure('Name','Furuta SAC V1 pilot','Color','w');
tiledlayout(2,1);
nexttile;
plot(Episode,Reward,'Color',[.65 .65 .65]); hold on;
plot(Episode,AverageReward,'LineWidth',1.5);
plot(Episode(evalRows),EvaluationStatistics(evalRows),'o-','LineWidth',1.5);
yline(988.178807829705,'--','Pole placement');
yline(997.668625253891,':','Discrete LQR');
ylabel('Episode reward'); grid on;
legend('Training reward','Running mean','Deterministic evaluation', ...
    'Location','best');
nexttile;
plot(Episode,Steps,'LineWidth',1); hold on;
yline(MaxStepsPerEpisode,'--','Horizon');
xlabel('Training episode'); ylabel('Transitions'); grid on;
sgtitle('Furuta pendulum - SAC V1 pilot');
savefig(fig,fullfile(runDir,'SAC_V1_Training.fig'));
exportgraphics(fig,fullfile(runDir,'SAC_V1_Training.png'),'Resolution',200);
save(fullfile(runDir,'TrainingMetrics.mat'),'TrainingSummary', ...
    'EvaluationSummary','TotalTrainingSteps','TrainingWallTime_s');
fprintf('\nPilot results saved to: %s\n',runDir);
