%% Furuta RL - Step 01I.9: Fast Restart validation
% Run from the RL project folder. Tests the ORIGINAL training model.
% No training, model saving, or permanent enabling of Fast Restart.

RL_Environment_Setup;
mdlFR = 'Furuta_RL_Stabilization';
assert(bdIsLoaded(mdlFR),'Training model is not loaded.');
assert(strcmp(get_param(mdlFR,'Solver'),'ode15s'),'Unexpected solver.');

% Matched resets: six independently generated states, plus two repeats
% separated by other episodes to reveal stale state/history.
rng(50,'twister');
XuniqueFR = x0_min_RL + (x0_max_RL-x0_min_RL).*rand(4,6);
X0_FR = XuniqueFR(:,[1 2 3 4 1 5 6 3]);
assert(size(unique(XuniqueFR','rows'),1)==6,'Duplicate reset states.');
FRSteps = MaxStepsPerEpisode;
FRConfig = struct('Ts',Ts_RL,'Vmax',Vmax_RL,'Pfail',P_fail_RL, ...
    'Rmax',R_max_RL,'MaxSteps',FRSteps, ...
    'ResetTol',[1e-5;1e-4;1e-5;1e-4],'TimeTol',1e-9, ...
    'StateTol',[deg2rad(0.05);0.05;deg2rad(0.05);0.05], ...
    'VoltageRMSTol',0.05,'RewardTol',1,'ObsTol',1e-8);
FRConfig.Solver = get_param(mdlFR,'Solver');
FRConfig.MaxStep = get_param(mdlFR,'MaxStep');
FRConfig.RelTol = get_param(mdlFR,'RelTol');
FRConfig.AbsTol = get_param(mdlFR,'AbsTol');

% Run the same sequence with Fast Restart OFF and ON. The function restores
% the original reset callback, agent exploration flag and OFF setting.
[FastRestartResults,FastRestartPassed,FastRestartSpeedup, ...
    FastRestartTimes,FRData,FastRestartError] = ...
    FRCompare(env,agentObj,mdlFR,X0_FR,FRConfig);

disp(FastRestartResults);
disp(FastRestartTimes);
fprintf('Fast Restart equivalence passed: %d\n',FastRestartPassed);
fprintf('Batch speedup (OFF / ON): %.3fx\n',FastRestartSpeedup);
if strlength(FastRestartError)>0
    fprintf('Diagnostic: %s\n',FastRestartError);
end

outputDirFR = fileparts(mfilename('fullpath'));
if isempty(outputDirFR), outputDirFR = pwd; end
save(fullfile(outputDirFR,'RL_Fast_Restart_Validation_01.mat'), ...
    'X0_FR','FRConfig','FRData','FastRestartResults', ...
    'FastRestartPassed','FastRestartSpeedup','FastRestartTimes','FastRestartError');

if FastRestartPassed
    disp('Fast Restart is compatible with the tested resets and policy.');
else
    disp('Fast Restart NOT approved. Keep UseFastRestart off.');
end
% Intentionally do not turn Fast Restart on in RL_Environment_Setup yet.

%% Local functions
function [results,passed,speedup,times,data,errorText] = FRCompare(env,agent,mdl,X0,cfg)
    originalReset = env.ResetFcn;
    originalExplore = agent.UseExplorationPolicy;
    originalRng = rng;
    cleanup = onCleanup(@() FRRestore(env,agent,mdl,originalReset,originalExplore,originalRng)); %#ok<NASGU>
    agent.UseExplorationPolicy = false;
    N = size(X0,2);
    data = cell(N,2);
    wall = nan(2,1);
    modes = ["off";"on"];
    results = table();
    passed = false;
    speedup = NaN;
    errorText = "";
    for mode = 1:2
        try
            % One sim call per mode: keep the compiled model available for
            % successive episodes within the ON batch.
            FRDisable(mdl);
            env.UseFastRestart = char(modes(mode));
            resetCount = 0;
            env.ResetFcn = @nextReset;
            rng(51,'twister');
            opts = rlSimulationOptions('MaxSteps',cfg.MaxSteps, ...
                'NumSimulations',N,'SimulationStorageType','memory', ...
                'UseParallel',false,'StopOnError','on');
            fprintf('\nFast Restart %s: %d episodes\n',modes(mode),N);
            timer = tic;
            experiences = sim(env,agent,opts);
            wall(mode) = toc(timer);
            assert(numel(experiences)==N,'Incorrect number of episode results.');
            assert(resetCount==N,'Unexpected reset callback count: %d.',resetCount);
            for i = 1:N
                ex = experiences(i);
                storage = ex.SimulationInfo;
                if storage.NumSimulations == N
                    simOut = storage(i);
                elseif storage.NumSimulations == 1
                    simOut = storage(1);
                else
                    error('Unexpected number of stored simulations.');
                end
                data{i,mode} = FRRead(ex,simOut.logsout,X0(:,i),cfg);
                fprintf('  Episode %02d | %d transitions | reset = %d | history = %d\n', ...
                    i,numel(data{i,mode}.Reward),data{i,mode}.ResetOK,data{i,mode}.HistoryOK);
            end
        catch ME
            errorText = string(getReport(ME,'extended','hyperlinks','off'));
            warning('FastRestartValidation:BatchFailed','Batch %s failed: %s',modes(mode),ME.message);
            break
        end
    end
    times = table(modes,wall,'VariableNames',{'FastRestart','BatchWallTime_s'});
    if all(isfinite(wall)) && wall(2)>0, speedup = wall(1)/wall(2); end
    if any(cellfun(@isempty,data),'all'), return; end

    sameTime = false(N,1); sameOutcome = false(N,1);
    resetOK = false(N,1); historyOK = false(N,1); pairPassed = false(N,1);
    armErr = nan(N,1); pendErr = nan(N,1); velErr = nan(N,1);
    voltErr = nan(N,1); rewardErr = nan(N,1); obsErr = nan(N,1);
    stepsOff = zeros(N,1); stepsOn = zeros(N,1);
    for i=1:N
        a = data{i,1}; b = data{i,2};
        stepsOff(i)=numel(a.Reward); stepsOn(i)=numel(b.Reward);
        resetOK(i)=a.ResetOK && b.ResetOK;
        historyOK(i)=a.HistoryOK && b.HistoryOK;
        sameTime(i)=numel(a.Time)==numel(b.Time) && ...
            all(abs(a.Time-b.Time)<=cfg.TimeTol);
        sameOutcome(i)=isequal(a.Done,b.Done) && a.EpisodeOK && b.EpisodeOK;
        rewardErr(i)=abs(sum(a.Reward)-sum(b.Reward));
        if sameTime(i)
            E = abs(a.X-b.X);
            armErr(i)=rad2deg(max(E(1,:)));
            pendErr(i)=rad2deg(max(E(3,:)));
            velErr(i)=max(E([2 4],:),[],'all');
            voltErr(i)=sqrt(mean((a.V-b.V).^2));
            obsErr(i)=max(abs(a.Obs-b.Obs),[],'all');
            pairPassed(i)=resetOK(i) && historyOK(i) && sameOutcome(i) && ...
                all(max(E,[],2)<=cfg.StateTol) && voltErr(i)<=cfg.VoltageRMSTol && ...
                rewardErr(i)<=cfg.RewardTol;
        end
    end
    results = table((1:N)',stepsOff,stepsOn,resetOK,historyOK,sameTime,sameOutcome, ...
        armErr,pendErr,velErr,voltErr,rewardErr,obsErr,pairPassed, ...
        'VariableNames',{'Episode','StepsOff','StepsOn','ResetOK','HistoryOK', ...
        'SameTime','SameOutcome','MaxArmError_deg','MaxPendError_deg', ...
        'MaxVelocityError_rad_s','RMSVoltageDifference_V','RewardDifference', ...
        'MaxObservationDifference','Passed'});
    % Ensure action history was tested on at least one genuinely moving command.
    exercised = any(cellfun(@(d) any(abs(d.V)>1e-6),data(:)));
    passed = all(pairPassed) && exercised;
    if ~exercised, errorText = "No nonzero voltage; action history coverage insufficient."; end
    if ~all(pairPassed), errorText = "One or more matched episodes failed equivalence checks."; end

    function in = nextReset(in)
        resetCount = resetCount+1;
        assert(resetCount<=N,'Reset callback invoked more than expected.');
        x0 = X0(:,resetCount);
        % Exercise the actual reset function using a degenerate interval.
        in = FurutaResetFcn(in,x0,x0);
    end
end

function d = FRRead(ex,logs,x0,cfg)
    fields=fieldnames(ex.Observation);
    assert(numel(fields)==1,'Unexpected observation channel count.');
    obsTS=ex.Observation.(fields{1});
    t=obsTS.Time(:); r=double(ex.Reward.Data(:));
    doneAgent=logical(ex.IsDone.Data(:));
    n=numel(r);
    assert(n>=1 && n<=cfg.MaxSteps && numel(t)==n+1 && numel(doneAgent)==n);
    assert(abs(t(1))<=cfg.TimeTol && all(abs(diff(t)-cfg.Ts)<=cfg.TimeTol));
    names={'theta0_raw','omega0_raw','theta1_raw','omega1_raw','V_applied','a_prev','a_prev2','isDone'};
    missing=setdiff(names,logs.getElementNames);
    assert(isempty(missing),'Missing signals: %s',strjoin(missing,', '));
    X=zeros(4,n+1); O=zeros(5,n+1);
    V=zeros(n,1); prev=zeros(n+1,1); prev2=prev; D=false(n+1,1);
    ts=cell(1,numel(names));
    for j=1:numel(names), ts{j}=logs.getElement(names{j}).Values; end
    for i=1:n+1
        for j=1:4, X(j,i)=FRSample(ts{j},t(i),cfg.TimeTol); end
        val=getdatasamples(obsTS,i); O(:,i)=val(:);
        prev(i)=FRSample(ts{6},t(i),cfg.TimeTol);
        prev2(i)=FRSample(ts{7},t(i),cfg.TimeTol);
        D(i)=logical(FRSample(ts{8},t(i),cfg.TimeTol));
        if i<=n, V(i)=FRSample(ts{5},t(i),cfg.TimeTol); end
    end
    assert(all(isfinite([X(:);O(:);V;prev;prev2;r])),'Nonfinite logged signal.');
    assert(all(abs(V)<=cfg.Vmax+1e-8),'Voltage bound exceeded.');
    resetOK=all(abs(X(:,1)-x0)<=cfg.ResetTol);
    ap=V/cfg.Vmax;
    historyOK=all(abs(prev-[0;ap])<=cfg.ObsTol) && ...
        all(abs(prev2-[0;0;ap(1:end-1)])<=cfg.ObsTol) && ...
        all(abs(O(5,:)'-prev)<=cfg.ObsTol);
    episodeOK=isequal(doneAgent,D(2:end)) && ~any(D(1:end-1)) && ...
        (D(end) || n==cfg.MaxSteps) && all(r>=-cfg.Pfail-1e-8 & r<=cfg.Rmax+1e-8) && ...
        all(r(~D(2:end))>0) && (~D(end) || abs(r(end)+cfg.Pfail)<=1e-8);
    d=struct('Time',t,'X',X,'Obs',O,'V',V,'Reward',r,'Done',D, ...
        'ResetOK',resetOK,'HistoryOK',historyOK,'EpisodeOK',episodeOK);
end

function v=FRSample(ts,t,tol)
    idx=find(abs(ts.Time-t)<=tol,1,'last');
    assert(~isempty(idx),'Missing sample at t=%.9f s.',t);
    v=getdatasamples(ts,idx); v=double(v(:));
    assert(isscalar(v),'Expected scalar logged signal.');
end

function FRDisable(mdl)
    if bdIsLoaded(mdl) && strcmp(get_param(mdl,'FastRestart'),'on')
        set_param(mdl,'FastRestart','off');
    end
end

function FRRestore(env,agent,mdl,resetFcn,explore,rngState)
    try, FRDisable(mdl); catch ME, warning('%s',ME.message); end
    try, env.UseFastRestart='off'; catch ME, warning('%s',ME.message); end
    try, env.ResetFcn=resetFcn; catch ME, warning('%s',ME.message); end
    try, agent.UseExplorationPolicy=explore; catch ME, warning('%s',ME.message); end
    rng(rngState);
end
