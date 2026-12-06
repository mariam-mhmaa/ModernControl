%% Run 03: quantitative validation of motor angular velocity
% Uses the saved Parameter Estimator session and your existing Simulink model.
% No parameter estimation is performed and model equations are not edited.

% Always select the actual Parameter Estimator session (not the split-data MAT).
[sessionName,sessionFolder] = uigetfile('*.mat', ...
    'Select Furuta_Run03_MotorVelocity.mat (Parameter Estimator SESSION)', ...
    'Furuta_Run03_MotorVelocity.mat');
assert(~isequal(sessionName,0), 'No Parameter Estimator session selected.');
sessionFile = fullfile(sessionFolder,sessionName);

sessionVars = who('-file',sessionFile);
if ~ismember('SDOSessionData',sessionVars)
    error(['This file is not a Parameter Estimator session: %s\n' ...
           'Variables in the chosen file: %s\n' ...
           'Select Furuta_Run03_MotorVelocity.mat instead.'], ...
           sessionFile, strjoin(sessionVars,', '));
end

S = load(sessionFile,'SDOSessionData');
si = sdo.SessionInterface(S.SDOSessionData);
fprintf('Loaded session: %s\n',sessionFile);
E = si.Experiments;
assert(~isempty(E), 'No experiments found in the saved session.');

allNames = string({E.Name});
fprintf('Saved session experiments:\n');
disp(allNames(:));

% This session may have been saved before PWM90/130 validation was added.
missing = ~all(ismember(["Exp_PWM90","Exp_PWM130"],allNames));
if missing
    fprintf('Validation experiments not in session. Rebuilding from your prepared data...\n');
    split = selectMatFile('Furuta_Estimation_Validation_Split.mat');
    raw = selectMatFile('Furuta_Parameter_Estimation_Data.mat');
    needed = {'V90','V130','x0_90','x0_130'};
    for j=1:numel(needed)
        assert(isfield(split,needed{j}), 'Missing prepared variable %s.',needed{j});
    end
    assert(isfield(raw,'t') && isfield(raw,'omega0_exp'), ...
        'Original prepared data must contain t and omega0_exp.');
    ixRef = find(allNames == "Exp_PWM160",1);
    assert(~isempty(ixRef), 'PWM160 experiment needed as velocity-output template.');
    ref = E(ixRef);
    assert(numel(ref.OutputData)==1, ...
        'PWM160 template should have one output (motor angular velocity).');
    E90  = rebuildExperiment(ref,'Exp_PWM90', split.V90, split.x0_90,raw.t,raw.omega0_exp,0);
    E130 = rebuildExperiment(ref,'Exp_PWM130',split.V130,split.x0_130,raw.t,raw.omega0_exp,10);
else
    E90  = E(find(allNames=="Exp_PWM90",1));
    E130 = E(find(allNames=="Exp_PWM130",1));
end

% Apply Run 03 parameters to each simulation without modifying the model file.
par = si.Parameters;
assert(~isempty(par), 'No shared parameter definitions found in session.');
seenKt = false; seenB0 = false;
for j=1:numel(par)
    if strcmp(string(par(j).Name),"Kt")
        par(j).Value = 0.013802; seenKt = true;
    elseif strcmp(string(par(j).Name),"p(6)")
        par(j).Value = 0.0011089; seenB0 = true;
    end
end
assert(seenKt && seenB0, 'Kt and p(6) not both found in shared session parameters.');

checkExps = {E90,E130};
levels = [90,130];
RMSE = zeros(2,1); MAE = zeros(2,1); Bias = zeros(2,1);
MaxAbsError = zeros(2,1); N = zeros(2,1);
traces = cell(2,1);

for i = 1:2
    Ex = checkExps{i};
    model = char(Ex.ModelName);
    load_system(model);

    % createSimulator preserves experiment input, initial states and logging.
    simulator = createSimulator(Ex);
    % Shared identification parameters must be injected into the SIMULATOR,
    % not into experiment-specific parameters.
    simulator.Parameters = par;
    simulator = sim(simulator);
    logName = get_param(model,'SignalLoggingName');
    dataCells = find(simulator,logName); % R2025b returns a CELL ARRAY
    assert(~isempty(dataCells), 'No logged dataset %s for %s. Available: %s', ...
        logName,char(Ex.Name),strjoin(who(simulator),', '));
    if iscell(dataCells)
        ds = dataCells{1};
    else
        ds = dataCells;
    end
    assert(isa(ds,'Simulink.SimulationData.Dataset'), ...
        'Expected a Simulink logging Dataset; check model signal logging.');

    outputName = char(Ex.OutputData(1).Name);
    logged = [];
    for k = 1:numElements(ds)
        candidate = getElement(ds,k);
        if ~isa(candidate,'Simulink.SimulationData.Signal')
            continue;
        end
        if strcmp(char(candidate.Name),outputName)
            logged = candidate;
            break;
        end
    end
    if isempty(logged) && numElements(ds)==1
        logged = getElement(ds,1);
    end
    assert(~isempty(logged), ...
        'Cannot locate simulated velocity signal %s. Inspect logged signals.',outputName);

    measured = Ex.OutputData(1).Values;
    simulated = logged.Values;
    tm = double(measured.Time(:));
    ym = double(measured.Data(:));
    ts = double(simulated.Time(:));
    ys = double(simulated.Data(:));
    [ts,uniqueIdx] = unique(ts,'stable');
    ys = ys(uniqueIdx);
    assert(numel(ts)>1 && all(diff(ts)>0),'Invalid simulation time values.');
    assert(tm(1)>=ts(1)-1e-7 && tm(end)<=ts(end)+1e-7, ...
        'Simulation does not cover all validation timestamps for PWM %d.',levels(i));
    yi = interp1(ts,ys,tm,'linear');
    assert(all(isfinite(yi)) && all(isfinite(ym)), ...
        'Non-finite measured/simulated sample for PWM %d.',levels(i));

    residual = yi - ym;
    RMSE(i) = sqrt(mean(residual.^2));
    MAE(i) = mean(abs(residual));
    Bias(i) = mean(residual);
    MaxAbsError(i) = max(abs(residual));
    N(i) = numel(residual);
    traces{i} = table(tm,ym,yi,residual, ...
        'VariableNames',{'Time_s','Measured_rad_s','Simulated_rad_s','Error_rad_s'});
    fprintf('PWM %d: %d samples, RMSE %.4f, MAE %.4f, Bias %.4f rad/s\n', ...
        levels(i),N(i),RMSE(i),MAE(i),Bias(i));
end

Results = table(levels(:),N,RMSE,MAE,Bias,MaxAbsError, ...
    'VariableNames',{'PWM','Samples','RMSE_rad_s','MAE_rad_s','Bias_rad_s','MaxError_rad_s'});
disp(Results);

save('Furuta_Run03_Validation_Metrics.mat','Results','traces');
writetable(Results,'Furuta_Run03_Validation_Metrics.csv');

figure('Name','Run03 Independent Velocity Validation');
tiledlayout(2,2);
for i=1:2
    v=traces{i};
    nexttile(i);
    plot(v.Time_s,v.Measured_rad_s,'b',v.Time_s,v.Simulated_rad_s,'r');
    title(sprintf('PWM %d - velocity',levels(i)));
    xlabel('Time (s)');ylabel('rad/s');grid on;
    legend('Measured','Simulated');
    nexttile(i+2);
    plot(v.Time_s,v.Error_rad_s);
    title(sprintf('PWM %d - residual',levels(i)));
    xlabel('Time (s)');ylabel('rad/s');grid on;
end

%% Local functions
function D = selectMatFile(fileName)
    if ~isfile(fileName)
        [fn,fp] = uigetfile('*.mat',['Select ',fileName]);
        assert(~isequal(fn,0), 'Missing required file %s.', fileName);
        fileName=fullfile(fp,fn);
    end
    D=load(fileName);
end

function Exp = rebuildExperiment(ref,expName,inputTS,x0,tAll,wAll,startTime)
    Exp = ref;
    Exp.Name = expName;
    Exp.InputData = inputTS;
    t = double(tAll(:));
    w = double(wAll.Data(:));
    window = t>=startTime & t<startTime+10;
    tref=t(window)-startTime;
    assert(numel(tref)==numel(inputTS.Time), ...
        'Input/velocity count mismatch for %s.',expName);
    assert(max(abs(tref-double(inputTS.Time(:))))<1e-6, ...
        'Input/velocity timestamp mismatch for %s.',expName);
    output=ref.OutputData(1);
    output.Values = timeseries(smoothdata(w(window),'sgolay',11),tref);
    Exp.OutputData = output;
    states=ref.InitialStates;
    mechAssigned = false;
    for j=1:numel(states)
        if contains(string(states(j).Name),'Non-Linear System') && numel(states(j).Value)==4
            states(j).Value=reshape(double(x0),size(states(j).Value));
            states(j).Free=false;
            mechAssigned=true;
        end
    end
    assert(mechAssigned,'Could not locate four-state nonlinear integrator.');
    Exp.InitialStates=states;
end
