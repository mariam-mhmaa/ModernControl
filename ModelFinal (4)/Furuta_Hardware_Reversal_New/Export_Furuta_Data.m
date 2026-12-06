function [data,filename] = Export_Furuta_Data_60s(runID,pendulumOffset)
% Export a completed Monitor & Tune run to MAT and CSV.
% Export_Furuta_Data_60s() uses the latest SDI run and relative pendulum angle.
% Export_Furuta_Data_60s([],pi) adds pi for an upright-zero model, if started down.
% Export_Furuta_Data_60s(runID,0) selects an older run explicitly.
if nargin < 1 || isempty(runID)
    ids = Simulink.sdi.getAllRunIDs;
    assert(~isempty(ids),'No recorded runs. Use Monitor & Tune first.');
    runID = ids(end);
end
if nargin < 2, pendulumOffset = 0; end
validateattributes(pendulumOffset,{'numeric'},{'real','finite','scalar'});
Ts = 0.005;
Motor_CPR = 1500;
Pendulum_CPR = 4000;
V_max = 12;
r = Simulink.sdi.getRun(runID);
assert(~isempty(regexp(char(r.Model),'^Furuta_Hardware_Reversal(_[0-9]+)?$','once')), ...
    'Select the SDI run created by the new Furuta_Hardware_Reversal model.');
assert(~strcmpi(r.Status,'Running'),'Stop or finish Monitor & Tune before exporting.');
if ~contains(lower(char(r.SimMode)),'external')
    error('Selected run is not marked as External Mode. Verify the SDI run before using physical data.');
end
fprintf('Exporting SDI run %d: %s (%s)\n',runID,char(r.Name),char(r.SimMode));

names = {'PWM_cmd','Motor_Count','Pendulum_Count'};
raw = struct;
for k = 1:r.SignalCount
    sig = getSignalByIndex(r,k);
    name = char(sig.Name);
    if ismember(name,names)
        assert(~isfield(raw,name),'Duplicate logged signal: %s',name);
        raw.(name) = sig.Values;
    end
end
assert(all(isfield(raw,names)), ...
    'Run is missing PWM_cmd, Motor_Count or Pendulum_Count. Check signal logging.');
folder = fileparts(mfilename('fullpath'));
base = fullfile(folder,['Furuta_Reversal_EXP_' datestr(now,'yyyymmdd_HHMMSS')]);
if isfile([base '.mat']) || isfile([base '.csv']) || isfile([base '_raw.mat'])
    base = sprintf('%s_run%d',base,runID);
end

% Refuse to silently align, interpolate or fill lost samples.
try
    t = double(raw.PWM_cmd.Time(:));
    assert(numel(t)>=2 && all(isfinite(t)),'Missing or invalid timestamps.');
    tol = 1e-5;
    assert(all(abs(diff(t)-Ts)<tol),'Missing, duplicated or irregular 5 ms samples.');
    assert(abs(t(1))<Ts/2 && t(end)>=59.99 && t(end)<=60.01, ...
        'Incomplete 60-second run. Verify the external-mode capture.');
    for k = 1:numel(names)
        v = raw.(names{k});
        tk = double(v.Time(:));
        assert(numel(tk)==numel(t) && all(abs(tk-t)<tol), ...
            'Signal timestamps are not aligned: %s',names{k});
        assert(numel(v.Data)==numel(t) && all(isfinite(double(v.Data(:)))), ...
            'Invalid scalar samples: %s',names{k});
    end
    pwm = double(raw.PWM_cmd.Data(:));
    assert(all(abs(pwm)<=255 & pwm==fix(pwm)), 'PWM outside the signed experiment limits.');
    allowed = false(size(t));
    for k = 0:5
        allowed = allowed | (t >= 1+10*k-1e-5 & t < 8+10*k-1e-5);
    end
    assert(all(pwm(~allowed)==0), 'PWM is nonzero outside scheduled powered windows.');
    assert(pwm(1)==0 && pwm(end)==0, 'PWM must start and end at zero.');
catch ME
    filename = [base '_raw.mat'];
    save(filename,'raw','runID','Ts','Motor_CPR','Pendulum_CPR');
    error('Capture rejected: %s\nRaw data preserved at %s',ME.message,filename);
end

PWM_cmd = double(raw.PWM_cmd.Data(:));
Motor_Count = double(raw.Motor_Count.Data(:));
Pendulum_Count = double(raw.Pendulum_Count.Data(:));
Theta0_real = 2*pi*(Motor_Count-Motor_Count(1))/Motor_CPR;
Theta1_relative = 2*pi*(Pendulum_Count-Pendulum_Count(1))/Pendulum_CPR;
Theta1_real = Theta1_relative + pendulumOffset;
% First speed sample is zero by the stationary-start experiment assumption.
Omega0_real = [0; diff(Theta0_real)./diff(t)];
Omega1_real = [0; diff(Theta1_real)./diff(t)];
V_model = V_max*PWM_cmd/255; % Nominal, not measured terminal voltage.

% Each variable is also exported as a timeseries for Parameter Estimator.
data = table(t,PWM_cmd,V_model,Motor_Count,Pendulum_Count, ...
    Theta0_real,Omega0_real,Theta1_real,Omega1_real,Theta1_relative);
data.Properties.VariableNames{1} = 'Time_s';
for k = 2:width(data)
    name = data.Properties.VariableNames{k};
    ts = timeseries(data.(name),t,'Name',name);
    if ismember(name,{'PWM_cmd','V_model'})
        ts = setinterpmethod(ts,'zoh');
    end
    assignin('base',name,ts);
    signals.(name) = ts; %#ok<AGROW>
end
filename = [base '.mat'];
save(filename,'data','raw','runID','Ts','Motor_CPR','Pendulum_CPR', ...
    'V_max','pendulumOffset');
save(filename,'-struct','signals','-append');
writetable(data,[base '.csv']);
if all(PWM_cmd==0)
    warning('Zero-PWM encoder test only: do not use it for powered motor identification.');
else
    first = find(PWM_cmd~=0,1,'first');
    travel = Motor_Count(first:end)-Motor_Count(first);
    if any(travel<0 | travel>3000)
        warning('Encoder travel exceeded the 0-3000 count envelope. Inspect before using this run.');
    end
    if ~(any(PWM_cmd>0) && any(PWM_cmd<0))
        warning('No bidirectional excitation recorded. Check PWM, direction, stall and travel limits.');
    end
end
fprintf('Saved %d aligned samples (%.3f s sample time).\n%s\n%s.csv\n', ...
    height(data),median(diff(t)),filename,base);

figure('Name','Furuta experiment');
subplot(3,1,1); stairs(t,PWM_cmd); grid on; ylabel('PWM');
subplot(3,1,2); plot(t,Theta0_real,t,Theta1_real); grid on;
ylabel('Position (rad)'); legend('Motor','Pendulum');
subplot(3,1,3); plot(t,Omega0_real,t,Omega1_real); grid on;
ylabel('Speed (rad/s)'); xlabel('Time (s)'); legend('Motor','Pendulum');
end
