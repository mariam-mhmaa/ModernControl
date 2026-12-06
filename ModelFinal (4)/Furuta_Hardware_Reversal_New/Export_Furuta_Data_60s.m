function [data,filename,quality] = Export_Furuta_Data_60s(source,pendulumOffset)
% Export the 60 s sweep without inventing missing samples.
% source: SDI run ID (default latest), or path to a previously saved raw MAT.
if nargin < 1 || isempty(source)
    ids = Simulink.sdi.getAllRunIDs;
    assert(~isempty(ids),'No SDI runs available.');
    source = ids(end);
end
if nargin < 2, pendulumOffset = 0; end
validateattributes(pendulumOffset,{'numeric'},{'real','finite','scalar'});
Ts = 0.005; Motor_CPR = 1500; Pendulum_CPR = 4000;
PWM_levels = [0 90 130 160 200 230 255];
Voltage_levels = [0 4.1 5.9 7.3 9.1 10.6 11.7];
voltageCalibration = table(PWM_levels(:),Voltage_levels(:), ...
    'VariableNames',{'PWM_magnitude','Voltage_magnitude_V'});
voltageAssumptions = ['Measured average magnitudes; symmetric sign mapping. ' ...
    'Zero PWM assumed zero equivalent voltage; transient voltage not measured.'];
names = {'PWM_cmd','Motor_Count','Pendulum_Count'};
if ischar(source) || isstring(source)
    s = load(source,'raw','runID');
    raw = s.raw;
    if isfield(s,'runID'), runID = s.runID; else, runID = 0; end
else
    runID = source;
    r = Simulink.sdi.getRun(runID);
    assert(~strcmpi(r.Status,'Running'),'Stop Monitor & Tune first.');
    assert(contains(lower(char(r.SimMode)),'external'),'Select an External Mode run.');
    raw = struct;
    for k = 1:r.SignalCount
        sig = getSignalByIndex(r,k);
        name = char(sig.Name);
        if ismember(name,names)
            assert(~isfield(raw,name),'Duplicate signal name: %s',name);
            raw.(name) = sig.Values;
        end
    end
end
assert(all(isfield(raw,names)),'Missing PWM_cmd, Motor_Count or Pendulum_Count.');
base = fullfile(pwd,sprintf('Furuta_Sweep_run%d_%s',runID,datestr(now,'yyyymmdd_HHMMSS')));
rawFile = [base '_raw.mat'];
save(rawFile,'raw','runID','Ts','Motor_CPR','Pendulum_CPR', ...
    'pendulumOffset','voltageCalibration','voltageAssumptions');
fprintf('Raw capture preserved: %s\n',rawFile);

% Analyze each signal using its own original timestamps.
t = cell(1,3); y = cell(1,3);
rows = zeros(3,10);
for k = 1:3
    tk = double(raw.(names{k}).Time(:));
    vk = double(raw.(names{k}).Data(:));
    assert(numel(tk)==numel(vk) && numel(tk)>=2 && ...
        all(isfinite(tk)) && all(isfinite(vk)), 'Invalid signal: %s',names{k});
    assert(all(diff(tk)>=0),'Out-of-order timestamps in %s. Raw MAT preserved.',names{k});
    % Remove identical duplicate records only; never choose between conflicting values.
    sameTime = [false;diff(tk)==0];
    sameValue = [false;diff(vk)==0];
    assert(~any(sameTime & ~sameValue), ...
        'Conflicting duplicate samples in %s. Raw MAT preserved.',names{k});
    dup = nnz(sameTime);
    tk(sameTime)=[]; vk(sameTime)=[];
    assert(numel(tk)>=2,'Insufficient distinct timestamps in %s.',names{k});
    t{k}=tk; y{k}=vk;
    dt=diff(tk);
    irregular=nnz(abs(dt-Ts)>=1e-5);
    gap=dt>1.5*Ts;
    missing=sum(max(round(dt(gap)/Ts)-1,0));
    rows(k,:)=[numel(tk),tk(1),tk(end),median(dt),min(dt),max(dt), ...
        dup,irregular,nnz(gap),missing];
end
quality = array2table(rows,'VariableNames',{'Samples','Start_s','End_s', ...
    'MedianStep_s','MinStep_s','MaxStep_s','DuplicatesRemoved', ...
    'IrregularIntervals','GapIntervals','EstimatedMissingInside'});
quality = addvars(quality,names(:),'Before',1,'NewVariableNames','Signal');
disp(quality);

pwm=y{1};
[known,idx]=ismember(abs(pwm),PWM_levels);
volts=nan(size(pwm));
volts(known)=sign(pwm(known)).*reshape(Voltage_levels(idx(known)),[],1);
if any(~known)
    warning('Uncalibrated PWM values: %s. Corresponding voltage is NaN.', ...
        mat2str(unique(pwm(~known)).'));
end
if any(abs(pwm)>255 | pwm~=fix(pwm)), warning('Invalid PWM command values.'); end
for k=2:numel(PWM_levels)
    p=PWM_levels(k);
    fprintf('PWM %3d: %d positive, %d negative samples\n',p,nnz(pwm==p),nnz(pwm==-p));
end

% Keep full input history and each measured output at its own timestamps.
% Position references assume stationary arm and downward pendulum at run start.
a0=2*pi*(y{2}-y{2}(1))/Motor_CPR;
a1rel=2*pi*(y{3}-y{3}(1))/Pendulum_CPR;
a1=a1rel+pendulumOffset;
w0=[0;diff(a0)./diff(t{2})]; w1=[0;diff(a1)./diff(t{3})];
% Do not report a gap-spanning difference as instantaneous velocity.
w0([false;diff(t{2})>1.5*Ts])=NaN;
w1([false;diff(t{3})>1.5*Ts])=NaN;
PWM_cmd=timeseries(pwm,t{1},'Name','PWM_cmd');
V_model=timeseries(volts,t{1},'Name','V_model');
PWM_cmd=setinterpmethod(PWM_cmd,'zoh');
V_model=setinterpmethod(V_model,'zoh');
Motor_Count=timeseries(y{2},t{2},'Name','Motor_Count');
Pendulum_Count=timeseries(y{3},t{3},'Name','Pendulum_Count');
Theta0_real=timeseries(a0,t{2},'Name','Theta0_real');
Theta1_real=timeseries(a1,t{3},'Name','Theta1_real');
Theta1_relative=timeseries(a1rel,t{3},'Name','Theta1_relative');
Omega0_real=timeseries(w0,t{2},'Name','Omega0_real');
Omega1_real=timeseries(w1,t{3},'Name','Omega1_real');

% CSV contains only contemporaneous measured rows (10 us matching tolerance).
% Nothing is interpolated; unmatched samples are retained in the MAT timeseries.
tol=1e-5;
[ok0,i0]=ismembertol(t{1},t{2},tol,'DataScale',1);
[ok1,i1]=ismembertol(t{1},t{3},tol,'DataScale',1);
keep=ok0 & ok1;
j0=i0(keep); j1=i1(keep);
assert(numel(unique(j0))==numel(j0) && numel(unique(j1))==numel(j1), ...
    'Ambiguous timestamp alignment. Raw MAT preserved.');
data=table(t{1}(keep),pwm(keep),volts(keep),y{2}(j0),y{3}(j1), ...
    a0(j0),w0(j0),a1(j1),w1(j1),a1rel(j1), ...
    'VariableNames',{'Time_s','PWM_cmd','V_model','Motor_Count','Pendulum_Count', ...
    'Theta0_real','Omega0_real','Theta1_real','Omega1_real','Theta1_relative'});
complete=all(abs(rows(:,2))<Ts/2 & rows(:,3)>=59.99 & rows(:,3)<=60.01);
allLevels=all(ismember(PWM_levels(2:end),abs(pwm)));
aligned=nnz(keep)==numel(pwm) && nnz(keep)==numel(y{2}) && nnz(keep)==numel(y{3});
% Conservative automatic flag; even a true flag does not validate physical behaviour.
readyForReview=complete && aligned && all(known) && allLevels && ...
    all(rows(:,8)==0) && pwm(1)==0 && pwm(end)==0;
filename=[base '.mat'];
save(filename,'data','quality','raw','runID','Ts','Motor_CPR','Pendulum_CPR', ...
    'pendulumOffset','voltageCalibration','voltageAssumptions','readyForReview', ...
    'PWM_cmd','V_model','Motor_Count','Pendulum_Count','Theta0_real','Omega0_real', ...
    'Theta1_real','Omega1_real','Theta1_relative');
writetable(data,[base '.csv']);
fprintf('Exported %d common measured rows.\nMAT: %s\nCSV: %s.csv\n',height(data),filename,base);
if ~readyForReview
    warning(['Capture needs review before estimation. Do not assume a held PWM ' ...
        'through a missing input interval is the real command. Inspect quality and original timeseries.']);
else
    fprintf('Automatic timing and calibration checks passed; inspect physical response before fitting.\n');
end
figure('Name','Furuta sweep (original timestamps)');
subplot(4,1,1); stairs(t{1},pwm); grid on; ylabel('PWM');
subplot(4,1,2); stairs(t{1},volts); grid on; ylabel('Voltage (V)');
subplot(4,1,3); plot(t{2},a0,t{3},a1); grid on; ylabel('Position (rad)'); legend('Motor','Pendulum');
subplot(4,1,4); plot(t{2},w0,t{3},w1); grid on; ylabel('Speed (rad/s)'); xlabel('Time (s)'); legend('Motor','Pendulum');
end
