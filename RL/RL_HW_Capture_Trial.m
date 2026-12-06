function file = RL_HW_Capture_Trial
% Run AFTER one supervised hardware trial, with motor power disabled.
% Select explicit SDI run ID. Saves raw data, never runs hardware/trains.
ids = Simulink.sdi.getAllRunIDs;
assert(~isempty(ids),'No SDI runs available.');
for i=1:numel(ids)
    r=Simulink.sdi.getRun(ids(i));
    fprintf('Run %d: %s\n',ids(i),char(r.Name));
end
id=input('Enter the SDI run ID of the finished trial: ');
assert(isscalar(id)&&ismember(id,ids),'Invalid run ID.');
r=Simulink.sdi.getRun(id);
HWData=Simulink.sdi.exportRun(id);
assert(isa(HWData,'Simulink.SimulationData.Dataset'),'Expected SDI Dataset.');
disp(HWData);
kind=menu('Choose actual end of this run','Angle safety trip','Normal 5 s horizon','Manual stop / other interruption','Motor disconnected / logging check');
assert(kind>0,'Capture cancelled.');
labels=["angle_trip","horizon","manual_stop","unpowered"];
metadata=struct('RunID',id,'RunName',string(r.Name), ...
    'EndReason',labels(kind),'SampleTime',0.005,'NominalVoltage',12, ...
    'ArmTrip_deg',15,'PendTrip_deg',10,'MaxPWMLimit',NaN, ...
    'SafetyConfirmed',false,'Notes',"");
if kind~=4
    metadata.MaxPWMLimit=input('Verified actual PWM ceiling used (integer 1..255): ');
    assert(isscalar(metadata.MaxPWMLimit)&&isfinite(metadata.MaxPWMLimit)&& ...
        metadata.MaxPWMLimit>=1&&metadata.MaxPWMLimit<=255&& ...
        metadata.MaxPWMLimit==floor(metadata.MaxPWMLimit),'Invalid PWM limit.');
    metadata.SafetyConfirmed=strcmpi(strtrim(input(['Did the actual model use a verified manual one-shot enable, ', ...
        '15/10 deg trips, independent cutoff and 5 s maximum? (yes/no): '],'s')),'yes');
end
metadata.Notes=string(input('Notes (include policy, start angles, supply, anomalies): ','s'));
folder=fullfile(pwd,'SAC_HW_Raw');
if ~isfolder(folder), mkdir(folder); end
file=fullfile(folder,['HW_' char(datetime('now','Format','yyyyMMdd_HHmmss_SSS')) '_run' num2str(id) '.mat']);
assert(~isfile(file),'Capture file already exists.');
save(file,'HWData','metadata','-v7.3');
fprintf('Saved raw trial: %s\n',file);
if ~metadata.SafetyConfirmed, fprintf('Not approved for training; raw file preserved.\n'); end
end
