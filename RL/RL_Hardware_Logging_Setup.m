function RL_Hardware_Logging_Setup
% Configure logging on a separate copy of the supplied Furuta hardware model.
% Does not initialize, compile, deploy, arm, or run hardware.
% Run from the RL project directory after saving the original model.

src = 'Furuta_Hardware_SAC';
dst = 'Furuta_Hardware_SAC_DataCollection';
sourceFile = fullfile(pwd,[src '.slx']);
destFile = fullfile(pwd,[dst '.slx']);
assert(isfile(sourceFile),'Run from the RL project folder.');
if bdIsLoaded(src)
    assert(strcmp(get_param(src,'Dirty'),'off'), ...
        'Save the original hardware model before continuing.');
end
assert(~bdIsLoaded(dst) && ~isfile(destFile), ...
    'Data collection copy already exists. Do not overwrite it.');
[ok,msg] = copyfile(sourceFile,destFile);
assert(ok,msg);
load_system(destFile);

% Exact top-level source block names in the uploaded SLX.
% Logging aliases do not change the signal connections or values.
map = {
    'Data Type Conversion',             'theta0_hw';
    'Bias',                             'theta1_hw';
    'Discrete Derivative',              'omega0_unfiltered';
    'Discrete Derivative1',             'omega1_unfiltered';
    sprintf('Discrete\nTransfer Fcn1'), 'omega0_hw';
    sprintf('Discrete\nTransfer Fcn2'), 'omega1_hw';
    'Mux',                              'obs_raw_hw';
    'Bias1',                            'obs_hw';
    'Policy',                           'a_SAC';
    'Gain4',                            'V_requested';
    'Switch',                           'V_gated';
    'Motor Driver',                     'PWM_applied';
    'Relay',                            'ControllerEnabled';
    'Motor Encoder',                    'Motor_Count';
    'Pendulum Encoder',                 'Pendulum_Count';
    };

for k = 1:size(map,1)
    p = get_param([dst '/' map{k,1}],'PortHandles');
    assert(numel(p.Outport)==1,'Unexpected output port count.');
    h = p.Outport(1);
    set_param(h,'DataLogging','on', ...
        'DataLoggingNameMode','Custom', ...
        'DataLoggingName',map{k,2}, ...
        'DataLoggingDecimateData','off', ...
        'DataLoggingLimitDataPoints','off');
end
set_param(dst,'SignalLogging','on','SignalLoggingName','logsout');
save_system(dst);
open_system(dst);
disp(cell2table(map,'VariableNames',{'SourceBlock','LoggingName'}));
fprintf('\nLogging copy saved: %s\n',destFile);
fprintf('No safety, gain, timing or policy changes were made.\n');
fprintf('Motor supply must remain disconnected for the first logging test.\n');
fprintf('Verify safety interlocks and actual timing before powered trials.\n');
end
