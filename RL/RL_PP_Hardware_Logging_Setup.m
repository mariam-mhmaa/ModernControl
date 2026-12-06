function RL_PP_Hardware_Logging_Setup
% Run from the folder containing your SAVED, updated PP hardware model.
% Creates a logging-only copy. No build, deployment, motor enable or training.
src = 'Furuta_Hardware_PolePlacement';
dst = 'Furuta_Hardware_PP_DataCollection';
sourceFile = fullfile(pwd,[src '.slx']);
destFile = fullfile(pwd,[dst '.slx']);
assert(isfile(sourceFile),'Run from the folder containing the PP model.');
assert(~bdIsLoaded(dst) && ~isfile(destFile), ...
    'PP data collection copy already exists. Open it instead.');
load_system(sourceFile);
assert(strcmp(get_param(src,'Dirty'),'off'),'Save the updated PP model first.');
K = evalin('base','Kv'); V = evalin('base','V_max');
assert(isequal(size(K),[1 4]) && max(abs(K-[-0.40030781 -0.66100879 -18.2889636 -1.29089811]))<1e-8, 'Unexpected Kv.');
assert(isscalar(V) && V==12,'Unexpected voltage scale.');
% Check saved filters and relay values, without changing them.
for k=1:2
    b = [src '/' sprintf('Discrete\nTransfer Fcn%d',k)];
    n = slResolve(get_param(b,'Numerator'),b);
    d = slResolve(get_param(b,'Denominator'),b);
    assert(isequal(size(n),[1 2]) && max(abs(n-[.2 0]))<1e-9 && ...
           isequal(size(d),[1 2]) && max(abs(d-[1 -.8]))<1e-9, ...
           'Filter %d is not matched to SAC trial 002.',k);
end
b = [src '/Relay'];
assert(abs(slResolve(get_param(b,'OnSwitchValue'),b)+5*pi/180)<1e-9 && ...
       abs(slResolve(get_param(b,'OffSwitchValue'),b)+20*pi/180)<1e-9, ...
       'Relay thresholds do not match the requested configuration.');
[ok,msg] = copyfile(sourceFile,destFile); assert(ok,msg);
load_system(destFile);
map = {
    'Data Type Conversion','theta0_hw';
    sprintf('Discrete\nTransfer Fcn1'),'omega0_hw';
    'Bias','theta1_hw';
    sprintf('Discrete\nTransfer Fcn2'),'omega1_hw';
    'Discrete Derivative','omega0_unfiltered';
    'Discrete Derivative1','omega1_unfiltered';
    'Subsystem','V_requested';
    'Switch','V_gated';
    'Motor Driver','PWM_applied';
    'Motor Encoder','Motor_Count';
    'Pendulum Encoder','Pendulum_Count';
    };
for k=1:size(map,1)
    p = get_param([dst '/' map{k,1}],'PortHandles');
    assert(numel(p.Outport)==1,'Unexpected number of output ports: %s',map{k,1});
    mark(p.Outport(1),map{k,2});
end
% Log the actual switch control source, not necessarily the relay output.
p = get_param([dst '/Switch'],'PortHandles');
l = get_param(p.Inport(2),'Line');
assert(l~=-1,'Safety switch control input is disconnected.');
h = get_param(l,'SrcPortHandle');
assert(isscalar(h) && h>0,'Cannot locate safety gate signal.');
mark(h,'ControllerEnabled');
set_param(dst,'SignalLogging','on','SignalLoggingName','logsout');
set_param(dst,'StopTime','20');
save_system(dst);
open_system(dst);
disp(cell2table([map;{'Switch control source','ControllerEnabled'}], ...
    'VariableNames',{'Source','LoggingName'}));
fprintf('\nSaved %s\n',destFile);
fprintf('Recording window 20 s; NOT a powered-control time limit.\n');
fprintf('Verify actual gate, zero PWM when disabled, 5 ms timing,\n');
fprintf('manual arming/latch, independent cutoff, and travel protection before power.\n');
end
function mark(h,name)
set_param(h,'DataLogging','on','DataLoggingNameMode','Custom', ...
    'DataLoggingName',name,'DataLoggingDecimateData','off', ...
    'DataLoggingLimitDataPoints','off');
end
