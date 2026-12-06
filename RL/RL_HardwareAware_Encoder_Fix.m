%% Fix the sensor chain in the inspected hardware-aware model.
% Simulation only. Run once in the RL project folder, after saving the model.
mdl = 'Furuta_RL_SAC_HardwareAware';
load_system(mdl);
assert(strcmp(get_param(mdl,'Dirty'),'off'),'Save your latest model first.');
plant = [mdl '/Nonlinear_Furuta_Plant'];
Ts = 0.005;
CPR = [1500 4000];
idx = [1 3];
zoh = {sprintf('Zero-Order\nHold'),sprintf('Zero-Order\nHold1')};
deriv = {'Discrete Derivative','Discrete Derivative1'};
angle = {'Theta0','Theta1'};
quant = {'Arm_Encoder_Quantizer','Pendulum_Encoder_Quantizer'};
% Check exact wiring before changing anything.
for i = 1:2
    zh = get_param([plant '/' zoh{i}],'PortHandles');
    dh = get_param([plant '/' deriv{i}],'PortHandles');
    ah = get_param([plant '/' angle{i}],'PortHandles');
    assert(strcmp(get_param([plant '/' deriv{i}],'gainval'),'1.0') || ...
        str2double(get_param([plant '/' deriv{i}],'gainval'))==1,'Unexpected derivative gain.');
    assert(abs(str2double(get_param([plant '/' zoh{i}],'SampleTime'))-Ts)<1e-12, ...
        'Unexpected sampling time.');
    assert(getSimulinkBlockHandle([plant '/' quant{i}])==-1, ...
        'Quantizer already exists. Do not rerun this one-time patch.');
    lh = get_param(zh.Outport(1),'Line');
    assert(lh>0,'Disconnected sample output.');
    ds = get_param(lh,'DstPortHandle');
    assert(isequal(sort(ds(:)),sort([dh.Inport(1);ah.Inport(1)])), ...
        'Sensor wiring differs from inspected SLX. No changes made.');
end
modelFile = get_param(mdl,'FileName');
backup = fullfile(fileparts(modelFile),[mdl '_BeforeEncoderFix_' ...
    char(datetime('now','Format','yyyyMMdd_HHmmss_SSS')) '.slx']);
copyfile(modelFile,backup);
fprintf('Backup: %s\n',backup);
for i = 1:2
    zh = get_param([plant '/' zoh{i}],'PortHandles');
    dh = get_param([plant '/' deriv{i}],'PortHandles');
    ah = get_param([plant '/' angle{i}],'PortHandles');
    qexpr = sprintf('(2*pi/%d)',CPR(i));
    ic = sprintf('%s*round(x0_RL(%d)/%s)/0.005',qexpr,idx(i),qexpr);
    % Discrete Derivative stores the PREVIOUS SCALED input (angle/Ts).
    set_param([plant '/' deriv{i}],'ICPrevScaledInput',ic);
    pos = get_param([plant '/' zoh{i}],'Position');
    add_block('simulink/Discontinuities/Quantizer',[plant '/' quant{i}], ...
        'QuantizationInterval',qexpr,'SampleTime','-1', ...
        'Position',[pos(3)+15 pos(2) pos(3)+65 pos(4)]);
    qh = get_param([plant '/' quant{i}],'PortHandles');
    delete_line(get_param(zh.Outport(1),'Line'));
    add_line(plant,zh.Outport(1),qh.Inport(1),'autorouting','on');
    add_line(plant,qh.Outport(1),dh.Inport(1),'autorouting','on');
    add_line(plant,qh.Outport(1),ah.Inport(1),'autorouting','on');
    fprintf('%s: q=%s, ICPrevScaledInput=%s\n',quant{i},qexpr,ic);
end
save_system(mdl);
open_system(plant);
fprintf('Encoder fix saved. Run RL_PP_HardwareAware_Validation next.\n');
