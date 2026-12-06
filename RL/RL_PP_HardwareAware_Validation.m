%% Step 14: Compare hardware-aware Simscape PP with 10 recorded hardware trials
% Run from the RL directory. Save the edited SLX first. Simulation only.
% RL_Environment_Setup may clear the workspace, so configure after it.
RL_Environment_Setup;
rootPP = pwd;
if isfile(fullfile(rootPP,'Furuta_RL_SAC_HardwareAware.slx'))
    sourcePP = 'Furuta_RL_SAC_HardwareAware';
else
    sourcePP = 'Furuta_RL_SAC_Calibrated';
end
% Prefer hardware-aware copy; change this line if your edited file has another name.
fprintf('Source model selected: %s.slx\n',sourcePP);
if isfile(fullfile(rootPP,'Furuta_RL_SAC_HardwareAware.slx')) && ...
        isfile(fullfile(rootPP,'Furuta_RL_SAC_Calibrated.slx'))
    fprintf('Both models exist: confirm that the selected file contains your latest edits.\n');
end
% To smoke test only trial 001, replace 1:10 below with 1.
[PPValidation,PPValidationFolder] = validatePP(rootPP,sourcePP,1:10);
disp(PPValidation);
fprintf('Results: %s\n',PPValidationFolder);

function [Results,outDir] = validatePP(root,source,trialIDs)
D=load(fullfile(root,'Furuta_PP_Hardware_Dataset_V1.mat'));
K=[-0.40030781 -0.66100879 -18.28896360 -1.29089811];
Ts=.005; Vnom=12;
assert(isequal(size(D.States),[4 1001 10]) && isequal(size(D.PWM),[10 1001]));
assert(abs(D.Ts-Ts)<1e-12 && D.NominalVoltage==Vnom && max(abs(D.Kv-K))<1e-9);
assert(all(isfinite(D.States),'all') && all(isfinite(D.PWM),'all'));
assert(all(abs(D.States([2 4],1,:))<1e-3,'all'),'Recorded starts are not stationary.');
assert(all(abs(D.PWM)<=255,'all'));
assert(isfile(fullfile(root,[source '.slx'])),'Edited simulation model not found.');
load_system(source);
assert(strcmp(get_param(source,'Dirty'),'off'),'Save your edited simulation model first.');
if isfolder(fullfile(root,'Furuta_Pendulum_URDF_Files'))
    addpath(genpath(fullfile(root,'Furuta_Pendulum_URDF_Files')));
end
stamp=char(datetime('now','Format','yyyyMMdd_HHmmss_SSS'));
outDir=fullfile(root,['PP_HardwareAware_Validation_' stamp]);
mkdir(outDir);
mdl=['Furuta_PP_HA_' stamp];
copyfile(fullfile(root,[source '.slx']),fullfile(outDir,[mdl '.slx']));
load_system(fullfile(outDir,[mdl '.slx']));
% Only edit the copy. Reuse exact measured signals entering the SAC normalizer.
ob=get_param([mdl '/Observation Processing'],'PortHandles');
assert(numel(ob.Inport)==5,'Expected five observation inputs.');
stateSrc=arrayfun(@srcOf,ob.Inport(1:4));
plant=get_param([mdl '/Nonlinear_Furuta_Plant'],'PortHandles');
hist=get_param([mdl '/action_history'],'PortHandles');
act=get_param([mdl '/Subsystem'],'PortHandles');
agent=[mdl '/RL Agent']; ag=get_param(agent,'PortHandles');
assert(numel(ag.Outport)==1 && numel(act.Inport)==1);
assert(srcOf(act.Inport(1))==ag.Outport(1),'Action path changed; inspect before replacing SAC.');
finalV=srcOf(plant.Inport(1));
fprintf('Final voltage source: %s\n',get_param(finalV,'Parent'));
assert(srcOf(hist.Inport(1))==finalV,'Action history is not fed from final motor voltage.');
% Remove the RL block in the validation copy, retaining its old destinations.
agentLine=get_param(ag.Outport(1),'Line');
dests=get_param(agentLine,'DstPortHandle'); dests=dests(dests>0);
assert(any(dests==act.Inport(1)),'Cannot locate actuator input.');
delete_line(agentLine);
for j=1:numel(ag.Inport)
    h=get_param(ag.Inport(j),'Line');
    if h>0, delete_line(mdl,srcOf(ag.Inport(j)),ag.Inport(j)); end
end
delete_block(agent);
% Exact state-feedback law, at the same 5 ms sample period as the hardware.
add_block('simulink/Signal Routing/Mux',[mdl '/PP validation state mux'], ...
    'Inputs','4','Position',[1810 270 1830 400]);
add_block('simulink/Discrete/Zero-Order Hold',[mdl '/PP validation sample'], ...
    'SampleTime','0.005','Position',[1870 310 1925 350]);
add_block('simulink/Math Operations/Gain',[mdl '/PP normalized action'], ...
    'Gain',mat2str(-K/Vnom,17),'Multiplication','Matrix(K*u)', ...
    'Position',[1965 310 2060 350]);
add_block('simulink/Discontinuities/Saturation',[mdl '/PP normalized saturation'], ...
    'UpperLimit','1','LowerLimit','-1','Position',[2100 310 2150 350]);
mux=get_param([mdl '/PP validation state mux'],'PortHandles');
zoh=get_param([mdl '/PP validation sample'],'PortHandles');
g=get_param([mdl '/PP normalized action'],'PortHandles');
sat=get_param([mdl '/PP normalized saturation'],'PortHandles');
for j=1:4, add_line(mdl,stateSrc(j),mux.Inport(j),'autorouting','on'); end
add_line(mdl,mux.Outport,zoh.Inport,'autorouting','on');
add_line(mdl,zoh.Outport,g.Inport,'autorouting','on');
add_line(mdl,g.Outport,sat.Inport,'autorouting','on');
for j=1:numel(dests), add_line(mdl,sat.Outport,dests(j),'autorouting','on'); end
% Match hardware experiment: no arm termination in this SIMULATION COPY.
% Use existing pendulum and invalid-state termination; never modify real hardware.
term=get_param([mdl '/Termination_Logic'],'PortHandles');
assert(numel(term.Inport)==6,'Unexpected termination interface.');
armConst=get_param(srcOf(term.Inport(5)),'Parent');
pendConst=get_param(srcOf(term.Inport(6)),'Parent');
assert(strcmp(get_param(armConst,'BlockType'),'Constant') && ...
    strcmp(get_param(pendConst,'BlockType'),'Constant'));
set_param(armConst,'Value','inf');
set_param(pendConst,'Value','20*pi/180');
done=get_param([mdl '/OR'],'PortHandles');
add_block('simulink/Sinks/Stop Simulation',[mdl '/PP validation stop'], ...
    'Position',[1630 1110 1680 1140]);
st=get_param([mdl '/PP validation stop'],'PortHandles');
add_line(mdl,done.Outport,st.Inport,'autorouting','on');
% Log controller's measured states, requested action, actual final plant voltage.
mark(zoh.Outport,'PP_measured_states'); mark(sat.Outport,'PP_action');
mark(finalV,'PP_motor_voltage'); mark(done.Outport,'PP_done');
set_param(mdl,'SignalLogging','on','SignalLoggingName','logsout','StopTime','5', ...
    'LoadInitialState','off','FastRestart','off','ReturnWorkspaceOutputs','on');
% Copy retains the user's geometry and mechanical plant unchanged.
assignin('base','SACArmBias',[-.61003472/30;0;0;0;0]);
assignin('base','x0_RL',double(D.States(:,1,trialIDs(1))));
save_system(mdl);
open_system(mdl);
Results=table(); Trajectories=cell(10,1);
localX0=hasVariable(get_param(mdl,'ModelWorkspace'),'x0_RL');
for k=trialIDs
    % Near-rest measured initial angles are proxies for true physical angles.
    x0=double(D.States(:,1,k)); x0([2 4])=0;
    assignin('base','x0_RL',x0);
    in=Simulink.SimulationInput(mdl);
    in=in.setVariable('x0_RL',x0);
    if localX0, in=in.setVariable('x0_RL',x0,'Workspace',mdl); end
    in=in.setModelParameter('StopTime','5');
    fprintf('Running hardware trial %03d | x0 = %s\n',k,mat2str(x0.',8));
    out=sim(in); L=out.logsout;
    stateTS=L.getElement('PP_measured_states').Values;
    t=(0:Ts:5).'; t=t(t<=stateTS.Time(end)+1e-8);
    assert(numel(t)>=2,'No complete controller transition.');
    X=readAt(stateTS,t,4);
    a=readAt(L.getElement('PP_action').Values,t(1:end-1),1);
    V=readAt(L.getElement('PP_motor_voltage').Values,t(1:end-1),1);
    doneTrace=readAt(L.getElement('PP_done').Values,t,1);
    assert(all(isfinite([X(:);a(:);V(:)])),'Nonfinite simulated signals.');
    % Encoder-rounding tolerance, not a substitute for the strict true-state reset test.
    tol=[pi/1500+1e-5;1e-3;pi/4000+1e-5;1e-3];
    assert(all(abs(X(:,1)-x0)<=tol),'Measured initial condition mismatch; inspect joint targets/derivative IC.');
    expected=max(-1,min(1,-K*X(:,1:end-1)/Vnom));
    assert(max(abs(a-expected))<1e-6,'PP control law mismatch.');
    % Hardware actuator: nearest integer (ties toward +inf), final +/-255 saturation.
    pwmUnclipped=255*a+15*sign(a);
    pwmContinuous=max(-255,min(255,pwmUnclipped));
    pwmExpected=floor(pwmContinuous+.5);
    Vexpected=pwmExpected*12/255;
    Verr=V-Vexpected;
    if any(abs(V)>12+1e-7) || any(abs(Verr)>=1e-6)
        tm=t(1:end-1).';
        Diagnostic=table(tm(:),a(:),pwmContinuous(:),pwmExpected(:), ...
            Vexpected(:),V(:),Verr(:),V(:)*255/12, ...
            'VariableNames',{'Time_s','Action','PWMBeforeRounding','ExpectedPWM', ...
            'ExpectedVoltage','ActualVoltage','VoltageError','ActualEquivalentPWM'});
        bad=find(abs(Verr)>=1e-6 | abs(V)>12+1e-7);
        fprintf('PWM mismatch in trial %03d | %d/%d samples\n',k,numel(bad),numel(V));
        disp(Diagnostic(bad(1:min(12,numel(bad))),:));
        models=[Vexpected; pwmContinuous*12/255; pwmUnclipped*12/255; ...
            floor(pwmContinuous)*12/255; fix(pwmContinuous)*12/255; ...
            round(pwmContinuous)*12/255; a*12; ...
            floor(max(-255,min(255,255*a))+.5)*12/255; ...
            round(Vexpected)];
        labels=["Expected nearest PWM";"Compensated saturated but unquantized"; ...
            "Compensated without final saturation/quantization";"Floor PWM"; ...
            "Zero (truncate) PWM";"Round PWM (ties away from zero)"; ...
            "Requested voltage before compensation";"Quantized without compensation"; ...
            "Voltage rounded to integer"];
        ModelComparison=table(labels,max(abs(models-V),[],2), ...
            sqrt(mean((models-V).^2,2)), ...
            'VariableNames',{'Hypothesis','MaxError_V','RMSError_V'});
        ModelComparison=sortrows(ModelComparison,'RMSError_V');
        disp(ModelComparison);
        fprintf('Actual final voltage source: %s\n',get_param(finalV,'Parent'));
        fprintf('Maximum absolute voltage error: %.12g V\n',max(abs(Verr)));
        save(fullfile(outDir,'PWM_Diagnostic.mat'),'Diagnostic','ModelComparison','source','mdl','k');
        writetable(Diagnostic,fullfile(outDir,'PWM_Diagnostic.csv'));
        fprintf('Diagnostics saved in %s\n',outDir);
        error('PWM model mismatch. Strict validation retained; inspect diagnostic table.');
    end
    N=numel(t)-1; hw=double(D.States(:,:,k)); hv=double(D.PWM(k,:))*12/255;
    ht=double(D.Time_s(k,:)); ht=ht-ht(1);
    sp=rad2deg(X(3,1:N)); hp=rad2deg(hw(3,1:N));
    simHz=NaN; hwHz=NaN;
    if N==1000
        simHz=peakHz(sp,Ts); hwHz=peakHz(hp,Ts);
    end
    row=table(k,t(end),t(end)>=5-1e-8 && ~any(doneTrace), ...
        sqrt(mean(sp.^2)),sqrt(mean(hp.^2)),max(abs(sp)),max(abs(hp)), ...
        simHz,hwHz,sqrt(mean(V.^2)),sqrt(mean(hv(1:N).^2)), ...
        max(abs(rad2deg(X(1,:)))),max(abs(rad2deg(hw(1,1:N+1)))), ...
        100*mean(abs(V)>=12-1e-6), ...
        'VariableNames',{'Trial','SimDuration_s','SimSurvived','SimRMSPend_deg','HWRMSPend_deg', ...
        'SimPeakPend_deg','HWPeakPend_deg','SimDominant_Hz','HWDominant_Hz', ...
        'SimRMSVoltage_V','HWRMSVoltage_V','SimPeakArm_deg','HWPeakArm_deg','SimSaturation_pct'});
    Results=[Results;row]; %#ok<AGROW>
    Trajectories{k}=struct('SimTime',t,'SimStates',X,'SimVoltage',V, ...
        'SimDone',doneTrace,'HWTime',ht,'HWStates',hw,'HWVoltage',hv,'InitialState',x0);
    disp(row);
    save(fullfile(outDir,'PP_HardwareAware_Results.mat'),'Results','Trajectories','source','K','Ts','trialIDs');
    writetable(Results,fullfile(outDir,'PP_HardwareAware_Results.csv'));
end
% Plot only completed cases. Metrics use all samples, no interpolation.
fig=figure('Color','w','Name','Pole placement: hardware-aware simulation vs hardware');
tiledlayout(numel(trialIDs),2,'TileSpacing','compact');
for k=trialIDs
    q=Trajectories{k}; nexttile; plot(q.HWTime,rad2deg(q.HWStates(3,:))); hold on;
    plot(q.SimTime,rad2deg(q.SimStates(3,:))); grid on; ylabel('Pendulum [deg]');
    title(sprintf('Trial %03d',k)); legend('Hardware','Simulation');
    nexttile; stairs(q.HWTime(1:end-1),q.HWVoltage(1:end-1)); hold on;
    stairs(q.SimTime(1:end-1),q.SimVoltage); grid on; ylabel('Voltage [V]');
end
savefig(fig,fullfile(outDir,'PP_Comparison.fig'));
exportgraphics(fig,fullfile(outDir,'PP_Comparison.png'),'Resolution',150);
fprintf('Validation only; no training, no deployment.\n');
end

function p=srcOf(inPort)
l=get_param(inPort,'Line'); assert(l>0,'Disconnected input.');
p=get_param(l,'SrcPortHandle'); assert(isscalar(p)&&p>0,'Cannot resolve source.');
end
function mark(p,name)
set_param(p,'DataLogging','on','DataLoggingNameMode','Custom','DataLoggingName',name, ...
    'DataLoggingDecimateData','off','DataLoggingLimitDataPoints','off');
end
function X=readAt(ts,t,n)
X=zeros(n,numel(t));
for j=1:numel(t)
    idx=find(abs(ts.Time(:)-t(j))<=1e-8,1,'last');
    assert(~isempty(idx),'Missing sample at %.9f s; verify discrete sample times/logging.',t(j));
    v=double(getdatasamples(ts,idx)); assert(numel(v)==n,'Unexpected signal width.');
    X(:,j)=v(:);
end
end
function f=peakHz(y,Ts)
y=double(y(:)); y=y-mean(y); N=numel(y);
if sqrt(mean(y.^2))<1e-5, f=NaN; return; end
w=.5-.5*cos(2*pi*(0:N-1)'/(N-1)); A=abs(fft(y.*w));
freq=(0:N-1)'/(N*Ts); ii=find(freq>=1 & freq<=50);
[~,j]=max(A(ii)); f=freq(ii(j));
end
