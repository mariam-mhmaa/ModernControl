function results = run_hybrid_tests(modelFile)
% Run four nominal simulation cases plus E-stop and operator stop. No hardware.
assert(isfile(modelFile),'Build the model first.');
[folder,mdl]=fileparts(modelFile); load_system(modelFile);
labels={'PID','PolePlacement','LQR','SAC','EStopDuringSwing','StopDuringSwing'};
controller=[1 2 3 4 3 3];
estop=[100 100 100 100 1 100]; stop=[100 100 100 100 100 1];
results=table('Size',[6 8],'VariableTypes',{'string','double','double','double','double','double','logical','string'}, ...
    'VariableNames',{'Case','CaptureTime_s','FinalPendulum_deg','PeakArm_deg','PeakVoltage_V','FinalMode','Pass','Notes'});
for i=1:6
    results.Case(i)=string(labels{i});
    try
        si=Simulink.SimulationInput(mdl);
        si=si.setVariable('hybridControllerSelect',controller(i),'Workspace',mdl);
        si=si.setVariable('hybridEStopTime',estop(i),'Workspace',mdl);
        si=si.setVariable('hybridStopTime',stop(i),'Workspace',mdl);
        so=sim(si);
        x=reshapeState(so.x_log); t=so.x_log.Time(:); modes=squeeze(so.mode_log.Data); modes=modes(:);
        v=squeeze(so.voltage_log.Data); v=v(:); states=squeeze(so.state_log.Data); states=states(:);
        angle=rad2deg(mod(x(:,3)+pi,2*pi)-pi);
        capture=find(modes==controller(i)+1,1);
        if isempty(capture),cap=NaN;else,cap=so.mode_log.Time(capture);end
        results.CaptureTime_s(i)=cap; results.FinalPendulum_deg(i)=angle(end);
        results.PeakArm_deg(i)=max(abs(rad2deg(x(:,1)))); results.PeakVoltage_V(i)=max(abs(v)); results.FinalMode(i)=modes(end);
        if i<=4
            last=t>=t(end)-2;
            results.Pass(i)=~isnan(cap)&&modes(end)==controller(i)+1&&all(abs(angle(last))<2)&&all(abs(v)<=12+1e-9)&&~any(states==3);
            results.Notes(i)="Nominal capture and last 2 seconds within 2 deg; simulation only.";
        else
            disabled=so.voltage_log.Time>=1.01;
            results.Pass(i)=modes(end)==0&&all(abs(v(disabled))<1e-9)&&((i==5&&states(end)==3)||(i==6&&states(end)==0));
            results.Notes(i)="Zero commanded voltage after test stop; not a physical E-stop test.";
        end
        save(fullfile(folder,[mdl '_' labels{i} '_results.mat']),'so');
        fig=figure('Visible','off'); tiledlayout(3,1); nexttile; plot(t,angle); ylabel('theta1 (deg)'); grid on;
        nexttile; plot(t,rad2deg(x(:,1))); ylabel('theta0 (deg)'); grid on;
        nexttile; plot(so.voltage_log.Time,v); hold on; stairs(so.mode_log.Time,modes); ylabel('Voltage / mode'); xlabel('Time (s)'); grid on;
        exportgraphics(fig,fullfile(folder,[mdl '_' labels{i} '_plot.png'])); close(fig);
    catch ME
        results{i,2:6}=nan(1,5); results.Pass(i)=false; results.Notes(i)=string(ME.message);
    end
end
writetable(results,fullfile(folder,[mdl '_test_summary.csv'])); disp(results);
end
function x=reshapeState(ts)
a=squeeze(ts.Data); n=numel(ts.Time);
if size(a,1)==n && size(a,2)==4, x=a; elseif size(a,2)==n && size(a,1)==4,x=a.';else,error('Unexpected state data dimensions');end
end
