function modelFile = build_furuta_hybrid(destination,plantType,sourceModel)
% Build a NEW simulation-only SLX; never modify original or generate hardware code.
% build_furuta_hybrid(destination,'analytical')
% build_furuta_hybrid(destination,'simscape',fullfile(...,'Furuta_Simulation.slx'))
% Requires Simulink + Stateflow; 'simscape' also requires original toolboxes.
if nargin<1 || isempty(destination), destination=pwd; end
if nargin<2, plantType='analytical'; end
if nargin<3, sourceModel=''; end
assert(isfolder(destination),'Destination folder does not exist.');
assert(any(strcmp(plantType,{'analytical','simscape'})),'Unknown plant type.');
root=fileparts(mfilename('fullpath')); addpath(root);
if strcmp(plantType,'analytical'), mdl='Furuta_Hybrid_Analytical'; else, mdl='Furuta_Hybrid_Simscape'; end
modelFile=fullfile(destination,[mdl '.slx']);
assert(~isfile(modelFile) && ~bdIsLoaded(mdl),'Output model already exists or is loaded. Rename it or choose another folder.');
new_system(mdl); open_system(mdl);
try
    set_param(mdl,'StopTime','20','SolverType','Fixed-step','Solver','FixedStepDiscrete','FixedStep','0.005');
    ws=get_param(mdl,'ModelWorkspace');
    assignin(ws,'hybridControllerSelect',3); % 1 PID, 2 PP, 3 LQR, 4 SAC
    assignin(ws,'hybridStopTime',100); assignin(ws,'hybridEStopTime',100); assignin(ws,'hybridFaultTime',100);
    add_block('simulink/Sources/Step',[mdl '/Start'],'Time','0.005','Before','0','After','1','SampleTime','0.005','Position',[25 25 65 55]);
    add_block('simulink/Sources/Step',[mdl '/Stop'],'Time','hybridStopTime','Before','0','After','1','SampleTime','0.005','Position',[25 70 65 100]);
    add_block('simulink/Sources/Step',[mdl '/EStop'],'Time','hybridEStopTime','Before','0','After','1','SampleTime','0.005','Position',[25 115 65 145]);
    add_block('simulink/Sources/Step',[mdl '/Fault'],'Time','hybridFaultTime','Before','0','After','1','SampleTime','0.005','Position',[25 160 65 190]);
    con(mdl,'Reset','0',[25 205 65 235]); con(mdl,'ControllerSelect','hybridControllerSelect',[25 250 85 280]);
    mf(mdl,'Guards','furuta_guards.m',[190 105 305 180],root);
    mf(mdl,'SwingUp','furuta_swingup.m',[410 275 545 345],root);
    mf(mdl,'Stabilizers','furuta_stabilizers.m',[410 365 545 465],root);
    makeSupervisor(mdl);
    con(mdl,'ZeroVoltage','0',[420 225 465 250]);
    add_block('simulink/Signal Routing/Multiport Switch',[mdl '/Exclusive Controller'], ...
        'DataPortOrder','Zero-based contiguous','Inputs','6','Position',[630 235 680 460]);
    add_block('simulink/Discrete/Unit Delay',[mdl '/Previous Voltage'],'SampleTime','0.005','InitialCondition','0','Position',[840 485 885 520]);
    % Use explicit mode to select one and only one voltage command.
    wire(mdl,'Supervisor/1','Exclusive Controller/1'); wire(mdl,'ZeroVoltage/1','Exclusive Controller/2');
    wire(mdl,'SwingUp/1','Exclusive Controller/3');
    for i=1:4, wire(mdl,sprintf('Stabilizers/%d',i),sprintf('Exclusive Controller/%d',i+3)); end
    wire(mdl,'Supervisor/1','Stabilizers/2'); wire(mdl,'Previous Voltage/1','Stabilizers/3');
    wire(mdl,'EStop/1','Guards/2'); wire(mdl,'Fault/1','Guards/3');
    for i=1:3, wire(mdl,sprintf('Guards/%d',i),sprintf('Supervisor/%d',i)); end
    cmds={'Start','Stop','Reset','ControllerSelect'};
    for i=1:4, wire(mdl,[cmds{i} '/1'],sprintf('Supervisor/%d',i+3)); end
    if strcmp(plantType,'analytical')
        mf(mdl,'PWM','furuta_pwm.m',[740 275 815 330],root);
        wire(mdl,'Exclusive Controller/1','PWM/1'); wire(mdl,'Supervisor/2','PWM/2');
        mf(mdl,'Reduced Nonlinear Plant','furuta_plant_step.m',[915 250 1050 330],root);
        add_block('simulink/Discrete/Unit Delay',[mdl '/State'],'SampleTime','0.005','InitialCondition','[0;0;pi;0]','Position',[1100 250 1160 330]);
        wire(mdl,'PWM/1','Reduced Nonlinear Plant/2'); wire(mdl,'State/1','Reduced Nonlinear Plant/1');
        wire(mdl,'Reduced Nonlinear Plant/1','State/1');
        applied='PWM/1'; state='State/1';
    else
        assert(isfile(sourceModel),'Supply the original Furuta_Simulation.slx path.');
        [~,src]=fileparts(sourceModel); assert(strcmp(src,'Furuta_Simulation'),'Expected original Furuta_Simulation.slx filename.');
        load_system(sourceModel);
        % Preserve the original Simscape plant; extract mesh assets to separate folder.
        sw=get_param(src,'ModelWorkspace'); meshes=evalin(sw,'FurutaMeshes');
        meshDir=fullfile(destination,'Furuta_Hybrid_Meshes'); if ~isfolder(meshDir),mkdir(meshDir);end
        for j=1:numel(meshes.Names)
            f=fopen(fullfile(meshDir,meshes.Names{j}),'wb'); assert(f>=0); fwrite(f,meshes.Bytes{j},'uint8'); fclose(f);
        end
        addpath(meshDir,'-begin');
        % Copy known workspace data and parameter code. No original model changes.
        run(fullfile(root,'source_parameters.m'));
        names={'Ts','V_max','m1','L0','l1','I0','J1','B0','B1','g','Rm','Kt','Ke','PWM_max','x0_RL'};
        for j=1:numel(names), assignin(ws,names{j},eval(names{j})); end
        assignin(ws,'FurutaSACSelected',1);
        assignin(ws,'x0_RL',[0;0;pi;0]);
        add_block([src '/Simscape Plant'],[mdl '/Simscape Plant'],'Position',[940 210 1070 350]);
        set_param([mdl '/Simscape Plant/Motor_Joint'],'PositionTargetValue','0','VelocityTargetSpecify','on','VelocityTargetValue','0');
        set_param([mdl '/Simscape Plant/Pendulum_Joint'],'PositionTargetValue','pi','VelocityTargetSpecify','on','VelocityTargetValue','0');
        % Avoid differentiator startup kick due to the new hanging initial angle.
        set_param([mdl '/Simscape Plant/Discrete Derivative'],'ICPrevScaledInput','0');
        set_param([mdl '/Simscape Plant/Discrete Derivative1'],'ICPrevScaledInput','(2*pi/4000)*round(pi/(2*pi/4000))/Ts');
        set_param(mdl,'SolverType','Variable-step','Solver','ode23t','MaxStep','0.001');
        % Keep the original PWM/voltage chain exactly; commands now in volts.
        add_block('simulink/Math Operations/Gain',[mdl '/Normalize Voltage'],'Gain','1/V_max','Position',[730 250 775 280]);
        add_block([src '/Voltage Limitation'],[mdl '/Voltage Limitation'],'Position',[800 250 865 280]);
        add_block([src '/PWM and Dead Zone'],[mdl '/PWM and Dead Zone'],'Position',[875 250 925 280]);
        add_block('simulink/Math Operations/Product',[mdl '/Enable Gate'],'Position',[690 200 720 235]);
        wire(mdl,'Exclusive Controller/1','Enable Gate/1'); wire(mdl,'Supervisor/2','Enable Gate/2');
        wire(mdl,'Enable Gate/1','Normalize Voltage/1'); wire(mdl,'Normalize Voltage/1','Voltage Limitation/1');
        wire(mdl,'Voltage Limitation/1','PWM and Dead Zone/1'); wire(mdl,'PWM and Dead Zone/1','Simscape Plant/1');
        add_block('simulink/Signal Routing/Mux',[mdl '/State Mux'],'Inputs','4','Position',[1110 210 1125 350]);
        for j=1:4,wire(mdl,sprintf('Simscape Plant/%d',j),sprintf('State Mux/%d',j));end
        % Explicit column-vector shape for MATLAB Function blocks.
        add_block('simulink/Math Operations/Reshape',[mdl '/State Column'],'OutputDimensionality','Customize','OutputDimensions','[4 1]','Position',[1150 240 1190 320]);
        wire(mdl,'State Mux/1','State Column/1');
        add_block('simulink/Discrete/Zero-Order Hold',[mdl '/Sample State'],'SampleTime','0.005','Position',[1200 350 1250 380]);
        wire(mdl,'State Column/1','Sample State/1');
        applied='PWM and Dead Zone/1'; state='Sample State/1';
        % Reopen mesh directory automatically in future sessions.
        set_param(mdl,'PostLoadFcn',sprintf('addpath(''%s'',''-begin'');',strrep(meshDir,'''','''''')));
    end
    wire(mdl,state,'Guards/1'); wire(mdl,state,'SwingUp/1'); wire(mdl,state,'Stabilizers/1'); wire(mdl,applied,'Previous Voltage/1');
    logSignal(mdl,state,'x_log',[1210 30 1320 60]); logSignal(mdl,applied,'voltage_log',[1210 80 1320 110]);
    logSignal(mdl,'Supervisor/1','mode_log',[1210 130 1320 160]); logSignal(mdl,'Supervisor/3','state_log',[1210 180 1320 210]);
    logSignal(mdl,'SwingUp/2','energy_log',[1210 230 1320 260]); logSignal(mdl,'Supervisor/2','enable_log',[1210 280 1320 310]);
    add_block('simulink/Sinks/Terminator',[mdl '/Energy Error Terminator'],'Position',[560 340 580 360]); wire(mdl,'SwingUp/3','Energy Error Terminator/1');
    set_param(mdl,'ReturnWorkspaceOutputs','on');
    save_system(mdl,modelFile);
    % Compile/update only: no hardware connection or deployment.
    set_param(mdl,'SimulationCommand','update');
    save_system(mdl,modelFile);
    fprintf('Created and updated %s\n',modelFile);
catch ME
    fprintf(2,'Build/update incomplete: %s\n',ME.message);
    % Preserve diagnostic draft if it can be saved; never overwrite existing project models.
    if bdIsLoaded(mdl) && ~isfile(modelFile), try,save_system(mdl,modelFile);catch,end,end
    rethrow(ME);
end
end
function con(m,n,v,p)
add_block('simulink/Sources/Constant',[m '/' n],'Value',v,'SampleTime','0.005','Position',p);
end
function wire(m,a,b)
add_line(m,a,b,'autorouting','on');
end
function mf(m,n,file,p,root)
add_block('simulink/User-Defined Functions/MATLAB Function',[m '/' n],'Position',p);
r=sfroot; e=r.find('-isa','Stateflow.EMChart','Path',[m '/' n]); assert(numel(e)==1);
e.Script=fileread(fullfile(root,file));
end
function logSignal(m,src,n,p)
add_block('simulink/Sinks/To Workspace',[m '/' n],'VariableName',n,'SaveFormat','Timeseries','Position',p); wire(m,src,[n '/1']);
end
function makeSupervisor(m)
load_system('sflib'); add_block('sflib/Chart',[m '/Supervisor'],'Position',[370 30 570 190]);
r=sfroot; c=r.find('-isa','Stateflow.Chart','Path',[m '/Supervisor']); assert(numel(c)==1); c.ActionLanguage='MATLAB';
c.ChartUpdate='DISCRETE'; c.SampleTime='0.005';
in={'safe','capture','lost','start','stop','reset','controllerSelect'};
for i=1:numel(in),d=Stateflow.Data(c);d.Name=in{i};d.Scope='Input';d.Port=i;end
out={'mode','motorEnable','activeState'};
for i=1:numel(out),d=Stateflow.Data(c);d.Name=out{i};d.Scope='Output';d.Port=i;end
d=Stateflow.Data(c);d.Name='latched';d.Scope='Local';
idle=st(c,'IDLE',[40 35 180 80],sprintf('entry:\nmode=0; motorEnable=0; activeState=0; latched=0;'));
swing=st(c,'SWING_UP',[40 190 180 95],sprintf('entry:\nmode=1; motorEnable=1; activeState=1;'));
bal=st(c,'STABILIZATION',[40 370 220 105],sprintf('entry:\nmode=latched+1; motorEnable=1; activeState=2;'));
fault=st(c,'SAFE_STOP',[380 190 190 95],sprintf('entry:\nmode=0; motorEnable=0; activeState=3;'));
t=Stateflow.Transition(c);t.Destination=idle;t.DestinationOClock=0;t.SourceEndPoint=[130 10];t.MidPoint=[130 20];
% Guard evaluation order is safety first, then operator stop, then normal control.
tr(c,idle,fault,'[~safe]',1,3,0);
tr(c,idle,swing,'[start && ~stop && ~reset && safe && controllerSelect>=1 && controllerSelect<=4 && controllerSelect==floor(controllerSelect)]{latched=controllerSelect;}',2,6,0);
tr(c,swing,fault,'[~safe || after(15,sec)]',1,3,9);
tr(c,swing,idle,'[stop]',2,9,9);
tr(c,swing,bal,'[capture]',3,6,0);
tr(c,bal,fault,'[~safe]',1,3,6);
tr(c,bal,idle,'[stop]',2,9,8);
tr(c,bal,swing,'[lost]',3,0,6);
tr(c,fault,idle,'[reset && safe && ~start && ~stop]',1,0,3);
end
function s=st(c,n,p,a)
s=Stateflow.State(c);s.Position=p;s.LabelString=[n newline a];
end
function tr(c,a,b,label,order,so,di)
t=Stateflow.Transition(c);t.Source=a;t.Destination=b;t.SourceOClock=so;t.DestinationOClock=di;t.LabelString=label;t.ExecutionOrder=order;
end
