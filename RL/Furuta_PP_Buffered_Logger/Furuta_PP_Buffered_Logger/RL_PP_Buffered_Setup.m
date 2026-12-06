function RL_PP_Buffered_Setup
% Creates a separate model, with one-shot serial arming and post-trial RAM dump.
% Does not build, deploy, arm, or operate the motor.
src='Furuta_Hardware_PP_DataCollection'; dst='Furuta_Hardware_PP_Buffered';
root=fileparts(mfilename('fullpath'));
sourceFile=fullfile(pwd,[src '.slx']);
assert(isfile(sourceFile),'Run from the directory containing the PP data collection model.');
assert(~bdIsLoaded(dst)&&~isfile(fullfile(pwd,[dst '.slx'])),'Buffered copy exists; do not overwrite it.');
load_system(sourceFile);
assert(strcmp(get_param(src,'Dirty'),'off'),'Save the source model first.');
K=evalin('base','Kv'); V=evalin('base','V_max');
assert(isequal(size(K),[1 4]) && max(abs(K-[-.40030781 -.66100879 -18.2889636 -1.29089811]))<1e-8 && V==12,'Unexpected controller parameters.');
assert(abs(str2double(get_param(src,'FixedStep'))-.005)<1e-12,'Expected 5 ms fixed step.');
assert(strcmp(get_param(src,'ExtMode'),'off'),'Disable External Mode before setup.');
assert(isempty(strtrim(get_param(src,'CustomSource'))) && isempty(strtrim(get_param(src,'CustomInclude'))),'Existing custom code requires manual merge.');
for k=1:2
 b=[src '/' sprintf('Discrete\nTransfer Fcn%d',k)];
 assert(max(abs(slResolve(get_param(b,'Numerator'),b)-[.2 0]))<1e-9 && max(abs(slResolve(get_param(b,'Denominator'),b)-[1 -.8]))<1e-9,'Filter mismatch.');
end
b=[src '/Relay'];
assert(abs(slResolve(get_param(b,'OnSwitchValue'),b)+5*pi/180)<1e-9 && abs(slResolve(get_param(b,'OffSwitchValue'),b)+20*pi/180)<1e-9,'Relay mismatch.');
assert(isfile(fullfile(root,'furuta_ram_logger.cpp'))&&isfile(fullfile(root,'furuta_ram_logger.h')),'Logger C++ and header must stay beside this script.');
copyfile(sourceFile,fullfile(pwd,[dst '.slx'])); load_system(dst);
try
 set_param(dst,'SignalLogging','off','StopTime','inf','ExtMode','off');
 % Disable streaming at every marked output in this copy.
 blocks=find_system(dst,'LookUnderMasks','all','FollowLinks','off','Type','Block');
 for k=1:numel(blocks)
  p=get_param(blocks{k},'PortHandles');
  for h=p.Outport(:)'
   try, if strcmp(get_param(h,'DataLogging'),'on'),set_param(h,'DataLogging','off');end, catch, end
  end
 end
 set_param(dst,'CustomInclude',['"' root '"'],'CustomSource',['"' fullfile(root,'furuta_ram_logger.cpp') '"']);
 set_param([dst '/Motor Driver/Duty'],'SaturateOnIntegerOverflow','on');
 % Gate depends on the true state, voltage request, and original relay.
 gate=[dst '/OneShot USB Arm Gate']; rec=[dst '/RAM Trial Recorder'];
 add_block('simulink/User-Defined Functions/MATLAB Function',gate,'Position',[1400 800 1580 930]);
 add_block('simulink/User-Defined Functions/MATLAB Function',rec,'Position',[1650 800 1830 950]);
 rt=sfroot;
 ch=rt.find('-isa','Stateflow.EMChart','Path',gate); assert(isscalar(ch),'Cannot find gate chart.');
 ch.Script=sprintf(['function en = fcn(th0,w0,th1,w1,v,relay)\n' ...
 '%%#codegen\nen=uint8(0);\nif coder.target(''Rtw'')\n' ...
 ' coder.cinclude(''furuta_ram_logger.h'');\n' ...
 ' en=coder.ceval(''furuta_gate'',single(th0),single(w0),single(th1),single(w1),single(v),uint8(relay~=0));\nend\n']);
 ch=rt.find('-isa','Stateflow.EMChart','Path',rec);assert(isscalar(ch),'Cannot find recorder chart.');
 ch.Script=sprintf(['function status = fcn(th0,w0,th1,w1,v,pwm,en)\n' ...
 '%%#codegen\nstatus=uint8(0);\nif coder.target(''Rtw'')\n' ...
 ' coder.cinclude(''furuta_ram_logger.h'');\n' ...
 ' status=coder.ceval(''furuta_record'',single(th0),single(w0),single(th1),single(w1),single(v),single(pwm),uint8(en));\nend\n']);
 stateSources={'Data Type Conversion',sprintf('Discrete\nTransfer Fcn1'),'Bias',sprintf('Discrete\nTransfer Fcn2'),'Subsystem'};
 gp=get_param(gate,'PortHandles');rp=get_param(rec,'PortHandles');
 assert(numel(gp.Inport)==6&&numel(rp.Inport)==7,'Unexpected MATLAB Function ports.');
 for k=1:5
  h=out(dst,stateSources{k});add_line(dst,h,gp.Inport(k),'autorouting','on');add_line(dst,h,rp.Inport(k),'autorouting','on');
 end
 relay=out(dst,'Relay'); sw=get_param([dst '/Switch'],'PortHandles');
 old=get_param(sw.Inport(2),'Line');assert(old~=-1&&get_param(old,'SrcPortHandle')==relay,'Unexpected original gate source.');
 delete_line(old);
 add_line(dst,relay,gp.Inport(6),'autorouting','on');
 add_line(dst,gp.Outport(1),sw.Inport(2),'autorouting','on');
 add_line(dst,out(dst,'Motor Driver'),rp.Inport(6),'autorouting','on');
 add_line(dst,gp.Outport(1),rp.Inport(7),'autorouting','on');
 add_block('simulink/Sinks/Terminator',[dst '/Logger status sink'],'Position',[1870 850 1890 870]);
 p=get_param([dst '/Logger status sink'],'PortHandles');add_line(dst,rp.Outport(1),p.Inport(1),'autorouting','on');
 save_system(dst);open_system(dst);
 fprintf('Created %s.slx. Keep the logger files at %s.\n',dst,root);
 fprintf('Use Build, Deploy & Start ONLY. First build/test with motor supply disconnected.\n');
 fprintf('No arm software limit was added. Verify independent travel protection and emergency cutoff.\n');
catch ME
 % Leave source untouched; do not leave a partially configured copy on disk.
 if bdIsLoaded(dst),close_system(dst,0);end
 if isfile(fullfile(pwd,[dst '.slx'])),delete(fullfile(pwd,[dst '.slx']));end
 rethrow(ME)
end
end
function h=out(mdl,name)
p=get_param([mdl '/' name],'PortHandles');assert(numel(p.Outport)==1,'Unexpected output: %s',name);h=p.Outport(1);
end
