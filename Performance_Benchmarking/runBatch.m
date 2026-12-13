function runBatch(c,indices)
% Split repeated tests into distinct compilations. All changes are in memory.
m=c.m;b=@benchBlock;
for k=indices
 set_param(m,'FastRestart','off');
 spec=variation(c,k);
 for j=1:4
  id=c.labels(k)+"_"+c.controllers(j);
  dest=fullfile("Results",c.groups(k),id);
  if isfile(dest+".mat"),error('Move the existing result before rerunning %s',id);end
 end
 keys={47,'Mass';47,'MomentsOfInertia';27,'DampingCoefficient';27,'PositionTargetValue';45,'PositionTargetValue';24,'ICPrevScaledInput';25,'ICPrevScaledInput'};
 for a=1:size(keys,1),keys{a,3}=get_param(b(keys{a,1}),keys{a,2});end
 cleanup=onCleanup(@()restore(c,keys,k));
 % Set compile-time plant properties on the loaded diagram, without saving it.
 if k>=7
  set_param(b(47),'Mass',num2str(spec.mass,17),'MomentsOfInertia',mat2str(spec.J,17))
  set_param(b(27),'DampingCoefficient',num2str(spec.B0,17))
  set_param(b(27),'PositionTargetValue',num2str(spec.arm,17))
  set_param(b(45),'PositionTargetValue',num2str(spec.pend,17))
  set_param(b(24),'ICPrevScaledInput',num2str(round(spec.arm/(2*pi/1500))*(2*pi/1500)/c.Ts,17))
  set_param(b(25),'ICPrevScaledInput',num2str(round(spec.pend/(2*pi/4000))*(2*pi/4000)/c.Ts,17))
  assert(abs(str2double(get_param(b(47),'Mass'))-spec.mass)<1e-15)
  assert(max(abs(str2num(get_param(b(47),'MomentsOfInertia'))-spec.J))<1e-16)
  assert(abs(str2double(get_param(b(27),'DampingCoefficient'))-spec.B0)<1e-14)
 end
 spec.massSetting=get_param(b(47),'Mass');spec.inertiaSetting=get_param(b(47),'MomentsOfInertia');spec.dampingSetting=get_param(b(27),'DampingCoefficient');
 set_param(m,'FastRestart','on')
 for j=1:4
  id=c.labels(k)+"_"+c.controllers(j);dest=fullfile("Results",c.groups(k),id);
  meta=struct('id',id,'sel',j,'k',k,'plant',spec,'Nm',c.amplitudes(k),'config',c);
  in=Simulink.SimulationInput(m);
  for sid=[336 337],in=in.setBlockParameter(b(sid),'After',sprintf('%.10g',meta.Nm));end
  in=in.setBlockParameter(b(210),'Value',num2str(j));
  in=in.setModelParameter('StopTime','30','ReturnWorkspaceOutputs','on');
  out=sim(in);meta.chartPeriod=get_param(b(190),'CompiledSampleTime');meta.status="completed";
  save(dest+".mat",'meta','out');
  D=out.logsout;md=double(D.get('mode').Values.Data(:));ts=D.get('mode').Values.Time;ii=find([true;diff(md)~=0]);fault=double(D.get('faultCode').Values.Data(:));
  fprintf('%s   %s   %s   fault=%g\n',id,mat2str(md(ii)'),mat2str(ts(ii)'),max(fault))
  assert(abs(D.get('qArm').Values.Data(1)-spec.arm)<1e-7 && abs(D.get('qPend').Values.Data(1)-spec.pend)<1e-7)
 end
 clear cleanup
end
end
function restore(c,keys,k)
set_param(c.m,'FastRestart','off')
if k>=7
 for a=1:size(keys,1),set_param(benchBlock(keys{a,1}),keys{a,2},keys{a,3});end
end
end
function p=variation(c,k)
p=struct('mass',c.mass,'J',c.J,'B0',c.B0,'arm',c.a,'pend',c.p);
d=1-2*mod(k,2);s=1+.1*d;
switch k
case {7,8},p.mass=c.mass*s;p.J=c.J*s;
case {9,10},p.J=c.J*s;
case {11,12},p.B0=c.B0*s;
case {13,14},p.pend=c.p+deg2rad(5*d);
case {15,16},p.arm=c.a+deg2rad(5*d);
end
end
