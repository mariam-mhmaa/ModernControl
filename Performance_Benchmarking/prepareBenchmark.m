function c=prepareBenchmark(alreadyCompiled)
c=Benchmark_Config;m=c.m;
assert(isfile(c.path),'Project SLX missing')
if nargin<1,alreadyCompiled=false;end
if ~alreadyCompiled
assert(~bdIsLoaded(m),'A model of the same name is already loaded. Use a fresh MATLAB session.')
load_system(c.path);
end
assert(strcmpi(get_param(m,'FileName'),c.path))
set_param(m,'SimMechanicsOpenEditorOnUpdate','off')
b=@benchBlock;
w=get_param(m,'ModelWorkspace');
for item=whos(w)'
 if ~strcmp(item.name,'FurutaMeshes'),params.(item.name)=evalin(w,item.name);end
end
assert(isequal(params.SU_params(10:15),[16500 125 7 135 8 12]))
assert(strcmp(get_param(b(338),'Inputs'),'|+-') && strcmp(get_param(b(339),'Unit'),'N*m'))
assert(strcmp(get_param(b(45),'TorqueActuationMode'),'InputTorque'))
assert(strcmp(get_param(b(336),'Time'),'10') && strcmp(get_param(b(337),'Time'),'10.1'))
g=sfroot().find('-isa','Stateflow.EMChart','Path',b(247));guard=g.Script;assert(contains(guard,'aBrake = 60') && contains(guard,'lost = armRisk ||'))
for key={'Solver','SolverType','MaxStep','FixedStep','RelTol','AbsTol','StopTime','ModelVersion','InitFcn','PostLoadFcn','CloseFcn','SignalLogging'}
 c.settings.(key{1})=get_param(m,key{1});
end
c.matlab=version;c.version=c.settings.ModelVersion;
fid=fopen(c.path,'rb');bytes=fread(fid,Inf,'*uint8');fclose(fid);md=java.security.MessageDigest.getInstance('SHA-256');md.update(bytes);c.hash=upper(reshape(dec2hex(typecast(md.digest(),'uint8'),2)',1,[]));
disp(c.hash)
c.mass=str2double(get_param(b(47),'Mass'));c.J=str2num(get_param(b(47),'MomentsOfInertia'));
assert(c.mass==.015 && all(c.J>0) && params.B0>0)
c.B0=params.B0;c.a=params.SU_theta0_initial;c.p=params.SU_theta1_initial;
c.default=[str2double(get_param(b(210),'Value')),str2double(get_param(b(336),'After')),str2double(get_param(b(337),'After'))];
if ~alreadyCompiled,set_param(m,'SimulationCommand','update');end
save('Evidence/Parameter_Snapshots/reference.mat','c','params','guard')
writelines(jsonencode(c,'PrettyPrint',true),'Evidence/Parameter_Snapshots/config.json')
writelines(guard,'Evidence/Parameter_Snapshots/guard.txt')
disp('COMPILE VERIFIED')
end
