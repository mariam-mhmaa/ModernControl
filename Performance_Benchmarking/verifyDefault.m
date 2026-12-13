function verifyDefault
ref=load('Evidence/Parameter_Snapshots/reference.mat');c=ref.c;m=c.m;
assert(~bdIsLoaded(m));load_system(c.path);clean=onCleanup(@()close_system(m,0));
assert(strcmp(get_param(benchBlock(210),'Value'),'4'))
for i=[336 337],assert(strcmp(get_param(benchBlock(i),'After'),'0'));end
w=get_param(m,'ModelWorkspace');for f=fieldnames(ref.params)',assert(isequaln(evalin(w,f{1}),ref.params.(f{1})),f{1});end
g=sfroot().find('-isa','Stateflow.EMChart','Path',benchBlock(247));assert(strcmp(g.Script,ref.guard))
set_param(m,'SimMechanicsOpenEditorOnUpdate','off');
base=load('Results/Nominal/A1_SAC.mat');meta=base.meta;meta.id="DefaultSAC";meta.config.default=[4 0 0];meta.config.version=get_param(m,'ModelVersion');
fid=fopen(c.path,'rb');bytes=fread(fid,Inf,'*uint8');fclose(fid);md=java.security.MessageDigest.getInstance('SHA-256');md.update(bytes);meta.config.hash=upper(reshape(dec2hex(typecast(md.digest(),'uint8'),2)',1,[]));
out=sim(m);save('Evidence/Verification/DefaultSAC.mat','meta','out');
T=extractTrace(out,meta);U=extractTrace(base.out,base.meta);
assert(isequaln(T,U));disp('DEFAULT ZERO MATCH ALL SAMPLES')
writelines(["All nominal SAC channels identical";string(meta.config.version);string(meta.config.hash)],'Evidence/Verification/DefaultSAC.txt');
end
