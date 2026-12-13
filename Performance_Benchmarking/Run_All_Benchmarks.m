function target=Run_All_Benchmarks
% Run from a fresh MATLAB R2025b process. Never overwrite the delivered results.
root=fileparts(mfilename('fullpath'));path0=path;old=pwd;
target=fullfile(root,['Replay_' char(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))]);
assert(~isfolder(target));mkdir(target);addpath(root);cd(target)
restore=onCleanup(@()resetFolder(old,path0));
m='Furuta_SwingUp_Simulation';assert(~bdIsLoaded(m),'Use a fresh MATLAB session')
modelCleanup=onCleanup(@()closeLocal(m));
c=prepareBenchmark;
Run_Repeatability_Tests(c)
runBatch(c,5:6)
Run_Parameter_Sensitivity(c)
close_system(m,0)
analyseBenchmarks
supplement
Generate_Comparison_Plots
if isequal(c.default,[4 0 0]),verifyDefault;end
fprintf('Benchmark output written to %s\n',target)
end
function resetFolder(old,path0)
cd(old);path(path0);
end
function closeLocal(m)
if bdIsLoaded(m),set_param(m,'FastRestart','off');close_system(m,0);end
end
