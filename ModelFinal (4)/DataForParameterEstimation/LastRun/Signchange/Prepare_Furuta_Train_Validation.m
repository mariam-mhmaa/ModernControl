%% Prepare independent experiments for Furuta parameter estimation
% Uses the sign-corrected MATLAB timeseries already saved previously.
% Does not edit the original file or any Simulink model.
% Estimation: PWM 160, 200, 230, 255
% Validation: PWM 90, 130

sourceFile = fullfile( ...
    fileparts(mfilename('fullpath')), ...
    'Furuta_Parameter_Estimation_Data.mat');
assert(isfile(sourceFile), 'File not found: %s', sourceFile);
D = load(sourceFile);
required = {'V_exp','theta0_exp','theta1_exp','omega0_exp','omega1_exp','t'};
for i = 1:numel(required)
    assert(isfield(D,required{i}), 'Missing MAT variable: %s', required{i});
end

% Read all recorded samples without resampling or altering signs.
t = double(D.t(:));
v  = double(D.V_exp.Data(:));
q0 = double(D.theta0_exp.Data(:));
q1 = double(D.theta1_exp.Data(:));
w0 = double(D.omega0_exp.Data(:));
w1 = double(D.omega1_exp.Data(:));

assert(all([numel(v),numel(q0),numel(q1),numel(w0),numel(w1)] == numel(t)), ...
    'One or more signals have a different number of samples from t.');
assert(all(isfinite([t,v,q0,q1,w0,w1]),'all'), ...
    'Nonfinite recorded data detected.');
assert(numel(t)==12001 && abs(t(1))<1e-8 && abs(t(end)-60)<1e-8, ...
    'Expected 12,001 samples from 0 to 60 seconds.');
assert(max(abs(diff(t)-0.005))<1e-6, 'Timestamps are not uniformly spaced at 5 ms.');
assert(max(abs(D.V_exp.Time(:)-t))<1e-6, 'Voltage timestamps do not match t.');

% Ten-second slices include the pause before each PWM level.
% Rebase time to zero for each independent experiment.
% Rebase ONLY the motor angle (the model does not depend on its absolute angle).
% Preserve the corrected pendulum angle, including its initial orientation.
[V90, theta0_90, theta1_90, x0_90] = furutaSegment(t,v,q0,q1,w0,w1,0,10);
[V130,theta0_130,theta1_130,x0_130] = furutaSegment(t,v,q0,q1,w0,w1,10,20);
[V160,theta0_160,theta1_160,x0_160] = furutaSegment(t,v,q0,q1,w0,w1,20,30);
[V200,theta0_200,theta1_200,x0_200] = furutaSegment(t,v,q0,q1,w0,w1,30,40);
[V230,theta0_230,theta1_230,x0_230] = furutaSegment(t,v,q0,q1,w0,w1,40,50);
[V255,theta0_255,theta1_255,x0_255] = furutaSegment(t,v,q0,q1,w0,w1,50,60);

assert(all(abs([max(abs(V90.Data)),max(abs(V130.Data)), ...
    max(abs(V160.Data)),max(abs(V200.Data)),max(abs(V230.Data)), ...
    max(abs(V255.Data))]-[4.1 5.9 7.3 9.1 10.6 11.7])<0.05), ...
    'Voltage magnitudes do not match the six calibrated PWM levels.');

save('Furuta_Estimation_Validation_Split.mat', ...
    'V90','theta0_90','theta1_90','x0_90', ...
    'V130','theta0_130','theta1_130','x0_130', ...
    'V160','theta0_160','theta1_160','x0_160', ...
    'V200','theta0_200','theta1_200','x0_200', ...
    'V230','theta0_230','theta1_230','x0_230', ...
    'V255','theta0_255','theta1_255','x0_255');

fprintf('\nCreated six non-overlapping approximately 10-second experiments.\n');
fprintf('Estimation:  V160, V200, V230, V255\n');
fprintf('Validation:  V90, V130\n');
fprintf('Saved: Furuta_Estimation_Validation_Split.mat\n\n');
disp('Measured mechanical initial states for each experiment:');
InitialStates = table([90;130;160;200;230;255], ...
    [x0_90.';x0_130.';x0_160.';x0_200.';x0_230.';x0_255.'], ...
    'VariableNames',{'PWM','x0_Theta0_Omega0_Theta1_Omega1'});
disp(InitialStates);

% Helper lives at the end of this MATLAB script (R2016b or later).
function [u,theta0,theta1,x0] = furutaSegment(t,v,q0,q1,w0,w1,tStart,tEnd)
    % Half-open windows avoid sharing samples between estimation and validation.
    % The final interval includes the very last sample at 60 s.
    if tEnd == 60
        idx = find(t >= tStart-1e-8 & t <= tEnd+1e-8);
        expectedSamples = 2001;
    else
        idx = find(t >= tStart-1e-8 & t < tEnd-1e-8);
        expectedSamples = 2000;
    end
    assert(numel(idx)==expectedSamples, ...
        'Unexpected sample count in [%g,%g] s.', tStart,tEnd);
    tau = t(idx)-tStart;
    tau(1) = 0;
    u = timeseries(v(idx),tau);
    u = setinterpmethod(u,'zoh');
    theta0 = timeseries(q0(idx)-q0(idx(1)),tau);
    theta1 = timeseries(q1(idx),tau);
    x0 = [0;w0(idx(1));q1(idx(1));w1(idx(1))];
end
