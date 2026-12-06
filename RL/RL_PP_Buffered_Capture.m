function Trial=RL_PP_Buffered_Capture(filename)
% Standalone USB UART capture; one trial per reset. No Monitor & Tune.
% First use with motor supply DISCONNECTED; label that test unpowered.
if nargin<1,filename='PP_Buffered_Trial_001.mat';end
assert(~isfile(filename),'Output file exists; choose a new name.');
disp(serialportlist('available'));
port=input('Enter ESP32 COM port (e.g. COM5): ','s');
kind=input('Trial type (unpowered or powered): ','s');
assert(any(strcmpi(kind,{'unpowered','powered'})),'Invalid trial type.');
s=serialport(port,115200,'Timeout',2);cleanup=onCleanup(@()delete(s)); %#ok<NASGU>
pause(2);flush(s); % opening USB may reset the board; allow boot before arming
fprintf('Controller must be disabled. Position pendulum within 5 degrees.\n');
fprintf('For a powered run, verify independent cutoff, travel protection and supervision.\n');
reply=input('Type ARM to send a single arm request (anything else cancels): ','s');
assert(strcmp(reply,'ARM'),'Cancelled without arming.');
write(s,uint8('A'),'uint8');
magic=uint8('FURPP001'); buf=uint8([]); start=tic; raw=[]; meta=[];
while toc(start)<35
 m=s.NumBytesAvailable;
 if m>0
  buf=[buf reshape(read(s,m,'uint8'),1,[])]; %#ok<AGROW>
  idx=strfind(char(buf),char(magic));
  if isempty(idx)
   if ~isempty(strfind(char(buf),'REJECT')),error('Arm rejected: no trial started. Disable motor supply and retry.');end
   if numel(buf)>1024,buf=buf(end-15:end);end
  else
   buf=buf(idx(1):end);
   if numel(buf)>=24
    meta=typecast(buf(9:24),'uint32'); n=double(meta(2));
    assert(meta(1)==1&&n>=2&&n<=1001,'Invalid frame header.');
    if numel(buf)>=24+32*n,raw=buf(25:24+32*n);break,end
   end
  end
 end
 pause(.01);
end
assert(~isempty(raw),'No complete frame received. Disable motor power before resetting/retrying.');
assert(uint32(sum(double(raw)))==meta(4),'Payload checksum mismatch.');
words=reshape(typecast(raw,'uint32'),8,[])';
vals=reshape(typecast(raw,'single'),8,[])';
Trial=table(double(words(:,1))*1e-6,double(vals(:,2)),double(vals(:,3)),double(vals(:,4)),double(vals(:,5)),double(vals(:,6)),double(vals(:,7)),logical(words(:,8)), ...
 'VariableNames',{'Time','theta0_hw','omega0_hw','theta1_hw','omega1_hw','V_requested','PWM_applied','ControllerEnabled'});
assert(all(words(:,8)<=1)&&all(Trial.ControllerEnabled(1:end-1))&&~Trial.ControllerEnabled(end),'Unexpected gate sequence.');
assert(Trial.PWM_applied(end)==0,'Nonzero terminal PWM.');
dt=diff(Trial.Time);
ControllerType='PolePlacement'; Kv=[-.40030781 -.66100879 -18.2889636 -1.29089811]; V_max=12;
TerminationReason=double(meta(3)); TrialType=lower(kind); TimestampSource='ESP32 micros at gate evaluation';
Timing=struct('Min_s',min(dt),'Median_s',median(dt),'Max_s',max(dt),'MaxAbsError_s',max(abs(dt-.005)),'NonpositiveCount',nnz(dt<=0),'IntervalsOutside_4p75_to_5p25ms',nnz(dt<.00475|dt>.00525));
save(filename,'Trial','ControllerType','Kv','V_max','TerminationReason','TrialType','TimestampSource','Timing','raw','meta','-v7.3');
fprintf('Saved %s | %d transitions | %.3f s | reason %d\n',filename,height(Trial)-1,Trial.Time(end),TerminationReason);
disp(Timing);
fprintf('Reason: 1 pendulum/relay, 2 wall-time cap, 3 invalid state, 4 sample cap.\n');
fprintf('Raw capture only; do not train until timing, action and terminal data are reviewed.\n');
end
