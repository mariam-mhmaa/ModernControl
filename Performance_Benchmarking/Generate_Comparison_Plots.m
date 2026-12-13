function Generate_Comparison_Plots(startFig)
fig=[];tl=[];
if nargin<1,startFig=1:12;end
load('Tables/metrics.mat','R','B','C','D','E','F','G','S','c')
load('Evidence/Verification/traces.mat','traces');Z=traces;
pal=[0 .36 .65;.84 .33 .06;.00 .51 .36;.55 .28 .69];names={'PID','Pole placement','LQR','SAC'};
dark=[.11 .21 .30];grey=[.39 .45 .53];red=[.74 .15 .11];t0=S.Capture_s(1);
if ismember(1,startFig)
 new(3,1,'Full response to the standard pulse','The controllers share the initial swing. Shading marks the 0.001 N m pulse from 10.0 to 10.1 s.');
 overlay(2,'pend_deg',[0 30],'Wrapped angle (deg)',1);ylim([-190 190]);overlay(2,'joint_deg',[0 30],'Arm joint (deg)',1);bounds(90)
 overlay(2,'mode',[0 30],'Mode',1);yticks(0:5);ylim([-.2 5.25]);xlabel('Time (s)');key();finish('01_Full_response')
end
if ismember(2,startFig)
 new(3,1,'Initial swing and energy transfer','The pendulum joint angle is unwrapped. Identical traces overlap until capture.');
 overlay(1,'qPend',[.95 2.85],'Pendulum (rad)',0);xline(t0,'--','Capture','Color',grey)
 overlay(1,'joint_deg',[.95 2.85],'Arm (deg)',0);bounds(90);xline(t0,'--','Color',grey)
 overlay(1,'energy',[.95 2.85],'Energy (J)',0);yline(Z{1,1}.targetEnergy(1),'--','Target','Color',dark);xline(t0,'--','Color',grey);xlabel('Time (s)');key();finish('02_Swing')
end
if ismember(3,startFig)
 new(3,1,'Stabilization after initial capture','Nominal runs. Dashed lines show the one-degree settling band.');
 overlay(1,'pend_deg',[t0 4.1],'Pendulum (deg)',0);bounds(1)
 overlay(1,'joint_deg',[t0 10],'Arm (deg)',0);
 overlay(1,'pend_deg',[25 25.5],'Residual (deg)',0);bounds(1);xlabel('Time (s)');key();finish('03_Stabilization')
end
if ismember(4,startFig)
 new(2,2,'Disturbance rejection and joint rates','Standard pulse. Rates are filtered encoder estimates used by the supervisor.');
 overlay(2,'pend_deg',[9.9 11.1],'Pendulum (deg)',1);bounds(1)
 overlay(2,'joint_deg',[9.9 13],'Arm (deg)',1)
 overlay(2,'omega1',[9.9 10.75],'Pendulum rate (rad/s)',1);xlabel('Time (s)')
 overlay(2,'omega0',[9.9 11.1],'Arm rate (rad/s)',1);xlabel('Time (s)');key();finish('04_Disturbance')
end
if ismember(5,startFig)
 new(3,1,'Motor voltage across the command chain','Standard pulse. The requested and limited traces coincide where the limit is inactive.');
 overlay(2,'vApplied',[9.96 10.6],'Applied (V)',1)
 for k=[2 3]
  z=Z{k,3};nexttile;hold on;win=[9.95 10.43];if k==3,win=[11 11.21];z=Z{6,3};end
  ix=z.t>=win(1)&z.t<=win(2);
  stairs(z.t(ix),z.request_V(ix),'Color',dark,'LineWidth',2.2)
  stairs(z.t(ix),z.vLimited(ix),'--','Color',[.98 .67 .2],'LineWidth',1.3)
  stairs(z.t(ix),z.vApplied(ix),'Color',pal(3,:),'LineWidth',1.05)
  xlim(win);ylabel('Voltage (V)');style()
  if k==2,title('LQR at 0.001 N m');pulse();legend({'Request','Limited','Applied'},'Box','off','NumColumns',3,'Location','northeast')
  else,title('LQR at recapture after 0.004 N m');bounds(12);xline(11.075,':','Color',dark);end
 end
 xlabel('Time (s)');key();finish('05_Voltage')
end
if ismember(6,startFig)
 new(3,2,'Strong disturbances and controller switching','Columns show 0.0035 and 0.004 N m. Off is mode 0, swing-up is 1 and stabilization is 2 through 5.');
 for k=5:6
  overlay(k,'pend_deg',[9.95 14],'Wrapped (deg)',1);title(sprintf('%.4f N m',c.amplitudes(k)));ylim([-190 190])
 end
 for k=5:6,overlay(k,'joint_deg',[9.95 14],'Arm (deg)',1);bounds(90);end
 for k=5:6,overlay(k,'mode',[9.95 14],'Mode',1);yticks(0:5);ylim([-.25 5.2]);xlabel('Time (s)');end
 key();finish('06_Strong_pulses')
end
if ismember(7,startFig)
 new(4,2,'Predictive guard and arm travel','Solid curves show absolute arm position. Dashes show the projection until switching. Dots mark the risk trigger. Red lines mark SAFE STOP.');
 for j=1:4
  for k=5:6
   z=Z{k,j};r=R(4*(k-1)+j,:);nexttile;hold on;ix=z.t>=9.98 & z.t<=min([30 r.Trip_s+.2 max(11.4,r.Recapture_s+.25)],[],'omitnan');
   if isfinite(r.Trip_s),ix=z.t>=9.98 & z.t<=r.Trip_s+.18;end
   plot(z.t(ix),abs(z.joint_deg(ix)),'Color',pal(j,:),'LineWidth',1.55);proj=z.predicted_deg;proj(z.t>r.Reswing_s)=NaN;
   plot(z.t(ix),proj(ix),'--','Color',grey,'LineWidth',1.15);
   xlim([9.98 max(z.t(ix))]);yline(90,':','Color',red,'LineWidth',1.2);ylim([0 max([112,1.05*max(abs(z.joint_deg(ix))),1.05*max(z.predicted_deg(ix&z.t<=r.Reswing_s))])]);
   if isfinite(r.Reswing_s),xline(r.Reswing_s,':','Color',dark);plot(r.Reswing_s,z.predicted_deg(find(z.t>=r.Reswing_s,1)),'o','Color',dark,'MarkerFaceColor',dark);end
   if isfinite(r.Trip_s),xline(r.Trip_s,'-','Color',red,'LineWidth',1.6);end
   title(sprintf('%s   %.4f N m    %s',names{j},r.Torque_Nm,strrep(r.Event,'_',' ')));ylabel('Arm (deg)');style();pulse();if j==4,xlabel('Time (s)');end
  end
 end
 finish('07_Arm_safety')
end
if ismember(8,startFig)
 new(2,2,'Repeatability of the standard pulse','Solid lines show run 1 and dashed black lines show run 2. The traces overlap.');
 for j=1:4
  nexttile;hold on;z=Z{2,j};u=Z{4,j};ix=z.t>=9.96 & z.t<=10.62;
  plot(z.t(ix),z.pend_deg(ix),'Color',pal(j,:),'LineWidth',2.4);plot(u.t(ix),u.pend_deg(ix),'--','Color',dark,'LineWidth',.9)
  xlim([9.96 10.62]);title(names{j});ylabel('Pendulum (deg)');xlabel('Time (s)');bounds(1);style();pulse()
 end
 finish('08_Repeatability')
end
if ismember(9,startFig)
 new(2,2,'Sensitivity to plant properties','Mass trials include matching inertia scaling. Vertical red lines indicate a shutdown. Lower panels show inertia at fixed mass.');
 for k=[7 8 9 10]
  if k<9
   overlay(k,'joint_deg',[0 18],'Arm (deg)',1);bounds(90);xline(R.Trip_s(4*(k-1)+1),'-','Color',red,'LineWidth',1.3);
  else
   overlay(k,'pend_deg',[9.95 11],'Pendulum (deg)',1);bounds(1);
  end
  lab={'Mass -10%','Mass +10%','Inertia -10%','Inertia +10%'};title(lab{k-6});xlabel('Time (s)')
 end
 key();finish('09_Sensitivity')
end
if ismember(10,startFig)
 vals={S.Duration_s,B.Settling_s,B.PendRMS_deg,C.Peak_deg,C.Recovery_s,C.IAE_rad_s,C.ISE_rad2_s,C.ITAE_rad_s2,C.Arm10to20_deg};
 labels={'Swing duration (s)','Capture settling (s)','Residual RMS (deg)','Peak error (deg)','Recovery (s)','IAE (rad s)','ISE (rad^2 s)','ITAE (rad s^2)','Peak arm (deg)'};
 new(3,3,'Controller performance','Top row uses nominal runs. Other rows use the 0.001 N m pulse over 10 to 20 s.');
 for l=1:9,bars(vals{l},labels{l});end
 finish('10_Performance')
end
if ismember(11,startFig)
 new(3,3,'Applied motor effort','Windows cover initial capture to 10 s, then 10 to 20 s for each pulse. * includes zero output after shutdown.');
 for a=["A1" "B1" "C40"]
  ix=startsWith(D.Run,a)&D.Window~="Swing";n=char(a);
  if a=="A1",n='Nominal';elseif a=="B1",n='Standard';else,n='0.004 N m';end
  bars(D.Peak_V(ix),[n ' peak (V)']);bars(D.RMS_V(ix),[n ' RMS (V)']);bars(1000*D.Clip_s(ix),[n ' clipping (ms)'])
 end
 finish('11_Effort')
end
if ismember(12,startFig)
 new(3,1,'Unsuccessful recovery attempts','Each response shows the measured arm angle, a red line at the safety trip and zero applied voltage after shutdown.');
 for h=find(~E.Passed)'
  j=mod(h-1,4)+1;k=5+(h>4);z=Z{k,j};r=E(h,:);nexttile;hold on;ix=z.t>=10 & z.t<=r.Trip_s+.1;
  yyaxis left;plot(z.t(ix),z.arm_deg(ix),'Color',pal(j,:),'LineWidth',1.7);ylabel('Arm (deg)');bounds(90);ylim([-205 205]);
  yyaxis right;stairs(z.t(ix),z.vApplied(ix),'Color',grey,'LineWidth',.9);ylabel('Voltage (V)');ylim([-14 14]);xlim([10 r.Trip_s+.1]);style();xline(r.Reswing_s,':','Swing','Color',dark);xline(r.Trip_s,'-','Stop','Color',red,'LineWidth',1.5)
  title(sprintf('%s at %.4f N m    Fault %d at %.3f s',names{j},r.Torque_Nm,r.Fault,r.Trip_s));xlabel('Time (s)')
 end
 finish('12_Failures')
end
function new(n,m,head,sub)
 fig=figure('Visible','off','Color','w','Position',[40 40 1090 790+90*(n>3)]);
 tl=tiledlayout(fig,n,m,'TileSpacing','compact','Padding','compact');
 title(tl,head,'FontSize',17,'Color',dark,'FontWeight','bold');subtitle(tl,sub,'FontSize',10,'Color',grey)
end
function overlay(k,field,win,label,shade)
 nexttile;hold on
 for jj=1:4
  zz=Z{k,jj};ii=zz.t>=win(1) & zz.t<=win(2);v=zz.(field);x=zz.t(ii);y=v(ii);
  if strcmp(field,'pend_deg'),y([false;abs(diff(y))>180])=NaN;end
  if strcmp(field,'mode')||strcmp(field,'vApplied'),hh(jj)=stairs(x,y,'Color',pal(jj,:),'LineWidth',1.15);
  else,hh(jj)=plot(x,y,'Color',pal(jj,:),'LineWidth',1.15);end
 end
 if ~isappdata(fig,'series'),setappdata(fig,'series',hh);end
 xlim(win);ylabel(label);style();if shade,pulse();end
end
function style()
 ax=gca;grid on;ax.GridAlpha=.13;ax.XColor=dark;ax.YColor=dark;ax.FontName='Arial';ax.FontSize=10;ax.Box='off';
end
function bounds(v)
 for y=[-v v],yline(y,':','Color',grey,'LineWidth',1.1,'HandleVisibility','off');end
end
function pulse()
 xregion(10,10.1,'FaceColor',[.98 .72 .18],'FaceAlpha',.14,'HandleVisibility','off');
end
function key()
 hh=getappdata(fig,'series');lg=legend(hh,names,'Orientation','horizontal','Box','off','FontSize',11);lg.Layout.Tile='south';
end
function bars(z,caption)
 nexttile;hold on;h=bar(1:4,z,.63,'FaceColor','flat','EdgeColor','none');h.CData=pal;xticks(1:4);xticklabels(c.controllers);mx=max(z,[],'omitnan');if mx==0 || ~isfinite(mx),mx=1;end
 ylim([0 mx*1.28]);xlim([.45 4.55]);title(caption,'FontSize',11);style();ax=gca;ax.XGrid='off';
 for jj=1:4
  if isfinite(z(jj)),label=sprintf('%.4g',z(jj));yp=z(jj);else,label='N/A';yp=0;end
  if contains(caption,'0.004') && ~E.Passed(jj+4),label=[label ' *'];end
  text(jj,yp+mx*.07,label,'HorizontalAlignment','center','Color',dark,'FontSize',9)
 end
end
function finish(n)
 drawnow;savefig(fig,fullfile('Figures','FIG',[n '.fig']));
 exportgraphics(fig,fullfile('Figures','PNG',[n '.png']),'Resolution',300);
 exportgraphics(fig,fullfile('Figures','PDF',[n '.pdf']),'ContentType','vector');
 close(fig);fprintf('Exported %s\n',n)
end
end
