from pathlib import Path
from html import escape
import pandas as pd, numpy as np,base64,io
from PIL import Image
out=Path('Reports')
def load(name):return pd.read_csv('Tables/'+name+'.csv')
A,B,C,D,E,F,G,R=[load(n) for n in ['SwingUp_Performance','Stabilization_Performance','Disturbance_Performance','Control_Effort','Strong_Disturbance_Results','Repeatability_Results','Sensitivity_Results','All_Runs']]
parts=[];add=parts.append
def h(s):add('<h2>'+s+'</h2>')
def p(s):add('<p>'+s+'</p>')
def table(T,keys,labels,digits=3):
 keys=keys.split();labels=labels.split('|');assert len(keys)==len(labels)
 def num(x,k):
  if pd.isna(x):return '&mdash;'
  if isinstance(x,str):return escape(x)
  if k in ['Passed','Fault','Reentries','Count','FullCycles','ClipEvents']:return str(int(x))
  places=7 if ('ISE_' in k or 'Mean_deg' in k or 'Energy_' in k) else 5 if 'IAE_' in k or 'ITAE_' in k else 4 if 'Torque' in k or 'RMS_' in k else digits
  return f'{x:.{places}f}'
 add('<div class="scroll"><table><thead><tr>'+''.join('<th>'+x+'</th>' for x in labels)+'</tr></thead><tbody>')
 for row in T[keys].to_dict(orient='records'):
  add('<tr>'+''.join('<td>'+num(row[k],k)+'</td>' for k in keys)+'</tr>')
 add('</tbody></table></div>')
def fig(n):
 a=next(Path('Figures/PNG').glob(f'{n:02d}_*.png'));i=Image.open(a);i.thumbnail((1650,1450));f=io.BytesIO();i.save(f,format='PNG')
 data=base64.b64encode(f.getvalue()).decode()
 add(f'<figure><img alt="{a.stem}" src="data:image/png;base64,{data}"><figcaption>Figure {n} &nbsp; <a href="../Figures/PDF/{a.stem}.pdf">Vector PDF</a> &nbsp; <a href="../Figures/PNG/{a.name}">300 dpi PNG</a> &nbsp; <a href="../Figures/FIG/{a.stem}.fig">MATLAB FIG</a></figcaption></figure>')
add("""<!doctype html><html lang="en"><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1"><title>Furuta benchmark | Section 4.7</title>
<style>body{max-width:1080px;margin:auto;padding:35px 5%;font:17px/1.58 'Segoe UI',sans-serif;color:#172f42}h1{font-size:clamp(32px,5vw,52px);line-height:1.08;margin:18px 0 24px;letter-spacing:-.03em}h2{margin:1.65em 0 .5em;border-top:1px solid #9bb6c4;padding-top:.8em;font-size:26px;line-height:1.2}small,b,a{color:#006859}a{text-underline-offset:3px}aside{background:#eff6f6;padding:15px 22px;border-left:4px solid #118073}table{width:100%;border-collapse:collapse;font-size:14px;line-height:1.3;font-variant-numeric:tabular-nums}th,td{padding:9px 8px;text-align:right;border-bottom:1px solid #dbe5ec}th{background:#203d54;color:white}td:first-child,th:first-child{text-align:left}tr:nth-child(even){background:#f4f8fa}.scroll{overflow:auto;margin:18px 0}figure{margin:26px 0}img{width:100%;display:block}figcaption{font-size:13px;text-align:center}code{font-size:14px;overflow-wrap:anywhere}h2{break-after:avoid}tr,figure{break-inside:avoid}@media print{body{padding:0;font-size:10pt}table{font-size:8pt}td,th{padding:5px 3px}img{max-height:80vh;object-fit:contain}.scroll{overflow:visible}}</style>
<small>SECTION 4.7 &nbsp; / &nbsp; 13 DECEMBER 2026 &nbsp; / &nbsp; SIMULATION ONLY</small>
<h1>Furuta pendulum control under disturbance</h1>
<aside><b>Pole placement settled fastest. LQR limited the standard-pulse deflection most and returned fastest after both forced re-swings.</b> PID also recovered both strong pulses. No stabilizer could compensate for an initial swing-up that never handed over.</aside>""")
p('All 64 Simscape Multibody simulations ran to 30 s. Of these, 45 met the balance criterion and 19 entered SAFE_STOP. Fifteen tripped the arm limit and four timed out. A separate 65th run verified the saved zero-disturbance model and matched nominal SAC. It is excluded from comparisons.')
p('<a href="../outputs/Furuta_20261213/Benchmark.xlsx">Comparison workbook</a> &nbsp; <a href="../Tables/All_Runs.csv">All runs</a> &nbsp; <a href="../Tables/Failed_Windows.csv">Failure windows</a> &nbsp; <a href="Coverage.md">Section 4.7 checklist</a>')
p('The requirements follow Project Description F26, page 4, section 4.7. PP denotes pole placement. Each controller had two nominal runs, two standard pulses, two strong pulses and ten sensitivity trials. Success requires active stabilization within one degree throughout 9 to 10 s (excluding onset), the same condition throughout 25 to 30 s, and no safety stop. This criterion permits a safe re-swing. All reported pulse times are simulated seconds.')
h('A. Shared swing-up')
p('MATLAB R2025b Update 7 ran model version 1.31 with VariableStepAuto, automatic maximum step, relative tolerance 0.001, absolute tolerance auto and a 5 ms supervisor. Nominal physical initial angles were 0 and 3.091592654 rad (177.1352 degrees). Initial joint rates were zero. The pendulum encoder read 177.12 degrees. Start was high from 1 to 2 s. Stop, Reset, emergency stop and external fault were false.')
table(A,'Controller Start_s Capture_s Duration_s ArmJointPeak_deg ArmRate_rad_s JointRate_rad_s Peak_V','Controller|Start (s)|Capture (s)|Swing (s)|Arm peak (deg)|Filtered peak (rad/s)|Joint peak (rad/s)|Peak (V)')
p('The arm and pendulum joint angles and rates, energy, swing-up command, applied voltage and mode agreed sample for sample before nominal handover. At capture the wrapped pendulum measured &minus;2.16&deg; at +1.8545 rad/s and the arm measured &minus;9.36&deg; at &minus;2.6765 rad/s. Energy was 13.7264 mJ against 13.6555 mJ targeted. Initial swing gains remained 16500, 125 and 7 with the 135 rad/s&sup2; and 8 V caps.')
fig(2);fig(1)
h('B. Stabilization after capture')
table(B,'Controller Rise_s Settling_s Overshoot_pct PeakTime_s MaxPend_deg MaxArm_deg IAE_rad_s ISE_rad2_s ITAE_rad_s2','Controller|Rise (s)|Settle (s)|Overshoot (%)|Opposite peak (s)|Pend. peak (deg)|Arm peak (deg)|IAE|ISE|ITAE')
p('The nominal window runs from capture to 10 s. Correction is 1 minus the signed wrapped angle divided by its capture value. Rise spans the first sampled 10% and 90% crossings. Overshoot divides the largest opposite-side excursion by the initial absolute error. Peak time measures that excursion from capture. The initial denominator was 2.16 degrees. PID crossed quickly but its 3.87-degree opposite excursion produced 179.17% overshoot. LQR first moved farther from upright. Its 2.88-degree absolute peak occurred 25 ms after capture.')
p('Settling starts at the first sample that stays in stabilization within &plusmn;1&deg; through the window end. Pole placement led SAC by only one 5 ms sample. The following errors use zero minus the measured angle over 25 to 30 s. MAE is mean absolute error and P-P is peak to peak. All entries are degrees.')
table(B,'Controller PendMean_deg PendMAE_deg PendRMS_deg PendP2P_deg ArmMean_deg ArmMAE_deg ArmRMS_deg ArmP2P_deg','Controller|Pend. mean|Pend. MAE|Pend. RMS|Pend. P-P|Arm mean|Arm MAE|Arm RMS|Arm P-P')
p('LQR had the smallest magnitude of mean signed pendulum error. Pole placement had the smallest angular RMS, MAE and peak-to-peak oscillation. PID had the smallest arm RMS. The very small signed means mask persistent oscillation.')
fig(3)
h('C. Standard disturbance rejection')
p('Two positive Steps with subtraction drove the pendulum torque input through the N m converter. The disturbance log was exactly 0.001 N m for 20 samples on [10.000, 10.100) and zero elsewhere. All four remained in stabilization without a recovery transition. The comparison interval is 10 to 20 s. Relative peak uses the mean signed pendulum angle over [9.5,10). Peak and settling times start at 10 s. Recovery starts at 10.1 s and requires the same continuous one-degree condition through 20 s.')
table(C,'Controller Peak_deg RelativePeak_deg Arm10to20_deg PeakTime_s SettleFromOnset_s Recovery_s FullCycles','Controller|Peak (deg)|Relative (deg)|Arm (deg)|Peak time (s)|Settle (s)|Recovery (s)|Cycles')
p('Cycles count pairs of successive sign reversals among samples outside the one-degree band. A zero count means no complete out-of-band cycle. Smaller residual oscillations are still visible.')
table(C,'Controller IAE_rad_s ISE_rad2_s ITAE_rad_s2 PendRMS_deg ArmRMS_deg','Controller|IAE (rad s)|ISE (rad&sup2; s)|ITAE (rad s&sup2;)|Tail pend. RMS (deg)|Tail arm RMS (deg)')
p('MATLAB trapz integrates absolute error, squared error and elapsed time times absolute error in radians. The time origin is the start of each window. Tail RMS covers 25 to 30 s. Pole placement minimized IAE and ITAE. LQR minimized peak deflection and ISE at higher RMS voltage. PID kept the arm closest to center but took 1.700 s to settle after the pulse ended.')
fig(4);fig(10)
h('D. Actuator effort')
table(D[D.Run.str.startswith('B1')],'Controller RequestPeak_V Peak_V RMS_V MeanAbs_V PeakU RmsU Clip_s ClipEvents','Controller|Request peak (V)|Peak (V)|RMS (V)|Mean abs. (V)|Peak |u||RMS u|Clip (s)|Events'.replace('Peak |u|','Peak u'),5)
p('The table covers the standard 10 to 20 s interval. Peak u is absolute. RMS is the square root of the trapezoidal integral of the squared signal divided by interval duration. Voltage is an effort proxy. Electrical energy would require current. The normalized final command times 12 is the common voltage request. The common path clips to &plusmn;1 and &plusmn;12 V. Each branch may already have limited its output. Compensation adds a signed 15-count equivalent before the 12 V clamp, rounding and conversion back from PWM at 12/255 V per count.')
p('Clipping counts actual excess before a common or compensated limiter, using held 5 ms samples. Quantization alone does not count. The 8 V swing cap was reached for 50 ms on initial swing. The applied peak was 8.706 V. The cap, full normalized command and full PWM are counted separately. During swing the last command is held up to the handover boundary to exclude the new stabilizer.')
p('No nominal or standard run clipped. In the strong tests only LQR clipped, for 10 ms at 0.004 N m starting at 11.075 s. With the +5-degree arm start PID accumulated 35 ms and LQR 5 ms over 30 s. Failed-window RMS includes motor shutdown and cannot establish efficiency.')
fig(5);fig(11)
h('E. Strong pulses and safety')
p('All eight strong pulses triggered arm risk while the pendulum-only loss flag was still false. The same sample set lost and selected swing-up. The unchanged predictor adds outward speed squared divided by 120 to absolute arm angle in radians, only for outward motion. The assumed 60 rad/s&sup2; is empirical. The independent arm, arm-rate and pendulum-rate limits remain 90&deg;, 35 rad/s and 65 rad/s.')
table(E,'Controller Torque_Nm Risk_s Recapture_s ReswingDuration_s Recovery_s ArmAfter_deg MarginAfter_deg Trip_s Fault','Controller|N m|Risk / swing (s)|Recapture (s)|Re-swing (s)|Recovery (s)|Arm peak (deg)|Margin (deg)|Stop (s)|Fault')
p('Risk, recapture and stop are absolute times. Recovery is settling from pulse end, so it includes post-recapture motion. Arm peaks and margins cover 10 to 30 s, including coasting after shutdown. A dash means the event did not occur or a metric is inapplicable. The four controllers use modes 2 through 5 in the order PID, PP, LQR, SAC. Initial 0-1-stabilizer was followed by 1-stabilizer on successful recovery and 1-0 on failure.')
table(E[E.Passed==0],'Controller Torque_Nm Trip_s TripArm_deg TripRate_rad_s TripPend_deg TripPendRate_rad_s ClipBeforeTrip_s','Controller|N m|Stop (s)|Arm (deg)|Arm rate (rad/s)|Pend. (deg)|Pend. rate (rad/s)|Prior clip (s)')
p('Each failed case entered SAFE_STOP on fault 4 during re-swing, before recapture. No prior actuator clipping, rate fault or timeout was observed in these trials. The prior stabilizer determined the handoff state. Differences in that state plausibly explain the different subsequent swing paths, but the runs do not isolate a particular gain or policy defect. Motor cutoff does not stop the moving arm instantaneously.')
fig(6);fig(7);fig(12)
h('F. Independent repeats')
p('Each nominal and standard run had a second simulation after a fresh compilation. Fast Restart reused compilation within a four-controller group, without any transfer of final state. All eight pairs were identical on every synchronized trace column across 6,001 samples. Every listed sample SD is zero. This establishes deterministic repeatability under the tested solver and conditions. It does not quantify hardware variation.')
table(F[F.Metric.isin(['Settling_s','Recovery_s'])],'Controller Scenario Metric Run1 Run2 Mean SampleSD MaxTraceDelta','Controller|Scenario|Metric|Run 1 (s)|Run 2 (s)|Mean (s)|SD (s)|Max trace delta')
fig(8)
h('G. Plant uncertainty')
p('All 40 trials used the standard pulse and fixed controller values. The pendulum body has explicit mass 0.015 kg and principal moments [1.1718e-5, 3.2e-8, 1.1718e-5] kg m&sup2;. The visual solid has zero mass. The mass trials scale all three moments with mass at fixed geometry and center of mass. The separate inertia trials change those moments at fixed mass. This changes the central inertia contribution, while the pivot offset remains fixed. Pendulum damping is zero, so only the arm damping of 0.0011089 N m s/rad was varied. Initial offsets are relative to the physical joint targets and use matched encoder derivative history.')
p('Each controller succeeded in 6 of 10 cases. Every unsuccessful variation failed before first capture. A lighter pendulum was still swinging at the pulse and timed out at 16 s. That case cannot isolate behavior without the pulse. The heavier pendulum, higher arm damping and negative initial arm angle tripped fault 4 at 2.310, 2.260 and 3.390 s. All four shared these outcomes. With the positive arm offset, PID lost its first capture at 2.740 s and recaptured at 5.450 s before rejecting the pulse directly.')
G['Case']=G.Run.str.rsplit('_',n=1).str[0];results=[]
for case,z in G.groupby('Case',sort=False):
 ok=z.Passed.sum();r=z.iloc[0];s=z.ChangePct_DistRMS_deg.abs()
 results.append([case,r.Change,str(int(ok)),r.Capture_s,z.MaxJoint_deg.max(),r.StopCause if ok==0 else 'Direct',z.loc[s.idxmax(),'Controller'] if ok else 'Unavailable',s.max()])
table(pd.DataFrame(results,columns=list('abcdefgh')),'a b c d e f g h','Trial|Change|Pass / 4|Capture (s)|Arm peak (deg)|Outcome|Largest RMS shift|Absolute change (%)',3)
p('The sensitivity ranking uses absolute percentage change of 10 to 20 s pendulum RMS from each controller&rsquo;s standard run. Arm peak is the full native joint peak across all four controllers. Recovery and steady-state comparisons exclude runs without handover. The maximum absolute RMS change over successful variations was 1.39% for LQR, 1.93% for PID, 3.23% for SAC and 4.74% for PP. LQR varied least by this measure. That does not give it a higher startup success rate. The complete sensitivity sheet includes every controller, baseline, changed value, outcome and voltage.')
fig(9)
h('Evidence and scope')
p('All main tables use one initial run per scenario. The workbook also records the repeated runs and full-window indices for failures. Each MAT retains the SimulationOutput and original clocks. The CSVs use the 5 ms chart grid, the last sample at duplicate timestamps and held values for other clocks. Wrapped angles are used for error and discontinuities are broken for plotting. Initial motion also uses the unwrapped physical joint. For the negative arm start the native peak exceeds the synchronized peak by 0.00244&deg;. The sensitivity table reports the native peak.')
p('Simulation evidence covers Section 4.7 except the comparison to experiments. No hardware measurements were supplied. Unmodeled delay, current limits, sensor noise, parameter combinations and hardware safety margins remain untested. The saved version 1.32 retains SAC selection and defaults both Steps to zero. See the README for exact run instructions.')
p('<a href="../Tables/Sensitivity_Results.csv">Detailed sensitivity</a> &nbsp; <a href="../Tables/Repeatability_Results.csv">All repeat metrics</a> &nbsp; <a href="../Evidence/Verification/checks.csv">Sample checks</a> &nbsp; <a href="../Evidence/Parameter_Snapshots/signals.csv">Signal map</a>')
add('</html>')
(out/'Benchmarking_Report.html').write_text(''.join(parts),encoding='utf-8')

