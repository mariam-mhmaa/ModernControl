from pathlib import Path
import pandas as pd,json
tabs=[]
for name,file,title,note in [
("Swing","SwingUp_Performance","Initial swing and capture","Nominal, 1 s to first capture. Joint peak uses the physical arm. Other capture states use encoder estimates."),
("Balance","Stabilization_Performance","Post-capture stabilization","Nominal, capture to 10 s. Residual errors use 25 to 30 s. Time to opposite peak is relative to capture."),
("Pulse","Disturbance_Performance","Direct disturbance rejection","0.001 N m, 10 to 20 s. Recovery starts at 10.1 s. Residual errors use 25 to 30 s."),
("Effort","Control_Effort","Motor voltage and clipping","Clip records actual limiter excess. Rail records full PWM. Swing cap records 8 V requests."),
("Strong","Strong_Disturbance_Results","Strong pulses and automatic recovery","Events from 10 to 30 s. Recovery uses 10.1 to 20 s. Negative arm margins include travel after cutoff."),
("Repeats","Repeatability_Results","Two independent runs per controller and scenario","Capture metrics end at 10 s. Pulse metrics use 10 to 20 s. Residual RMS uses 25 to 30 s. SD uses n minus one."),
("Sensitivity","Sensitivity_Results","Plant and initial-condition sensitivity","Pulse at 10 s. Change columns compare to the corresponding B1 baseline. Unavailable means no stable handover before the pulse."),
("Failures","Failed_Windows","Unsuccessful runs","Error integrals include 10 to 20 s even when the drive was off. Exclude these rows from successful controller comparisons."),
("Runs","All_Runs","All 64 benchmark runs","30 s each. Peak, disturbance RMS and integrals use 10 to 20 s. Angles use degrees unless radians are specified."),
("Windows","All_Effort","Control effort by interval","Each row covers the listed time interval. After shutdown the zero output reduces RMS values."),
("Captures","All_Captures","First capture in runs with a handover","Initial capture to 10 s. A later loss of balance in this window can make correction metrics unavailable.")]:
 d=pd.read_csv("Tables/"+file+".csv")
 tabs.append([name,title,note,list(d),json.loads(d.to_json(orient="values",double_precision=15))])
Path("Evidence/Verification/bookdata.json").write_text(json.dumps(tabs))

