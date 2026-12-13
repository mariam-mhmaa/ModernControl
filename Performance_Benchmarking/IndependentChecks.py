from pathlib import Path
from zipfile import ZipFile
import numpy as np, pandas as pd, hashlib,json,xml.etree.ElementTree as ET
root=Path.cwd(); res=root/'Evidence/Verification'
old=next((root/'Backup_20261213_1630').glob('*.slx'))
new=root.parent/'FinalHardwareAndSimulation (2)'/'Hybrid_Stateflow'/old.name
def sha(f):return hashlib.sha256(f.read_bytes()).hexdigest().upper()
def settings(f):
 result=[]
 with ZipFile(f) as z:
  for n in sorted(z.namelist()):
   if not n.startswith(('simulink/systems/','simulink/stateflow/','simulink/blockdiagram.xml')) or not n.endswith('.xml'):continue
   e=ET.fromstring(z.read(n))
   for el in e.iter('P'):
    key=el.get('Name','')
    if key in ['Src','Dst','labelString','executionOrder','GotoTag','Value','Gain','Inputs','After','Time','SampleTime','script','Unit','Mass','MomentsOfInertia','PositionTargetValue','DampingCoefficient','UpperLimit','LowerLimit','InitFcn','PostLoadFcn','CloseFcn']:result.append((n,key,el.text))
 return result
a,b=settings(old),settings(new)
changes=[(x,y) for x,y in zip(a,b) if x!=y]
assert len(a)==len(b) and len(changes)==2 and all(x[1:] == ('After','0.001') and y[1:]==('After','0') for x,y in changes),changes
assert sha(old.with_name('SwingUpParameters.m'))==sha(new.with_name('SwingUpParameters.m'))
print(len(a),'settings and connections, only changes',changes,sha(old),sha(new))
R=pd.read_csv('Tables/All_Runs.csv').set_index('Run')
V=pd.read_csv(res/'checks.csv')
assert (V.Samples==6001).all() and (V.MaxPreHandoverDifference==0).all() and (V.PWMCountDifference==0).all()
assert V.MaxRepeatDifference.dropna().eq(0).sum()==8 and (V.MaxDifferenceFromNominalStart.tail(40)>0).all()
def eq(x,y):np.testing.assert_allclose(x,y,atol=1e-9,rtol=1e-9)
count=0
for f in Path('Results').glob('*/*.csv'):
 t=pd.read_csv(f);row=R.loc[f.stem];count+=1
 eq(t.t,np.arange(6001)*.005)
 eq(t.disturbance,row.Torque_Nm*((t.t>=10)&(t.t<10.1)))
 eq(t.pend_deg,np.rad2deg(t.wrappedAngle));eq((t.pend_deg-np.rad2deg(t.theta1)+180)%360-180,0)
 eq(t.vApplied,12*t.pwm/255)
 eq(t.armRisk,((t.theta0*t.omega0>0)&(np.abs(t.theta0)+t.omega0**2/120>=np.pi/2)).astype(int))
 z=t[(t.t>=10)&(t.t<=20)]
 err=z.wrappedAngle.to_numpy()
 def quad(y):return .005*(np.sum(y)-.5*(y[0]+y[-1]))
 eq([row.IAE_rad_s,row.ISE_rad2_s,row.ITAE_rad_s2,row.RMS_V],[quad(abs(err)),quad(err**2),quad(abs(err)*(z.t.to_numpy()-10)),np.sqrt(quad(z.vApplied.to_numpy()**2)/10)])
 eq(row.ArmPeak_deg,abs(t.joint_deg).max());assert row.MaxJoint_deg>=row.ArmPeak_deg-1e-9
 if row.Passed:
  ii=z[(z.t>=10.1)&((z.pend_deg.abs()>1.000000001)|(z.activeState!=2))]
  eq(row.Recovery_s,ii.t.max()+.005-10.1 if len(ii) else 0)
  eq(row.PendRMS_deg,np.sqrt((t.pend_deg[t.t>=25]**2).mean()))
 else:
  i=t.index[t.activeState==3][0];assert (t.activeState.iloc[i:]==3).all() and (t.vApplied.iloc[i:]==0).all()
  eq(t.t.iloc[i],row.Trip_s)
  assert np.isnan(row.Recovery_s) and np.isnan(row.PendRMS_deg)
 if f.stem.startswith('C'):
  start=t[(t.t>=10)&(t['mode']==1)].iloc[0]
  assert start.armRisk==1 and start.pendLost==0 and start.safe==1
  eq(start.t,row.Reswing_s)
  if not row.Passed:
   assert (t.saturated[t.t>=10]==0).all() and abs(t.arm_deg.iloc[i])>=90
print(count,'synchronized CSV checks passed, 8 other runs compared in MATLAB.')
assert count==56 and len(list(Path('Results').glob('*/*.mat')))==64
assert R.Passed.sum()==45
print(R.groupby(['Controller','StopCause']).size())
with ZipFile('outputs/Furuta_20261213/Benchmark.xlsx') as z:
 ss=ET.fromstring(z.read('xl/sharedStrings.xml'));strings=[''.join(e.itertext()) for e in ss]
 for idx,tab in enumerate(json.loads((res/'bookdata.json').read_text()),2):
  e=ET.fromstring(z.read(f'xl/worksheets/sheet{idx}.xml'));cells={c.get('r'):c for c in e.findall('.//{*}c')}
  def col(j):return (col((j-1)//26) if j>26 else '')+chr(65+(j-1)%26)
  for r,rec in enumerate(tab[4],7):
   for j,x in enumerate(rec,2):
    cell=cells[col(j)+str(r)];v=cell.findtext('{*}v')
    if cell.get('t')=='s':v=strings[int(v)]
    if x is None:assert v=='n.a.'
    elif isinstance(x,str):assert x==v
    else:eq(float(v),x)
 print('All Excel data tabs reconciled cell by cell.')

