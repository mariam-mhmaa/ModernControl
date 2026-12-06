"""Independent RK4 test from the supplied reduced model; not a MATLAB or hardware test."""
from pathlib import Path
import csv, math, re
import numpy as np
ROOT=Path(__file__).resolve().parent
m=.015; L=.05644; l=.0464; I=.00006924+m*L**2
J=.000011718+m*l*l; b=m*L*l; k=m*9.81*l; B=.0011089; R=5.1; Kt=.013802; Ke=.00767; dt=.005
text=(ROOT/'source_parameters.m').read_text()
def matrix(name):
    a=re.search(r'\b'+name+r'\s*=\s*(?:single\()?\[([\s\S]*?)\]',text).group(1)
    return np.array([[float(x) for x in row.split()] for row in a.replace('...','').split(';')],dtype=float)
W1=matrix('SAC_W1').astype(np.float32); W2=matrix('SAC_W2').astype(np.float32); b1=matrix('SAC_b1').astype(np.float32).reshape(-1); bias=matrix('SACArmBias').reshape(-1)
K={'PID':np.array([-10.798745316604371,-1.503688914235227,-71.377433900530917,-2.7185403142302071]),'PolePlacement':np.array([-.40030781,-.66100879,-18.28896360,-1.29089811]),'LQR':np.array([-1.0327955589886397,-1.9847312405514184,-64.922414739701949,-5.9219345958873379])}
def f(x,v):
    q,w,t,z=x; c=math.cos(t); s=math.sin(t); f0=Kt/R*(v-Ke*w)-B*w+b*s*z*z; f1=k*s; den=I*J-b*b*c*c
    return np.array([w,(J*f0-b*c*f1)/den,z,(I*f1-b*c*f0)/den])
def run(name, stop=None, estop=None):
    x=np.array([0.,0.,math.pi,0.]); mode=0; state=0; integ=0.; prev=0.; cap=None; start_swing=None; log=[]
    sel={'PID':2,'PolePlacement':3,'LQR':4,'SAC':5}[name]
    for i in range(4001):
        time=i*dt; q,w,t,z=x; t=(t+math.pi)%(2*math.pi)-math.pi
        safe=np.all(np.isfinite(x)) and abs(q)<math.pi/2 and abs(w)<35 and abs(z)<65 and not (estop is not None and time>=estop)
        stopped=stop is not None and time>=stop
        capture=safe and abs(t)<math.radians(10) and abs(z)<2 and abs(q)<math.radians(25) and abs(w)<3
        if not safe or (state==1 and time-start_swing>=15):state=3;mode=0
        elif state!=3:
            if stopped:state=0;mode=0
            elif state==0 and i>=1:state=1;mode=1;start_swing=time
            elif state==1 and capture:state=2;mode=sel;cap=time if cap is None else cap
            elif state==2 and (abs(t)>math.radians(20) or abs(z)>8):state=1;mode=1;start_swing=time
        if mode!=2:integ=0.
        E=.5*J*z*z+k*(1+math.cos(t)); e=1.1*2*k-E; v=0.
        if mode==1:
            a=-2000*e*np.sign(z*math.cos(t))-70*q-15*w
            if abs(z)<.8 and abs(abs(t)-math.pi)<.10 and abs(q)<.15 and abs(w)<4:a=35.
            a=np.clip(a,-140,140); zdd=(k*math.sin(t)-b*math.cos(t)*a)/J
            v=(I*a+b*math.cos(t)*zdd+B*w-b*math.sin(t)*z*z)*R/Kt+Ke*w
        elif mode==sel and state==2:
            xw=np.array([q,w,t,z])
            if name=='SAC':
                obs=np.array([q/(math.pi/6),w/5,t/(math.pi/9),z/5,prev/12])+bias
                v=12*math.tanh(float((W2@np.maximum(W1@obs.astype(np.float32)+b1,0))[0]))
            else:
                v=float(-K[name]@xw)
                if name=='PID':
                    v+=5.6002672151869994*integ
                    integ+=dt*(q+(np.clip(v,-12,12)-v)/(5.6002672151869994*.2))
        v=np.clip(v,-12,12)
        v=float(np.sign(v)*min(255,math.floor(abs(v)*255/12+15+.5))*12/255) if mode else 0.
        prev=v
        log.append([time,q,w,t,z,v,mode,state,E])
        a=f(x,v); c=f(x+dt/2*a,v); d=f(x+dt/2*c,v); h=f(x+dt*d,v); x+=dt/6*(a+2*c+2*d+h)
    a=np.array(log); nominal=stop is None and estop is None
    passed=(cap is not None and a[-1,6]==sel and np.all(np.abs(np.rad2deg(a[a[:,0]>=18,3]))<2) and np.max(np.abs(a[:,5]))<=12 and not np.any(a[:,7]==3)) if nominal else (a[-1,6]==0 and np.all(np.abs(a[a[:,0]>=1.01,5])<1e-9) and a[-1,7]==(3 if estop else 0))
    label=name if nominal else 'EStopDuringSwing' if estop else 'StopDuringSwing'
    np.savetxt(ROOT/('independent_'+label+'.csv'),a,delimiter=',',header='time_s,theta0_rad,omega0_rad_s,theta1_wrapped_rad,omega1_rad_s,voltage_V,mode,state,energy_J',comments='')
    return [label,cap,math.degrees(a[-1,3]),float(np.max(np.abs(np.rad2deg(a[:,1])))),float(np.max(np.abs(a[:,5]))),int(a[-1,6]),bool(passed)]
if __name__=='__main__':
    results=[run(n) for n in K]+[run('SAC'),run('LQR',estop=1),run('LQR',stop=1)]
    with (ROOT/'independent_summary.csv').open('w',newline='') as f:
        w=csv.writer(f);w.writerow(['case','capture_s','final_pendulum_deg','peak_arm_deg','peak_voltage_V','final_mode','pass']);w.writerows(results)
    for row in results:print(row)
