import pandas as pd, numpy as np, json
from scipy import signal
G={'antes':['ff_BB001','ff_BB002','ff_BB003','d1_BB001'],
   'problema':['vuelo_dic03_BB002','vuelo_dic03_BB003','vuelo_dic03_BB005','m1_arreglado_BB002','m1_arreglado_BB003'],
   'ahora':['rp_BB001','rp_BB002','rp_BB003']}
def band(x,a,b):
    fq,P=signal.welch(x,fs=1000,nperseg=1024); m=(fq>=a)&(fq<b); return np.sqrt(np.trapezoid(P[m],fq[m]))
def lag(t,a):
    x=t-t.mean(); y=a-a.mean(); best=(0,-1e9)
    for L in range(0,300,2):
        r=np.dot(x[:len(x)-L],y[L:])/len(x[L:])
        if r>best[1]: best=(L,r)
    return best[0]
rows=[]
for g,L in G.items():
    for n in L:
        d=pd.read_csv(n+'.csv'); f=d[d.throttle>=0.2]
        if len(f)<3000: continue
        r={'grupo':g,'log':n,'s':len(f)/1000,'thr':f.throttle.median()*100}
        # M1 rpm per command vs others, 350-650
        k=[]
        for c in (1,2,3,4):
            m=(f[f'motor_ch{c}']>=350)&(f[f'motor_ch{c}']<650)&(f[f'erpm_ch{c}']>0)
            k.append((f[f'erpm_ch{c}'][m]/7/(f[f'motor_ch{c}'][m]-20)).median())
        r['m1_rpm']=100*(k[3]/np.mean(k[:3])-1)
        cm=[f[f'motor_ch{c}'].mean() for c in (1,2,3,4)]
        r['m1_cmd']=100*(cm[3]/np.mean(cm[:3])-1)
        for ax in ('roll','pitch','yaw'): r['I_'+ax]=f['i_'+ax].mean()
        r['stick_roll']=30*np.median(np.clip(f.stick_roll,-1,1)); r['stick_pitch']=30*np.median(np.clip(f.stick_pitch,-1,1)); r['stick_yaw']=f.stick_yaw.mean()
        r['ruido_filt']=np.mean([band(f['gyro_'+a].values,30,500) for a in ('roll','pitch')])
        r['ruido_crudo']=np.mean([band(f['gyro_raw_'+a].values,30,500) for a in ('roll','pitch')])
        r['D_rms']=np.mean([f.d_roll.std(),f.d_pitch.std()])
        r['ang_lag']=np.mean([lag(30*np.clip(f['stick_'+a].values,-1,1),f['angle_'+a].values) for a in ('roll','pitch')])
        r['ang_err']=np.mean([np.sqrt(np.mean((30*np.clip(f['stick_'+a],-1,1)-f['angle_'+a])**2)) for a in ('roll','pitch')])
        r['rotor']=np.mean([(f[f'erpm_ch{c}']/420).median() for c in (1,2,3,4)])
        r['jitter']=np.mean([f[f'motor_ch{c}'].diff().abs().mean() for c in (1,2,3,4)])
        rows.append(r)
R=pd.DataFrame(rows)
pd.set_option('display.width',260)
print(R.round(1).to_string(index=False))
print(R.groupby('grupo',sort=False).mean(numeric_only=True).round(1).T.to_string())
R.to_csv('cmp3.csv',index=False)
