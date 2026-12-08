import numpy as np, pandas as pd, matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
from scipy import signal
OUT='/home/hernan/FC-DRON-P3/tools/blackbox/analisis_faseA_d1/lazo_rate_vs_D.png'
logs=[('vl_BB002.csv','D 0.5 (vuelo libre BB002)','#bbb'),('f4_BB008.csv','D 0.8 (fase 4 BB008)','#888'),
      ('ff_BB003.csv','D 0.8 + FF (BB003)','#e67e22'),('d1_BB001.csv','D 1.0 + FF (BB001)','#2471a3')]
fig,axs=plt.subplots(1,3,figsize=(16,4.8))
for f,lab,c in logs:
    d=pd.read_csv(f); d=d[d.throttle>=0.2]; fs=1000
    for i,ax in enumerate(['roll','pitch']):
        z=d['stick_'+ax].values; x=d['setpoint_'+ax].values; y=d['gyro_'+ax].values
        fq,Pzy=signal.csd(z,y,fs=fs,nperseg=2048); _,Pzx=signal.csd(z,x,fs=fs,nperseg=2048); _,C=signal.coherence(z,x,fs=fs,nperseg=2048)
        H=Pzy/Pzx; m=(fq>0.5)&(fq<15)&(C>0.5)
        axs[i].plot(fq[m],abs(H[m]),'.-',color=c,label=lab)
d=pd.read_csv('d1_BB001.csv'); d=d[d.throttle>=0.2]
for ch in range(1,5):
    u=d[f'motor_ch{ch}'].values.astype(float); r=d[f'erpm_ch{ch}'].values.astype(float)
    fq,Pur=signal.csd(u,r,fs=1000,nperseg=1024); _,Puu=signal.welch(u,fs=1000,nperseg=1024); _,C=signal.coherence(u,r,fs=1000,nperseg=1024)
    H=Pur/Puu; H0=abs(H[(fq>0.5)&(fq<2)]).mean(); m=(fq>0.5)&(fq<40)&(C>0.7)
    axs[2].plot(fq[m],abs(H[m])/H0,'.-',label=f'M{ch}')
ff=np.linspace(0.5,40,200); axs[2].plot(ff,1/np.sqrt(1+(2*np.pi*ff*0.037)**2),'k--',label='1er orden tau 37 ms')
for i,t in enumerate(['Roll: lazo de rate (setpoint -> gyro)','Pitch: lazo de rate (setpoint -> gyro)']):
    axs[i].axhline(1,ls='--',c='k',lw=.8); axs[i].set_title(t); axs[i].set_xlabel('Hz'); axs[i].grid(alpha=.3); axs[i].legend(fontsize=8)
axs[2].axhline(0.707,ls=':',c='k',lw=.8); axs[2].set_title('Motor: comando DShot -> RPM (D 1.0)'); axs[2].set_xlabel('Hz'); axs[2].set_xscale('log'); axs[2].grid(alpha=.3); axs[2].legend(fontsize=8)
fig.tight_layout(); fig.savefig(OUT,dpi=110); print(OUT)
