import sys, numpy as np, pandas as pd
from scipy import signal
for f in sys.argv[1:]:
    d=pd.read_csv(f); d=d[d.throttle>=0.2]; fs=1/np.median(np.diff(d.time_s.values)); out=[]
    for ch in range(1,5):
        u=d[f'motor_ch{ch}'].values.astype(float); r=d[f'erpm_ch{ch}'].values.astype(float)
        ok=r>0; u=u[ok]; r=r[ok]
        fq,Pur=signal.csd(u,r,fs=fs,nperseg=1024); _,Puu=signal.welch(u,fs=fs,nperseg=1024); _,C=signal.coherence(u,r,fs=fs,nperseg=1024)
        H=Pur/Puu; H0=abs(H[(fq>0.5)&(fq<2)]).mean()
        m=(fq>1)&(fq<40)&(C>0.7)
        g=abs(H[m])/H0; ph=np.degrees(np.angle(H[m]))
        fc=fq[m][np.argmax(g<0.707)] if np.any(g<0.707) else np.nan
        f45=fq[m][np.argmax(ph<-45)] if np.any(ph<-45) else np.nan
        # pure-delay estimate from phase slope 2-10 Hz
        mm=m&(fq>2)&(fq<10); slope=np.polyfit(fq[mm],np.unwrap(np.angle(H[mm])),1)[0]
        out.append(f"M{ch}: -3dB {fc:.1f} Hz, fase -45° @ {f45:.1f} Hz (tau ~{1e3/(2*np.pi*f45):.0f} ms), retardo equiv 2-10 Hz {-slope/(2*np.pi)*1e3:.0f} ms")
    print(f, *out, sep='\n  ')
