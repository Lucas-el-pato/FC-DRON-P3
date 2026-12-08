# Rate loop setpoint->gyro estimated with the stick as instrument (removes the
# closed-loop bias of ANGLE mode: setpoint also reacts to disturbances).
import sys, numpy as np, pandas as pd
from scipy import signal
for f in sys.argv[1:]:
    d=pd.read_csv(f); d=d[d.throttle>=0.2]; fs=1/np.median(np.diff(d.time_s.values)); out=[f]
    for ax in ['roll','pitch']:
        z=d['stick_'+ax].values; x=d['setpoint_'+ax].values; y=d['gyro_'+ax].values
        fq,Pzy=signal.csd(z,y,fs=fs,nperseg=2048); _,Pzx=signal.csd(z,x,fs=fs,nperseg=2048)
        _,C=signal.coherence(z,x,fs=fs,nperseg=2048)
        H=Pzy/Pzx; m=(fq>0.5)&(fq<15)&(C>0.5)
        if not m.any(): out.append(ax+': sin coherencia'); continue
        k=np.argmax(abs(H[m]))
        s=" ".join(f"{fq[i]:.1f}:{abs(H[i]):.2f}/{np.degrees(np.angle(H[i])):.0f}" for i in np.where(m)[0][::2])
        out.append(f"{ax}: pico {abs(H[m])[k]:.2f} @ {fq[m][k]:.1f} Hz (coh>0.5 hasta {fq[m].max():.1f} Hz)\n      {s}")
    print(*out,sep='\n  ')
