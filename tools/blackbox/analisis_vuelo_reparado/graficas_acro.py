"""Graficas de seguimiento, PID, retardo y ruido para los vuelos tras la reparacion de M1.
Uso: python3 graficas_acro.py <dir_con_rp_BB00x.csv> <dir_salida>
"""
import sys, os
import numpy as np, pandas as pd
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from scipy import signal

src, out = sys.argv[1], sys.argv[2]
LOGS = ["BB001", "BB002", "BB003"]
FS = 1000.0
POLES = 14
AX = ["roll", "pitch", "yaw"]
COL = {"roll": "#1f5fd6", "pitch": "#d62728", "yaw": "#1a9a4a"}
data = {k: pd.read_csv(os.path.join(src, f"rp_{k}.csv")) for k in LOGS}

def xcorr_delay(sp, gy, maxlag=120):
    sp = sp - sp.mean(); gy = gy - gy.mean()
    lags = np.arange(0, maxlag + 1)
    c = [np.dot(sp[:len(sp) - l], gy[l:]) for l in lags]
    return lags[int(np.argmax(c))]

def flying(d):
    return (d.throttle > 0.18).values

# ------------------------------------------------------------ 1. Zoom seguimiento + PID
d = data["BB001"]
wins = [("roll", 13.0, 15.6), ("pitch", 24.2, 25.2), ("roll", 20.6, 22.6)]
fig, axs = plt.subplots(3, len(wins), figsize=(17, 10), sharex="col",
                        gridspec_kw=dict(height_ratios=[2.2, 1.6, 1.2]))
for j, (ax_, t0, t1) in enumerate(wins):
    m = (d.time_s >= t0) & (d.time_s <= t1)
    t = d.time_s[m].values; t = (t - t0) * 1000
    sp, gy = d[f"setpoint_{ax_}"][m].values, d[f"gyro_{ax_}"][m].values
    lag = xcorr_delay(sp, gy)
    a = axs[0, j]
    a.plot(t, sp, "k", lw=1.4, label="setpoint")
    a.plot(t, gy, color=COL[ax_], lw=1.2, label="gyro filtrado")
    a.plot(t + lag, sp, "k--", lw=0.8, alpha=0.5, label=f"setpoint desplazado {lag} ms")
    a.set_title(f"BB001 {ax_}  {t0:.1f}-{t1:.1f} s   retardo = {lag} ms")
    a.set_ylabel("deg/s"); a.legend(fontsize=8, loc="upper right"); a.grid(alpha=.3)
    b = axs[1, j]
    for term, c in [("p", "#1f5fd6"), ("i", "#ff9f1c"), ("d", "#8e44ad"), ("sum", "k")]:
        b.plot(t, d[f"{term}_{ax_}"][m].values, color=c, lw=1.6 if term == "sum" else 1.0,
               label={"p": "P", "i": "I", "d": "D", "sum": "suma"}[term])
    b.set_ylabel("salida PID"); b.legend(fontsize=8, ncol=4, loc="upper right"); b.grid(alpha=.3)
    c_ = axs[2, j]
    for ch, cc in zip(range(1, 5), ["#1f5fd6", "#d62728", "#1a9a4a", "#ff9f1c"]):
        lab = {1: "CH1 M4 del-der", 2: "CH2 M3 tras-der", 3: "CH3 M2 del-izq", 4: "CH4 M1 tras-izq"}[ch]
        c_.plot(t, d[f"motor_ch{ch}"][m].values, color=cc, lw=1.0, label=lab)
    c_.set_ylabel("comando motor"); c_.set_xlabel("ms"); c_.legend(fontsize=7, ncol=2); c_.grid(alpha=.3)
fig.suptitle("Seguimiento del setpoint, terminos PID y motores en maniobras (BB001, vuelo reparado)")
fig.tight_layout(); fig.savefig(os.path.join(out, "acro_seguimiento_pid.png"), dpi=110); plt.close(fig)

# ------------------------------------------------------------ 2. Retardo: xcorr + Bode del lazo de rate
fig, axs = plt.subplots(2, 3, figsize=(17, 8.5))
rows = []
for i, ax_ in enumerate(AX):
    for k in LOGS:
        dd = data[k]; f = flying(dd)
        sp = dd[f"setpoint_{ax_}"].values[f]; gy = dd[f"gyro_{ax_}"].values[f]
        st = dd[f"stick_{ax_}"].values[f]
        lag = xcorr_delay(sp, gy)
        # H = P(stick,gyro)/P(stick,setpoint)  (stick como variable instrumental)
        nps = 1024
        fr, Psg = signal.csd(st, gy, fs=FS, nperseg=nps)
        _, Pss = signal.csd(st, sp, fs=FS, nperseg=nps)
        _, coh = signal.coherence(st, gy, fs=FS, nperseg=nps)
        H = Psg / Pss
        sel = (fr > 0.5) & (fr <= 20)
        ok = sel & (coh > 0.5)
        mag = np.abs(H); ph = np.unwrap(np.angle(H)) * 180 / np.pi
        cc = {"BB001": "#1f5fd6", "BB002": "#d62728", "BB003": "#1a9a4a"}[k]
        axs[0, i].plot(fr[sel], mag[sel], color=cc, lw=0.6, alpha=0.3)
        axs[0, i].plot(fr[ok], mag[ok], "o-", color=cc, ms=3, lw=1.2, label=f"{k} (xcorr {lag} ms)")
        tau = -ph / 360 / np.where(fr > 0, fr, np.nan) * 1000
        axs[1, i].plot(fr[ok], tau[ok], "o-", color=cc, ms=3, lw=1.2, label=k)
        pk = np.argmax(np.where(ok, mag, 0))
        rows.append((ax_, k, lag, fr[pk], mag[pk]))
    a = axs[0, i]
    a.axhline(1, color="k", ls="--", lw=.8); a.set_title(f"{ax_}: |gyro/setpoint| (ideal 1, pico <1.2)")
    a.set_ylim(0, 2.5); a.set_xlim(0, 20); a.grid(alpha=.3); a.legend(fontsize=8)
    b = axs[1, i]
    b.set_title(f"{ax_}: retardo equivalente por fase"); b.set_ylabel("ms"); b.set_xlabel("Hz")
    b.set_xlim(0, 20); b.set_ylim(0, 80); b.grid(alpha=.3); b.legend(fontsize=8)
axs[0, 0].set_ylabel("ganancia")
fig.suptitle("Lazo de rate identificado con el stick (coherencia > 0.5). Pico = sobrepaso; retardo = cuanto llega tarde el gyro")
fig.tight_layout(); fig.savefig(os.path.join(out, "acro_retardo_bode.png"), dpi=110); plt.close(fig)

# ------------------------------------------------------------ 3. Ruido
fig = plt.figure(figsize=(17, 12))
gs = fig.add_gridspec(3, 3, height_ratios=[1, 1, 1.2])
for i, ax_ in enumerate(AX):
    a = fig.add_subplot(gs[0, i])
    for k, ls in zip(LOGS, ["-", "--", ":"]):
        dd = data[k]; f = flying(dd)
        for col, c, lab in [(f"gyro_raw_{ax_}", "#999999", "crudo"), (f"gyro_{ax_}", COL[ax_], "filtrado")]:
            fr, P = signal.welch(dd[col].values[f], fs=FS, nperseg=2048)
            a.semilogy(fr, P, color=c, ls=ls, lw=1, label=f"{k} {lab}")
    dd = data["BB001"]; f = flying(dd)
    rot = np.median(dd[[f"erpm_ch{c}" for c in range(1, 5)]].values[f]) / (POLES / 2) / 60
    for h, al in [(1, .25), (2, .12)]:
        a.axvspan(rot * h * 0.85, rot * h * 1.15, color="orange", alpha=al)
    a.text(rot, a.get_ylim()[1] if False else 1, f" rotor ~{rot:.0f} Hz", fontsize=8, color="darkorange")
    a.set_title(f"PSD gyro {ax_} (naranja: banda del motor 1x / 2x)"); a.set_xlabel("Hz")
    a.set_xlim(0, 500); a.grid(alpha=.3, which="both")
    if i == 0: a.set_ylabel("(deg/s)^2/Hz"); a.legend(fontsize=7, ncol=2)
# Ruido del comando de motor (lo que oyes / calienta motores)
a = fig.add_subplot(gs[1, 0:2])
for k, c in zip(LOGS, ["#1f5fd6", "#d62728", "#1a9a4a"]):
    dd = data[k]; f = flying(dd)
    for ch in range(1, 5):
        fr, P = signal.welch(dd[f"motor_ch{ch}"].values[f] - dd[f"motor_ch{ch}"].values[f].mean(), fs=FS, nperseg=2048)
        a.semilogy(fr, P, color=c, lw=.8, alpha=.7, label=k if ch == 1 else None)
a.set_title("PSD del comando de motor (4 motores). Arriba de ~100 Hz es ruido que el PID manda al motor (calor / sonido aspero)")
a.set_xlabel("Hz"); a.set_xlim(0, 500); a.grid(alpha=.3, which="both"); a.legend(fontsize=8)
# RMS por banda
a = fig.add_subplot(gs[1, 2]); a.axis("off")
txt = ["RMS en vuelo (throttle > 18 %)", ""]
txt.append(f"{'log':6s}{'eje':6s}{'crudo':>8s}{'filt':>7s}{'D':>7s}{'mot>80Hz':>10s}")
for k in LOGS:
    dd = data[k]; f = flying(dd)
    bh, ah = signal.butter(4, 80, "highpass", fs=FS)
    mhf = np.mean([np.std(signal.filtfilt(bh, ah, dd[f"motor_ch{c}"].values[f])) for c in range(1, 5)])
    for ax_ in AX:
        raw = np.std(signal.filtfilt(bh, ah, dd[f"gyro_raw_{ax_}"].values[f]))
        flt = np.std(signal.filtfilt(bh, ah, dd[f"gyro_{ax_}"].values[f]))
        dr = np.std(signal.filtfilt(bh, ah, dd[f"d_{ax_}"].values[f]))
        txt.append(f"{k:6s}{ax_:6s}{raw:8.1f}{flt:7.2f}{dr:7.2f}{(mhf if ax_=='roll' else float('nan')):10.1f}")
    txt.append("")
txt += ["crudo/filt: gyro deg/s >80 Hz", "D: termino D >80 Hz", "mot: comando motor >80 Hz"]
a.text(0, 1, "\n".join(txt), family="monospace", fontsize=9, va="top")
# Espectrograma crudo con linea del rotor
dd = data["BB001"]
for j, (ax_, lbl) in enumerate([("roll", "crudo"), ("roll", "filtrado")]):
    a = fig.add_subplot(gs[2, j * 1 + (0 if j == 0 else 0) + j])
    col = f"gyro_raw_{ax_}" if lbl == "crudo" else f"gyro_{ax_}"
    fr, tt, S = signal.spectrogram(dd[col].values, fs=FS, nperseg=256, noverlap=192)
    a.pcolormesh(tt, fr, 10 * np.log10(S + 1e-6), shading="auto", cmap="magma", vmin=-40, vmax=20)
    rot_t = dd[[f"erpm_ch{c}" for c in range(1, 5)]].mean(axis=1) / (POLES / 2) / 60
    a.plot(dd.time_s, rot_t, color="cyan", lw=.6, alpha=.8, label="rotor 1x (eRPM)")
    a.plot(dd.time_s, 2 * rot_t, color="cyan", lw=.6, ls="--", alpha=.6, label="2x")
    a.plot(dd.time_s, 3 * rot_t, color="lime", lw=.6, ls=":", alpha=.6, label="3x (paso de pala)")
    a.set_ylim(0, 500); a.set_title(f"Espectrograma gyro {ax_} {lbl} (BB001)")
    a.set_xlabel("s"); a.set_ylabel("Hz"); a.legend(fontsize=7, loc="upper left")
a = fig.add_subplot(gs[2, 1])
a.plot(dd.time_s, dd.throttle * 100, "k", lw=.8, label="throttle %")
a2 = a.twinx()
a2.plot(dd.time_s, dd[[f"erpm_ch{c}" for c in range(1, 5)]].mean(axis=1) / (POLES / 2), color="orange", lw=.8)
a2.set_ylabel("RPM mecanicas (prom.)", color="darkorange")
a.set_title("Throttle y RPM (BB001)"); a.set_xlabel("s"); a.set_ylabel("%"); a.grid(alpha=.3)
fig.suptitle("Ruido de motores y gyro - vuelos reparados (BB001-003)")
fig.tight_layout(); fig.savefig(os.path.join(out, "acro_ruido.png"), dpi=110); plt.close(fig)

print("eje log xcorr_ms f_pico_Hz pico")
for r in rows: print(f"{r[0]:5s} {r[1]} {r[2]:4d} {r[3]:5.1f} {r[4]:.2f}")
