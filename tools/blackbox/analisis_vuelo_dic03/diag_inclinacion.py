"""Diagnostico de la inclinacion hacia un lado (M1 trasero izq. / estimador).

Compara tres grupos de vuelos (solo tramos con throttle >= 20 %):
  antes   : vuelos del 23-nov (fase 4, feedforward, fase A, vuelo libre)
  3-dic   : analisis_vuelo_dic03/logs (dron inclinado, M1 con problema)
  despues : opcional, la carpeta de logs de la prueba con M1 arreglado

Escribe en <carpeta de este script>/hallazgos (o --out):
  01_resumen_m1.png         stick de roll sostenido, I-terms, comando y RPM de M1
  02_estimador_roll.png     angulo pedido vs estimado vs solo-gyro (log mas largo)
  03_m1_comando_vs_rpm.png  eRPM vs comando: M1 contra el promedio de los otros 3
  04_vibracion_1x.png       PSD del gyro crudo (roll+pitch) en hover

Uso (desde tools/blackbox):
  python3 analisis_vuelo_dic03/diag_inclinacion.py
  python3 analisis_vuelo_dic03/diag_inclinacion.py --despues analisis_m1_arreglado/logs \
      --out analisis_m1_arreglado/hallazgos
"""
import argparse
import glob
import os
import subprocess
import sys
import tempfile

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
from scipy.signal import welch

HERE = os.path.dirname(os.path.abspath(__file__))
BB = os.path.dirname(HERE)
ANTES = [
    "fase_vuelo_libre/BB002.BBL",
    "analisis_fase4/BB006.BBL", "analisis_fase4/BB007.BBL", "analisis_fase4/BB008.BBL",
    "analisis_feedforward/BB001.BBL", "analisis_feedforward/BB002.BBL",
    "analisis_feedforward/BB003.BBL",
    "analisis_faseA_d1/BB001.BBL",
]
COLORS = {"23-nov": "#2a78d6", "3-dic": "#eb6834", "despues": "#1baf7a"}
MIN_HOVER = 3000          # muestras (3 s a 1 kHz) con throttle >= 20 %


def decode(path, tmp):
    csv = os.path.join(tmp, path.replace("/", "_") + ".csv")
    subprocess.run([sys.executable, os.path.join(BB, "bbl_decode.py"), path, "--csv", csv],
                   check=True, capture_output=True)
    return pd.read_csv(csv)


def style(ax, title):
    ax.set_title(title, fontsize=10, loc="left", color="#222")
    ax.grid(axis="y", color="#e5e5e5", lw=0.6)
    ax.set_axisbelow(True)
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)


def metrics(d):
    h = d[d.throttle >= 0.20]
    m = np.array([h[f"motor_ch{c}"].mean() for c in range(1, 5)])
    k = np.array([np.polyval(np.polyfit(h[f"motor_ch{c}"], h[f"erpm_ch{c}"], 1), 500)
                  for c in range(1, 5)])
    return {
        "stick": 30 * h.stick_roll.mean(),
        "i_roll": h.i_roll.mean(), "i_pitch": h.i_pitch.mean(), "i_yaw": h.i_yaw.mean(),
        "m1_cmd": 100 * (m[3] / m.mean() - 1),
        "m1_rpm": 100 * (k[3] / k.mean() - 1),
    }


def fig_resumen(df, out):
    panels = [
        ("stick", "Stick de roll sostenido (grados pedidos)"),
        ("i_roll", "I-term roll medio"),
        ("i_pitch", "I-term pitch medio"),
        ("i_yaw", "I-term yaw medio"),
        ("m1_cmd", "M1 (CH4): comando vs promedio [%]"),
        ("m1_rpm", "M1 (CH4): RPM a igual comando vs promedio [%]"),
    ]
    fig, axs = plt.subplots(2, 3, figsize=(15, 7.5), constrained_layout=True)
    x = np.arange(len(df))
    colors = [COLORS[g] for g in df.grupo]
    for ax, (key, title) in zip(axs.flat, panels):
        ax.bar(x, df[key], color=colors, width=0.7, edgecolor="white", linewidth=2)
        ax.axhline(0, color="#888", lw=0.8)
        ax.set_xticks(x)
        ax.set_xticklabels(df.etiqueta, fontsize=8, color="#555")
        style(ax, title)
    grupos = list(dict.fromkeys(df.grupo))
    fig.legend([plt.Rectangle((0, 0), 1, 1, color=COLORS[g]) for g in grupos], grupos,
               loc="upper right", ncol=len(grupos), frameon=False)
    fig.suptitle("Desbalance hacia M1 (trasero izquierdo) por vuelo", x=0.01, ha="left",
                 fontsize=12)
    fig.savefig(out, dpi=120)
    plt.close(fig)


def fig_estimador(reps, out):
    fig, axs = plt.subplots(len(reps), 1, figsize=(13, 3.6 * len(reps)),
                            constrained_layout=True, squeeze=False)
    for ax, (grupo, name, d) in zip(axs[:, 0], reps):
        t = d.time_s.values
        dt = np.diff(t, prepend=t[0])
        gyro_only = d.angle_roll.iloc[0] + np.cumsum(d.gyro_roll.values * dt)
        hov = d.throttle.values >= 0.20
        ax.fill_between(t, -25, 25, where=~hov, color="#f2f2f2", step="mid", lw=0)
        ax.plot(t, 30 * d.stick_roll, color="#888", lw=1.2, label="pedido por el stick")
        ax.plot(t, d.angle_roll, color=COLORS[grupo], lw=2, label="estimado (gyro + accel)")
        ax.plot(t, gyro_only, color="#222", lw=1.2, ls="--", label="solo gyro integrado")
        ax.set_ylim(-25, 25)
        ax.set_ylabel("roll [deg]")
        style(ax, f"{grupo} {name}: roll (gris claro = throttle < 20 %)")
        ax.legend(loc="lower left", frameon=False, fontsize=8, ncol=3)
    axs[-1, 0].set_xlabel("tiempo [s]")
    fig.savefig(out, dpi=120)
    plt.close(fig)


def fig_comando_rpm(groups, out):
    fig, axs = plt.subplots(1, len(groups), figsize=(5 * len(groups), 4.2),
                            constrained_layout=True, sharey=True, squeeze=False)
    for ax, (grupo, ds) in zip(axs[0], groups.items()):
        h = pd.concat([d[d.throttle >= 0.20] for d in ds])
        h = h.iloc[::20]
        otros_cmd = h[["motor_ch1", "motor_ch2", "motor_ch3"]].values.ravel()
        otros_rpm = h[["erpm_ch1", "erpm_ch2", "erpm_ch3"]].values.ravel() / 7 / 60
        ax.scatter(otros_cmd, otros_rpm, s=3, color="#aaa", alpha=0.4, lw=0,
                   label="CH1-CH3 (otros)")
        ax.scatter(h.motor_ch4, h.erpm_ch4 / 7 / 60, s=3, color=COLORS[grupo], alpha=0.5,
                   lw=0, label="CH4 = M1")
        for x, y, c in ((otros_cmd, otros_rpm, "#555"),
                        (h.motor_ch4.values, h.erpm_ch4.values / 7 / 60, COLORS[grupo])):
            p = np.polyfit(x, y, 1)
            xs = np.linspace(250, 900, 10)
            ax.plot(xs, np.polyval(p, xs), color=c, lw=2)
        ax.set_xlim(250, 900)
        ax.set_xlabel("comando DShot")
        style(ax, f"{grupo}: giro del rotor vs comando")
        ax.legend(loc="upper left", frameon=False, fontsize=8, markerscale=4)
    axs[0, 0].set_ylabel("rotor [Hz]")
    fig.savefig(out, dpi=120)
    plt.close(fig)


def fig_vibracion(reps, out):
    fig, ax = plt.subplots(figsize=(11, 4.5), constrained_layout=True)
    for grupo, name, d in reps:
        h = d[d.throttle >= 0.20]
        f, p1 = welch(h.gyro_raw_roll.values, 1000, nperseg=2048)
        _, p2 = welch(h.gyro_raw_pitch.values, 1000, nperseg=2048)
        ax.semilogy(f, p1 + p2, color=COLORS[grupo], lw=1.5, label=f"{grupo} {name}")
    ax.set_xlim(20, 500)
    ax.set_xlabel("Hz")
    ax.set_ylabel("PSD gyro crudo roll+pitch [dps^2/Hz]")
    style(ax, "Vibracion en hover (el pico ~140-160 Hz es 1x rotor: helice/motor desbalanceado)")
    ax.legend(frameon=False, fontsize=8)
    fig.savefig(out, dpi=120)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--despues", help="carpeta con los BBnnn.BBL de la prueba nueva")
    ap.add_argument("--out", default=os.path.join(HERE, "hallazgos"))
    args = ap.parse_args()

    sets = {"23-nov": [os.path.join(BB, f) for f in ANTES],
            "3-dic": sorted(glob.glob(os.path.join(HERE, "logs", "BB*.BBL")))}
    if args.despues:
        sets["despues"] = sorted(glob.glob(os.path.join(os.path.abspath(args.despues), "BB*.BBL")))
    os.makedirs(args.out, exist_ok=True)

    rows, groups, reps = [], {}, []
    with tempfile.TemporaryDirectory() as tmp:
        for grupo, files in sets.items():
            best = None
            for f in files:
                try:
                    d = decode(f, tmp)
                except subprocess.CalledProcessError:
                    print("no se pudo decodificar", f)
                    continue
                n = int((d.throttle >= 0.20).sum())
                if n < MIN_HOVER:
                    continue
                name = os.path.basename(f)[:5]
                carpeta = os.path.basename(os.path.dirname(f))
                if carpeta == "logs":
                    carpeta = os.path.basename(os.path.dirname(os.path.dirname(f)))
                r = metrics(d)
                r.update(grupo=grupo, log=f"{carpeta}/{name}",
                         etiqueta=carpeta.replace("analisis_", "")[:6] + "\n" + name[2:])
                rows.append(r)
                groups.setdefault(grupo, []).append(d)
                if best is None or n > best[0]:
                    best = (n, name, d)
            if best:
                reps.append((grupo, best[1], best[2]))
    df = pd.DataFrame(rows)
    print(df.drop(columns="etiqueta").round(1).to_string())

    fig_resumen(df, os.path.join(args.out, "01_resumen_m1.png"))
    fig_estimador([r for r in reps if r[0] != "23-nov"] or reps,
                  os.path.join(args.out, "02_estimador_roll.png"))
    fig_comando_rpm(groups, os.path.join(args.out, "03_m1_comando_vs_rpm.png"))
    fig_vibracion(reps, os.path.join(args.out, "04_vibracion_1x.png"))
    print("->", args.out)


if __name__ == "__main__":
    main()
