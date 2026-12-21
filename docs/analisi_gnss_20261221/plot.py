"""Grafici delle prove del 21/12/2026. Solo scostamenti relativi: nessuna coordinata."""
import csv, json, math, statistics as st, collections, sys, io
from pathlib import Path
import numpy as np, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.colors import LinearSegmentedColormap

ROOT = Path.home() / "data/gnss"; OUT = Path(__file__).resolve().parent      # sessioni fuori da git, grafici qui
GROUND, QUICK, FULL = "20261221_160538_P1", "20261221_162306_P2", "20261221_162728_P2"
BLUE, ORANGE, AQUA, INK, MUTED, GRID = "#257de0", "#f47230", "#00b894", "#191919", "#666666", "#e6e6e6"
plt.rcParams.update({"font.size": 10, "text.color": INK, "axes.labelcolor": MUTED, "xtick.color": MUTED, "ytick.color": MUTED,
    "axes.edgecolor": "#cccccc", "axes.grid": True, "axes.axisbelow": True, "grid.color": GRID, "grid.linewidth": .8, "axes.spines.top": False,
    "axes.spines.right": False, "legend.frameon": False, "axes.titlesize": 11, "axes.titleweight": "bold",
    "axes.titlelocation": "left", "savefig.dpi": 160, "figure.facecolor": "white"})

def load(s):
    rows = list(csv.DictReader(open(ROOT / s / "pos.csv")))
    ev = [json.loads(l) for l in open(ROOT / s / "events.jsonl")]
    t = np.array([float(r["t_unix"]) for r in rows])
    col = lambda k: np.array([float(r[k] or "nan") for r in rows])
    d = dict(t=t, lat=col("lat"), lon=col("lon"), h=col("h_ell_m"), hacc=col("hacc_m"), carr=col("carr_soln"),
             nsv=col("num_sv"), ok=np.array([r["fix_ok"] in ("1", "True", "true") for r in rows]), ev=ev)
    return d
def at(d, name, phase=None, index=None):
    return next(e["t"] for e in d["ev"] if e["event"] == name and (phase is None or e.get("phase") == phase)
                and (index is None or e.get("index") == index))
g, q, f = load(GROUND), load(QUICK), load(FULL)

def s2_fixed(d):
    a, b = at(d, "phase_start", "S2"), at(d, "phase_end", "S2")
    return (d["t"] >= a) & (d["t"] <= b) & (d["carr"] == 2)
m = s2_fixed(f)
REF = (f["lat"][m].mean(), f["lon"][m].mean(), f["h"][m].mean())
K = 111320.0; C = math.cos(math.radians(REF[0]))
def enu(d): return (d["lon"] - REF[1]) * K * C, (d["lat"] - REF[0]) * K, d["h"] - REF[2]
E, N, U = enu(f); herr = np.hypot(E, N)
t0 = at(f, "phase_start", "S2")

# 1 -- tutta la prova completa
fig, (ax, ax2) = plt.subplots(2, 1, figsize=(11, 6), sharex=True, gridspec_kw={"height_ratios": [3, 1]})
x = (f["t"] - t0) / 60
for val, name, color in ((2, "RTK fixed", BLUE), (1, "RTK float", ORANGE), (0, "senza RTK", AQUA)):
    s = (f["carr"] == val) & f["ok"] & (x >= 0)
    ax.scatter(x[s], np.maximum(herr[s], 5e-4), s=5, color=color, label=name, linewidths=0, zorder=3)
s = (x >= 0) & f["ok"]
ax.plot(x[s], f["hacc"][s], color=INK, lw=1, label="precisione dichiarata (hAcc)", zorder=2)
ax.set_yscale("log"); ax.set_ylabel("errore orizzontale [m]")
ax.set_yticks([.001, .01, .1, 1, 10], ["1 mm", "1 cm", "10 cm", "1 m", "10 m"])
marks = [(t0, "S2  fermo"), (at(f, "restart_start", "S3", 1), "S3  10 riavvii"), (at(f, "phase_start", "S4"), "S4  senza correzioni")]
for tm, lab in marks:
    for a in (ax, ax2): a.axvline((tm - t0) / 60, color=MUTED, lw=.8, ls=":")
    ax.annotate(lab, ((tm - t0) / 60, 1.01), xycoords=("data", "axes fraction"), color=MUTED, fontsize=9, va="bottom")
ax.set_ylim(3e-4, 800); ax.legend(ncol=4, loc="upper left", markerscale=2.5)
ax.set_title("P2, prova completa: centimetri da fermo, metri solo dopo un riavvio o senza correzioni", pad=22)
ax2.plot(x[s], f["nsv"][s], color=BLUE, lw=1.5); ax2.set_ylabel("satelliti usati"); ax2.set_ylim(0, 36)
ax2.set_xlabel("minuti dall'inizio di S2  (errore rispetto alla media in fixed di S2)")
fig.tight_layout(); fig.savefig(OUT / "1_prova_completa.png"); plt.close(fig)

# 2 -- riavvii: tetto contro terra
fig, ax = plt.subplots(figsize=(10, 5))
for d, color, name, n in ((g, ORANGE, "P1, a terra (3 riavvii, mai fixed)", 3), (f, BLUE, "P2, sul tetto (10 riavvii, sempre fixed)", 10)):
    for i in range(1, n + 1):
        a, b = at(d, "restart_start", "S3", i), at(d, "restart_end", "S3", i)
        s = (d["t"] >= a) & (d["t"] <= b) & d["ok"]
        ax.plot(d["t"][s] - a, d["hacc"][s], color=color, lw=1.4, alpha=.75, label=name if i == 1 else None)
ax.set_yscale("log"); ax.set_xlim(0, 60)
ax.set_yticks([.01, .1, 1, 10], ["1 cm", "10 cm", "1 m", "10 m"])
ax.set_xlabel("secondi dal riavvio (hot start)"); ax.set_ylabel("precisione dichiarata (hAcc)")
ax.set_title("Dopo un riavvio: sul tetto 1,4 cm in pochi secondi, a terra decimetri per un minuto")
ax.legend(loc="upper right")
fig.tight_layout(); fig.savefig(OUT / "2_riavvii_tetto_terra.png"); plt.close(fig)

# 3 -- dispersione in fixed e accordo tra riavvii / sessioni
fig, (a1, a2) = plt.subplots(1, 2, figsize=(11, 5.4), sharex=True, sharey=True)
cm = LinearSegmentedColormap.from_list("b", ["#84b9f3", "#257de0", "#0e3d7e"])
m = s2_fixed(f)
sc = a1.scatter(E[m] * 100, N[m] * 100, c=(f["t"][m] - t0) / 60, cmap=cm, s=7, linewidths=0)
r95 = np.percentile(herr[m], 95) * 100
a1.add_patch(plt.Circle((0, 0), r95, fill=False, color=INK, lw=1.2))
a1.annotate(f"95 % entro {r95:.1f} cm", (0, r95), ha="center", va="bottom", fontsize=9, bbox=dict(fc="white", ec="none", pad=1.5))
a1.annotate("primo minuto", (-1.5, -1.45), ha="center", va="top", fontsize=9, color=MUTED)
a1.set_title("12 minuti da fermo"); a1.set_xlabel("est [cm]"); a1.set_ylabel("nord [cm]")
cb = fig.colorbar(sc, ax=a1, fraction=.046, pad=.03); cb.set_label("minuti", color=MUTED); cb.outline.set_visible(False)
pts = []
for i in range(1, 11):
    a, b = at(f, "record_start", "S3", i), at(f, "record_end", "S3", i)
    s = (f["t"] >= a) & (f["t"] <= b) & (f["carr"] == 2)
    pts.append((E[s].mean() * 100, N[s].mean() * 100))
a2.scatter(*zip(*pts), s=60, color=ORANGE, edgecolors="white", linewidths=1.5, label="media dopo ogni riavvio")
Eq, Nq, _ = enu(q); mq = s2_fixed(q)
a2.scatter(Eq[mq].mean() * 100, Nq[mq].mean() * 100, s=110, marker="D", color=AQUA, edgecolors="white", linewidths=1.5, label="sessione rapida (5 min prima)")
a2.scatter(0, 0, s=130, marker="P", color=BLUE, edgecolors="white", linewidths=1.5, label="media dei 12 minuti")
a2.set_title("Riavvii e altra sessione: tutto entro 7 mm"); a2.set_xlabel("est [cm]"); a2.legend(loc="upper left", fontsize=9)
for a in (a1, a2): a.set_aspect("equal"); a.set_xlim(-2.5, 1.5); a.set_ylim(-2, 2)
fig.tight_layout(); fig.savefig(OUT / "3_dispersione_fixed.png"); plt.close(fig)

# 4 -- S4: senza correzioni
off, on = at(f, "ntrip_off"), at(f, "ntrip_on")
s = (f["t"] >= off - 10) & (f["t"] <= off + 75) & f["ok"]
x = f["t"][s] - off
fig, ax = plt.subplots(figsize=(10, 4.8))
ax.axvspan(0, on - off, color="#f2f2f2", zorder=0)
ax.annotate("correzioni spente (60 s)", ((on - off) / 2, .97), xycoords=("data", "axes fraction"), ha="center", va="top", color=MUTED)
ax.plot(x, np.maximum(herr[s], 5e-4) * 100, color=BLUE, lw=1.8, label="errore orizzontale")
ax.plot(x, f["hacc"][s] * 100, color=ORANGE, lw=1.8, label="precisione dichiarata (hAcc)")
ax.set_yscale("log"); ax.set_yticks([.1, 1, 10, 100], ["1 mm", "1 cm", "10 cm", "1 m"])
ax.set_xlabel("secondi dallo spegnimento delle correzioni")
ax.set_title("Senza correzioni il fixed regge 59 s, poi salta a circa 1 m e torna in 3 s")
ax.legend(loc="upper left")
fig.tight_layout(); fig.savefig(OUT / "4_senza_correzioni.png"); plt.close(fig)

# 5 -- segnale: C/N0 mediano per segnale (valori calcolati da segnali.py sui NAV-SIG)
sig = [("GPS L1 C/A", 26, 42), ("GPS L2 CL", 29, 30), ("GLONASS L1", 23, 36), ("GLONASS L2", 28, 34), ("Galileo E1", 26, 39),
       ("Galileo E5b", 14, 32), ("BeiDou B1I", 26, 41), ("BeiDou B2I", 17, 29)]
fig, ax = plt.subplots(figsize=(9, 5))
for i, (name, a, b) in enumerate(sig):
    ax.plot([a, b], [i, i], color="#cccccc", lw=2, zorder=1)
    ax.annotate(f"+{b - a}", (b + .8, i), va="center", fontsize=9, color=MUTED)
ax.scatter([x[1] for x in sig], range(len(sig)), s=80, color=ORANGE, edgecolors="white", linewidths=1.5, label="P1, a terra", zorder=3)
ax.scatter([x[2] for x in sig], range(len(sig)), s=80, color=BLUE, edgecolors="white", linewidths=1.5, label="P2, sul tetto", zorder=3)
ax.set_yticks(range(len(sig)), [x[0] for x in sig]); ax.invert_yaxis(); ax.set_xlim(10, 46); ax.grid(axis="y", visible=False)
ax.set_xlabel("C/N0 mediano [dB-Hz]"); ax.legend(loc="lower left")
ax.set_title("Sul tetto il segnale sale di 6-18 dB, tranne GPS L2")
fig.tight_layout(); fig.savefig(OUT / "5_segnale_terra_tetto.png"); plt.close(fig)
print("ok")
