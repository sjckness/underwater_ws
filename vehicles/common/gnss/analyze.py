"""Analisi di una sessione statica: precisione (dispersione) e, se dai un punto noto, accuratezza.

  python -m uw gnss analyze logs/20261219_131500
  python -m uw gnss analyze logs/20261219_131500 --filter fixed
  python -m uw gnss analyze logs/20261219_131500 --ref 45.0628123 7.6624456 290.123   # punto noto (h ellissoidica)
  python -m uw gnss analyze logs/... --skip 120        # scarta i primi 120 s (convergenza)

Salva report.png e stats.json nella cartella della sessione.
"""
import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from .geo import llh_to_enu_np
from .stats import Timeline, precision_stats

SOL = {0: ("no RTK", "#e8833a"), 1: ("RTK float", "#3b82f6"), 2: ("RTK fixed", "#10b981")}


def load(path):
    p = Path(path)
    f = p / "pos.csv" if p.is_dir() else p
    d = np.genfromtxt(f, delimiter=",", names=True, dtype=None, encoding="utf-8")
    d = np.atleast_1d(d)
    return f.parent, d


def fmt(m):
    a = abs(m)
    return f"{m * 1000:.1f} mm" if a < 0.01 else f"{m * 100:.2f} cm" if a < 1 else f"{m:.3f} m"


def main(argv=None):
    ap = argparse.ArgumentParser(prog="uw gnss analyze", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("session", help="cartella della sessione (o file pos.csv)")
    ap.add_argument("--filter", default="all", choices=["all", "fix3d", "rtk", "fixed"])
    ap.add_argument("--ref", nargs=3, type=float, metavar=("LAT", "LON", "H_ELL"),
                    help="coordinate vere del punto (accuratezza); senza, si usa la media")
    ap.add_argument("--skip", type=float, default=0, help="secondi iniziali da scartare")
    args = ap.parse_args(argv)

    out, d = load(args.session)
    timeline = Timeline()                                  # the whole session: no filter, no --skip
    # the receiver's own validity flag; logs written before it was saved have none: take every fix
    valid = d["fix_ok"].astype(bool) if "fix_ok" in d.dtype.names else np.ones(len(d), bool)
    for row, fix_ok in zip(d, valid):
        timeline.add(float(row["t_unix"]), bool(fix_ok), int(row["fix_type"]), int(row["carr_soln"]))
    tl = timeline.summary()
    t = d["t_unix"] - d["t_unix"][0]
    carr, fix = d["carr_soln"].astype(int), d["fix_type"].astype(int)
    m = (t >= args.skip) & (fix >= 2) & valid
    m &= {"all": True, "fix3d": fix >= 3, "rtk": carr >= 1, "fixed": carr == 2}[args.filter]
    if m.sum() < 2:
        raise SystemExit("Troppi pochi campioni dopo il filtro.")
    lat, lon, h = d["lat"][m], d["lon"][m], d["h_ell_m"][m]
    t, carr = t[m], carr[m]
    hacc = np.array([float(x) if str(x) not in ("", "nan") else np.nan for x in d["hacc_m"][m]])

    ref = tuple(args.ref) if args.ref else (lat.mean(), lon.mean(), h.mean())
    e, n, u = llh_to_enu_np(lat, lon, h, *ref)
    st = precision_stats(e, n, u)
    r = np.hypot(e, n)

    # precisione = dispersione attorno alla PROPRIA media
    ec, nc, uc = e - e.mean(), n - n.mean(), u - u.mean()
    prec = precision_stats(ec, nc, uc)

    print(f"\nSessione: {out}   filtro: {args.filter}   campioni: {len(e)}   durata: {t[-1] - t[0]:.0f} s")
    after = lambda x: "mai" if x is None else f"{x:.0f} s"
    print(f"  dall'inizio: fix {after(tl['ttff_s'])}, float {after(tl['ttfloat_s'])}, fixed {after(tl['ttfixed_s'])}; "
          f"perdite del fixed: {tl['fixed_losses']}")
    print("  tempo per stato: " + ", ".join(f"{k} {v:.0f} %" for k, v in tl["state_pct"].items()))
    for k, (name, _) in SOL.items():
        if (carr == k).any():
            print(f"  {name:<10} {np.mean(carr == k) * 100:5.1f} %")
    print("\nPRECISIONE (ripetibilità attorno alla media)")
    print(f"  σE {fmt(prec['std_e'])}   σN {fmt(prec['std_n'])}   σU {fmt(prec['std_u'])}")
    print(f"  CEP50 {fmt(prec['cep50'])}   R95 {fmt(prec['r95'])}   2DRMS {fmt(prec['drms2'])}   "
          f"U95 {fmt(prec['u95'])}   max {fmt(prec['r_max'])}")
    if args.ref:
        bias_h = float(np.hypot(e.mean(), n.mean()))
        print("\nACCURATEZZA (rispetto al punto noto)")
        print(f"  bias E {fmt(e.mean())}   N {fmt(n.mean())}   U {fmt(u.mean())}   |bias oriz.| {fmt(bias_h)}")
        print(f"  errore oriz. CEP50 {fmt(st['cep50'])}   R95 {fmt(st['r95'])}")
    if np.any(~np.isnan(hacc)):
        ok = ~np.isnan(hacc)
        within = np.mean(np.hypot(ec, nc)[ok] <= hacc[ok]) * 100
        print(f"\nhAcc dichiarata media {fmt(np.nanmean(hacc))}: il {within:.0f}% dei punti sta "
              f"entro la propria hAcc dalla media (se è molto sotto ~40-60%, il ricevitore è ottimista)")
    print(f"\nMedia: {lat.mean():.9f}, {lon.mean():.9f}, h_ell {h.mean():.4f} m")

    # --- figura ---
    fig = plt.figure(figsize=(14, 9), constrained_layout=True)
    gs = fig.add_gridspec(3, 2, width_ratios=[1, 1.4])
    ax = fig.add_subplot(gs[:2, 0])
    for k, (name, c) in SOL.items():
        s = carr == k
        if s.any():
            ax.scatter(e[s], n[s], s=4, c=c, alpha=0.6, label=name, lw=0)
    me, mn = e.mean(), n.mean()
    for rad, ls, lab in ((st["cep50"] if args.ref else prec["cep50"], "--", "CEP50"),
                         (st["r95"] if args.ref else prec["r95"], "-", "R95")):
        cc = (0, 0) if args.ref else (me, mn)
        ax.add_patch(plt.Circle(cc, rad, fill=False, ls=ls, color="k", lw=1, label=f"{lab} {fmt(rad)}"))
    ax.plot(0, 0, "k+", ms=12, label="riferimento")
    ax.set_aspect("equal"); ax.grid(alpha=.3)
    ax.set_xlabel("Est [m]"); ax.set_ylabel("Nord [m]"); ax.legend(loc="upper right", fontsize=8)
    ax.set_title("Dispersione orizzontale")

    for i, (v, lab) in enumerate(((e, "Est"), (n, "Nord"), (u, "Su"))):
        a = fig.add_subplot(gs[i, 1])
        a.scatter(t, v, s=2, c=[SOL[c][1] for c in carr], lw=0)
        a.set_ylabel(f"{lab} [m]"); a.grid(alpha=.3)
        if i == 0:
            a.set_title("Serie temporali (colore = tipo di soluzione)")
        if i == 2:
            a.set_xlabel("tempo [s]")

    a = fig.add_subplot(gs[2, 0])
    rr = np.sort(np.hypot(ec, nc) if not args.ref else r)
    a.plot(rr, np.arange(1, len(rr) + 1) / len(rr) * 100, color="#00a19c")
    if np.any(~np.isnan(hacc)):
        hs = np.sort(hacc[~np.isnan(hacc)])
        a.plot(hs, np.arange(1, len(hs) + 1) / len(hs) * 100, "--", color="gray", label="hAcc dichiarata")
        a.legend(fontsize=8)
    a.axhline(50, color="k", lw=.5); a.axhline(95, color="k", lw=.5)
    a.set_xlabel("errore orizzontale [m]"); a.set_ylabel("% campioni"); a.grid(alpha=.3)
    a.set_title("Distribuzione cumulativa (CDF)")

    fig.suptitle(f"{out.name} — filtro {args.filter} — {len(e)} campioni", fontsize=12)
    fig.savefig(out / "report.png", dpi=110)
    json.dump({"filter": args.filter, "precision": prec, "vs_ref": st if args.ref else None,
               "ref": list(ref), "n": int(len(e)), "timeline": tl}, open(out / "stats.json", "w"), indent=2)
    print(f"\nSalvati: {out / 'report.png'}  {out / 'stats.json'}")

