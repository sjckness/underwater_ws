"""The report: one self-contained HTML file (figures inside, Italian) and metrics.json with every number."""
from __future__ import annotations

import base64
import html
import io
import json
import math
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from ..geo import llh_to_enu
from .analysis import Analysis
from .signals import GNSS

ACCENT, TITLE, TEXT, MUTED = "#00A19C", "#00615E", "#0B2E2D", "#5B6766"
GREY, LINE, BACK, ALERT = "#C9CFD1", "#D9E2E1", "#EEF5F4", "#B3261E"
CARR = {2: ("RTK fixed", ACCENT), 1: ("RTK float", TITLE), 0: ("senza RTK", MUTED)}
STATUS = {"OK": ACCENT, "ATTENZIONE": ALERT, "NON VALUTABILE": MUTED}

plt.rcParams.update({"figure.facecolor": "white", "axes.edgecolor": GREY, "axes.labelcolor": TEXT, "text.color": TEXT,
                     "xtick.color": MUTED, "ytick.color": MUTED, "grid.color": LINE, "axes.grid": True,
                     "axes.titlecolor": TITLE, "font.size": 9, "legend.frameon": False})


def _png(fig) -> str:
    buf = io.BytesIO()
    fig.savefig(buf, format="png", dpi=110, bbox_inches="tight")
    plt.close(fig)
    return f'<img alt="" src="data:image/png;base64,{base64.b64encode(buf.getvalue()).decode()}">'


def _clean(x):
    """JSON without NaN, and without the absolute coordinates' rounding noise."""
    if isinstance(x, dict):
        return {k: _clean(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [_clean(v) for v in x]
    if isinstance(x, (float, np.floating)):
        return None if not math.isfinite(x) else float(x)
    if isinstance(x, np.integer):
        return int(x)
    if isinstance(x, np.bool_):
        return bool(x)
    return x


# figures -----------------------------------------------------------------------------------------------------------
def fig_cloud(a: Analysis, met: dict) -> str | None:
    log = a.log
    m = a.static_mask() & (log.carr == 2)
    if m.sum() < 2:
        m = a.static_mask()
    if m.sum() < 2:
        return None
    ce, cn = a.e[m].mean(), a.n[m].mean()
    x, y = (a.e[m] - ce) * 100, (a.n[m] - cn) * 100
    fig, ax = plt.subplots(figsize=(5.5, 5.5))
    ax.scatter(x, y, s=4, c=ACCENT, alpha=0.4, lw=0)
    for q, style, name in ((50, "--", "CEP50"), (95, "-", "R95")):
        rad = np.percentile(np.hypot(x, y), q)
        ax.add_patch(plt.Circle((0, 0), rad, fill=False, ls=style, color=TEXT, lw=1, label=f"{name} {rad:.1f} cm"))
    ax.plot(0, 0, "+", color=TEXT, ms=12, label="media")
    if a.ref["horizontal"]:
        me, mn, _ = a.mark_enu()
        ax.plot((me - ce) * 100, (mn - cn) * 100, "X", color=TITLE, ms=10, label="punto di riferimento")
    ax.set_aspect("equal", adjustable="datalim")
    ax.set_xlabel("Est [cm]")
    ax.set_ylabel("Nord [cm]")
    ax.legend(loc="upper right")
    return _png(fig)


def fig_series(a: Analysis) -> str | None:
    log = a.log
    if a.origin is None or not log.ok.any():
        return None
    fig, axes = plt.subplots(3, 1, figsize=(10, 6.5), sharex=True)
    for ax, v, name in zip(axes, (a.e, a.n, a.u), ("Est [m]", "Nord [m]", "Su [m]")):
        for code, (label, color) in CARR.items():
            s = log.ok & (log.carr == code)
            if s.any():
                ax.scatter(log.t[s], v[s], s=2, c=color, lw=0, label=label)
        ax.set_ylabel(name)
        for seg in a.segs:
            if seg.get("marked") and seg["phase"] != "S3":
                i = np.flatnonzero(log.between(seg["start"], seg["end"]))
                if len(i):
                    ax.axvline(log.t[i[0]], color=GREY, lw=1)
                    if ax is axes[0]:
                        ax.annotate(seg["phase"], (log.t[i[0]], 1.02), xycoords=("data", "axes fraction"), color=MUTED)
    axes[0].legend(markerscale=4, loc="upper right")
    axes[-1].set_xlabel("tempo [s]")
    return _png(fig)


def fig_cdf(a: Analysis) -> str | None:
    log = a.log
    m = a.static_mask() & (log.carr == 2)
    if m.sum() < 2:
        return None
    ref = a.mark_enu() if a.ref["horizontal"] else (a.e[m].mean(), a.n[m].mean(), a.u[m].mean())
    fig, ax = plt.subplots(figsize=(7, 3.5))
    for v, name, color, style in ((np.hypot(a.e[m] - ref[0], a.n[m] - ref[1]), "errore orizzontale", ACCENT, "-"),
                                  (log.hacc[m], "hAcc dichiarata", MUTED, "--")):
        s = np.sort(v) * 100
        ax.plot(s, np.arange(1, len(s) + 1) / len(s) * 100, style, color=color, label=name)
    for q in (50, 95):
        ax.axhline(q, color=GREY, lw=0.8)
    ax.set_xlabel("[cm] rispetto al " + ("punto di riferimento" if a.ref["horizontal"] else "valore medio"))
    ax.set_ylabel("% dei campioni")
    ax.legend()
    return _png(fig)


def fig_averaging(met: dict) -> str | None:
    time = met.get("time") or {}
    if not time.get("E", {}).get("curve"):
        return None
    fig, ax = plt.subplots(figsize=(7, 3.5))
    for axis, color in zip("ENU", (ACCENT, TITLE, MUTED)):
        c = time[axis]["curve"]
        ax.loglog([p["T_s"] for p in c], [p["std_of_mean_m"] * 100 for p in c], "o-", ms=3, color=color, label=axis)
    ax.set_xlabel("tempo di mediazione [s]")
    ax.set_ylabel("dispersione della media [cm]")
    ax.legend()
    return _png(fig)


def fig_restarts(met: dict) -> str | None:
    rep = met.get("repeatability") or {}
    got = [r for r in rep.get("restarts", []) if r.get("n")]
    if len(got) < 2 or "dist_h" not in got[0]:
        return None
    fig, (ax, bx) = plt.subplots(1, 2, figsize=(10, 3.8))
    e0, n0 = np.median([r["e"] for r in got]), np.median([r["north"] for r in got])
    for r in got:
        color = ALERT if r["suspect"] else ACCENT
        x, y = (r["e"] - e0) * 100, (r["north"] - n0) * 100
        ax.errorbar(x, y, xerr=r["std_h"] * 100, yerr=r["std_h"] * 100, fmt="o", ms=4, color=color, lw=0.8)
        ax.annotate(str(r["index"]), (x, y), color=color)
    ax.set_aspect("equal", adjustable="datalim")
    ax.set_xlabel("Est [cm]")
    ax.set_ylabel("Nord [cm]")
    idx = [r["index"] for r in rep["restarts"]]
    bx.bar(idx, [r["to_fixed_s"] or 0 for r in rep["restarts"]], color=ACCENT)
    for r in rep["restarts"]:
        if not r["fixed"]:
            bx.annotate("no", (r["index"], 0), color=ALERT, ha="center")
    bx.set_xticks(idx)
    bx.set_xlabel("riavvio")
    bx.set_ylabel("tempo al fixed [s]")
    return _png(fig)


def fig_hacc(a: Analysis) -> str | None:
    log = a.log
    m = (a.static_mask() | a.phase_mask("S3")) & (log.carr == 2)
    if m.sum() < 10:
        return None
    err = np.hypot(a.e[m] - a.e[m].mean(), a.n[m] - a.n[m].mean()) * 100
    fig, ax = plt.subplots(figsize=(5, 4))
    ax.scatter(log.hacc[m] * 100, err, s=3, c=ACCENT, alpha=0.4, lw=0)
    top = max(err.max(), log.hacc[m].max() * 100)
    ax.plot([0, top], [0, top], color=TEXT, lw=0.8, label="errore = dichiarato")
    ax.set_xlabel("hAcc dichiarata [cm]")
    ax.set_ylabel("errore orizzontale [cm]")
    ax.legend()
    return _png(fig)


def fig_sky(a: Analysis) -> str | None:
    seen: dict = {}
    for _, sats in a.log.sats:
        for g, sv, el, az, cno, _used in sats:
            if 0 <= el <= 90 and cno > 0:
                seen.setdefault((g, sv), []).append((az, el, cno))
    if not seen:
        return None
    fig = plt.figure(figsize=(5.5, 5))
    ax = fig.add_subplot(projection="polar")
    ax.set_theta_zero_location("N")
    ax.set_theta_direction(-1)
    az, el, cno = (np.array([p[i] for v in seen.values() for p in v[::10]], float) for i in range(3))
    sc = ax.scatter(np.radians(az), 90 - el, c=cno, cmap="viridis", s=6, vmin=15, vmax=50)
    for (g, sv), v in seen.items():
        ax.annotate(f"{GNSS.get(g, g)[0]}{sv}", (math.radians(v[-1][0]), 90 - v[-1][1]), fontsize=6, color=MUTED)
    ax.set_ylim(0, 90)
    ax.set_yticks([0, 30, 60, 90], ["90°", "60°", "30°", "0°"])
    fig.colorbar(sc, ax=ax, label="C/N0 [dB-Hz]", shrink=0.8)
    return _png(fig)


# HTML ---------------------------------------------------------------------------------------------------------------
def _table(headers, rows) -> str:
    cell = lambda v: "-" if v is None else html.escape(v if isinstance(v, str) else f"{v}")
    return ("<table><tr>" + "".join(f"<th>{html.escape(h)}</th>" for h in headers) + "</tr>"
            + "".join("<tr>" + "".join(f"<td>{cell(v)}</td>" for v in r) + "</tr>" for r in rows) + "</table>")


def _cm(x, digits=1):
    return None if x is None else f"{x * 100:.{digits}f} cm"


def _page(title: str, body: list[str]) -> str:
    css = (f"body{{font:15px/1.5 system-ui,sans-serif;color:{TEXT};background:white;max-width:960px;margin:0 auto;"
           f"padding:24px}}h1,h2,h3{{color:{TITLE};line-height:1.25}}h2{{border-bottom:2px solid {LINE};"
           f"padding-bottom:4px;margin-top:32px}}.v{{background:{BACK};border-left:6px solid {ACCENT};padding:8px 12px;"
           f"margin:8px 0}}table{{border-collapse:collapse;margin:8px 0;font-size:13px}}td,th{{border:1px solid {LINE};"
           f"padding:3px 8px;text-align:right}}th{{background:{BACK};color:{TITLE}}}img{{max-width:100%}}"
           f".m{{color:{MUTED};font-size:13px}}.a{{color:{ALERT}}}")
    return (f'<!DOCTYPE html>\n<html lang="it"><head><meta charset="utf-8"><meta name="viewport" '
            f'content="width=device-width, initial-scale=1"><title>{html.escape(title)}</title><style>{css}</style>'
            f"</head><body><h1>{html.escape(title)}</h1>{''.join(body)}</body></html>\n")


def _verdicts(verdicts) -> str:
    return "".join(f'<div class="v" style="border-color:{STATUS[v["status"]]}"><b>{v["what"]}: '
                   f'<span style="color:{STATUS[v["status"]]}">{v["status"]}</span></b><br>'
                   f'{html.escape(v["text"])}</div>' for v in verdicts)


def session_html(a: Analysis, met: dict) -> str:
    body = []
    head = f"{met['session']} · punto {met.get('point') or '-'} · mountpoint {met.get('mount') or '-'} · esito {met.get('outcome') or '-'}"
    body.append(f'<p class="m">{html.escape(head)}</p>')
    if met.get("sim"):
        body.append('<p class="a"><b>Ricevitore simulato: questi numeri non dicono niente sul GNSS vero.</b></p>')
    if met.get("outcome") not in (None, "complete"):
        body.append('<p class="a"><b>Sessione incompleta.</b></p>')
    if met.get("quick"):
        body.append('<p class="a">Versione breve (--quick): troppo corta per concludere qualcosa.</p>')
    body.append(_verdicts(met["verdicts"]))

    def section(title, *parts):
        parts = [p for p in parts if p]
        if parts:
            body.append(f"<h2>{html.escape(title)}</h2>" + "".join(parts))

    precision = met.get("precision") or {}
    rows = [(f"{phase} {state}", d["n"], f"{d['n_eff']:.0f}", f"{d['tau_s']:.1f} s", _cm(d["std_e"]), _cm(d["std_n"]),
             _cm(d["std_u"]), _cm(d["cep50"]), _cm(d["r95"]), _cm(d["drms2"]), _cm(d["v50"]), _cm(d["v95"]),
             _cm(d["max_h"]), f"{_cm(d['ellipse']['major_m'])} × {_cm(d['ellipse']['minor_m'])} a "
                              f"{d['ellipse']['azimuth_deg']:.0f}°")
            for phase, states in precision.items() for state, d in states.items()]
    section("Precisione", fig_cloud(a, met), rows and _table(
        ["fase", "campioni", "indipendenti", "correlazione", "σE", "σN", "σU", "CEP50", "R95", "2DRMS", "vert. 50 %",
         "vert. 95 %", "max", "ellisse"], rows), "".join(
        f'<p class="a">{phase} {state}: meno di 20 campioni indipendenti, intervalli poco affidabili.</p>'
        for phase, states in precision.items() for state, d in states.items() if d.get("ci_reliable") is False))
    section("Nel tempo", fig_series(a), fig_cdf(a), fig_averaging(met), "".join(
        f'<p class="m">{ax}: deriva {d["drift_m_per_h"] * 100:.1f} cm/h'
        + (f", periodo più forte {d['period_s']:.0f} s ({d['period_share'] * 100:.0f} % della potenza)"
           if d["period_s"] else "") + "</p>"
        for ax, d in (met.get("time") or {}).items() if d["drift_m_per_h"] is not None))
    rep = met.get("repeatability")
    if rep:
        section("Riinizializzazioni", fig_restarts(met), _table(
            ["n.", "fixed", "al float", "al fixed", "distanza oriz.", "distanza vert.", "dispersione interna",
             "sospetto"],
            [(r["index"], "sì" if r["fixed"] else "no", r["to_float_s"] and f"{r['to_float_s']:.0f} s",
              r["to_fixed_s"] is not None and f"{r['to_fixed_s']:.0f} s" or None, _cm(r.get("dist_h")),
              _cm(r.get("dist_v")), _cm(r.get("std_h")), {True: "SÌ", False: "no", None: None}[r.get("suspect")])
             for r in rep["restarts"]]),
            "between_std_h" in rep and f'<p class="m">Dispersione tra riavvii {_cm(rep["between_std_h"], 2)} oriz., '
            f'{_cm(rep["between_std_u"], 2)} vert.; dentro un riavvio {_cm(rep["within_std_h"], 2)} e '
            f'{_cm(rep["within_std_u"], 2)}. Sospetto oltre {_cm(rep["threshold_h_m"])} in pianta o '
            f'{_cm(rep["threshold_v_m"])} in quota.</p>')
    acc = met.get("accuracy") or {}
    rows = [(name, _cm(x["d_e"]), _cm(x["d_n"]), _cm(x.get("d_u")), _cm(x["horizontal_m"]), _cm(x["u95_h_m"]),
             "sì" if x["compatible_h"] else "no", _cm(x.get("u95_v_m")))
            for name, x in (("RTK fixed", acc.get("fixed")), ("senza correzioni", acc.get("autonomous"))) if x]
    section("Accuratezza", rows and _table(["", "Est", "Nord", "Su", "orizzontale", "incertezza 95 %",
                                            "compatibile con zero", "incertezza vert."], rows),
            "".join(f'<p class="m">{html.escape(r)}</p>' for r in acc.get("reasons", [])),
            acc.get("autonomous") and f'<p class="m">{html.escape(acc["autonomous"]["transformation"])}</p>')
    hacc = met.get("hacc") or {}
    rows = [(state, "orizzontale" if k == "h" else "verticale", _cm(d["declared_median_m"]), f"{d['inside_pct']:.0f} %",
             f"{d['scale50']:.2f}", f"{d['scale68']:.2f}", f"{d['scale95']:.2f}")
            for state, row in hacc.items() if state != "against" for k, d in row.items()]
    section("Il ricevitore dice la verità?", fig_hacc(a), rows and _table(
        ["soluzione", "", "dichiarata (mediana)", "errori entro il dichiarato", "scala 50 %", "scala 68 %",
         "scala 95 %"], rows) + f'<p class="m">Errore contro: {html.escape(hacc["against"])}. La "scala" è il fattore '
                                "per cui moltiplicare hAcc/vAcc per contenere quella quota di errori.</p>")
    cor = met.get("corrections") or {}
    lines = []
    if cor.get("state_pct"):
        lines.append(_table(list(cor["state_pct"]), [[f"{v:.1f} %" for v in cor["state_pct"].values()]]))
        loss = cor["fixed_losses"]
        lines.append(f'<p>Perdite del fixed in S2: {loss["count"]} ({loss["total_s"]:.0f} s in tutto, la più lunga '
                     f'{loss["longest_s"]:.0f} s).</p>')
    for key, name in (("to_float_s", "float"), ("to_fixed_s", "fixed")):
        if cor.get(key):
            lines.append(f"<p>Tempo al {name} dopo un riavvio: mediana {cor[key]['median']:.0f} s, peggiore "
                         f"{cor[key]['worst']:.0f} s.</p>")
    if cor.get("correction_age_pct"):
        lines.append("<p>Età delle correzioni [s]: " + ", ".join(
            f"{k}: {v:.0f} %" for k, v in cor["correction_age_pct"].items()) + "</p>")
    if cor.get("rtcm"):
        r = cor["rtcm"]
        lines.append(f"<p>RTCM: {r['bytes'] / 1024:.0f} kB, buchi oltre 5 s: {r['gaps_over_5s']} (il più lungo "
                     f"{r['longest_gap_s']:.0f} s), tipi {', '.join(map(str, r['types']))}.</p>")
    for name, bins in (cor.get("error_against") or {}).items():
        lines.append(_table([name, "campioni", "errore mediano"],
                            [(f"{b['da']:.1f} - {b['a']:.1f}", b["n"], _cm(b["errore_mediano_m"], 2)) for b in bins]))
    out = met.get("outage")
    if out:
        lines.append("<p>S4, NTRIP spento: " + html.escape(out.get("note") or (
            f"{out['off_s']:.0f} s senza correzioni; fixed tenuto "
            + ("per tutto il tempo" if out["fixed_held_s"] is None else f"per {out['fixed_held_s']:.0f} s")
            + f", errore massimo {_cm(out['max_error_h_m'])}; fixed di nuovo "
            + ("mai" if out["fixed_again_s"] is None else f"dopo {out['fixed_again_s']:.0f} s"))) + "</p>")
    section("Fix e correzioni", *lines)
    section("Cielo", fig_sky(a))
    spec = met.get("spec")
    if spec:
        section("Confronto con la specifica", _table(
            ["", "misurato", "limite", "dentro"],
            [("orizzontale CEP50", _cm(spec["cep50_m"], 2), _cm(spec["limit_cep50_m"], 2), "sì" if spec["within_h"] else "NO"),
             ("verticale 50 %", _cm(spec["v50_m"], 2), _cm(spec["limit_v50_m"], 2), "sì" if spec["within_v"] else "NO")]),
            f'<p class="m">Base a {spec["base_km"]:.2f} km. Specifica ZED-F9P (datasheet UBX-21023276 R03): 0,01 m + '
            f'1 ppm, in queste condizioni: {html.escape(spec["conditions"])}.</p>')
    if met.get("rtk_gain"):
        g = met["rtk_gain"]
        section("Guadagno dell'RTK", f"<p>CEP50 senza correzioni {_cm(g['cep50_autonomo_m'])}, in fixed "
                                     f"{_cm(g['cep50_fixed_m'], 2)}: {g['factor']:.0f} volte.</p>")
    used = met["used"]
    section("Limiti e dati per rifare la prova", "<ul>"
            "<li>Una sessione vede una sola geometria dei satelliti: servono sessioni in ore e giorni diversi.</li>"
            "<li>La dispersione non dice se il fixed è giusto: contano le riinizializzazioni e il riferimento.</li>"
            "<li>La stazione dà le correzioni a tutte le riinizializzazioni: un suo errore non si vede.</li></ul>",
            f'<p class="m">Epoche {used["epochs"]}, senza fix {used["without_fix"]} (nessuna scartata oltre a queste)'
            f'{"; raw.ubx troncato" if used["raw_truncated"] else ""}. Firmware: {html.escape(met.get("firmware") or "-")}. '
            f"Altezza antenna {met.get('antenna_height_m')} m, orientamento {met.get('antenna_azimuth_deg')}°. Commit "
            f"{html.escape(str(a.log.manifest.get('git') or '-'))}. Note: {html.escape(met.get('note') or '-')}.</p>",
            f'<p class="m">Rifare il report: <code>./gnss_check.sh analyze {html.escape(str(a.log.dir))}</code></p>')
    return _page("GNSS check: " + met["session"], body)


def report(folder, check: dict, points: dict) -> dict:
    """Analyse one session and write report.html and metrics.json in it."""
    a = Analysis(folder, check, points)
    met = _clean(a.metrics())
    (a.log.dir / "metrics.json").write_text(json.dumps(met, indent=2), encoding="utf-8")
    (a.log.dir / "report.html").write_text(session_html(a, met), encoding="utf-8")
    return met


# compare ------------------------------------------------------------------------------------------------------------
def mark_position(m: dict):
    """(lat, lon, h) of the mark from a session's mean: the antenna height taken off."""
    p = m.get("mean_fixed")
    if not p or m.get("antenna_height_m") is None:
        return None
    return p["lat"], p["lon"], p["h"] - m["antenna_height_m"]


def compare_metrics(mets: list[dict], points: dict) -> dict:
    by_point: dict = {}
    for m in mets:
        if m.get("mean_fixed"):
            by_point.setdefault(m.get("point") or "-", []).append(m)
    out = {"points": {}, "distances": [], "rotations": []}
    means = {}
    for point, group in by_point.items():
        lat0, lon0 = group[0]["mean_fixed"]["lat"], group[0]["mean_fixed"]["lon"]
        pos = [mark_position(m) or (m["mean_fixed"]["lat"], m["mean_fixed"]["lon"], m["mean_fixed"]["h"]) for m in group]
        h0 = pos[0][2]
        enu = np.array([llh_to_enu(*p, lat0, lon0, h0) for p in pos])
        rows = [{"session": m["session"], "created": m.get("created"), "d_e": float(v[0] - enu[:, 0].mean()),
                 "d_n": float(v[1] - enu[:, 1].mean()), "d_u": float(v[2] - enu[:, 2].mean())}
                for m, v in zip(group, enu)]
        entry = {"sessions": rows, "count": len(group)}
        if len(group) > 1:
            entry["between_std_h_m"] = float(np.hypot(enu[:, 0].std(ddof=1), enu[:, 1].std(ddof=1)))
            entry["between_std_u_m"] = float(enu[:, 2].std(ddof=1))
            entry["max_dist_h_m"] = float(max(math.hypot(r["d_e"], r["d_n"]) for r in rows))
        out["points"][point] = entry
        full = [mark_position(m) for m in group]
        if all(full):
            means[point] = (tuple(np.mean(np.array(full), axis=0)),
                            float(np.sqrt(np.mean([m["mean_fixed"]["std_of_mean_m"] ** 2 for m in group]))))
        turned = [(m, mark_position(m) or p) for m, p in zip(group, pos) if m.get("antenna_azimuth_deg") is not None]
        for i, (m1, p1) in enumerate(turned):                       # S6: the antenna turned by 180 degrees
            for m2, p2 in turned[i + 1:]:
                if abs((m1["antenna_azimuth_deg"] - m2["antenna_azimuth_deg"]) % 360 - 180) <= 10:
                    e, n, _ = llh_to_enu(*p2, *p1)
                    out["rotations"].append({"point": point, "a": m1["session"], "b": m2["session"],
                                             "half_difference_m": float(math.hypot(e, n) / 2)})
    for d in points.get("distances", []):                           # S5
        a, b = means.get(d.get("a")), means.get(d.get("b"))
        if not (a and b) or d.get("distanza_m") is None:
            continue
        measured = float(math.dist((0, 0, 0), llh_to_enu(*b[0], *a[0])))
        sigma = math.sqrt((d.get("sigma_m") or 0) ** 2 + a[1] ** 2 + b[1] ** 2 + 2 * 0.003 ** 2)
        diff = measured - float(d["distanza_m"])
        out["distances"].append({"a": d["a"], "b": d["b"], "tape_m": float(d["distanza_m"]), "gnss_m": measured,
                                 "difference_m": diff, "u95_m": 1.96 * sigma, "compatible": abs(diff) <= 1.96 * sigma,
                                 "no_tape_sigma": d.get("sigma_m") is None})
    return out


def compare(folders, check: dict, points: dict, out_dir: Path) -> Path:
    mets = [report(f, check, points) for f in folders]
    cmp = _clean(compare_metrics(mets, points))
    body = [f'<p class="m">{len(mets)} sessioni</p>']
    if any(m.get("sim") for m in mets):
        body.append('<p class="a"><b>Ci sono sessioni simulate: non dicono niente sul GNSS vero.</b></p>')
    body.append("<h2>Sessioni</h2>" + _table(
        ["sessione", "punto", "precisione", "ripetibilità", "accuratezza", "CEP50 fixed", "R95 fixed"],
        [[m["session"], m.get("point"), *[v["status"] for v in m["verdicts"]],
          _cm(((m.get("precision") or {}).get("S2") or {}).get("fixed", {}).get("cep50"), 2),
          _cm(((m.get("precision") or {}).get("S2") or {}).get("fixed", {}).get("r95"), 2)] for m in mets]))
    for point, e in cmp["points"].items():
        body.append(f"<h2>Punto {html.escape(point)}: tra sessioni</h2>" + _table(
            ["sessione", "inizio", "Est", "Nord", "Su"],
            [(r["session"], r["created"], _cm(r["d_e"]), _cm(r["d_n"]), _cm(r["d_u"])) for r in e["sessions"]]))
        if e["count"] > 1:
            body.append(f"<p>Dispersione tra sessioni {_cm(e['between_std_h_m'], 2)} orizzontale, "
                        f"{_cm(e['between_std_u_m'], 2)} verticale; la più lontana dalla media a {_cm(e['max_dist_h_m'])}.</p>")
        else:
            body.append('<p class="a">Una sola sessione: la ripetibilità tra ore e giorni non è valutabile.</p>')
    if cmp["distances"]:
        body.append("<h2>S5: distanza nota</h2>" + _table(
            ["da", "a", "metro", "GNSS", "differenza", "incertezza 95 %", "compatibile"],
            [(d["a"], d["b"], f"{d['tape_m']:.4f} m", f"{d['gnss_m']:.4f} m", _cm(d["difference_m"]), _cm(d["u95_m"]),
              "sì" if d["compatible"] else "NO") for d in cmp["distances"]]))
    if cmp["rotations"]:
        body.append("<h2>S6: antenna ruotata di 180°</h2>" + _table(
            ["punto", "sessione", "sessione ruotata", "centro antenna + centramento"],
            [(r["point"], r["a"], r["b"], _cm(r["half_difference_m"], 2)) for r in cmp["rotations"]]))
    out_dir.mkdir(parents=True, exist_ok=True)
    (out_dir / "compare.json").write_text(json.dumps(cmp, indent=2), encoding="utf-8")
    path = out_dir / "compare.html"
    path.write_text(_page("GNSS check: confronto", body), encoding="utf-8")
    return path
