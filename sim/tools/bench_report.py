"""M12 P9: the bench session's report: tables and plots from trials.csv (sim/tools/bench.py writes it).

    python3 sim/tools/bench.py report output/bench/<dir>

Writes ``plots/`` (PNG, matplotlib's Agg backend: no display needed) and ``report.md``:
- per cell of the 2 x 2 (controller x DVL), a heatmap of the steady-state RMS over speed x direction;
- polar plots of the steady-state RMS against the current's direction, one line per speed;
- bars of the four cells at 0.25 and 0.4 m/s (or whatever speeds the grid has), mean over directions;
- the estimate's drift next to the controller's error, since the truth error is their sum.
"""
from __future__ import annotations

import csv
import json
import math
from collections import defaultdict
from pathlib import Path

CELL_ORDER = [("poshold", "a50"), ("keeper", "a50"), ("poshold", "nucleus"), ("keeper", "nucleus")]
LABEL = {"poshold": "POSHOLD", "keeper": "ROS keeper", "a50": "A50", "nucleus": "Nucleus1000"}


def _f(x):
    try:
        v = float(x)
        return v if math.isfinite(v) else float("nan")
    except (TypeError, ValueError):
        return float("nan")


def load(out_dir: Path) -> list[dict]:
    with (out_dir / "trials.csv").open() as fh:
        rows = list(csv.DictReader(fh))
    last = {}
    for r in rows:                                      # a resumed session may hold a trial twice: keep the last
        last[r["id"]] = r
    return list(last.values())


def mean(xs):
    v = [x for x in xs if math.isfinite(x)]
    return sum(v) / len(v) if v else float("nan")


def summary(rows: list[dict]) -> dict:
    """(controller, dvl) -> speed -> {"rms": mean steady RMS, "peak": mean transient max, "drift": mean drift, n}."""
    acc = defaultdict(lambda: defaultdict(list))
    for r in rows:
        if r["status"] != "ok":
            continue
        acc[(r["controller"], r["dvl"])][_f(r["speed_mps"])].append(r)
    out = {}
    for cell, by_speed in acc.items():
        out[cell] = {}
        for v, rs in sorted(by_speed.items()):
            out[cell][v] = {"rms": mean([_f(r["err_steady_rms"]) for r in rs]),
                            "peak": mean([_f(r["err_transient_max"]) for r in rs]),
                            "drift": mean([_f(r["estimate_drift_end_m"]) for r in rs]),
                            "effort": mean([_f(r["effort_ns"]) for r in rs]),
                            "sat": mean([_f(r["saturation_frac_steady"]) for r in rs]),
                            "settle": mean([_f(r["settling_s"]) for r in rs]), "n": len(rs)}
    return out


def plots(rows: list[dict], out_dir: Path) -> list[str]:
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        import numpy as np
    except ImportError:
        return []
    pdir = out_dir / "plots"
    pdir.mkdir(exist_ok=True)
    made = []
    ok = [r for r in rows if r["status"] == "ok"]
    speeds = sorted({_f(r["speed_mps"]) for r in ok if _f(r["speed_mps"]) > 0})
    dirs = sorted({_f(r["direction_deg"]) for r in ok if _f(r["speed_mps"]) > 0})
    cells = [c for c in CELL_ORDER if any((r["controller"], r["dvl"]) == c for r in ok)]
    if speeds and dirs and cells:
        fig, axes = plt.subplots(1, len(cells), figsize=(4.2 * len(cells), 3.6), squeeze=False)
        vmax = max([_f(r["err_steady_rms"]) for r in ok if math.isfinite(_f(r["err_steady_rms"]))] + [0.01])
        for ax, cell in zip(axes[0], cells):
            grid = np.full((len(speeds), len(dirs)), np.nan)
            for r in ok:
                if (r["controller"], r["dvl"]) != cell or _f(r["speed_mps"]) == 0:
                    continue
                i, j = speeds.index(_f(r["speed_mps"])), dirs.index(_f(r["direction_deg"]))
                grid[i, j] = np.nanmean([grid[i, j], _f(r["err_steady_rms"])]) if np.isfinite(grid[i, j]) \
                    else _f(r["err_steady_rms"])
            im = ax.imshow(100 * grid, origin="lower", aspect="auto", vmin=0, vmax=100 * vmax, cmap="viridis")
            ax.set_xticks(range(len(dirs)), [f"{d:.0f}" for d in dirs])
            ax.set_yticks(range(len(speeds)), [f"{v:.2f}" for v in speeds])
            ax.set_xlabel("current from [deg rel. heading]")
            ax.set_ylabel("speed [m/s]")
            ax.set_title(f"{LABEL[cell[0]]} + {LABEL[cell[1]]}")
            for i in range(len(speeds)):
                for j in range(len(dirs)):
                    if np.isfinite(grid[i, j]):
                        ax.text(j, i, f"{100 * grid[i, j]:.0f}", ha="center", va="center", color="w", fontsize=8)
        fig.colorbar(im, ax=axes[0].tolist(), label="steady RMS [cm]")
        fig.savefig(pdir / "heatmaps.png", dpi=110, bbox_inches="tight")
        plt.close(fig)
        made.append("plots/heatmaps.png")
    if len(dirs) > 1 and cells:
        fig, axes = plt.subplots(1, len(cells), figsize=(4.0 * len(cells), 4.0), squeeze=False,
                                 subplot_kw={"projection": "polar"})
        for ax, cell in zip(axes[0], cells):
            for v in speeds:
                pts = sorted((_f(r["direction_deg"]), _f(r["err_steady_rms"])) for r in ok
                             if (r["controller"], r["dvl"]) == cell and _f(r["speed_mps"]) == v)
                if pts:
                    th = [math.radians(d) for d, _ in pts]
                    ax.plot(th, [100 * e for _, e in pts], marker="o", label=f"{v:.2f} m/s")
            ax.set_theta_zero_location("S")                 # 0 = from astern: the water comes from below
            ax.set_title(f"{LABEL[cell[0]]} + {LABEL[cell[1]]}", fontsize=9)
        axes[0][-1].legend(fontsize=7, loc="upper right", bbox_to_anchor=(1.35, 1.1))
        fig.savefig(pdir / "polar.png", dpi=110, bbox_inches="tight")
        plt.close(fig)
        made.append("plots/polar.png")
    if speeds and cells:
        pick = [v for v in (0.25, 0.4) if v in speeds] or speeds[-2:]
        fig, axes = plt.subplots(1, len(pick), figsize=(4.5 * len(pick), 3.4), squeeze=False)
        for ax, v in zip(axes[0], pick):
            names, ctl, drift = [], [], []
            for cell in cells:
                rs = [r for r in ok if (r["controller"], r["dvl"]) == cell and _f(r["speed_mps"]) == v]
                names.append(f"{LABEL[cell[0]]}\n{LABEL[cell[1]]}")
                ctl.append(100 * mean([_f(r["err_steady_rms"]) for r in rs]))
                drift.append(100 * mean([_f(r["estimate_drift_end_m"]) for r in rs]))
            x = np.arange(len(names))
            ax.bar(x - 0.2, ctl, 0.4, label="steady RMS (truth)")
            ax.bar(x + 0.2, drift, 0.4, label="estimate drift at the end")
            ax.set_xticks(x, names, fontsize=8)
            ax.set_ylabel("cm")
            ax.set_title(f"{v:.2f} m/s, mean over directions")
        axes[0][0].legend(fontsize=8)
        fig.savefig(pdir / "bars.png", dpi=110, bbox_inches="tight")
        plt.close(fig)
        made.append("plots/bars.png")
    return made


def make(out_dir: Path) -> Path:
    out_dir = Path(out_dir)
    rows = load(out_dir)
    meta, runs = {}, []
    if (out_dir / "session.json").is_file():
        runs = json.loads((out_dir / "session.json").read_text()).get("runs", [])
        meta = dict(runs[-1]) if runs else {}
        pre = {}
        for r in runs:                                  # a resumed session: each run has its own blocks' preflight
            pre.update(r.get("preflight") or {})
        meta["preflight"] = pre
        meta["wall_s"] = sum(r.get("wall_s") or 0 for r in runs)
    figs = plots(rows, out_dir)
    s = summary(rows)
    n_ok = sum(r["status"] == "ok" for r in rows)
    n_ab = sum(r["status"] == "aborted" for r in rows)
    n_err = sum(r["status"] == "error" for r in rows)
    lines = [f"# Station-keeping bench: {meta.get('grid', {}).get('name', out_dir.name)}", "",
             f"Session `{out_dir.name}`; {len(rows)} trials: {n_ok} ok, {n_ab} aborted, {n_err} lost to errors"
             + (f" ({100 * n_err / len(rows):.0f} %)" if rows else "") + ".", ""]
    if meta.get("wall_s"):
        lines += [f"Wall time {meta['wall_s'] / 60:.0f} min over {len(runs)} run{'s' if len(runs) != 1 else ''} "
                  "(a resumed session has several).", ""]
    lines += ["Errors are horizontal distances from the point where hold started, from the simulator's truth (50 Hz). "
              "*Steady* is the last part of the current-on phase; *peak* the largest error while the current is on; "
              "*drift* how far ArduSub's estimate has walked from the truth by the end of the trial (the same EKF "
              "serves both controllers: it separates the DVL's dead reckoning from the control).", "",
              "| controller | DVL | speed [m/s] | n | steady RMS [cm] | peak [cm] | settling [s] | drift [cm] | "
              "effort [N s] | saturated |", "|---|---|---|---|---|---|---|---|---|---|"]
    for cell in CELL_ORDER:
        for v, m in s.get(cell, {}).items():
            lines.append(f"| {LABEL[cell[0]]} | {LABEL[cell[1]]} | {v:.2f} | {m['n']} | {100 * m['rms']:.1f} | "
                         f"{100 * m['peak']:.1f} | {m['settle']:.1f} | {100 * m['drift']:.1f} | {m['effort']:.0f} | "
                         f"{100 * m['sat']:.0f} % |")
    if figs:
        lines += [""] + [f"![{Path(f).stem}]({f})" for f in figs]
    bad = [r for r in rows if r["status"] != "ok"]
    if bad:
        lines += ["", "## Not ok", "", "| trial | status | reason |", "|---|---|---|"]
        lines += [f"| {r['id']} | {r['status']} | {r.get('reason', '')} |" for r in bad]
    pre = meta.get("preflight")
    if pre:
        lines += ["", "## Preflight", "", "```", json.dumps(pre, indent=1), "```"]
    (out_dir / "report.md").write_text("\n".join(lines) + "\n")
    return out_dir / "report.md"
