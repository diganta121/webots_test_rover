#!/usr/bin/env python3
"""Draw how a run actually went: the path on the arena, coloured by what the rover was doing, plus time plots.

    python tools/plot_run.py                              # the newest log in logs/ -> logs/<name>.png, and the text summary
    python tools/plot_run.py logs/20261126_191455_stage1_hardware.jsonl --out run.png
    python tools/plot_run.py LOG --summary                # only the text summary (timeline, warnings, distances, pose error)
    python tools/plot_run.py LOG --from 30 --to 90        # a time window (seconds of the run)

The map (internal frame, x right, y up, as the dashboard draws it): arena, tags with the direction they face, the layout rocks /
craters, tasks / waypoints, the ESTIMATED path coloured by activity (approach / map drive / avoid / search / arrived / fault /
manual), the TRUE path (simulator / Webots) as a thin black line, tag sightings (dots on the path, line to the tag), the planned
route (dashed, a few snapshots), numbered pins for warnings / faults / safety stops (listed under the map).
Below: speed and turn-rate commands, activity band, tag range, pose error against the truth (when known).
"""
import argparse
import glob
import math
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

import matplotlib  # noqa: E402

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.collections import LineCollection  # noqa: E402
from matplotlib.patches import Circle, Rectangle  # noqa: E402

from autonomy.runlog import ACT_COLOR, Run  # noqa: E402


def newest_log():
    logs = sorted(glob.glob(os.path.join(ROOT, "logs", "*.jsonl")), key=os.path.getmtime)
    if not logs:
        sys.exit("no logs in logs/")
    return logs[-1]


def draw(run, out, t_from=None, t_to=None, title=None):
    rows = [r for r in run.rows if (t_from is None or r["t"] >= t_from) and (t_to is None or r["t"] <= t_to)]
    if not rows:
        raise SystemExit("no samples in that time window")
    w = run.world
    a = w.get("arena", {})
    W, H = a.get("w", 9.0), a.get("h", 5.0)
    x0, y0 = a.get("cx", W / 2) - W / 2, a.get("cy", H / 2) - H / 2
    fig = plt.figure(figsize=(14, 11))
    gs = fig.add_gridspec(5, 1, height_ratios=[5.2, 1, 0.35, 1, 1], hspace=0.35)
    ax = fig.add_subplot(gs[0])
    ax.add_patch(Rectangle((x0, y0), W, H, fill=False, lw=2, ec="#555"))
    for o in w.get("rocks", []):
        ax.add_patch(Circle((o["x"], o["y"]), o["r"], fc="#8d6e63", ec="#4e342e", alpha=0.8))
    for o in w.get("craters", []):
        ax.add_patch(Circle((o["x"], o["y"]), o["r"], fc="#ffe0b2", ec="#e65100", ls="--", alpha=0.7))
    for k, m in (w.get("markers") or {}).items():
        ax.plot(m["x"], m["y"], "s", ms=11, mfc="white", mec="k", mew=2)
        n = m.get("normal_yaw", 0.0)
        ax.annotate("", (m["x"] + 0.45 * math.cos(n), m["y"] + 0.45 * math.sin(n)), (m["x"], m["y"]), arrowprops=dict(arrowstyle="->", lw=1.5))
        ax.text(m["x"] + 0.12, m["y"] + 0.12, f"tag {k}", fontsize=9, weight="bold")
    for k, p in (w.get("tasks") or {}).items():
        ax.plot(p["x"], p["y"], "x", color="#1565c0", ms=8)
        ax.text(p["x"] + 0.06, p["y"] - 0.18, k, fontsize=8, color="#1565c0")
    for k, p in (w.get("waypoints") or {}).items():
        ax.plot(p["x"], p["y"], "D", color="#6a1b9a", ms=5)
        ax.text(p["x"] + 0.06, p["y"] + 0.06, k, fontsize=7, color="#6a1b9a")
    # planned routes: a few snapshots
    plans = [r for r in rows if r.get("plan")]
    for r in plans[:: max(1, len(plans) // 6)]:
        pl = r["plan"]
        ax.plot([p[0] for p in pl], [p[1] for p in pl], "--", color="#1565c0", lw=0.8, alpha=0.5)
    # true path
    tr = [r["truth"] for r in rows if r["truth"]]
    if tr:
        ax.plot([p[0] for p in tr], [p[1] for p in tr], "-", color="k", lw=0.9, alpha=0.75, label="true path")
    # estimated path, coloured by activity
    segs, cols = [], []
    for p, q in zip(rows, rows[1:]):
        if math.hypot(q["x"] - p["x"], q["y"] - p["y"]) > 1.0:          # a pose jump (re-init): no line
            continue
        segs.append([(p["x"], p["y"]), (q["x"], q["y"])])
        cols.append(ACT_COLOR.get(p["act"], "#9e9e9e"))
    ax.add_collection(LineCollection(segs, colors=cols, linewidths=2.6, alpha=0.9))
    # heading ticks every ~2 s
    last = -1e9
    for r in rows:
        if r["t"] - last >= 2.0:
            last = r["t"]
            ax.plot([r["x"], r["x"] + 0.18 * math.cos(r["yaw"])], [r["y"], r["y"] + 0.18 * math.sin(r["yaw"])], "-", color="#333", lw=0.8)
    # tag sightings
    mk = w.get("markers") or {}
    lastt = {}
    for r in rows:
        for tg in r["tags"] or []:
            tid = tg[0] if isinstance(tg, (list, tuple)) else tg
            if str(tid) in mk and r["t"] - lastt.get(tid, -1e9) > 1.5:
                lastt[tid] = r["t"]
                m = mk[str(tid)]
                ax.plot([r["x"], m["x"]], [r["y"], m["y"]], ":", color="#2e7d32", lw=0.6, alpha=0.5)
                ax.plot(r["x"], r["y"], "o", color="#2e7d32", ms=3)
    s, e = rows[0], rows[-1]
    ax.plot(s["x"], s["y"], "o", ms=12, mfc="#4caf50", mec="k", label="start")
    ax.plot(e["x"], e["y"], "X", ms=13, mfc="#f44336", mec="k", label="end")
    # event pins
    pins = []
    t_lo, t_hi = rows[0]["t"], rows[-1]["t"]
    for ev in run.events:
        if not (t_lo <= ev["t"] <= t_hi):
            continue
        if ev["level"] in ("WARN", "ERROR") or "fault" in ev["msg"].lower():
            if pins and abs(pins[-1][0] - ev["t"]) < 1.0 and pins[-1][1]["msg"][:40] == ev["msg"][:40]:
                continue
            pins.append((ev["t"], ev))
    pins = pins[:30]
    import bisect
    ts = [r["t"] for r in rows]
    for i, (t, ev) in enumerate(pins, 1):
        r = rows[min(bisect.bisect_left(ts, t), len(rows) - 1)]
        ax.plot(r["x"], r["y"], "v", ms=9, color="#c62828" if ev["level"] == "ERROR" else "#f9a825", mec="k")
        ax.text(r["x"] + 0.05, r["y"] + 0.08, str(i), fontsize=8, weight="bold", color="#b71c1c")
    handles = [plt.Line2D([], [], color=c, lw=3, label=k) for k, c in ACT_COLOR.items() if any(r["act"] == k for r in rows)]
    h0, _ = ax.get_legend_handles_labels()
    ax.legend(handles=h0 + handles, loc="upper left", bbox_to_anchor=(1.0, 1.0), fontsize=8)
    ax.set_aspect("equal")
    pad = 0.4
    xs = [r["x"] for r in rows] + [x0, x0 + W]
    ys = [r["y"] for r in rows] + [y0, y0 + H]
    ax.set_xlim(min(xs) - pad, max(xs) + pad)
    ax.set_ylim(min(ys) - pad, max(ys) + pad)
    ax.grid(alpha=0.2)
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    dist = run.distance()
    pe = run.pose_errors()
    ttl = title or (f"{run.name}  |  {t_hi - t_lo:.0f} s, {dist:.1f} m driven (estimate)"
                    + (f", pose error median {sorted(p[1] for p in pe)[len(pe) // 2]:.2f} m" if pe else "")
                    + (" (world from the current config)" if w.get("from_config") else ""))
    ax.set_title(ttl, fontsize=11)
    # time plots
    t = ts
    a1 = fig.add_subplot(gs[1])
    a1.plot(t, [r["v"] for r in rows], label="v cmd (m/s)")
    a1.plot(t, [r["w"] for r in rows], label="w cmd (rad/s)")
    a1.axhline(0, color="#999", lw=0.5)
    a1.legend(fontsize=7, loc="upper right")
    a1.set_ylabel("command")
    a1.grid(alpha=0.2)
    a2 = fig.add_subplot(gs[2], sharex=a1)
    for p, q in zip(rows, rows[1:]):
        a2.axvspan(p["t"], q["t"], color=ACT_COLOR.get(p["act"], "#9e9e9e"), lw=0)
    a2.set_yticks([])
    a2.set_ylabel("doing", rotation=0, ha="right", va="center")
    a3 = fig.add_subplot(gs[3], sharex=a1)
    for tid in sorted({(tg[0] if isinstance(tg, (list, tuple)) else tg) for r in rows for tg in (r["tags"] or [])}, key=str):
        pts = [(r["t"], tg[1]) for r in rows for tg in (r["tags"] or []) if isinstance(tg, (list, tuple)) and tg[0] == tid and tg[1] is not None]
        if pts:
            a3.plot([p[0] for p in pts], [p[1] for p in pts], ".", ms=3, label=f"tag {tid}")
    a3.set_ylabel("tag range (m)")
    a3.grid(alpha=0.2)
    if a3.get_legend_handles_labels()[0]:
        a3.legend(fontsize=7, loc="upper right")
    a4 = fig.add_subplot(gs[4], sharex=a1)
    if pe:
        a4.plot([p[0] for p in pe], [p[1] for p in pe], color="#c62828", label="position error (m)")
        a4b = a4.twinx()
        a4b.plot([p[0] for p in pe], [abs(p[2]) for p in pe], color="#6a1b9a", lw=0.7, label="heading error (deg)")
        a4b.set_ylabel("deg")
        a4.legend(fontsize=7, loc="upper left")
        a4.set_ylabel("pose error")
    else:
        a4.plot(t, [r["std"] or 0 for r in rows], color="#555", label="filter position std (m)")
        a4.legend(fontsize=7, loc="upper left")
        a4.set_ylabel("std (m)")
    a4.set_xlabel("time (s)")
    a4.grid(alpha=0.2)
    for i, (tt, ev) in enumerate(pins, 1):
        for axx in (a1, a3, a4):
            axx.axvline(tt, color="#f9a825", lw=0.6, alpha=0.6)
        a1.text(tt, a1.get_ylim()[1], str(i), fontsize=7, color="#b71c1c", va="top")
    if pins:
        txt = "\n".join(f"{i}. {t:6.1f} s [{ev['cat']}] {ev['msg'][:120]}" for i, (t, ev) in enumerate(pins, 1))
        fig.text(0.01, -0.01, txt, fontsize=7, family="monospace", va="top")
    fig.savefig(out, dpi=110, bbox_inches="tight")
    plt.close(fig)
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("log", nargs="?", help="a logs/*.jsonl file (default: the newest)")
    ap.add_argument("--out", help="PNG path (default: next to the log)")
    ap.add_argument("--summary", action="store_true", help="only print the text summary")
    ap.add_argument("--from", dest="t_from", type=float)
    ap.add_argument("--to", dest="t_to", type=float)
    a = ap.parse_args()
    path = a.log or newest_log()
    run = Run(path)
    print(run.summary())
    if a.summary:
        return
    out = a.out or os.path.splitext(path)[0] + ".png"
    draw(run, out, a.t_from, a.t_to)
    print(f"\npath drawing: {out}")


if __name__ == "__main__":
    main()
