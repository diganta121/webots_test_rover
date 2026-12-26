"""Run a list of zone_eval courses, 1 to N simulators at a time (owner 2026-12-25: up to 4 at once on the Ubuntu computer).

    python tools/sim_queue.py --label night --cases "medium:9x5|1" "easy3:9x5:clutter12|2" [--max 4] [--slots 1 2 3 4] [--overrides @file]

Another simulator starts only when the computer has room for it: free memory above zone_eval.parallel_free_mb and the CPU below
zone_eval.parallel_cpu_pct, checked `settle_s` after the last start. An overloaded laptop makes false failures (late sensor data holds the rover), so every
result line says how many simulators ran beside it and how often the motor link was lost; a run with more than 10 losses is marked OVERLOADED,
one slower than zone_eval.parallel_min_speed x the asked --speed-factor SLOW: repeat it, it says nothing about the code.
DISTURBED = somebody else pressed Stop during the run: repeat it too.
Results: logs/results_<label>.txt, one line per run; runs in logs/eval/<label>_<case>_<seed>/. A file logs/STOP_QUEUE ends the queue after the running ones."""
import argparse
import glob
import os
import re
import subprocess
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)


def free_mb():
    """Memory that a new process can get, in MB (Windows and Linux; None = unknown)."""
    if os.name == "nt":
        import ctypes

        class M(ctypes.Structure):
            _fields_ = [("n", ctypes.c_ulong), ("load", ctypes.c_ulong)] + [(k, ctypes.c_ulonglong) for k in ("total", "avail", "a", "b", "c", "d", "e")]
        m = M()
        m.n = ctypes.sizeof(M)
        return m.avail / 1e6 if ctypes.windll.kernel32.GlobalMemoryStatusEx(ctypes.byref(m)) else None
    try:
        with open("/proc/meminfo", encoding="ascii") as fh:
            return next(int(ln.split()[1]) / 1e3 for ln in fh if ln.startswith("MemAvailable"))
    except (OSError, StopIteration):
        return None


def cpu_pct(wait_s=1.0):
    """CPU load over wait_s in percent (None = unknown)."""
    if os.name == "nt":
        import ctypes

        def t():
            a = [ctypes.c_ulonglong() for _ in range(3)]
            ctypes.windll.kernel32.GetSystemTimes(*[ctypes.byref(x) for x in a])
            return a[0].value, a[1].value + a[2].value                      # idle, kernel (incl. idle) + user
    else:
        def t():
            with open("/proc/stat", encoding="ascii") as fh:
                v = [int(x) for x in fh.readline().split()[1:]]
            return v[3], sum(v)
    a = t()
    time.sleep(wait_s)
    b = t()
    return None if b[1] <= a[1] else 100.0 * (1.0 - (b[0] - a[0]) / (b[1] - a[1]))


def may_start(running, limit, free, cpu, need_mb, max_cpu, since_last_s, settle_s):
    """(bool, why): may another simulator start now? The first one always may."""
    if running == 0:
        return True, "nothing is running"
    if running >= limit:
        return False, f"{running} of {limit} are running"
    if since_last_s < settle_s:
        return False, "the last one is still starting"
    if free is not None and free < need_mb:
        return False, f"only {free:.0f} MB free, {need_mb:.0f} needed"
    if cpu is not None and cpu > max_cpu:
        return False, f"CPU at {cpu:.0f} %, limit {max_cpu:.0f} %"
    return True, "there is room"


def link_losses(out):
    n = 0
    for f in glob.glob(os.path.join(out, "zeval*", "logs", "*.jsonl")):
        with open(f, encoding="utf-8", errors="replace") as fh:
            n += sum('"safety: link lost' in ln for ln in fh)
    return n


def stopped_from_outside(out, tail_s=5.0):
    """Mission time of a Stop that came while the run still went on (somebody else's command, not the end of the run), or None."""
    for f in glob.glob(os.path.join(out, "zeval*", "logs", "*.jsonl")):
        hit = end = None
        with open(f, encoding="utf-8", errors="replace") as fh:
            for ln in fh:
                m = re.search(r'"t": ([\d.]+)', ln)
                if m:
                    end = float(m.group(1))
                    if hit is None and '"msg": "mission stop"' in ln:
                        hit = end
        if hit is not None and end - hit > tail_s:
            return hit
    return None


def marks(line, lost, min_speed, factor=1.0):
    """What makes a result worthless, for its line: too many link losses, or simulated time ran clearly slower than in a run alone."""
    m = re.search(r" speed=([\d.]+)", line)
    slow = m is not None and float(m.group(1)) < min_speed * factor
    return (" OVERLOADED" if lost > 10 else "") + (f" SLOW (below {min_speed * factor:g} x real time)" if slow else "")


def main(argv=None):
    from autonomy.config import load_config
    zc = load_config(profile="webots")["zone_eval"]
    ap = argparse.ArgumentParser()
    ap.add_argument("--label", required=True)
    ap.add_argument("--cases", nargs="+", required=True, help="case|seed, e.g. medium:9x5|1 or easy3:9x5:clutter12|2")
    ap.add_argument("--max", type=int, default=int(zc.get("parallel_max", 4)))
    ap.add_argument("--slots", type=int, nargs="+", default=[1, 2, 3, 4], help="slot 0 (ROS domain 42, the default ports) stays free: "
                    "tests, terminals and hardware runs use it, and one of them stopped a scored run on 2026-12-26")
    ap.add_argument("--overrides", default="{}")
    ap.add_argument("--cycles", type=int, default=4)
    ap.add_argument("--sim-limit", type=int, default=1800)
    ap.add_argument("--speed-factor", type=float, default=1.0, help="Webots at this many times real time (tools/zone_eval.py); 1.0 = as before")
    a = ap.parse_args(argv)
    need, max_cpu, settle = float(zc.get("parallel_free_mb", 3000)), float(zc.get("parallel_cpu_pct", 75)), float(zc.get("parallel_settle_s", 150))
    min_speed = float(zc.get("parallel_min_speed", 0.9))
    os.makedirs(os.path.join(ROOT, "logs", "eval"), exist_ok=True)
    res, stop = os.path.join(ROOT, "logs", f"results_{a.label}.txt"), os.path.join(ROOT, "logs", "STOP_QUEUE")
    todo, run, last, said = [c.rsplit("|", 1) for c in a.cases], {}, -1e9, ""

    def note(t):
        with open(res, "a", encoding="utf-8") as fh:
            fh.write(time.strftime("%H:%M ") + t + "\n")
    while todo or run:
        for slot, (p, name, out, beside) in list(run.items()):
            run[slot][3] = max(beside, len(run) - 1)
            if p.poll() is None:
                continue
            del run[slot]
            with open(out + ".txt", encoding="utf-8", errors="replace") as fh:
                line = next((ln for ln in reversed(fh.read().splitlines()) if ln.startswith(("PASS", "FAIL", "None", "refusing"))), "no result line")
            lost, hit = link_losses(out), stopped_from_outside(out)
            other = "" if hit is None else f" DISTURBED (Stop from outside at {hit:.0f} s)"
            note(f"{name} slot {slot} beside {run_beside(beside)} link lost {lost}{marks(line, lost, min_speed, a.speed_factor)}{other}: {line[:1200]}")
        if todo and not os.path.exists(stop):
            free = [s for s in a.slots if s not in run]
            ok, why = may_start(len(run), min(a.max, len(a.slots)), free_mb(), cpu_pct(), need, max_cpu, time.time() - last, settle)
            if ok and free:
                case, seed = todo.pop(0)
                name = f"{a.label}_{case.replace(':', '_')}_{seed}"
                out = os.path.join(ROOT, "logs", "eval", name)
                with open(out + ".txt", "w", encoding="utf-8") as fh:
                    p = subprocess.Popen([sys.executable, os.path.join(ROOT, "tools", "zone_eval.py"), "--cycles", str(a.cycles), "--sim-limit", str(a.sim_limit), "--nav",
                                          "explorer", "--render", "--stop-after", "9", "--speed-factor", str(a.speed_factor), "--label", name, "--overrides", a.overrides, "--case", case, "--seeds", seed,
                                          "--slot", str(free[0]), "--out", out], cwd=ROOT, stdin=subprocess.DEVNULL, stdout=fh, stderr=subprocess.STDOUT)
                run[free[0]], last = [p, name, out, len(run)], time.time()
                print(f"started {name} in slot {free[0]} ({why})", flush=True)
            elif why != said:
                said = why
                print("waiting: " + why, flush=True)
        elif todo and not run:
            break
        time.sleep(10)
    note("queue done")


def run_beside(n):
    return f"{n} other" + ("" if n == 1 else "s")


if __name__ == "__main__":
    main()
