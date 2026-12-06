"""Calibration ledger + final report (v8 CAL).

* The ledger (<memory dir without the arena part>/calibration_log.json) remembers WHEN each setting was last written by a self-test step,
  so the report can say "measured 2026-12-07 14:03 by step cam_yaw" instead of "placeholder".
* `placeholders()` lists every robot.yaml line marked CALIBRATE with its dotted path, its current value and the ledger entry (if any).
* `build()` assembles the report the dashboard shows: per step (status, when, how long, what changed), the values still to calibrate.
Persistence never raises (CLAUDE.md invariant 6)."""
import json
import os
import re
import time

from .selfmask import mask_dir

_KEY = re.compile(r"^(\s*)([A-Za-z0-9_\-\"']+)\s*:(.*)$")


def ledger_path(cfg):
    return os.path.join(mask_dir(cfg), "calibration_log.json")


def load_ledger(cfg):
    try:
        with open(ledger_path(cfg), encoding="utf-8") as f:
            d = json.load(f)
        return d if isinstance(d, dict) else {}
    except (OSError, ValueError):
        return {}


def record(cfg, entries, step=None):
    """entries: {path: value}. Returns True when written."""
    if not entries:
        return True
    try:
        led = load_ledger(cfg)
        now = time.strftime("%Y-%m-%d %H:%M:%S")
        for p, v in entries.items():
            led[p] = dict(value=v, when=now, step=step)
        os.makedirs(os.path.dirname(ledger_path(cfg)), exist_ok=True)
        with open(ledger_path(cfg), "w", encoding="utf-8") as f:
            json.dump(led, f, indent=1)
        return True
    except (OSError, TypeError, ValueError):
        return False


def placeholders(yaml_path, get_value=None):
    """[(dotted path, text of the comment, value)] of every key whose line says CALIBRATE (indentation gives the nesting;
    list items and profile overlays are not followed)."""
    out, stack = [], []
    try:
        with open(yaml_path, encoding="utf-8") as f:
            lines = f.read().splitlines()
    except OSError:
        return out
    for ln in lines:
        if not ln.strip() or ln.lstrip().startswith("#"):
            continue
        m = _KEY.match(ln)
        if not m:
            continue
        ind, key = len(m.group(1)), m.group(2).strip("\"'")
        while stack and stack[-1][0] >= ind:
            stack.pop()
        stack.append((ind, key))
        if "CALIBRATE" in ln and "#" in ln:
            path = ".".join(k for _, k in stack)
            out.append((path, ln.split("#", 1)[1].strip(), get_value(path) if get_value else None))
    return out


def build(selftest):
    app = selftest.app
    cfg = app.cfg
    from .config import ROOT

    def getv(path):
        try:
            from .app import get_path
            return get_path(cfg, path)
        except Exception:                                   # noqa: BLE001 report must never fail
            return None
    led = load_ledger(cfg)
    ph = []
    for path, note, val in placeholders(os.path.join(ROOT, "config", "robot.yaml"), getv):
        e = led.get(path)
        ph.append(dict(path=path, note=note, value=val, measured=bool(e), when=e.get("when") if e else None, step=e.get("step") if e else None))
    steps = [dict(id=s["id"], title=s["title"], status=s["status"], msg=s["msg"], ran_at=s.get("ran_at"), dur_s=s.get("dur_s"),
                  changes=s.get("changes", []), todo=s.get("todo", "")) for s in selftest.steps]
    n_left = sum(1 for p in ph if not p["measured"])
    return dict(generated=time.strftime("%Y-%m-%d %H:%M:%S"), steps=steps, placeholders=ph, placeholders_left=n_left,
                summary={k: sum(1 for s in steps if s["status"] == k) for k in ("pass", "warn", "fail", "pending", "skipped", "blocked")})
