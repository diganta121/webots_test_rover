"""Which code and which settings made this run: git commit + dirty flag, a hash of the whole resolved config, what user_overrides.yaml and the code changed.

Written into every run log (the `run` part of its world lines), every zone_eval result, and printed when a program starts. It only reports: nothing here
decides anything, raises, or holds a start up (the git question gets 1 s once per process; no git = "unknown"). Values of keys that look like a secret are hidden."""
import hashlib
import json
import os
import re
import subprocess
import threading

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ENV_CASE = "CATERPILLAR_RUN_CASE"        # tools/zone_eval.py: course | seed, for the log only
GIT_WAIT_S = 1.0
UNKNOWN = "unknown"
WHERE = {"memory.dir", "world.arena_file", "dashboard.port", "ros.link.ports"}        # where a run lives, not how it drives: not part of the hash
_SECRET = re.compile(r"(token|passw|secret|api_?key|credential|psk)(?!\w*_env$)", re.I)
_git, _lock = None, threading.Lock()


def _ask_git(out, root):
    def run(*a):
        r = subprocess.run(["git", "--no-optional-locks", "-C", root, *a], capture_output=True, text=True, timeout=10.0, stdin=subprocess.DEVNULL)
        if r.returncode:
            raise OSError(r.stderr[:80])
        return r.stdout.strip()
    try:
        out["commit"] = run("rev-parse", "--short=10", "HEAD")
        out["dirty"] = bool(run("status", "--porcelain"))        # also a new file that git does not know yet: it may be running
    except Exception:
        pass


def git_info(root=ROOT, wait_s=GIT_WAIT_S):
    """{commit, dirty} of the checkout; "unknown" where git is missing, broken or slower than wait_s (a later call then has the answer)."""
    global _git
    try:
        with _lock:
            job = _git if root == ROOT else None
            if job is None:
                out = dict(commit=UNKNOWN, dirty=UNKNOWN)
                th = threading.Thread(target=_ask_git, args=(out, root), daemon=True, name="runinfo-git")
                job = (th, out)
                if root == ROOT:
                    _git = job
                th.start()
        job[0].join(wait_s)
        return dict(job[1])
    except Exception:
        return dict(commit=UNKNOWN, dirty=UNKNOWN)


def _plain(o, path=""):
    """The config as plain sorted-able data, without runtime entries (_name) and without WHERE."""
    if isinstance(o, dict):
        out = {}
        for k, v in o.items():
            p = f"{path}.{k}" if path else str(k)
            if not str(k).startswith("_") and p not in WHERE:
                out[str(k)] = _plain(v, p)
        return out
    if isinstance(o, (list, tuple)):
        return [_plain(v, path) for v in o]
    return o


def config_hash(cfg):
    """12 hex digits of the resolved config: two runs with the same digits had the same settings. "unknown" when it cannot be made."""
    try:
        return hashlib.sha256(json.dumps(_plain(cfg), sort_keys=True, default=repr).encode()).hexdigest()[:12]
    except Exception:
        return UNKNOWN


def _show(path, v):
    if _SECRET.search(path):
        return "(hidden)"
    if isinstance(v, dict):                  # a block with no default: its keys may be secrets too
        v = {k: _show(f"{path}.{k}", x) for k, x in v.items()}
    s = re.sub(r"//[^/@\s]+@", "//(hidden)@", str(v))
    return s if len(s) <= 100 else s[:97] + "..."


def changes(base, over, path=""):
    """[[key, value before, new value], ...] for every key in which `over` changes `base`; values as short text. Never raises."""
    out = []
    try:
        for k, v in (over or {}).items():
            p = f"{path}.{k}" if path else str(k)
            has = isinstance(base, dict) and k in base
            old = base[k] if has else None
            if isinstance(v, dict) and isinstance(old, dict):
                out += changes(old, v, p)
            elif not has or old != v:
                out.append([p, _show(p, old) if has else "(not set)", _show(p, v)])
    except Exception as e:
        out.append([path or "?", "?", f"not readable: {type(e).__name__}"])
    return out


def collect(cfg):
    """Everything about a run, for its log. Never raises."""
    try:
        w, over = cfg.get("world") or {}, cfg.get("_changes") or {}
        return dict(git_info(), config=config_hash(cfg), user_overrides=over.get("user") or [], overrides=over.get("code") or [], case=os.environ.get(ENV_CASE) or None,
                    seed=(cfg.get("sim") or {}).get("seed"), world=os.path.basename(str(w.get("arena_file") or "")) or None)
    except Exception as e:
        return dict(commit=UNKNOWN, dirty=UNKNOWN, config=UNKNOWN, error=repr(e)[:100])


def code_text(info):
    """One short piece of text for a result line: `code 633e6449ab dirty config 0123456789ab`."""
    d = info.get("dirty")
    return f"code {info.get('commit')}{' dirty' if d is True else '' if d is False else ' dirty?'} config {info.get('config', UNKNOWN)}"


def start_lines(cfg):
    """What a program prints when it starts: the code, and every key the user's file changes. Never raises."""
    try:
        i = collect(cfg)
        ch = i.get("user_overrides") or []
        head = f"[run] {code_text(i)}; config/user_overrides.yaml changes {len(ch)} setting(s) of profile {cfg.get('profile')}" + (":" if ch else "")
        return [head] + [f"[run]   {k}: {a} -> {b}" for k, a, b in ch]
    except Exception as e:
        return [f"[run] unknown ({e!r})"]
