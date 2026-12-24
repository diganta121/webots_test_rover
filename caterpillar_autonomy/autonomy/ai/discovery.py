"""Find a reachable Ollama server (optional AI advisor, advisory only; never raises).

Candidates in order: the configured URL, the OLLAMA_HOST_URL environment variable, `ai.discovery.hosts`, then (when `ai.discovery.auto`)
the addresses a WSL2 / Linux machine usually reaches a server on: the nameserver in /etc/resolv.conf (the Windows host in WSL2) and the
default gateway. Each is asked for /api/tags with a short timeout. Nothing is sent but that one GET.
"""
import json
import os
import urllib.request


def _hosts_from_system(read=None):
    """Addresses from /etc/resolv.conf (nameserver) and /proc/net/route (default gateway); [] where those files do not exist."""
    read = read or (lambda p: open(p, encoding="utf-8", errors="replace").read())
    out = []
    try:
        for line in read("/etc/resolv.conf").splitlines():
            parts = line.split()
            if len(parts) >= 2 and parts[0] == "nameserver" and parts[1] not in out:
                out.append(parts[1])
    except OSError:
        pass
    try:
        for line in read("/proc/net/route").splitlines()[1:]:
            f = line.split()
            if len(f) >= 3 and f[1] == "00000000":
                g = int(f[2], 16)
                ip = ".".join(str((g >> (8 * i)) & 255) for i in range(4))
                if ip not in out:
                    out.append(ip)
    except (OSError, ValueError):
        pass
    return out


def candidates(cfg_ai, env=None, system_hosts=None):
    """The URLs to try, in order, without duplicates."""
    env = os.environ if env is None else env
    d = cfg_ai.get("discovery") or {}
    port = int(d.get("port", 11434))
    urls = [cfg_ai.get("url"), env.get("OLLAMA_HOST_URL")]
    urls += [h if "://" in h else f"http://{h}:{port}" for h in (d.get("hosts") or [])]
    if d.get("auto", True):
        urls += [f"http://{h}:{port}" for h in (system_hosts if system_hosts is not None else _hosts_from_system())]
    seen, out = set(), []
    for u in urls:
        u = str(u or "").rstrip("/")
        if u and u not in seen:
            seen.add(u)
            out.append(u)
    return out


def _tags(url, timeout_s):
    with urllib.request.urlopen(url + "/api/tags", timeout=timeout_s) as r:       # noqa: S310 (http to a LAN address chosen by the config)
        return json.loads(r.read().decode("utf-8", "replace"))


def find_ollama(cfg_ai, model=None, fetch=_tags, env=None, system_hosts=None):
    """(url, reason). url is the first server that answers (and has `model` when given), else None; reason says what was tried."""
    d = cfg_ai.get("discovery") or {}
    timeout_s = float(d.get("timeout_s", 0.8))
    tried = []
    for u in candidates(cfg_ai, env, system_hosts):
        try:
            data = fetch(u, timeout_s)
        except Exception as e:                    # unreachable / not JSON: next candidate
            tried.append(f"{u}: {type(e).__name__}")
            continue
        names = [str(m.get("name", "")) for m in (data or {}).get("models", [])]
        if model and not any(n == model or n.startswith(model + ":") for n in names):
            tried.append(f"{u}: answers, but model {model!r} is not installed ({', '.join(names) or 'none'})")
            continue
        return u, "found at " + u
    return None, "no Ollama server found; tried " + ("; ".join(tried) if tried else "nothing")
