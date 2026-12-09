"""The AI panel's settings side: validate what the user types (server address, model name, timeout), turn it into the config paths the
advisor reads, run 'Test connection', and say errors in plain words. Pure functions except `probe` (one short request, its own backend
object: the running advisor is never touched). Used by app.ai_action (dashboard POST /api/ai) and tested in tests/test_ai_panel.py.

Config written (through the normal set_param path, so it persists per profile in user_overrides.yaml):
    ai.backend      "ollama:<model>" | "remote" | "ground_station" | "mock"
    ai.url          Ollama server address (backend ollama)
    ai.timeout_s    Ollama: one answer may take this long
    ai.server.url   VLM hint server address (backend remote)
    ai.server.timeout_s   remote: one answer may take this long
The token is never a setting here: it is an environment variable (ai.server.token_env) read by the client, never shown or stored.
"""
import json
import re
import time
import urllib.parse
import urllib.request

KINDS = ("ollama", "remote", "ground_station", "mock")
MODEL_RE = re.compile(r"^[A-Za-z0-9][A-Za-z0-9._:/-]{0,99}$")
TIMEOUT_RANGE = (1.0, 300.0)


def validate_url(url):
    """(normalised address, '') when acceptable, else (None, reason in plain words). Accepted: http:// or https://, a host, an optional port
    1-65535, an optional path. Refused: no host, credentials (user:password@), a query or # part, spaces, any other scheme."""
    u = str(url or "").strip()
    if not u:
        return None, "the address is empty (example: http://192.168.1.20:8771)"
    if any(ch.isspace() for ch in u):
        return None, "the address contains a space"
    try:
        p = urllib.parse.urlsplit(u)
    except ValueError as e:
        return None, f"not a valid address ({e})"
    if p.scheme not in ("http", "https"):
        return None, "the address must start with http:// or https://"
    if "@" in p.netloc:
        return None, "no user name or password in the address (the token is an environment variable, not part of the address)"
    if not p.hostname:
        return None, "the address has no host (example: http://192.168.1.20:8771)"
    try:
        port = p.port
    except ValueError:
        return None, "the port must be a number from 1 to 65535"
    if port is not None and not 1 <= port <= 65535:
        return None, "the port must be a number from 1 to 65535"
    if p.query or p.fragment:
        return None, "no ? or # part in the address (only scheme, host, port and an optional path)"
    return f"{p.scheme}://{p.netloc}{p.path.rstrip('/')}", ""


def check_model(name):
    """The model name as it is written in Ollama (qwen2.5vl:3b, llava:13b, ...). Returns the stripped name or raises ValueError."""
    m = str(name or "").strip()
    if not MODEL_RE.match(m):
        raise ValueError("the model name is empty or has characters that are not allowed (letters, digits, . _ : / -)")
    return m


def check_timeout(v):
    try:
        t = float(v)
    except (TypeError, ValueError):
        raise ValueError("the timeout must be a number of seconds") from None
    lo, hi = TIMEOUT_RANGE
    if not lo <= t <= hi:
        raise ValueError(f"the timeout must be between {lo:g} and {hi:g} seconds")
    return t


def plan_settings(kind, url="", model="", timeout_s=None, enabled=None):
    """The config paths and values for the panel's form. Raises ValueError with the reason (the dashboard shows it). Only the fields of the
    chosen backend are returned: an Ollama URL is not written as the remote server address, and so on."""
    if kind not in KINDS:
        raise ValueError(f"unknown backend {kind!r} (choose: {', '.join(KINDS)})")
    out = {}
    if enabled is not None:
        out["ai.enabled"] = bool(enabled)
    if kind == "ollama":
        addr, why = validate_url(url)
        if addr is None:
            raise ValueError(why)
        out["ai.backend"] = "ollama:" + check_model(model)
        out["ai.url"] = addr
        if timeout_s is not None:
            out["ai.timeout_s"] = check_timeout(timeout_s)
    elif kind == "remote":
        addr, why = validate_url(url)
        if addr is None:
            raise ValueError(why)
        out["ai.backend"] = "remote"
        out["ai.server.url"] = addr
        if timeout_s is not None:
            out["ai.server.timeout_s"] = check_timeout(timeout_s)
    else:
        out["ai.backend"] = kind
    return out


def plain_error(err):
    """An error text from a backend, said in plain words for the panel (the raw text stays in the record)."""
    e = str(err or "")
    low = e.lower()
    if not e:
        return ""
    if "timed out" in low or "timeout" in low:
        return "no answer in time: the model is slow or the server is busy (raise the timeout, or check the server)"
    if "http 401" in low:
        return "the server refused the token: CATERPILLAR_TOKEN must be the same value on both machines"
    if "http 429" in low:
        return "the server is busy with another question (one question per client at a time)"
    if "http 503" in low:
        return "the server's queue is full: the model is busy"
    if "vlm server off" in low:
        return "the server is not reachable right now; the advisor retries by itself: " + e.split(":", 1)[-1].strip()
    if "no vlm server" in low or "connection refused" in low or "urlopen error" in low or "winerror 10061" in low:
        return "the server is not reachable (is it running, and is the address right?)"
    if "no ollama server" in low:
        return "Ollama is not reachable at its address (is Ollama running?)"
    if "not pulled" in low:
        return "the model is not downloaded on that computer (ollama pull <model>)"
    if "empty answer" in low:
        return "the model answered nothing (twice)"
    return e[:200]


def _get_json(url, timeout):
    with urllib.request.urlopen(url, timeout=timeout) as r:
        return json.loads(r.read())


def probe(kind, url, model, cfg, timeout_s=3.0):
    """'Test connection': one short request to the server, no question asked. Returns dict(ok, latency_ms, detail, models, server):
    ok True = reachable and usable, False = not, None = nothing to test (ground station: its own page shows it). Never raises."""
    t0 = time.perf_counter()
    out = dict(ok=False, latency_ms=0, detail="", models=[], server={})
    try:
        if kind == "mock":
            out.update(ok=True, detail="mock backend: canned answers, no server is contacted")
        elif kind == "ground_station":
            out.update(ok=None, detail="the model runs inside the ground station: its status is on the ground station's page")
        elif kind == "ollama":
            addr, why = validate_url(url)
            if addr is None:
                out["detail"] = why
            else:
                tags = _get_json(addr + "/api/tags", timeout_s)
                names = [m.get("name", "") for m in tags.get("models", [])]
                out["models"] = names
                ok = model in names or (model + ":latest") in names
                out.update(ok=ok, detail="server reachable, model ready" if ok else
                           f"server reachable, but model {model} is not downloaded (ollama pull {model})")
        elif kind == "remote":
            from .backends import RemoteBackend
            addr, why = validate_url(url)
            if addr is None:
                out["detail"] = why
            else:
                sc = dict(cfg.get("server") or {}, timeout_s=float(timeout_s))
                be = RemoteBackend(addr, dict(cfg, server=sc))
                ok, reason = be.available()
                h = be.last_health or {}
                out["server"] = {k: h.get(k) for k in ("model", "warm", "backend") if k in h}
                if ok:
                    out.update(ok=True, detail="server reachable, model " + str(h.get("model") or "?") +
                               (" ready" if h.get("warm") else " is still loading (the first question waits for it)"))
                else:
                    out["detail"] = plain_error(reason)
        else:
            out["detail"] = f"unknown backend {kind!r}"
    except Exception as e:                                 # a test that fails must say why, never raise into the dashboard
        out.update(ok=False, detail=plain_error(f"{type(e).__name__}: {e}"))
    out["latency_ms"] = round((time.perf_counter() - t0) * 1000.0)
    return out
