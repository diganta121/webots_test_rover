"""One optional shared token for every network listener of the stack (dashboard, telemetry stream, VLM server). See SECURITY in GUI_SPLIT.md.

The token is read from the environment variable NAMED by `security.token_env` (robot.yaml; default CATERPILLAR_TOKEN). The value is never in
a file, a log line or a commit. Unset = no authentication (the behaviour before v8). Standard library only: the ground station and the
ROS bridge import this module too.
"""
import hmac
import os
import sys
import threading
from urllib.parse import parse_qs, urlparse

DEFAULT_TOKEN_ENV = "CATERPILLAR_TOKEN"
LOOPBACK_HOSTS = ("127.0.0.1", "localhost", "::1")
_warned = set()
_warn_lock = threading.Lock()


def token_env_name(security=None):
    """Name of the environment variable that holds the token (config section `security`, or None for the default)."""
    return str((security or {}).get("token_env") or DEFAULT_TOKEN_ENV)


def get_token(security=None, environ=None):
    """The shared token, or "" when none is set (authentication off)."""
    return (environ if environ is not None else os.environ).get(token_env_name(security), "").strip()


def is_loopback(addr):
    """True for 127.0.0.0/8, ::1 and the IPv4-mapped form ::ffff:127.x.x.x (a client on the rover's own computer)."""
    a = str(addr or "").lower()
    if a.startswith("::ffff:"):
        a = a[7:]
    return a == "::1" or a == "localhost" or a.startswith("127.")


def tokens_match(given, expected):
    """Constant-time comparison; an empty expected token never matches (callers test `expected` first)."""
    if not expected or given is None:
        return False
    return hmac.compare_digest(str(given).encode("utf-8"), str(expected).encode("utf-8"))


def http_token(headers, query=""):
    """The token a request presents: `Authorization: Bearer <t>` first, else `?token=<t>` (browsers: pictures, EventSource)."""
    h = (headers.get("Authorization") or "").strip()
    if h[:7].lower() == "bearer ":
        return h[7:].strip()
    q = parse_qs(query or "").get("token")
    return q[0] if q else ""


def http_allowed(expected, peer, headers, raw_path):
    """True when no token is configured, the client is on this computer, or it presents the right token."""
    if not expected or is_loopback(peer):
        return True
    return tokens_match(http_token(headers, urlparse(raw_path).query), expected)


def warn_if_open(name, host, token, say=None):
    """Print one WARN per listener name when it is bound beyond this computer with no token. Returns True when it warned."""
    if token or str(host or "") in LOOPBACK_HOSTS:
        return False
    with _warn_lock:
        if name in _warned:
            return False
        _warned.add(name)
    (say or (lambda m: print(m, file=sys.stderr, flush=True)))(
        f"WARN [{name}] listening on {host} (not this computer only) with NO authentication: set the environment variable "
        f"{DEFAULT_TOKEN_ENV} (or the name in security.token_env) to require a token")
    return True
