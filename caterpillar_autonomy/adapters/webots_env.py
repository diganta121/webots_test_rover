"""Environment switches of the Webots controller, in one place (the controller and tools/webots_launch.py both use it).

Webots starts the controller as its own process, so the only way to configure it from outside is the environment:

    CATERPILLAR_DASHBOARD=0|1        web dashboard on (default 1)
    CATERPILLAR_PORT=<n>             dashboard port (default: the config's)
    CATERPILLAR_TELEMETRY=0|1        stream the telemetry (TELEMETRY.md); turns telemetry.enabled on
    CATERPILLAR_TELEMETRY_HOST=<ip>  telemetry.host (default 127.0.0.1; set only on a trusted network, see SECURITY in GUI_SPLIT.md)
    CATERPILLAR_TELEMETRY_PORT=<n>   telemetry.port
    CATERPILLAR_OVERRIDES=<json>     any config section, merged LAST (it wins over the switches above)
    CATERPILLAR_MAX_SIM_S=<s>        end the run (and Webots) after this many simulated seconds; 0 / unset = run until Webots is closed

The token is NOT handled here: autonomy.auth reads the variable NAMED by `security.token_env` from the environment, which the controller inherits.
Pure functions, no Webots import, so they are unit tested.
"""
import json
import os

from autonomy.config import deep_merge

ENV_DASHBOARD = "CATERPILLAR_DASHBOARD"
ENV_PORT = "CATERPILLAR_PORT"
ENV_TELEMETRY = "CATERPILLAR_TELEMETRY"
ENV_TELEMETRY_HOST = "CATERPILLAR_TELEMETRY_HOST"
ENV_TELEMETRY_PORT = "CATERPILLAR_TELEMETRY_PORT"
ENV_OVERRIDES = "CATERPILLAR_OVERRIDES"
ENV_MAX_SIM_S = "CATERPILLAR_MAX_SIM_S"

_TRUE = ("1", "true", "yes", "on")
_FALSE = ("0", "false", "no", "off", "")


def _flag(env, name, default):
    """A switch variable: 1 / true / yes / on = True, 0 / false / no / off = False, unset = default; anything else is an error."""
    raw = env.get(name)
    if raw is None:
        return default
    v = raw.strip().lower()
    if v in _TRUE:
        return True
    if v in _FALSE:
        return False
    raise ValueError(f"{name}={raw!r}: use 1 or 0")


def _int(env, name):
    raw = (env.get(name) or "").strip()
    if not raw:
        return 0
    try:
        return int(raw)
    except ValueError:
        raise ValueError(f"{name}={raw!r}: not a whole number") from None


def overrides_from_env(environ=None):
    """The config overrides the environment asks for (a dict for `load_config(overrides=...)` and `App(overrides=...)`)."""
    env = os.environ if environ is None else environ
    ov = {"dashboard": {"enabled": _flag(env, ENV_DASHBOARD, True)}}
    port = _int(env, ENV_PORT)
    if port:
        ov["dashboard"]["port"] = port
    t_host = (env.get(ENV_TELEMETRY_HOST) or "").strip()
    t_port = _int(env, ENV_TELEMETRY_PORT)
    asked = _flag(env, ENV_TELEMETRY, bool(t_host or t_port))       # like main_sim.py: a host or port alone also turns the stream on
    if asked:
        ov["telemetry"] = {"enabled": True}
        if t_host:
            ov["telemetry"]["host"] = t_host
        if t_port:
            ov["telemetry"]["port"] = t_port
    extra = (env.get(ENV_OVERRIDES) or "").strip()
    if extra:
        try:
            extra = json.loads(extra)
        except ValueError as e:
            raise ValueError(f"{ENV_OVERRIDES} is not valid JSON: {e}") from None
        if not isinstance(extra, dict):
            raise ValueError(f"{ENV_OVERRIDES} must be a JSON object")
        ov = deep_merge(ov, extra)
    return ov


def max_sim_seconds(environ=None):
    """Simulated seconds after which the controller ends the run; 0 = never."""
    env = os.environ if environ is None else environ
    raw = (env.get(ENV_MAX_SIM_S) or "").strip()
    if not raw:
        return 0.0
    try:
        v = float(raw)
    except ValueError:
        raise ValueError(f"{ENV_MAX_SIM_S}={raw!r}: not a number") from None
    if v < 0:
        raise ValueError(f"{ENV_MAX_SIM_S}={raw!r}: must be >= 0")
    return v
