"""Everything the operator GUI decides that is not drawing. Pure Python (no Tk, no ROS), unit-tested.

The GUI never trusts a value it has not heard recently: `GuiState.connected` is false when telemetry is older than the timeout, and
the panels then show "no data", not the last numbers as if they were live.
"""
import collections
import math

from . import messages as M


def ros_graph_snapshot(nodes, topics):
    """Normalise ROS graph discovery into sorted node and topic rows for the operator view.

    `nodes` contains (name, namespace) pairs. `topics` contains
    (name, types, publisher_pairs, subscriber_pairs) tuples, where endpoint
    pairs use the same (name, namespace) shape.
    """
    def endpoint_fqn(pair):
        name, namespace = pair
        namespace = str(namespace or "/").rstrip("/")
        return f"{namespace}/{name}" if namespace else f"/{name}"

    node_rows = sorted({endpoint_fqn(n) for n in nodes})
    topic_rows = []
    for name, types, publishers, subscribers in topics:
        topic_rows.append({
            "name": str(name),
            "type": ", ".join(sorted({str(t) for t in types})),
            "publishers": sorted({endpoint_fqn(p) for p in publishers}),
            "subscribers": sorted({endpoint_fqn(s) for s in subscribers}),
        })
    topic_rows.sort(key=lambda row: row["name"])
    return {"nodes": node_rows, "topics": topic_rows, "error": ""}


class GuiState:
    def __init__(self, stale_s=2.0, rate_window_s=10.0):
        self.stale_s = float(stale_s)
        self.rate_window_s = float(rate_window_s)
        self.tel = None
        self.world = None
        self.camera = None
        self.ros_graph = {"nodes": [], "topics": [], "error": "waiting for ROS graph"}
        self.t_tel = self.t_world = self.t_cam = None
        self.acks = collections.deque(maxlen=60)
        self.hands_free = False                        # set by the GUI: an autonomy attempt is declared and the controls are locked
        self.estop_requested = False                   # the GUI is still sending E-STOP until the wrapper confirms the latch
        self._rx = collections.deque()                 # (time, bytes) for the received-rate readout
        self._ack_shown = 0
        self._ack_total = 0
        self._declared_t = 0.0
        self._seen_active = False

    # ------------------------------------------------------------------ incoming (never raise)
    def _note_rx(self, now, n):
        self._rx.append((now, n))
        while self._rx and now - self._rx[0][0] > self.rate_window_s:
            self._rx.popleft()

    def on_telemetry(self, text, now):
        ok, d = M.parse_json(text)
        if ok and isinstance(d, dict):
            self.tel, self.t_tel = d, now
            self._note_rx(now, len(text))
            if self.estop_requested and (d.get("guard") or {}).get("estop_latched"):
                self.estop_requested = False           # the wrapper holds the latch now: stop repeating the command
            return True
        return False

    def on_world(self, text, now):
        ok, d = M.parse_json(text)
        if ok and isinstance(d, dict):
            self.world, self.t_world = d, now
            self._note_rx(now, len(text))
            return True
        return False

    def on_camera(self, data, now):
        if data:
            self.camera, self.t_cam = bytes(data), now
            self._note_rx(now, len(data))
            return True
        return False

    def on_ack(self, text, now):
        ok, d = M.parse_json(text)
        if ok and isinstance(d, dict):
            self.acks.append(dict(d, rx_t=now))
            self._ack_total += 1
            return d
        return None

    # ------------------------------------------------------------------ derived
    def tel_age(self, now):
        return None if self.t_tel is None else now - self.t_tel

    def connected(self, now):
        a = self.tel_age(now)
        return a is not None and a <= self.stale_s

    def guard(self):
        return (self.tel or {}).get("guard") or {}

    def estop_latched(self):
        return bool(self.guard().get("estop_latched"))

    def attempt_active(self):
        return bool(self.guard().get("attempt_active"))

    def link_ok(self):
        """The wrapper's view: it hears our heartbeat."""
        return bool(self.guard().get("link_ok"))

    def rx_kbps(self, now):
        while self._rx and now - self._rx[0][0] > self.rate_window_s:
            self._rx.popleft()
        return M.estimate_kbps(sum(n for _, n in self._rx), self.rate_window_s)

    def last_ack(self):
        return self.acks[-1] if self.acks else None

    def new_acks(self):
        """Acks not handed out before (for the log view: each shown once)."""
        n = min(self._ack_total - self._ack_shown, len(self.acks))       # a full deque has dropped the oldest ones
        self._ack_shown = self._ack_total
        return list(self.acks)[len(self.acks) - n:] if n else []

    # ------------------------------------------------------------------ hands-free lock
    def declare(self, now):
        """The operator pressed 'declare autonomy attempt': lock the controls now; the wrapper confirms through telemetry."""
        self.hands_free = True
        self._declared_t = now
        self._seen_active = False

    def sync_hands_free(self, now, confirm_timeout_s=3.0):
        """Release the lock when the rover says the attempt is over, or when it never started (refused / lost). Returns True if it
        released. While the rover reports an attempt the lock stays on whatever else happens."""
        if self.attempt_active():
            self._seen_active = True
            return False
        if not self.hands_free:
            return False
        if self._seen_active:                              # was running, now over (mission end, stop, E-STOP, link policy)
            self.hands_free = self._seen_active = False
            return True
        if now - self._declared_t > confirm_timeout_s:      # the wrapper never confirmed: the attempt did not start
            self.hands_free = False
            return True
        return False


# ---------------------------------------------------------------------- operator input
def drive_from_keys(keys, max_v, max_w):
    """Held keys -> (v m/s, w rad/s). Forward: w/Up, back: s/Down, turn left (CCW +): a/Left, right: d/Right. Opposite keys cancel.
    Only these keys count; anything else is ignored."""
    k = {str(x).lower() for x in keys}
    fwd = (1 if k & {"w", "up"} else 0) - (1 if k & {"s", "down"} else 0)
    turn = (1 if k & {"a", "left"} else 0) - (1 if k & {"d", "right"} else 0)
    return fwd * float(max_v), turn * float(max_w)


def pad_drive(direction, speed_frac, max_v, max_w):
    """The on-screen pad: direction 'fwd' 'back' 'left' 'right' 'stop', speed_frac 0..1 (clamped)."""
    f = max(0.0, min(1.0, float(speed_frac)))
    table = dict(fwd=(1, 0), back=(-1, 0), left=(0, 1), right=(0, -1), stop=(0, 0))
    a, b = table.get(direction, (0, 0))
    return a * f * float(max_v), b * f * float(max_w)


# ---------------------------------------------------------------------- map geometry (display frame: x right, y DOWN)
def fit_map(world_w, world_h, canvas_w, canvas_h, margin=12):
    """(scale px per metre, offset_x, offset_y) that fits a world_w x world_h arena in the canvas and centres it."""
    ww, wh = max(float(world_w), 1e-6), max(float(world_h), 1e-6)
    s = max(1e-6, min((canvas_w - 2 * margin) / ww, (canvas_h - 2 * margin) / wh))
    return s, (canvas_w - ww * s) / 2.0, (canvas_h - wh * s) / 2.0


def to_px(x, y, scale, ox, oy):
    return ox + x * scale, oy + y * scale


def heading_vec(heading_deg):
    """Unit vector in display coordinates for a display heading (0 = right, 90 = down)."""
    r = math.radians(heading_deg)
    return math.cos(r), math.sin(r)


# ---------------------------------------------------------------------- text
def fmt(v, nd=2, unit=""):
    """A number for a label; None / NaN show as '--' (unknown, never 0)."""
    if v is None:
        return "--"
    try:
        f = float(v)
    except (TypeError, ValueError):
        return "--"
    return "--" if not math.isfinite(f) else f"{f:.{nd}f}{unit}"


def status_text(tel):
    """One-paragraph state of the rover for the status panel."""
    if not tel:
        return "no telemetry yet"
    pose = tel.get("pose")
    ptxt = "pose: unknown" if not pose else (f"pose x {fmt(pose.get('x'))} y {fmt(pose.get('y'))} yaw {fmt(math.degrees(pose['yaw']) if pose.get('yaw') is not None else None, 0)} deg"
                                              f" (error +-{fmt((pose.get('err') or {}).get('a', pose.get('std')))} m, {(pose.get('err') or {}).get('level', 'unknown')})")
    return (f"mission {tel.get('mission') or '--'} (step {tel.get('step')}/{tel.get('steps')}), nav {tel.get('nav') or '--'}, target {tel.get('target')}\n"
            f"{ptxt}\n{tel.get('narrative') or ''}")


def link_text(state, now):
    """The connection line of the top bar and its colour name (green / amber / red)."""
    age = state.tel_age(now)
    if age is None:
        return "no telemetry", "red"
    if age > state.stale_s:
        return f"telemetry lost ({age:.1f} s old)", "red"
    g = state.guard()
    tx = (state.tel or {}).get("tx_kbps")
    mx = (state.tel or {}).get("max_kbps")
    rate = f", wrapper tx {fmt(tx, 0)} / {fmt(mx, 0)} kbps"
    if not g.get("link_ok"):
        return "rover does not hear the GUI" + rate, "amber"
    return f"connected{rate}", "green"
