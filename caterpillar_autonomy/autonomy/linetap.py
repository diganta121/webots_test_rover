"""LineTap: a small ring buffer of the text lines sent to / received from a serial board (dashboard traffic panel).

* O(1) per line (the sensor board sends ~3000 lines/s): a deque of at most `maxlen` entries, no scanning, no regex.
* Repeats are collapsed: a line that equals the previous line of the same direction (sequence numbers ignored) only
  raises that entry's counter, so `DRIVE,..,0,0 x 37` is one row at 20-50 Hz.
* `data_prefixes` lines (LiDAR points, IMU samples) are only counted, never stored; every other line is stored in full.
* Counters give lines per second for each direction, the last sequence number sent / acknowledged and the age of the
  last acknowledgement.
Thread safe (reader thread writes, dashboard thread reads).
"""
import collections
import threading
import time

_SEQ_AT_1 = ("DRIVE", "STOP", "PING", "PONG")        # DRIVE,seq,l,r   STOP,seq   PING,seq   PONG,seq
_SEQ_AT_2 = ("ACK",)                                # ACK,DRIVE,seq,l,r   ACK,STOP,seq


def _key_and_seq(text):
    """(collapse key, seq or None). The sequence number must not stop identical commands from collapsing."""
    i = text.find(",")
    if i < 0:
        return text, None
    cmd = text[:i]
    if cmd in _SEQ_AT_1:
        p = text.split(",", 2)
        if len(p) >= 2 and p[1].isdigit():
            return cmd + ("," + p[2] if len(p) > 2 else ""), int(p[1])
    elif cmd in _SEQ_AT_2:
        p = text.split(",", 3)
        if len(p) >= 3 and p[2].isdigit():
            return p[0] + "," + p[1] + ("," + p[3] if len(p) > 3 else ""), int(p[2])
    return text, None


class LineTap:
    def __init__(self, name="", maxlen=200, data_prefixes=(), simulated=False):
        self.name = name
        self.maxlen = maxlen
        self.data_prefixes = tuple(data_prefixes)
        self.simulated = simulated
        self.lines = collections.deque(maxlen=maxlen)
        self._lock = threading.Lock()
        self._id = 0
        self._ver = 0
        self._last = {}                                   # direction -> last stored entry (collapse target)
        self.total = {"TX": 0, "RX": 0}
        self.data_counts = collections.Counter()          # counted-only lines by prefix
        self._sec = int(time.monotonic())
        self._n = {"TX": 0, "RX": 0}
        self.rate = {"TX": 0.0, "RX": 0.0}
        self.seq_tx = None
        self.seq_ack = None
        self.t_ack = None
        self.t_tx = None
        self.t_rx = None
        self.last = {"TX": "", "RX": ""}

    # ------------------------------------------------------------ writers
    def tx(self, text, now=None):
        self._add("TX", text, now)

    def rx(self, text, now=None):
        self._add("RX", text, now)

    def _add(self, d, text, now):
        now = time.monotonic() if now is None else now
        s = int(now)
        if s != self._sec:                                 # roll the one-second counters
            same = s == self._sec + 1
            self.rate = {k: (float(v) if same else 0.0) for k, v in self._n.items()}
            self._n = {"TX": 0, "RX": 0}
            self._sec = s
        self._n[d] += 1
        self.total[d] += 1
        if d == "TX":
            self.t_tx = now
        else:
            self.t_rx = now
        if self.data_prefixes and text.startswith(self.data_prefixes):
            self.data_counts[text[: text.find(",")] if "," in text else text] += 1
            return
        key, seq = _key_and_seq(text)
        with self._lock:
            if seq is not None:
                if d == "TX":
                    self.seq_tx = seq
                else:
                    self.seq_ack, self.t_ack = seq, now
            self.last[d] = text
            self._ver += 1
            e = self._last.get(d)
            if e is not None and e["key"] == key and self.lines and e["id"] >= self.lines[0]["id"]:
                e["n"] += 1
                e["text"], e["t_last"], e["ver"] = text, now, self._ver
                return
            self._id += 1
            e = dict(id=self._id, dir=d, key=key, text=text, n=1, t=now, t_last=now, ver=self._ver)
            self.lines.append(e)
            self._last[d] = e

    # ------------------------------------------------------------ readers
    def snapshot(self, since=0, now=None):
        """Entries changed after version `since` (all of them for 0) plus the counters."""
        now = time.monotonic() if now is None else now
        with self._lock:
            reset = since > self._ver                      # the link was replaced (reconnect): the client starts over
            since = 0 if reset else since
            ents = [dict(e, age=round(now - e["t_last"], 2)) for e in self.lines if e["ver"] > since]
            ver = self._ver
        return dict(name=self.name, reset=reset, simulated=self.simulated, ver=ver, lines=ents, wall0=time.time() - time.monotonic(), rate_tx=self.rate["TX"], rate_rx=self.rate["RX"],
                    total_tx=self.total["TX"], total_rx=self.total["RX"], seq_tx=self.seq_tx, seq_ack=self.seq_ack,
                    ack_age=None if self.t_ack is None else round(now - self.t_ack, 2),
                    rx_age=None if self.t_rx is None else round(now - self.t_rx, 2), data=dict(self.data_counts),
                    first_id=self.lines[0]["id"] if self.lines else 0)

    def text_dump(self):
        """Plain text of the stored lines (copy to clipboard)."""
        with self._lock:
            rows = list(self.lines)
        base = time.time() - time.monotonic()
        return "\n".join(f"{time.strftime('%H:%M:%S', time.localtime(base + e['t']))}.{int((base + e['t']) % 1 * 1000):03d} {e['dir']} {e['text']}"
                         + (f"  x{e['n']}" if e["n"] > 1 else "") for e in rows)
