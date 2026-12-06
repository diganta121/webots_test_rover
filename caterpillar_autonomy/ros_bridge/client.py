"""Telemetry client for the ROS bridge: connects to the rover's TelemetryServer, reconnects by itself, keeps the hello message and
hands every other message to a callback. Uses the framing of autonomy/telemetry.py (read_frame / pack_json), nothing is copied."""
import socket
import threading
import time

from autonomy import auth
from autonomy.telemetry import pack_json, read_frame


class TelemetryClient:
    def __init__(self, host, port, on_message, channels=None, retry_s=1.0, token=None):
        self.token = auth.get_token(None) if token is None else token      # env CATERPILLAR_TOKEN (security.token_env); "" = none
        self.host, self.port, self.retry_s = host, int(port), retry_s
        self.on_message = on_message              # called as on_message(header, payload) on the reader thread
        self.channels = list(channels) if channels else None
        self.hello = None                         # the last hello message (cfg + camera model)
        self.cfg_msg = None
        self.connected = False
        self.reconnects = 0
        self._sock = None
        self._lock = threading.Lock()
        self._stop = False

    def start(self):
        threading.Thread(target=self._run, daemon=True, name="ros-bridge-client").start()
        return self

    def stop(self):
        self._stop = True
        self.connected = False
        try:
            self._sock.close()
        except (OSError, AttributeError):
            pass

    def send(self, msg):
        with self._lock:
            if self._sock is None or not self.connected:
                raise ConnectionError("rover not connected")
            try:
                self._sock.sendall(pack_json(msg))
            except OSError as e:
                self.connected = False
                raise ConnectionError(f"rover not connected: {e}") from e

    def estop(self):
        """Always honoured by the rover, from any client (TELEMETRY.md)."""
        self.send({"cmd": "estop"})

    def _run(self):
        while not self._stop:
            try:
                s = socket.create_connection((self.host, self.port), timeout=3.0)
                s.settimeout(None)
                s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                self._sock = s
                if self.token:
                    s.sendall(pack_json({"cmd": "auth", "token": self.token}))          # must be the first frame when the rover has a token
                self.connected = True
                if self.channels:
                    self.send({"cmd": "subscribe", "channels": self.channels})
                while not self._stop:
                    h, payload = read_frame(s)
                    if h.get("ch") == "hello":
                        self.hello = h
                    elif h.get("ch") == "cfg" and self.hello is not None:           # cfg re-sent when the config or camera model changed
                        self.hello = dict(self.hello, cfg=h["cfg"], camera=h.get("camera", self.hello.get("camera")))
                    self.on_message(h, payload)
            except (OSError, ValueError, ConnectionError):
                pass
            finally:
                try:
                    self._sock.close()
                except (OSError, AttributeError):
                    pass
                if self.connected:
                    self.reconnects += 1
                self.connected = False
            time.sleep(self.retry_s)
