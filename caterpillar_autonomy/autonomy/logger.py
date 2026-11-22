import json
import os
import time


class RunLogger:
    """JSON-lines log: one record per ~0.2 s plus events. Keeps a log from every stage (review rule)."""

    def __init__(self, directory, stage, profile):
        os.makedirs(directory, exist_ok=True)
        name = time.strftime("%Y%m%d_%H%M%S") + f"_stage{stage}_{profile}.jsonl"
        self.path = os.path.join(directory, name)
        self.f = open(self.path, "a", encoding="utf-8")
        self._last = 0.0
        self.recent = []            # last events for the dashboard

    def event(self, t, msg):
        self.recent.append((round(t, 2), msg))
        self.recent = self.recent[-60:]
        self.f.write(json.dumps({"t": round(t, 3), "event": msg}) + "\n")
        self.f.flush()

    def sample(self, t, status):
        if t - self._last < 0.2:
            return
        self._last = t
        self.f.write(json.dumps({"t": round(t, 3), **status}, default=str) + "\n")

    def close(self):
        try:
            self.f.close()
        except Exception:
            pass
