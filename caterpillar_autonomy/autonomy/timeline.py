"""Transition timeline: every change of the mission state and of the navigator state, with the time and the reason.

The navigator and the mission call `Timeline.add(...)` AT THE PLACE where a state changes (navigator._go / _sub, mission._to),
so nothing is lost between two dashboard polls (the page used to diff the state every 300 ms and missed fast changes). The
dashboard asks for the entries after a cursor (`since(seq)`), shows them as a list and replays the highlight through every
one of them in order.

Entries: dict(seq, t, which="nav"|"mission", frm, to, why, mission, step, target, ...extra). `frm` / `to` are node ids of
fsm_spec (navigator: VISUAL ... SEARCH_SWEEP ... GOTO_SPOT; mission: GOTO, PAUSE ...). A ring of `maxlen` entries is kept.
"""
import collections
import itertools

MAXLEN = 200
_epochs = itertools.count(1)


class Timeline:
    def __init__(self, maxlen=MAXLEN):
        self.ring = collections.deque(maxlen=maxlen)
        self.seq = 0                      # sequence number of the newest entry (0 = none yet)
        self.now = 0.0                    # the core sets this at the start of every control step
        self.ctx = lambda: {}             # extra fields for every entry (mission state, step, target): set by the core
        self.epoch = next(_epochs)        # a new timeline (core rebuilt) has a new epoch: the page starts again

    def add(self, which, frm, to, why="", **extra):
        self.seq += 1
        e = dict(seq=self.seq, t=round(float(self.now), 2), which=which, frm=frm, to=to, why=str(why))
        try:
            e.update(self.ctx())
        except Exception:
            pass
        e.update(extra)
        self.ring.append(e)
        return e

    def since(self, cursor=0):
        """(entries with seq > cursor, number of entries that were dropped from the ring since the cursor)."""
        cursor = max(int(cursor or 0), 0)
        if cursor > self.seq:             # a cursor from before a rebuild
            cursor = 0
        out = [e for e in self.ring if e["seq"] > cursor]
        first = self.ring[0]["seq"] if self.ring else self.seq + 1
        lost = max(first - cursor - 1, 0) if self.seq > cursor else 0
        return out, lost
