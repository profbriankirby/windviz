"""
windviz.live.engine -- runs a source (windviz.live.sources) against the wall clock, so the turbine
moves in real time (or faster or slower), and keeps the latest frame for the page.

Clock: every wall-clock tick (about 1/120 s) the engine owes the source
  (wall time since the last tick) x speed      seconds of simulated time
and calls source.step() until it has caught up (at most MAX_STEPS_PER_TICK steps, so a slow source
falls behind the clock instead of freezing the computer; the page then shows the lag).
Robustness: a source that raises, or returns a non-number, does not stop the engine: a failing
step pauses the run and the page shows the message; a bad signal value is sent as null and named in
the frame's warnings.  Your homework functions run inside sources, so this is what keeps a
half-finished function from crashing the view.
Packages: standard library, numpy.
"""

import math
import threading
import time
import traceback

TICK_S = 1.0 / 120.0
MAX_STEPS_PER_TICK = 400


class Engine:
    def __init__(self, source, speed=1.0):
        self.source = source
        self.speed = float(speed)
        self.paused = False
        self.error = None
        self.lag_s = 0.0
        self._lock = threading.Lock()
        self._frame = None
        self._stop = threading.Event()
        self._thread = None
        self._advance(1)                      # a first frame before the page asks

    # -- control from the page ------------------------------------------------
    def control(self, msg):
        """Apply one control message from the page: {"cmd": "pause" | "play" | "reset" |
        "speed" | "set", "value": ..., "key": ...}.  Returns a short reply text."""
        cmd = msg.get("cmd")
        with self._lock:
            if cmd == "pause":
                self.paused = True
            elif cmd == "play":
                self.paused, self.error = False, None
            elif cmd == "reset":
                self.source.reset()
                self.error, self.lag_s = None, 0.0
            elif cmd == "speed":
                self.speed = float(min(max(float(msg["value"]), 0.01), 1000.0))
            elif cmd == "set":
                try:
                    self.source.set(msg["key"], float(msg["value"]))
                except Exception as e:                    # a bad setting must not stop the run
                    return "could not set %s: %s" % (msg.get("key"), e)
            else:
                return "unknown command %r" % cmd
        return "ok"

    # -- running ----------------------------------------------------------------
    def start(self):
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def stop(self):
        self._stop.set()

    def _run(self):
        last = time.perf_counter()
        owed = 0.0
        while not self._stop.is_set():
            time.sleep(TICK_S)
            now = time.perf_counter()
            with self._lock:
                if not self.paused and self.error is None:
                    owed += (now - last) * self.speed
                    n = int(owed / self.source.dt_s)
                    if n > MAX_STEPS_PER_TICK:
                        self.lag_s += (n - MAX_STEPS_PER_TICK) * self.source.dt_s
                        n = MAX_STEPS_PER_TICK
                        owed = 0.0
                    else:
                        owed -= n * self.source.dt_s
                    if n:
                        self._advance(n)
                else:
                    owed = 0.0
                    self._publish(self._frame["state"] if self._frame else None)
            last = now

    def _advance(self, n):
        state = None
        try:
            for _ in range(n):
                state = self.source.step()
        except Exception as e:
            self.error = "%s: %s" % (type(e).__name__, e)
            self.paused = True
            traceback.print_exc()
            state = self._frame["state"] if self._frame else None
        self._publish(state)

    def _publish(self, state):
        if state is None:
            return
        vals, warn = {}, []
        for k, v in state.get("values", {}).items():
            try:
                f = float(v)
                ok = math.isfinite(f)
            except (TypeError, ValueError):
                ok = False
            vals[k] = f if ok else None
            if not ok:
                warn.append("%s is not a finite number" % k)
        clean = dict(state, values=vals)
        self._frame = {"state": clean, "paused": self.paused, "speed": self.speed,
                       "error": self.error, "lag_s": round(self.lag_s, 2), "warnings": warn,
                       "wall_s": time.time()}

    def frame(self):
        with self._lock:
            return self._frame
