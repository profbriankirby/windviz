"""
windviz.live.engine -- runs a source (windviz.live.sources) against the wall clock, so the turbine
moves in real time or faster, and keeps the latest frame for the page.

Time (windviz PLAN decision 9e): SPEED (1 to 3600) speeds up the SIMULATION -- the wind, its
direction, the controller, everything slow -- but never the drawing: the page always turns the rotor
at its real rate Omega (and, in later steps, sways the tower at its real frequency).  There is no
slow motion.  The time charts stretch their window with the speed, so traces cross the screen at the
same pace at any speed.
Clock: every wall-clock tick (about 1/120 s) the engine owes the source
  (wall time since the last tick) x speed      seconds of simulated time
and steps the source until it has caught up (at most MAX_STEPS_PER_TICK steps, so a slow source
falls behind the clock instead of freezing the computer; the page then shows the speed achieved).
A quasi-steady source (no dynamics, e.g. step 02's steady operating point) may declare max_dt_s, the
largest step that leaves its result unchanged; at high speed the engine then takes fewer, longer
steps (step(h) with dt_s <= h <= max_dt_s).  A dynamic source keeps its own dt_s.
Envelope: at 60 x real time each frame the page receives covers 2 s of simulated time, so sampling
one value per frame would alias fast cycles (1P, 3P loads) into false slow waves.  The engine
therefore keeps, for every signal, the minimum and maximum over all steps since the last frame was
sent ("env": {key: [min, max]}); the page draws them as a band under the line, as an oscilloscope
does.
Robustness: a source that raises, or returns a non-number, does not stop the engine: a failing
step pauses the run and the page shows the message; a bad signal value is sent as null and named in
the frame's warnings.  Your homework functions run inside sources, so this is what keeps a
half-finished function from crashing the view.
Packages: standard library, numpy.
"""

import inspect
import math
import threading
import time
import traceback

TICK_S = 1.0 / 120.0
MAX_STEPS_PER_TICK = 400
SPEED_MIN, SPEED_MAX = 1.0, 3600.0     # simulated seconds per wall second (no slow motion)


class Engine:
    def __init__(self, source, speed=1.0):
        self.source = source
        self.speed = float(min(max(float(speed), SPEED_MIN), SPEED_MAX))
        self.paused = False
        self._env = {}                         # signal -> [min, max] since the last frame sent
        try:                                   # long steps only if step() accepts a step length
            self._takes_h = len(inspect.signature(source.step).parameters) >= 1
        except (TypeError, ValueError):
            self._takes_h = False
        self._rate = [time.perf_counter(), 0.0, None]   # wall start, sim t at start, achieved speed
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
                self.speed = float(min(max(float(msg["value"]), SPEED_MIN), SPEED_MAX))
                self._rate = [time.perf_counter(), self._t(), None]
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
                    h = self._step_size(owed)
                    n = int(owed / h)
                    if n > MAX_STEPS_PER_TICK:
                        self.lag_s += (n - MAX_STEPS_PER_TICK) * h
                        n = MAX_STEPS_PER_TICK
                        owed = 0.0
                    else:
                        owed -= n * h
                    if n:
                        self._advance(n, h)
                    self._measure(now)
                else:
                    owed = 0.0
                    self._publish(self._frame["state"] if self._frame else None)
            last = now

    def _step_size(self, owed):
        """Step length (s): the source's dt_s, or for a quasi-steady source (max_dt_s) a longer
        step so that one tick needs at most about MAX_STEPS_PER_TICK / 4 steps."""
        dt = self.source.dt_s
        big = getattr(self.source, "max_dt_s", None)
        if not big or big <= dt or not self._takes_h:
            return dt
        return min(big, max(dt, owed / (MAX_STEPS_PER_TICK / 4)))

    def _t(self):
        return self._frame["state"].get("t_s", 0.0) if self._frame else 0.0

    def _measure(self, now):
        """The speed actually achieved over the last second or more (simulated s per wall s)."""
        w0, t0, _ = self._rate
        if now - w0 >= 1.0:
            t = self._t()
            self._rate = [now, t, (t - t0) / (now - w0)]

    def _advance(self, n, h=None):
        state = None
        quasi = h is not None and h != self.source.dt_s
        try:
            for _ in range(n):
                state = self.source.step(h) if quasi else self.source.step()
                self._envelope(state)
        except Exception as e:
            self.error = "%s: %s" % (type(e).__name__, e)
            self.paused = True
            traceback.print_exc()
            state = self._frame["state"] if self._frame else None
        self._publish(state)

    def _envelope(self, state):
        for k, v in state.get("values", {}).items():
            try:
                f = float(v)
            except (TypeError, ValueError):
                continue
            if not math.isfinite(f):
                continue
            e = self._env.get(k)
            if e is None:
                self._env[k] = [f, f]
            else:
                if f < e[0]:
                    e[0] = f
                if f > e[1]:
                    e[1] = f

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
                       "achieved": self._rate[2], "error": self.error,
                       "lag_s": round(self.lag_s, 2), "warnings": warn, "wall_s": time.time()}

    def frame(self):
        with self._lock:
            return self._frame

    def take_frame(self):
        """The latest frame plus, per signal, [min, max] over every step since the last call
        (then starts a new interval).  The page's stream calls this once per frame sent; a
        signal that did not change carries no envelope."""
        with self._lock:
            if self._frame is None:
                return None
            env = {k: e for k, e in self._env.items() if e[1] > e[0]}
            self._env = {}
            return dict(self._frame, env=env)
