"""
windviz.live.sources -- what drives the live view: a SOURCE advances the turbine in time and reports
its state and signals.  The engine (windviz.live.engine) calls a source; the page draws what it gets.

The source interface (any object with these attributes works; later build-up steps add sources
driven by your homework functions -- your controller, your loads, your yaw controller):
  dt_s              time step of the source (s)
  channels          {key: {"label", "sym", "unit", "family"}} ("sym": an ASCII symbol such as "Omega"
                    or "V_tip", shown as a Greek letter with a subscript): the signals it reports; "family" names the
                    course family whose functions compute it (None for plain kinematics)
  inputs            [{"key", "label", "unit", "min", "max", "step", "value"}]: settings the page
                    shows as sliders; set(key, value) changes one
  reset()           back to the start
  step()            advance one dt_s; returns the state dict:
                      t_s, psi_deg (azimuth of blade 1, see windviz.live.mesh), omega_deg_s (its
                      rate, used by the page to draw smoothly between frames), pitch_deg (list, one
                      per blade), yaw_deg (NACELLE POSITION: the compass direction the rotor
                      faces, deg clockwise from north, the SCADA convention), optionally
                      wind_from_deg (the direction the wind comes from; the page's compass shows
                      it), values {channel key: number}
A source must never need the page: it is plain Python and runs (and can be tested) without it.
Units: SI; angles in deg; rotor speed in rpm where named.  Packages: numpy.
"""

import numpy as np


class ConstantSpeed:
    """The rotor turning at a constant speed (build-up step 01): kinematics only.
      azimuth psi(t) = psi0 - Omega t    (clockwise seen from upwind)
      tip speed      V_tip = Omega R
      blade passing  f_3P = B Omega / (2 pi)   (the frequency at which blades pass the tower)
    """

    def __init__(self, R_m, B, rpm, dt_s=0.02, pitch_deg=0.0, rpm_max=None, yaw_deg=225.0):
        self.R, self.B, self.dt_s = float(R_m), int(B), float(dt_s)
        self.rpm0, self.pitch0, self.yaw0 = float(rpm), float(pitch_deg), float(yaw_deg) % 360.0
        top = rpm_max or max(2.0 * rpm, 1.0)
        self.inputs = [{"key": "rpm", "label": "rotor speed", "unit": "rpm", "min": 0.0,
                        "max": round(top, 2), "step": 0.05, "value": round(float(rpm), 2)},
                       {"key": "pitch", "label": "blade pitch", "unit": "deg", "min": -5.0,
                        "max": 90.0, "step": 0.5, "value": float(pitch_deg)},
                       {"key": "yaw", "label": "nacelle position (rotor faces)", "unit": "deg",
                        "min": 0.0, "max": 359.0, "step": 1.0, "value": round(self.yaw0, 1)}]
        self.channels = {
            "rpm": {"label": "rotor speed", "sym": "Omega", "unit": "rpm", "family": None},
            "tip_speed": {"label": "tip speed", "sym": "V_tip", "unit": "m/s", "family": None},
            "azimuth": {"label": "azimuth of blade 1", "sym": "psi_1", "unit": "deg", "family": None},
            "f_1P": {"label": "rotor frequency", "sym": "f_1P", "unit": "Hz", "family": None},
            "f_3P": {"label": "blade-passing frequency", "sym": "f_%dP" % self.B, "unit": "Hz", "family": None},
            "yaw": {"label": "nacelle position", "sym": "phi_nac", "unit": "deg", "family": None},
        }
        self.reset()

    def set(self, key, value):
        """Change a setting from the page (rotor speed in rpm, pitch in deg)."""
        if key == "rpm":
            self.rpm = float(np.clip(value, 0.0, self.inputs[0]["max"]))
        elif key == "pitch":
            self.pitch = float(np.clip(value, -5.0, 90.0))
        elif key == "yaw":
            self.yaw = float(value) % 360.0

    def reset(self):
        self.t, self.psi = 0.0, 90.0           # blade 1 starts pointing up
        self.rpm, self.pitch, self.yaw = self.rpm0, self.pitch0, self.yaw0

    def step(self):
        om = self.rpm * 6.0                     # rotor speed (deg/s): rpm x 360/60
        self.t += self.dt_s
        self.psi = (self.psi - om * self.dt_s) % 360.0
        f1 = self.rpm / 60.0                    # 1P (Hz)
        return {"t_s": self.t, "psi_deg": self.psi, "omega_deg_s": -om,
                "pitch_deg": [self.pitch] * self.B, "yaw_deg": self.yaw,
                "wind_from_deg": self.yaw,      # step 01 has no wind: shown aligned with the rotor
                "values": {"rpm": self.rpm, "tip_speed": self.rpm * np.pi / 30.0 * self.R,
                           "azimuth": self.psi, "f_1P": f1, "f_3P": self.B * f1, "yaw": self.yaw}}
