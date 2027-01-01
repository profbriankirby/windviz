"""
windviz.live.costs -- level 10b: the COST OF ENERGY of the running turbine, by YOUR module-AA
functions.

Purpose
-------
Level 10 counted the fatigue life the loads spend; level 10b puts a price on it.  At start-up your
module-AA functions price the turbine, its annual energy at a real site and its levelized cost of
energy (LCOE).  While the view runs, the energy the turbine makes is counted and valued at that
LCOE, and the design life its tower spends (level 10) is valued at the tower's share of the capital
cost: the FATIGUE COST PER MWh.  Beside it, the undamped twin (level 08) in the same wind, so the
dampers' worth is read in dollars per MWh.

Method (NREL cost and scaling model, Fingersh et al. 2006 with the 2015 update; Stehly et al. 2024,
NREL/TP-5000-91775 (the 2024 cost review); course module AA; full statements in AA's starter)
------
At start-up (homework.cost_data, once):
  turbine_cost    capital cost of each of 19 components (USD) from D, rating, hub height, rated
                  rotor torque and blade count, times the calibration (and offshore) factor
  power_curve     P(U) = min(1/2 rho (pi D^2 / 4) C_P eta U^3, P_r) between cut-in and cut-out
  aep             net annual energy E_yr (MWh) from the site's Weibull rose at hub height (power-law
                  shear), minus wake and other losses
  plant_lcoe      one turbine's capital cost CapEx, annual cost C_yr = FCR CapEx + OpEx and
                      LCOE = C_yr / E_yr                                          (USD/MWh)
  uncertainty     P90 energy E_90 = E_yr (1 - 1.282 sigma) (sigma: root sum of squares of the
                  independent uncertainties), LCOE at P50 and P90, the tornado of LCOE with each of
                  CapEx, FCR, OpEx and energy changed by +/- delta
While it runs (every step dt):
  energy made     E += P_el dt                                                  (MWh)
  its worth       E x LCOE_P50                                                  (USD)
  fatigue cost    C_fat = C_tower x t_used / t_life                             (USD)
                  t_used: the design life the tower-base weld has used (level 10: sum of D dt), t_life
                  the design life (20 years 5-MW, 25 years 15-MW), C_tower your turbine_cost's tower
  per MWh         c_fat = C_fat / E                                             (USD/MWh)
  as designed     c_fat,design = C_tower / (t_life_years x E_yr): the tower's cost spread evenly
                  over the energy of its design life (a dotted line on the chart); c_fat above it
                  means the tower is being used up faster, per MWh, than the design allowed
Simplifications (stated on the page): a "damage x part cost" fatigue cost is a common simplification in
economic control studies (e.g. the load-cost trade-offs of wind-farm control), not a standard method;
only the tower base has an S-N detail here (level 10), so the blades' fatigue is not priced; the
turbine's cost model is the course's (NREL's cost and scaling model, recalibrated to the 2024
review), not a vendor price; one turbine's share of the site's farm (array cable and lease scaled
by D and D^2).

Inputs: the source of level 10 (fatigue.FatigueLife inside) or any level below it, and
homework.cost_data's result.  Units: MWh, USD (k USD and USD/MWh on the page), h, years.
Packages: numpy (through the inner layers).
"""

# ---------------------------------------------------------------------------
# 0. Imports
# ---------------------------------------------------------------------------
from windviz.live import sources


class CostOfEnergy:
    """The cost of energy (module header).  inner: the level-10 source (or an earlier one); cd:
    homework.cost_data's result."""

    FORWARD = sources.BladeLoads.FORWARD

    # ------------------------------------------------------------------
    # 1. Set-up: the prices found at start-up, the signals
    # ------------------------------------------------------------------
    def __init__(self, inner, cd):
        object.__setattr__(self, "inner", inner)
        from windviz.live import fatigue, layer
        self.cd = cd
        self.fl = layer(inner, fatigue.FatigueLife)
        self.dt_s, self.yaw0 = inner.dt_s, inner.yaw0
        self.groups = dict(getattr(inner, "groups", {}))
        self.inputs = list(inner.inputs)
        twin = self.fl is not None and self.fl.twin_td is not None
        life = cd["life_years"]
        # the design fatigue cost per MWh: the tower's cost over the energy of its design life
        self.c_design = cd["tower_usd"] / (life * cd["net_MWh"])
        A = "AA"
        ch = dict(inner.channels)
        ch.update({
            "E_MWh": {"label": "energy made since the view started", "sym": "E", "unit": "MWh", "family": A, "min": 0.0},
            "worth_k": {"label": "its worth at your LCOE (P50, %.0f USD/MWh)" % cd["lcoe_P50"], "sym": "E LCOE",
                        "unit": "k USD", "family": A, "min": 0.0},
            "lcoe": {"label": "your levelized cost of energy at %s (P50)" % cd["site_name"], "sym": "LCOE",
                     "unit": "USD/MWh", "family": A, "min": 0.0,
                     "max": round(1.3 * cd["lcoe_P90"], -1) or None}})
        if self.fl is not None:
            ch.update({
                "fat_usd": {"label": "fatigue cost of the tower since the view started (tower cost x design life used)",
                            "sym": "C_fat", "unit": "USD", "family": A, "min": 0.0},
                "fat_per_MWh": {"label": "fatigue cost per MWh made (tower cost x life used / energy; a simplification)",
                                "sym": "c_fat", "unit": "USD/MWh", "family": A, "min": 0.0,
                                "max": 2.0 * self.c_design,        # fixed scale: twice "as designed"
                                "ref": {"value": self.c_design, "label": "as designed %.2f" % self.c_design,
                                        "place": "title"}}})
            if twin:
                ch.update({
                    "fat_usd_twin": {"label": "undamped twin: fatigue cost of the tower since the view started",
                                     "sym": "C_fat,twin", "unit": "USD", "family": A, "min": 0.0},
                    "fat_per_MWh_twin": {"label": "undamped twin: fatigue cost per MWh made", "sym": "c_fat,twin",
                                         "unit": "USD/MWh", "family": A, "min": 0.0, "max": 2.0 * self.c_design}})
        self.channels = ch
        if self.fl is not None:
            self.groups.update({
                "fatigue cost per MWh": {"label": "tower fatigue cost per MWh (dotted: as designed)",
                                         "members": ["fat_per_MWh"] + (["fat_per_MWh_twin"] if twin else []),
                                         "names": ["this turbine"] + (["undamped twin"] if twin else [])},
                "fatigue cost": {"label": "tower fatigue cost since the view started",
                                 "members": ["fat_usd"] + (["fat_usd_twin"] if twin else []),
                                 "names": ["this turbine"] + (["undamped twin"] if twin else [])}})
        self.reset_cost()

    # attribute handling as in sources.BladeLoads: the inner source does the simulating
    def __getattr__(self, name):
        return getattr(object.__getattribute__(self, "inner"), name)

    def __setattr__(self, name, value):
        object.__setattr__(self, name, value)
        if name in self.FORWARD:
            setattr(self.inner, name, value)

    # ------------------------------------------------------------------
    # 2. Controls
    # ------------------------------------------------------------------
    def set(self, key, value):
        self.inner.set(key, value)

    def reset(self):
        self.inner.reset()
        self.reset_cost()

    def reset_dyn(self):
        self.inner.reset_dyn()
        self.reset_cost()

    def reset_cost(self):
        self.E = 0.0                                                # energy made (MWh)

    def cost_setup(self):
        """What the 'cost' inset draws (fixed at start-up): the components' costs, the LCOE at P50
        and P90 and the tornado, and the reference numbers."""
        c = self.cd
        keep = ("components", "cost_usd", "turbine_usd", "rotor_usd", "nacelle_usd", "tower_usd", "net_MWh",
                "P90_MWh", "sigma", "CF", "capex_usd", "annual_cost_usd", "lcoe_P50", "lcoe_P90", "tornado_low",
                "tornado_high", "tornado_names", "delta", "life_years", "site_name", "fcr", "opex_usd_yr")
        return dict({k: c[k] for k in keep}, c_design=self.c_design, fatigue=self.fl is not None)

    # ------------------------------------------------------------------
    # 3. One step
    # ------------------------------------------------------------------
    def step(self):
        st = self.inner.step()
        v = st["values"]
        c = self.cd
        self.E += max(0.0, float(v.get("power_MW", 0.0))) * self.dt_s / 3600.0      # MW x h = MWh
        v["E_MWh"] = self.E
        v["worth_k"] = self.E * c["lcoe_P50"] / 1e3
        v["lcoe"] = c["lcoe_P50"]
        if self.fl is not None:
            t_life_h = c["life_years"] * 365.25 * 24.0                             # design life (h)
            v["fat_usd"] = c["tower_usd"] * float(v.get("used_h", 0.0)) / t_life_h
            v["fat_per_MWh"] = v["fat_usd"] / self.E if self.E > 1e-3 else 0.0
            if "used_h_twin" in v:
                v["fat_usd_twin"] = c["tower_usd"] * float(v["used_h_twin"]) / t_life_h
                v["fat_per_MWh_twin"] = v["fat_usd_twin"] / self.E if self.E > 1e-3 else 0.0
        return st
