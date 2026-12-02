"""Magic Formula tyre with combined slip and load sensitivity.  MODELLED (typical coefficients, spec files).

Pure slip (Pacejka's Magic Formula, [Pac] ch. 4, simplified: constant B, C, E):
    F0(s) = D * Fz * mu * (1 + ls * (Fz / Fz0 - 1)) * sin(C * atan(B s - E (B s - atan(B s))))
with s = longitudinal slip kappa or slip angle alpha (rad). D is the peak friction coefficient at the
nominal load, `ls` the load sensitivity d(mu)/d(Fz/Fz0), mu an external surface scale.

Combined slip by the similarity / friction-ellipse method ([Pac] ch. 4.2, [M&M] ch. 2 nondimensional tyre):
the slips are normalised by the slip at the pure-slip peak, sx = kappa / kappa_peak, sy = alpha / alpha_peak,
s = hypot(sx, sy), and
    Fx =  (sx / s) * Fx0(s * kappa_peak),   Fy = -(sy / s) * Fy0(s * alpha_peak)
This reduces exactly to the pure curves for pure slip, has the pure-slip slopes at the origin and puts
the force on the ellipse (Fx/Fx_max)^2 + (Fy/Fy_max)^2 = 1 when s = 1.

Sign convention (ISO 8855 wheel frame): kappa > 0 drives (Fx > 0); a positive slip angle (wheel velocity
pointing to the left of the wheel heading) gives a NEGATIVE lateral force.

Not modelled: camber thrust, turn slip, temperature, wear; the pneumatic trail is a linear fall-off.
"""
from __future__ import annotations

import math

import numpy as np
from scipy.optimize import brentq

_MIN_LOAD_FACTOR = 0.3      # floor on the load-sensitivity factor (numerical guard far outside the data)


def _peak_slip(B: float, C: float, E: float) -> float:
    """Slip at which the Magic Formula peaks: C * atan(g) = pi/2 with g = Bx - E (Bx - atan Bx)."""
    if C <= 1.0:
        return float("inf")
    g = math.tan(math.pi / (2 * C))
    return brentq(lambda x: x - E * (x - math.atan(x)) - g, 0.0, 1e3 * g + 10.0) / B


class Tyre:
    """One tyre parameter set; `forces` is scalar and fast (called 4x per step by the vehicle model)."""

    def __init__(self, mf_lateral: dict, mf_longitudinal: dict, nominal_load: float | None = None,
                 load_sensitivity: float = 0.0, pneumatic_trail: float = 0.0):
        self.By, self.Cy, self.Dy, self.Ey = (float(mf_lateral[k]) for k in "BCDE")
        self.Bx, self.Cx, self.Dx, self.Ex = (float(mf_longitudinal[k]) for k in "BCDE")
        self.fz0 = float(nominal_load) if nominal_load else 1.0
        self.ls = float(load_sensitivity) if nominal_load else 0.0
        self.trail0 = float(pneumatic_trail)
        self.alpha_peak = _peak_slip(self.By, self.Cy, self.Ey)
        self.kappa_peak = _peak_slip(self.Bx, self.Cx, self.Ex)

    @classmethod
    def from_spec(cls, sp: dict) -> "Tyre":
        """Build from a vehicle spec: car `tyres` section or RC `wheels` section (+ `sim.pneumatic_trail`)."""
        t = sp["tyres"] if "tyres" in sp else sp["wheels"]
        return cls(t["mf_lateral"], t["mf_longitudinal"], t.get("nominal_load"), t.get("load_sensitivity", 0.0),
                   sp.get("sim", {}).get("pneumatic_trail", 0.0))

    # ---- scalar fast path -------------------------------------------------------------------------
    def load_factor(self, fz: float) -> float:
        f = 1.0 + self.ls * (fz / self.fz0 - 1.0)
        return f if f > _MIN_LOAD_FACTOR else _MIN_LOAD_FACTOR

    def forces(self, kappa: float, alpha: float, fz: float, mu: float = 1.0):
        """(Fx, Fy, s) in the wheel frame for slip ratio, slip angle (rad) and load (N). s is the
        normalised combined slip (1 = at the friction peak)."""
        if fz <= 0.0:
            return 0.0, 0.0, 0.0
        sx = kappa / self.kappa_peak
        sy = alpha / self.alpha_peak
        s = math.sqrt(sx * sx + sy * sy)
        peak = mu * fz * (1.0 + self.ls * (fz / self.fz0 - 1.0))
        if peak < _MIN_LOAD_FACTOR * mu * fz:
            peak = _MIN_LOAD_FACTOR * mu * fz
        if s < 1e-9:
            return self.Bx * self.Cx * self.Dx * peak * kappa, -self.By * self.Cy * self.Dy * peak * alpha, s
        x = self.Bx * s * self.kappa_peak
        fx0 = self.Dx * math.sin(self.Cx * math.atan(x - self.Ex * (x - math.atan(x))))
        y = self.By * s * self.alpha_peak
        fy0 = self.Dy * math.sin(self.Cy * math.atan(y - self.Ey * (y - math.atan(y))))
        return peak * fx0 * sx / s, -peak * fy0 * sy / s, s

    def trail(self, s: float) -> float:
        """Pneumatic trail (m): trail0 at zero slip falling linearly to zero at the force peak (s = 1)."""
        return self.trail0 * (1.0 - s) if s < 1.0 else 0.0

    # ---- numpy helpers (plots, analytic checks) ---------------------------------------------------
    def pure_fy(self, alpha, fz, mu: float = 1.0):
        """Magnitude-signed pure lateral curve F0(alpha) (positive for positive alpha), numpy-capable."""
        y = self.By * np.asarray(alpha, dtype=float)
        return (mu * fz * np.maximum(1.0 + self.ls * (fz / self.fz0 - 1.0), _MIN_LOAD_FACTOR) * self.Dy
                * np.sin(self.Cy * np.arctan(y - self.Ey * (y - np.arctan(y)))))

    def pure_fx(self, kappa, fz, mu: float = 1.0):
        x = self.Bx * np.asarray(kappa, dtype=float)
        return (mu * fz * np.maximum(1.0 + self.ls * (fz / self.fz0 - 1.0), _MIN_LOAD_FACTOR) * self.Dx
                * np.sin(self.Cx * np.arctan(x - self.Ex * (x - np.arctan(x)))))

    def cornering_stiffness(self, fz: float, mu: float = 1.0) -> float:
        """dFy/dalpha at the origin (N/rad) = B*C*D*Fz*mu*load_factor."""
        return self.By * self.Cy * self.Dy * mu * fz * self.load_factor(fz)

    def slip_stiffness(self, fz: float, mu: float = 1.0) -> float:
        return self.Bx * self.Cx * self.Dx * mu * fz * self.load_factor(fz)
