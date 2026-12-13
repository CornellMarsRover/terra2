"""CAD-linkage-derived suspension force law (SI units, simulation only)."""

from bisect import bisect_right
from dataclasses import dataclass
import json
from math import isfinite
from pathlib import Path

REFERENCE = Path(__file__).with_name("suspension_fourbar_reference.json")
CORNERS = ("front_left", "front_right", "rear_left", "rear_right")


@dataclass(frozen=True)
class Profile:
    spring_n_m: float
    preload_m: float
    compression_n_s_m: float
    rebound_n_s_m: float
    extended_m: float
    compressed_m: float
    corner_unsprung_kg: float
    tire_stiffness_n_m: float
    tire_damping_n_s_m: float
    tire_max_deflection_m: float
    max_wheel_force_n: float
    calibrated: bool = False

    def __post_init__(self):
        data = {k: v for k, v in vars(self).items() if k != "calibrated"}
        if not all(type(x) in (float, int) and isfinite(x) and x >= 0 for x in data.values()):
            raise ValueError("Expected finite, nonnegative suspension profile inputs")
        if not (.07 <= self.compressed_m < self.extended_m <= .4):
            raise ValueError("Shock lengths must be ordered and in metres")
        if not (0.5 <= self.corner_unsprung_kg <= 10 and 0 < self.tire_max_deflection_m <= .040):
            raise ValueError("Unsprung mass or tire deflection outside model envelope")
        if not (0 <= self.preload_m <= .060 and 0 < self.spring_n_m <= 100_000
                and 0 < self.tire_stiffness_n_m <= 100_000
                and max(self.compression_n_s_m, self.rebound_n_s_m, self.tire_damping_n_s_m) <= 2_000):
            raise ValueError("Spring or damping outside the simulated operating envelope")
        if not 0 < self.max_wheel_force_n <= 4_000 or self.calibrated is not False:
            raise ValueError("Use a bounded, explicitly uncalibrated suspension profile")

    @classmethod
    def read(cls, path):
        return cls(**json.loads(Path(path).read_text(encoding="utf-8")))


class FourBar:
    """Use C1 Hermite interpolation so force and motion ratio share one curve."""

    def __init__(self, rows):
        self.rows = tuple(tuple(map(float, row)) for row in rows)
        self.q, self.length, self.ratio = zip(*self.rows, strict=True)
        if not (len(self.rows) >= 3 and all(isfinite(v) for r in self.rows for v in r)
                and all(a < b for a,b in zip(self.q,self.q[1:]))
                and all(a > b for a,b in zip(self.length,self.length[1:]))
                and all(r > 0. for r in self.ratio)):
            raise ValueError("Invalid or nonmonotone four-bar profile")
        # Bound derivative maxima economically: a cubic has a quadratic derivative.
        self.coefficients = []
        for i in range(len(self.q)-1):
            d = self.q[i+1]-self.q[i]
            y0,y1 = self.length[i:i+2]
            m0,m1 = (-d*r for r in self.ratio[i:i+2])
            c = 3*(y1-y0)-2*m0-m1
            b = 2*(y0-y1)+m0+m1
            turning = -c/(3*b) if abs(b)>1e-14 else -1.
            if 0.<turning<1. and (m0+turning*(2*c+turning*3*b)) >= 0.:
                raise ValueError("Nonmonotone Hermite suspension interval")
            self.coefficients.append((d, y0, m0, c, b))

    @classmethod
    def read(cls, path=REFERENCE):
        return cls(json.loads(Path(path).read_text(encoding="utf-8"))["profile"])

    def properties(self, q):
        q = min(self.q[-1],max(self.q[0],q))
        i = min(len(self.coefficients)-1,bisect_right(self.q,q)-1)
        span,y,m,c,b = self.coefficients[i]
        z = (q-self.q[i])/span
        return y+z*(m+z*(c+z*b)), -(m+z*(2*c+3*z*b))/span

    def inverse(self, length):
        lo,hi = self.q[0],self.q[-1]
        for _ in range(36):
            mid = (lo+hi)*.5
            if self.properties(mid)[0] > length:
                lo=mid
            else:
                hi=mid
        return (lo+hi)*.5

    def travel(self, cfg):
        lo = self.q[0] if cfg.extended_m >= self.length[0] else self.inverse(cfg.extended_m)
        hi = self.q[-1] if cfg.compressed_m <= self.length[-1] else self.inverse(cfg.compressed_m)
        if not lo < 0 < hi or hi-lo < .018:
            raise ValueError("Shock stops must bracket the exported CAD wheel reference")
        return lo,hi


def wheel_force(linkage, cfg, bump_m, bump_rate_m_s):
    """Return force acting down on wheel for positive values; not wheel normal load."""
    length,r = linkage.properties(bump_m)
    stroke = max(0., min(cfg.extended_m-cfg.compressed_m, cfg.extended_m-length))
    c = cfg.compression_n_s_m if bump_rate_m_s >= 0 else cfg.rebound_n_s_m
    # The shock velocity is r*qdot and virtual work maps axial force by r again.
    force = r*(cfg.spring_n_m*max(0.,cfg.preload_m+stroke) + c*r*bump_rate_m_s)
    return min(cfg.max_wheel_force_n,max(-cfg.max_wheel_force_n,force))
