"""ARM-0610 calibration primitives. No driver or hardware connection."""

from dataclasses import dataclass
from math import isfinite

import numpy as np


# Rail and pad faces from the registered ARM-0617 installed assembly, in the
# existing wrist flange coordinates. x=forward, y=positive rail, z=x cross y.
WRIST_TO_GRIPPER = np.array([
    [0.974434108851, -0.223336913136, 0.024470201033, .059138244295],
    [-0.068266280990, -0.398082341687, -0.914806080061, -.001515891543],
    [0.214051120967, 0.889747757776, -0.403151392339, .007029298434],
    [0., 0., 0., 1.],
])
REFERENCE_GAP_M = .08788
# REV-21-2196: 16 teeth at 20 teeth/inch of pitch diameter, radius=.400".
PINION_PITCH_RADIUS_M = .01016
CAD_SLIDER_OPEN_M = .0254
CAD_SLIDER_CLOSED_M = -.02032
CAD_SLIDER_TRAVEL_M = CAD_SLIDER_OPEN_M - CAD_SLIDER_CLOSED_M
CAD_HEAD_LIMITS_RAD = (-np.pi/2, 0.)
# CAD pad faces from the left/right ARM-0556-020 solids, not the jaws' bounding boxes.
PAD_CONTACT_XZ = (
    ((.046693998, -.019171294), (.095588998, .019178706)),
    ((.046493998, -.019175), (.095388998, .019175)),
)


@dataclass(frozen=True)
class GripperTravel:
    """Positive signed per-jaw travel from the STEP pose is closing, in metres.

    Inventor confirms only one active slider (open .0254, closed -.02032 m).
    The other slider is suppressed in the CAD solve; equal/opposite motion
    is a trial assumption. Trial stops must also respect pad nonpenetration.
    """

    opening_m: float
    closing_m: float
    verified: bool = False

    def __post_init__(self):
        if not (isfinite(self.opening_m) and isfinite(self.closing_m) and
                0. <= self.opening_m <= self.closing_m <= REFERENCE_GAP_M / 2):
            raise ValueError("Invalid per-jaw travel limits")

    def aperture(self, displacement_m):
        q = float(displacement_m)
        if not isfinite(q) or not self.opening_m <= q <= self.closing_m:
            raise ValueError("Jaw displacement outside configured travel")
        return REFERENCE_GAP_M - 2*q

    def mesh_displacement(self, displacement_m):
        """Translation of the negative and positive rail jaw in flange coordinates."""
        self.aperture(displacement_m)
        rail = WRIST_TO_GRIPPER[:3, 1]
        return np.stack((rail, -rail)) * displacement_m

    def direct_rack_displacement(self, pinion_rad):
        """Ideal rack-pinion travel for a confirmed direct drive, without slack."""
        if not isfinite(pinion_rad):
            raise ValueError("Invalid pinion angle")
        return float(np.clip(PINION_PITCH_RADIUS_M * pinion_rad, self.opening_m, self.closing_m))


def shared_pad_span():
    """Intersect the two pad rectangles, in gripper-local x/z."""
    a, b = np.asarray(PAD_CONTACT_XZ)
    return np.maximum(a[0], b[0]), np.minimum(a[1], b[1])
