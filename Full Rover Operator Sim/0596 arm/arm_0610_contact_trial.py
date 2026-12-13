"""Run a repeatable ARM-0610 jaw-contact test with an uncalibrated bench setup.

MuJoCo is optional and used only for this isolated rigid body trial. No rover
controller, CAN adapter, or hardware is loaded.
"""

import argparse
import json
from math import isfinite

import numpy as np

from arm_0610_grasp_model import GripperTravel, PAD_CONTACT_XZ, REFERENCE_GAP_M


def make_scene(*, pad_mu, actuator_force):
    # Each sliding body uses a conservative, rectangular contact pad bounded
    # by the CAD rubbing face, rather than using the decorative triangle mesh.
    # These stiffness/force/mass settings describe the trial, not the real unit.
    bodies = []
    for name, sign, (begin, end) in zip(("left", "right"), (-1, 1), PAD_CONTACT_XZ, strict=True):
        x, z = (np.array(begin) + end) / 2
        dx, dz = (np.array(end) - begin) / 2
        face = sign * REFERENCE_GAP_M / 2
        bodies.append(f'''<body name="{name}">
          <joint name="{name}_slide" type="slide" axis="0 {-sign} 0" range="0 .04" damping="1"/>
          <geom name="{name}_pad" type="box" pos="{x} {face + sign*.004} {z}"
                size="{dx} .004 {dz}" mass=".11" friction="{pad_mu} .001 .0001"
                priority="1" solref=".005 1"/>
        </body>''')
    return f'''<mujoco model="ARM-0610 contact trial">
      <compiler angle="radian"/>
      <option timestep=".001" cone="elliptic" gravity="0 0 -9.81"/>
      <worldbody>
        <geom name="table" type="plane" pos="0 0 -.020" size=".5 .5 .05"/>
        <!-- A driven stand translates so contact sees its actual relative velocity. -->
        <body name="stand">
          <joint name="stand_lift" type="slide" axis="0 0 1"/>
          <inertial pos="0 0 0" mass="1" diaginertia=".003 .003 .003"/>
          {''.join(bodies)}
        </body>
        <body name="specimen" pos=".072 0 .004">
          <freejoint/>
          <geom name="specimen_face" type="box" size=".012 .020 .020"
            mass=".080" friction="{pad_mu} .001 .0001" solref=".005 1"/>
        </body>
      </worldbody>
      <equality>
        <!-- Opposite guide axes share one actuator travel. -->
        <joint joint1="right_slide" joint2="left_slide" polycoef="0 1 0 0 0" solref=".004 1"/>
      </equality>
      <actuator>
        <position name="jaw_target" joint="left_slide" kp="1500" dampratio=".8"
          ctrllimited="true" ctrlrange="0 .04" forcelimited="true"
          forcerange="-{actuator_force} {actuator_force}"/>
        <position name="stand_target" joint="stand_lift" kp="50000" dampratio="1"/>
      </actuator>
    </mujoco>'''


def run(pad_mu, actuator_force):
    import mujoco

    if not (isfinite(pad_mu) and isfinite(actuator_force) and pad_mu >= 0 and actuator_force > 0):
        raise ValueError("Use finite nonnegative friction and positive actuator force")
    m = mujoco.MjModel.from_xml_string(make_scene(pad_mu=pad_mu, actuator_force=actuator_force))
    d = mujoco.MjData(m)
    travel = GripperTravel(0., .040)
    q_indices = [m.joint(f"{k}_slide").qposadr[0] for k in ("left", "right")]
    specimen = m.body("specimen").id
    pad_ids = {m.geom(f"{k}_pad").id for k in ("left", "right")}
    specimen_id = m.geom("specimen_face").id
    force = np.zeros(6)
    pressure_peak = 0.
    pair_seen = False
    sync = 0.

    def advance(duration, lift=0.):
        nonlocal pressure_peak, pair_seen, sync
        n = round(duration/m.opt.timestep)
        for i in range(n):
            d.ctrl[1] += lift/n
            mujoco.mj_step(m, d)
            sync = max(sync, abs(d.qpos[q_indices[0]] - d.qpos[q_indices[1]]))
            touched = set()
            for j in range(d.ncon):
                con = d.contact[j]
                ids = {con.geom1, con.geom2}
                if specimen_id in ids and (p := ids & pad_ids):
                    mujoco.mj_contactForce(m,d,j,force)
                    if force[0] > .001:
                        touched.update(p)
                        pressure_peak = max(pressure_peak, float(force[0]))
            pair_seen |= touched == pad_ids
    advance(.25)
    z_before = d.xpos[specimen, 2].item()
    d.ctrl[0] = .034
    advance(.70)
    closed = d.qpos[q_indices].copy()
    aperture = travel.aperture(float(np.clip(np.mean(closed), 0, .040)))
    advance(.7, .07)
    advance(.25)
    lifted = d.xpos[specimen, 2].item() - z_before
    d.ctrl[0] = 0.
    advance(.55)
    released = d.xpos[specimen, 2].item() - z_before
    return dict(calibrated=False, trial_pad_friction=pad_mu, actuator_force_limit_n=actuator_force,
                specimen_width_mm=40., bilateral_contact=bool(pair_seen), stopping_gap_mm=aperture*1000.,
                max_jaw_sync_error_mm=sync*1000., peak_pad_normal_n=pressure_peak,
                lift_mm=lifted*1000., height_after_release_mm=released*1000.)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--pad-friction", type=float, required=True,
                        help="Test input, not a measured property")
    parser.add_argument("--actuator-force", type=float, required=True,
                        help="Configured trial force cap in newtons, not the physical rating")
    a = parser.parse_args()
    print(json.dumps(run(a.pad_friction, a.actuator_force), indent=2))
