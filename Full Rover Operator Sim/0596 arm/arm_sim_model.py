"""0596 rigid-body kinematics in the arm base frame, in metres and radians."""

from dataclasses import dataclass
from pathlib import Path
from xml.etree import ElementTree

import numpy as np
from scipy.spatial.transform import Rotation


DESCRIPTION = Path(__file__).with_name("arm_0596_description")
if not DESCRIPTION.is_dir():
    from ament_index_python.packages import get_package_share_directory

    DESCRIPTION = Path(get_package_share_directory("arm_0596_description"))
URDF = DESCRIPTION / "urdf" / "arm_0596.urdf"
POSITION_TOL = 0.00015
ANGLE_TOL = np.deg2rad(0.075)
# A radian of attitude error has the same cost as 0.20 m of position error.
ATTITUDE_WEIGHT = 0.20
JOG_LINEAR_SPEED = 0.10  # m/s for radial and vertical jogs
JOG_AZIMUTH_SPEED = np.deg2rad(25)  # rad/s about the J1 axis


def align_about_axis(hinge, direction, target):
    """Rotate direction toward target in the plane normal to hinge."""
    cross = hinge @ np.cross(direction, target)
    dot = direction @ target - (hinge @ direction) * (hinge @ target)
    return np.arctan2(cross, dot)


def cylindrical_jog(point, yaw_center, axes, elapsed):
    """Apply commanded changes in radius, azimuth and height around the base yaw axis."""
    radial, azimuth, vertical = axes
    x, y = point[:2] - yaw_center
    radius = max(0., np.hypot(x, y) + radial * JOG_LINEAR_SPEED * elapsed)
    theta = np.arctan2(y, x) + azimuth * JOG_AZIMUTH_SPEED * elapsed
    goal = point.copy()
    goal[:2] = yaw_center + radius * np.array([np.cos(theta), np.sin(theta)])
    goal[2] += vertical * JOG_LINEAR_SPEED * elapsed
    return goal


def vector(element, attribute, default="0 0 0"):
    return np.array([float(v) for v in element.get(attribute, default).split()])


def origin(element):
    transform = np.eye(4)
    pose = element.find("origin")
    if pose is not None:
        transform[:3, 3] = vector(pose, "xyz")
        transform[:3, :3] = Rotation.from_euler("xyz", vector(pose, "rpy")).as_matrix()
    return transform


@dataclass(frozen=True)
class Visual:
    link: int
    path: Path
    transform: np.ndarray
    color: tuple[float, float, float] | None = None


@dataclass(frozen=True)
class Solution:
    q: np.ndarray
    converged: bool
    iterations: int
    position_error: float
    angle_error: float


class Arm0596:
    def __init__(self, urdf=URDF, tcp_xyz=(0, 0, 0), tcp_rpy=(0, 0, 0)):
        urdf = Path(urdf)
        root = ElementTree.parse(urdf).getroot()
        self.links = ["base_link"]
        joints = {j.find("parent").get("link"): j for j in root.findall("joint")}
        transforms, axes, lower, upper = [], [], [], []
        while self.links[-1] in joints:
            joint = joints[self.links[-1]]
            self.links.append(joint.find("child").get("link"))
            transforms.append(origin(joint))
            axis = vector(joint.find("axis"), "xyz")
            axes.append(axis / np.linalg.norm(axis))
            limit = joint.find("limit")
            continuous = joint.get("type") == "continuous"
            lower.append(-np.inf if continuous else float(limit.get("lower")))
            upper.append(np.inf if continuous else float(limit.get("upper")))
        if len(axes) != 6 or self.links[-1] != "wrist_flange":
            raise ValueError("Expected six joints between base_link and wrist_flange")
        self.offsets = np.asarray(transforms)[:, :3, 3]
        self.frames = np.asarray(transforms)[:, :3, :3]
        self.axes = np.asarray(axes)
        self.parent_axes = (self.frames @ self.axes[:, :, None])[:, :, 0]
        self.lower, self.upper = np.asarray(lower), np.asarray(upper)
        self.tcp_xyz = np.asarray(tcp_xyz, dtype=float)
        self.tcp_rotation = Rotation.from_euler("xyz", tcp_rpy).as_matrix()
        self.visuals = []
        for link in root.findall("link"):
            index = self.links.index(link.get("name"))
            for visual in link.findall("visual"):
                mesh = visual.find("geometry/mesh")
                transform = origin(visual)
                transform[:3, :3] *= vector(mesh, "scale", "1 1 1")
                package_path = mesh.get("filename").removeprefix("package://")
                rgba = visual.find("material/color")
                color = None if rgba is None else tuple(map(float, rgba.attrib["rgba"].split()[:3]))
                self.visuals.append(Visual(index, urdf.parents[2] / package_path, transform, color))

        # Simulation shoulder zero is the most vertical shoulder-to-elbow line.
        # Remove the component parallel to the hinge before measuring the angle.
        hinge = self.axes[1]
        up = (self.frames[0] @ self.frames[1]).T @ np.array([0., 0., 1.])
        link = self.offsets[2]
        up = up - hinge * (hinge @ up)
        link = link - hinge * (hinge @ link)
        vertical = np.arctan2(hinge @ np.cross(link, up), link @ up)
        self.zero = np.zeros(6)
        self.zero[1] = vertical
        self.lower[1] = max(self.lower[1], vertical - np.pi / 2)
        self.upper[1] = min(self.upper[1], vertical + np.pi / 2)
        axes = self.kinematics(np.zeros(6))[-1][3:]
        wrist = align_about_axis(axes[:, 4], axes[:, 5], axes[:, 3])
        self.forearm_aligned_wrist = np.clip(wrist, self.lower[4], self.upper[4])

    def upright_pose(self):
        """Align the forearm and wrist roll axes with base +Z from vertical shoulder zero."""
        pose = self.bound(self.zero)
        up = np.array([0., 0., 1.])
        for hinge_index in (2, 4):
            axes = self.kinematics(pose)[-1][3:]
            hinge, link = axes[:, hinge_index], axes[:, hinge_index + 1]
            pose[hinge_index] += align_about_axis(hinge, link, up)
        return self.bound(pose)

    def joint_move(self, start, target):
        """Use the shortest path on continuous joints and cap peak speed at 65 degrees/s."""
        delta = self.bound(target) - start
        continuous = ~np.isfinite(self.lower) & ~np.isfinite(self.upper)
        delta[continuous] = (delta[continuous] + np.pi) % (2 * np.pi) - np.pi
        duration = max(.35, 1.875 * np.max(np.abs(delta)) / np.deg2rad(65))
        return delta, duration

    def bound(self, q):
        return np.clip(q, self.lower, self.upper)

    def display_angles(self, q):
        angles = np.asarray(q) - self.zero
        continuous = ~np.isfinite(self.lower)
        angles[continuous] = (angles[continuous] + np.pi) % (2 * np.pi) - np.pi
        return np.rad2deg(angles)

    def forward(self, q):
        """Return base-to-link transforms, TCP position and rotation, and spatial Jacobian."""
        pivots, rotations, point, attitude, jacobian = self.kinematics(q)
        links = np.zeros((7, 4, 4))
        links[:, 3, 3] = 1
        links[0, :3, :3] = np.eye(3)
        links[1:, :3, :3] = rotations
        links[1:, :3, 3] = pivots
        return links, point, attitude, jacobian

    def kinematics(self, q):
        local_rotations = Rotation.from_rotvec(self.axes * np.asarray(q)[:, None]).as_matrix()
        joint_frames = self.frames @ local_rotations
        pivots = np.empty((6, 3))
        axes = np.empty((6, 3))
        rotations = np.empty((6, 3, 3))
        pivots[0], axes[0], rotations[0] = self.offsets[0], self.parent_axes[0], joint_frames[0]
        for i in range(1, 6):
            parent = rotations[i - 1]
            pivots[i] = pivots[i - 1] + parent @ self.offsets[i]
            axes[i] = parent @ self.parent_axes[i]
            rotations[i] = parent @ joint_frames[i]
        point = pivots[-1] + rotations[-1] @ self.tcp_xyz
        attitude = rotations[-1] @ self.tcp_rotation
        dx, dy, dz = (point - pivots).T
        ax, ay, az = axes.T
        jacobian = np.array([ay*dz - az*dy, az*dx - ax*dz, ax*dy - ay*dx, ax, ay, az])
        return pivots, rotations, point, attitude, jacobian

    def solve(self, position, start, attitude=None, locked=(), max_iterations=35,
              position_tol=POSITION_TOL, angle_tol=ANGLE_TOL):
        """Damped Jacobian IK with a bounded step and strict acceptance tolerance."""
        q = self.bound(np.asarray(start, dtype=float))
        active = np.ones(6, dtype=bool)
        active[list(locked)] = False
        damping = 0.003

        def evaluate(angles):
            _, _, point, rotation, jacobian = self.kinematics(angles)
            delta = position - point
            if attitude is None:
                return delta, jacobian[:3], np.linalg.norm(delta), 0.0
            turn = Rotation.from_matrix(attitude @ rotation.T).as_rotvec()
            return (
                np.r_[delta, ATTITUDE_WEIGHT * turn],
                np.vstack((jacobian[:3], ATTITUDE_WEIGHT * jacobian[3:])),
                np.linalg.norm(delta), np.linalg.norm(turn),
            )

        error, jacobian, metres, radians = evaluate(q)
        identity = np.eye(len(error))
        for iteration in range(max_iterations + 1):
            if metres <= position_tol and radians <= angle_tol:
                return Solution(q, True, iteration, metres, radians)
            if iteration == max_iterations:
                break
            available = active.copy()
            for _ in range(7):
                columns = jacobian[:, available]
                step = columns.T @ np.linalg.solve(
                    columns @ columns.T + damping**2 * identity, error
                )
                delta = np.zeros(6)
                delta[available] = step
                blocked = ((q <= self.lower + 1e-10) & (delta < 0)) | (
                    (q >= self.upper - 1e-10) & (delta > 0)
                )
                if not blocked.any():
                    break
                available[blocked] = False
            delta *= min(1., 0.20 / max(np.max(np.abs(delta)), 1e-12))
            next_q = self.bound(q + delta)
            trial = evaluate(next_q)
            if trial[0] @ trial[0] < error @ error:
                q = next_q
                error, jacobian, metres, radians = trial
                damping = max(0.001, damping * 0.7)
            else:
                damping *= 3
                if damping > 2:
                    break
        return Solution(q, False, iteration, metres, radians)
