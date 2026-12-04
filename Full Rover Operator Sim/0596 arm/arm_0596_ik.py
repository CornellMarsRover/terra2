"""ARM-0596 Cartesian pose demo. Units are metres and degrees in the UI."""
import argparse
import math
from pathlib import Path
import sys
import time
import xml.etree.ElementTree as ET

import numpy as np

BASE = "base_link"
TIP = "wrist_flange"
IK_TOPIC = "/arm0596_ik/joint_states"

def rotation(axis, angle):
    x, y, z = axis
    skew = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + math.sin(angle) * skew + (1 - math.cos(angle)) * (skew @ skew)

def rpy_matrix(angles):
    x, y, z = np.eye(3)
    r, p, yaw = angles
    return rotation(z, yaw) @ rotation(y, p) @ rotation(x, r)

def rotation_error(matrix):
    skew = np.array([matrix[2, 1] - matrix[1, 2],
                     matrix[0, 2] - matrix[2, 0],
                     matrix[1, 0] - matrix[0, 1]]) / 2
    sine = np.linalg.norm(skew)
    cosine = np.clip((np.trace(matrix) - 1) / 2, -1, 1)
    angle = math.atan2(sine, cosine)
    if sine > 1e-7:
        return skew * (angle / sine)
    if cosine > 0:
        return skew
    _, vectors = np.linalg.eigh((matrix + matrix.T) / 2)
    axis = vectors[:, -1]
    return angle * (-axis if axis @ skew < 0 else axis)

class Arm:
    def __init__(self, urdf):
        root = ET.parse(urdf).getroot()
        by_parent = {joint.find("parent").get("link"): joint for joint in root.findall("joint")}
        self.chain = []
        parent = BASE
        seen = set()
        while parent != TIP:
            if parent in seen or parent not in by_parent:
                raise ValueError(f"No complete {BASE} to {TIP} chain")
            seen.add(parent)
            joint = by_parent[parent]
            origin = joint.find("origin")
            xyz = np.fromstring(origin.get("xyz", "0 0 0"), sep=" ")
            rpy = np.fromstring(origin.get("rpy", "0 0 0"), sep=" ")
            axis = np.fromstring(joint.find("axis").get("xyz"), sep=" ")
            if joint.get("type") != "continuous" or np.linalg.norm(axis) < 1e-8:
                raise ValueError(f"Unexpected joint definition: {joint.get('name')}")
            self.chain.append((joint.get("name"), xyz, rpy_matrix(rpy), axis / np.linalg.norm(axis)))
            parent = joint.find("child").get("link")
        self.names = [joint[0] for joint in self.chain]
        if len(self.names) != 6:
            raise ValueError("Expected six arm joints")

    def forward(self, angles):
        point, orient = np.zeros(3), np.eye(3)
        pivots, axes = [], []
        for (_, offset, frame_rotation, axis), angle in zip(self.chain, angles, strict=True):
            point = point + orient @ offset
            orient = orient @ frame_rotation
            pivots.append(point)
            axes.append(orient @ axis)
            orient = orient @ rotation(axis, angle)
        # A revolute joint moves the flange perpendicular to the axis and lever arm.
        linear = np.cross(axes, point - np.array(pivots)).T
        return point, orient, np.vstack((linear, np.array(axes).T))

    def solve(self, target, orientation, start):
        # Scale orientation error so it does not overwhelm position error in metres.
        weight = 0.18
        def error(q):
            x, r, jacobian = self.forward(q)
            position = target - x
            if orientation is None:
                return position, jacobian[:3], np.linalg.norm(position), 0.0
            angular = rotation_error(orientation @ r.T)
            return (np.r_[position, weight * angular],
                    np.vstack((jacobian[:3], weight * jacobian[3:])),
                    np.linalg.norm(position), np.linalg.norm(angular))

        # Start from the displayed pose. Retry with fixed seeds near singularities.
        rng = np.random.default_rng(596)
        seeds = [start, np.zeros(6)]
        seeds.extend(start + rng.uniform(-1.7, 1.7, 6) for _ in range(8))
        best = (math.inf, math.inf, math.inf)
        for seed in seeds:
            q = seed.copy()
            damping = 0.012
            for _ in range(85):
                residual, jacobian, metres, radians = error(q)
                cost = np.linalg.norm(residual)
                best = min(best, (cost, metres, radians))
                if metres < 0.0005 and radians < math.radians(0.5):
                    return start + (q - start + np.pi) % (2 * np.pi) - np.pi, metres, radians
                step = jacobian.T @ np.linalg.solve(
                    jacobian @ jacobian.T + damping**2 * np.eye(len(residual)), residual)
                step *= min(1, 0.35 / max(np.max(np.abs(step)), 1e-9))
                if np.linalg.norm(error(q + step)[0]) < cost:
                    q += step
                    damping = max(0.003, damping * 0.7)
                else:
                    damping *= 2
                    if damping > 2:
                        break
        return None, best[1], best[2]

def demo(arm):
    import rclpy
    from python_qt_binding import QtCore, QtWidgets
    from sensor_msgs.msg import JointState

    class Window(QtWidgets.QWidget):
        def __init__(self, node):
            super().__init__()
            self.node = node
            self.publisher = node.create_publisher(JointState, IK_TOPIC, 10)
            self.current = np.zeros(6)
            self.start = self.goal = self.current.copy()
            self.started = self.duration = 0.0
            self.setWindowTitle("ARM-0596 Cartesian IK")
            self.setMinimumWidth(520)
            self.setStyleSheet("""
                QWidget { font-size: 14px; }
                QPushButton { padding: 7px 10px; }
                QGroupBox { font-weight: bold; margin-top: 14px; padding-top: 12px; }
                QGroupBox::title { subcontrol-origin: margin; left: 8px; }
                QLabel#title { font-size: 23px; font-weight: bold; }
                QLabel#readout { background: #eaf1f7; color: #142c40; padding: 9px; }
                QPushButton#primary { background: #175984; color: white; font-weight: bold; }
                QPushButton#primary:hover { background: #206b98; }
            """)
            layout = QtWidgets.QVBoxLayout(self)
            layout.setContentsMargins(18, 15, 18, 15)
            header = QtWidgets.QLabel("ARM-0596 wrist control")
            header.setObjectName("title")
            layout.addWidget(header)
            layout.addWidget(QtWidgets.QLabel("Moves the RViz model. Coordinates are relative to the base origin."))
            self.actual = QtWidgets.QLabel()
            self.actual.setObjectName("readout")
            layout.addWidget(self.actual)

            presets = QtWidgets.QGroupBox("Try a pose")
            preset_row = QtWidgets.QHBoxLayout(presets)
            for label, angles in (
                ("Inventor pose", None),
                ("Reach forward", [0.0, 0.24, 0.12, -0.12, 0.05, 0.0]),
                ("Sweep left", [0.45, -0.10, 0.15, 0.12, -0.12, 0.0]),
                ("Sweep right", [-0.45, -0.10, 0.15, -0.12, 0.12, 0.0]),
            ):
                button = QtWidgets.QPushButton(label)
                button.clicked.connect(lambda checked=False, q=angles: self.preset(q))
                preset_row.addWidget(button)
            layout.addWidget(presets)

            jog = QtWidgets.QGroupBox("Jog the wrist")
            jog_grid = QtWidgets.QGridLayout(jog)
            self.step = QtWidgets.QComboBox()
            for mm in (5, 10, 25, 50):
                self.step.addItem(f"{mm} mm", mm)
            self.step.setCurrentIndex(2)
            jog_grid.addWidget(QtWidgets.QLabel("Step"), 0, 0)
            jog_grid.addWidget(self.step, 0, 1, 1, 2)
            for axis, label in enumerate(("X", "Y", "Z (up / down)")):
                jog_grid.addWidget(QtWidgets.QLabel(label), axis + 1, 0)
                for col, sign in enumerate((-1, 1), 1):
                    button = QtWidgets.QPushButton(f"{'−' if sign < 0 else '+'}{label[0]}")
                    button.clicked.connect(lambda checked=False, i=axis, direction=sign: self.jog(i, direction))
                    jog_grid.addWidget(button, axis + 1, col)
            layout.addWidget(jog)

            target = QtWidgets.QGroupBox("Enter an exact target")
            form = QtWidgets.QFormLayout(target)
            self.fields = []
            for i, label in enumerate(("X (m)", "Y (m)", "Z (m)", "Roll (°)", "Pitch (°)", "Yaw (°)")):
                field = QtWidgets.QDoubleSpinBox()
                field.setRange(-2 if i < 3 else -180, 2 if i < 3 else 180)
                field.setDecimals(4 if i < 3 else 1)
                field.setSingleStep(0.01 if i < 3 else 5)
                field.setKeyboardTracking(False)
                self.fields.append(field)
                form.addRow(label, field)
            self.pose = QtWidgets.QCheckBox("Set wrist orientation")
            form.insertRow(3, self.pose)
            self.pose.toggled.connect(lambda enabled: self.show_orientation(form, enabled))
            self.show_orientation(form, False)
            actions = QtWidgets.QHBoxLayout()
            here = QtWidgets.QPushButton("Use current XYZ")
            here.clicked.connect(lambda: self.set_xyz(arm.forward(self.current)[0]))
            go = QtWidgets.QPushButton("Move to target")
            go.setObjectName("primary")
            go.clicked.connect(self.move)
            actions.addWidget(here)
            actions.addWidget(go)
            form.addRow(actions)
            layout.addWidget(target)

            footer = QtWidgets.QHBoxLayout()
            self.status = QtWidgets.QLabel()
            self.status.setWordWrap(True)
            footer.addWidget(self.status, 1)
            stop = QtWidgets.QPushButton("Stop motion")
            stop.clicked.connect(self.stop)
            footer.addWidget(stop)
            layout.addLayout(footer)
            self.home()
            self.status.setText("Ready. Try a pose or jog one axis.")
            self.timer = QtCore.QTimer(self)
            self.timer.timeout.connect(self.tick)
            self.timer.start(40)

        def show_orientation(self, form, enabled):
            for field in self.fields[3:]:
                field.setVisible(enabled)
                form.labelForField(field).setVisible(enabled)
            self.adjustSize()

        def set_xyz(self, point):
            for field, value in zip(self.fields[:3], point, strict=True):
                field.setValue(float(value))

        def preset(self, angles):
            self.pose.setChecked(False)
            if angles is None:
                self.home()
                return
            q = np.asarray(angles, dtype=float)
            self.set_xyz(arm.forward(q)[0])
            self.aim(self.current + (q - self.current + np.pi) % (2*np.pi) - np.pi)
            self.status.setText("Moving to the selected demo pose.")

        def jog(self, axis, direction):
            # Jog from the last requested pose so repeated clicks accumulate during motion.
            target, orientation, _ = arm.forward(self.goal)
            target[axis] += direction * self.step.currentData() / 1000
            self.solve_and_move(target, orientation if self.pose.isChecked() else None, update_target=True)

        def stop(self):
            self.aim(self.current.copy())
            self.set_xyz(arm.forward(self.current)[0])
            self.status.setText("Stopped. Holding the current pose.")

        def aim(self, goal):
            self.start, self.goal = self.current.copy(), goal
            self.started = time.monotonic()
            self.duration = max(0.35, np.max(np.abs(goal - self.start)) / 0.7)

        def home(self):
            point, _, _ = arm.forward(np.zeros(6))
            for field, value in zip(self.fields, np.r_[point, 0, 0, 0], strict=True):
                field.setValue(float(value))
            self.aim(self.current + (-self.current + np.pi) % (2 * np.pi) - np.pi)
            self.status.setText("Returning to the Inventor Free pose")

        def move(self):
            values = np.array([field.value() for field in self.fields])
            orientation = rpy_matrix(np.deg2rad(values[3:])) if self.pose.isChecked() else None
            self.solve_and_move(values[:3], orientation)

        def solve_and_move(self, target, orientation, update_target=False):
            solution, metres, radians = arm.solve(target, orientation, self.current)
            if solution is None:
                self.status.setText(f"No solution found. Best position error: {1000 * metres:.1f} mm.")
                return
            if update_target:
                self.set_xyz(target)
            self.aim(solution)
            self.status.setText(f"Solved. Position error {1000 * metres:.2f} mm"
                                + (f", orientation error {math.degrees(radians):.2f}°" if orientation is not None else ""))

        def tick(self):
            t = min(1.0, (time.monotonic() - self.started) / self.duration)
            # Smooth the start and finish of the joint-space preview.
            self.current = self.start + (3*t*t - 2*t*t*t) * (self.goal - self.start)
            msg = JointState()
            msg.header.stamp = self.node.get_clock().now().to_msg()
            msg.name = arm.names
            msg.position = self.current.tolist()
            self.publisher.publish(msg)
            point, _, _ = arm.forward(self.current)
            self.actual.setText("Current wrist (m)    " + "    ".join(f"{axis} {value:+.4f}" for axis, value in zip("XYZ", point, strict=True)))

    rclpy.init(args=[])
    node = rclpy.create_node("arm0596_ik_gui")
    app = QtWidgets.QApplication([])
    window = Window(node)
    window.show()
    try:
        return (getattr(app, "exec", None) or app.exec_)()
    finally:
        node.destroy_node()
        rclpy.shutdown()

def test(arm):
    start = np.zeros(6)
    for pose in ([0, 0, 0, 0, 0, 0], [0.2, -0.35, 0.25, 0.4, -0.23, 0.55],
                 [-0.53, 0.32, -0.31, -0.21, 0.29, -0.18]):
        target, orientation, jac = arm.forward(pose)
        for i in range(6):
            delta = np.eye(6)[i] * 1e-6
            p2, r2, _ = arm.forward(np.array(pose) + delta)
            np.testing.assert_allclose(jac[:, i], np.r_[(p2-target)/1e-6, rotation_error(r2 @ orientation.T)/1e-6], atol=1e-6)
        for requested in (None, orientation):
            q, metres, radians = arm.solve(target, requested, start)
            assert q is not None and metres < 0.0005 and radians < math.radians(0.5)
    q, _, _ = arm.solve(np.array([2., 2., 2.]), None, start)
    assert q is None
    print("Forward Jacobian, reachable IK and unreachable target verified")

if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("urdf", type=Path)
    parser.add_argument("--test", action="store_true")
    args = parser.parse_args()
    arm = Arm(args.urdf)
    if args.test:
        test(arm)
    else:
        sys.exit(demo(arm))
