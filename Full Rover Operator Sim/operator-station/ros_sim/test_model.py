import http.client
import json
import math
from pathlib import Path
import random
import tempfile
from threading import Thread
import unittest

import numpy as np

from gateway import CAMERAS, Gateway, make_server
from model import Sim, EMPTY, GEOMETRY, MODULE_NAMES, RADII, steer

OWNER = "test-operator-01"

def packet(mode="drive", seq=0, client=OWNER):
    return {"client": client, "seq": seq, "mode": mode, "motion": {"x": 1}, "events": []}


class ModelTests(unittest.TestCase):
    def setUp(self):
        self.sim = Sim()

    def test_swerve_preserves_cad_vectors_and_uses_shortest_swing(self):
        # Use the named CAD positions, not the controller's derived MODULES.
        pivots = np.array([GEOMETRY["corners"][name]["steer_xyz"][:2] for name in MODULE_NAMES])
        cases = [
            ("forward", (1., 0., 0.)),
            ("reverse", (-1., 0., 0.)),
            ("strafe-left", (0., 1., 0.)),
            ("strafe-right", (0., -1., 0.)),
            ("yaw-left", (0., 0., 1.)),
            ("yaw-right", (0., 0., -1.)),
            ("saturated", (1.25, 1.25, 1.4)),
            ("zero", (-0., 0., -0.)),
        ]
        rng = random.Random(596)
        for index in range(48):
            motion = tuple(rng.uniform(-cap, cap) for cap in (1.25, 1.25, 1.4))
            cases.append((f"seed-596-{index}", motion))
        for label, (x, y, w) in cases:
            measured = ([0.] * 4 if label in ("forward", "reverse", "strafe-left", "strafe-right")
                        else [rng.uniform(-2 * math.pi, 2 * math.pi) for _ in pivots])
            old = [{"angle": angle, "speed": .25} for angle in measured]
            output, scale = steer({"x": x, "y": y, "w": w}, old)
            velocity = np.array([x, y]) + w * pivots[:, [1, 0]] * [-1., 1.]
            expected_scale = 1.25 / max(1.25, *np.linalg.norm(velocity, axis=1))
            with self.subTest(case=label):
                self.assertAlmostEqual(scale, expected_scale)
                self.assertEqual(len(output), len(MODULE_NAMES))
                for name, module, angle, vector in zip(MODULE_NAMES, output, measured, velocity, strict=True):
                    with self.subTest(wheel=name):
                        turn = math.remainder(module["angle"] - angle, math.tau)
                        self.assertLessEqual(abs(turn), math.pi / 2 + 1e-12)
                        heading = np.array([math.cos(module["angle"]), math.sin(module["angle"])])
                        np.testing.assert_allclose(module["speed"] * heading, expected_scale * vector, atol=1e-12)
                        if not np.any(vector):
                            self.assertEqual(module["angle"], angle)
                            self.assertEqual(module["speed"], 0.)
                        if label == "reverse":
                            self.assertAlmostEqual(turn, 0.)
                            self.assertLess(module["speed"], 0.)

    def test_only_active_subsystem_moves(self):
        q = self.sim.q.copy()
        self.sim.tick({"x": 1., "dy": .10}, "drive", .05)
        self.assertAlmostEqual(self.sim.x, -.05)
        np.testing.assert_array_equal(self.sim.q, q)
        self.sim.tick({"x": 1., "dz": .10}, "arm", .05)
        self.assertAlmostEqual(self.sim.x, -.05)
        self.assertFalse(np.array_equal(self.sim.q, q))

    def test_arm_end_is_operator_front_at_rotated_heading(self):
        self.sim.heading = math.pi / 2
        self.sim.tick({"x": .5, "y": .4, "w": .3}, "drive", .05)
        np.testing.assert_allclose(self.sim.twist, (-.5, -.4, .3))
        self.assertAlmostEqual(self.sim.x, .02)
        self.assertAlmostEqual(self.sim.y, -.025)
        self.assertGreater(self.sim.heading, math.pi / 2)

    def test_reverse_and_stop_preserve_wheel_phase(self):
        self.sim.tick({"x": -1.0}, "drive", 0.04)
        rolling = self.sim.snapshot()["wheels"]
        self.sim.tick({}, "stop", 0.04)
        for wheel, stopped, radius in zip(rolling, self.sim.modules, RADII, strict=True):
            self.assertAlmostEqual(wheel["angle"], 0.0)
            self.assertAlmostEqual(wheel["roll"], 0.04 / radius)
            self.assertAlmostEqual(stopped["roll"], wheel["roll"])

    def test_0596_nudge(self):
        before = self.sim.arm.forward(self.sim.q)[0]
        self.sim.event({"kind": "nudge", "delta": [0, 0, .005]})
        after = self.sim.arm.forward(self.sim.q)[0]
        np.testing.assert_allclose(after - before, [0, 0, .005], atol=.001)

    def test_shoulders_center_and_clamp_for_fk_and_ik(self):
        self.assertAlmostEqual(math.degrees(self.sim.vertical), 13.38, places=2)
        for sign, limit in [(1, self.sim.hi[1]), (-1, self.sim.lo[1])]:
            self.sim.event({"kind": "fk", "joint": 1, "value": sign * 10})
            self.assertAlmostEqual(self.sim.q[1], limit)
            for _ in range(10):
                self.sim.jog(np.array([0., 0., -.004]), 0., 0., 0.)
                self.assertLessEqual(self.sim.q[1], self.sim.hi[1])
                self.assertGreaterEqual(self.sim.q[1], self.sim.lo[1])

    def test_bad_values_never_enter_state(self):
        self.sim.tick({"x": float("nan"), "y": "10"}, "drive", .05)
        self.assertEqual(self.sim.snapshot()["twist"], [0,0,0])


class GatewayTests(unittest.TestCase):
    def test_watchdog_replay_and_second_owner(self):
        bus = Gateway({})
        self.assertTrue(bus.accept(packet(), now=0))
        self.assertEqual(bus.take(now=.1)[:2], ("drive", {"x": 1}))
        self.assertFalse(bus.accept(packet(), now=.12))
        self.assertFalse(bus.accept(packet(client="test-operator-02"), now=.2))
        self.assertEqual(bus.take(now=.251)[:2], ("stop", EMPTY))
        self.assertTrue(bus.accept(packet(client="test-operator-02"), now=.26))

    def test_events_only_consume_once_in_arm_mode(self):
        bus = Gateway({})
        item = {"kind": "nudge", "delta": [0, 0, .005]}
        self.assertTrue(bus.accept(packet("arm") | {"events": [item]}, now=0))
        self.assertEqual(bus.take(now=.01)[2], [item])
        self.assertEqual(bus.take(now=.02)[2], [])
        bus.accept(packet("arm", seq=1) | {"events": [item]}, now=.03)
        bus.accept(packet("drive", seq=2), now=.04)
        self.assertEqual(bus.take(now=.05)[2], [])

    def test_http_api_and_same_origin_camera_contract(self):
        bus = Gateway({"q": [0]*6})
        with tempfile.TemporaryDirectory() as d:
            server = make_server(bus, 0, Path(d))
            worker = Thread(target=server.serve_forever, daemon=True)
            worker.start()
            port = server.server_port
            # Pass the fixed origin expected by the isolated server (ephemeral port in this test).
            origin = {"Host": "127.0.0.1:0", "Origin": "http://127.0.0.1:0"}
            def request(method,path,body=None,headers=None):
                with_conn = http.client.HTTPConnection("127.0.0.1",port,timeout=2)
                try:
                    with_conn.request(method,path,body,headers or {})
                    res = with_conn.getresponse()
                    return res.status, res.read()
                finally:
                    with_conn.close()
            try:
                headers = origin | {"Content-Type": "application/json"}
                body = json.dumps(packet())
                self.assertEqual(request("POST","/api/sim/input",body,headers | {"Origin":"https://other.example"})[0],403)
                self.assertEqual(request("POST","/api/sim/input",body,headers)[0],204)
                self.assertEqual(json.loads(request("GET","/api/sim/state",headers=origin)[1])["q"],[0]*6)
                self.assertEqual(sorted(CAMERAS),[0,2,4,6,8,10])
                headers = origin | {"Content-Type":"image/jpeg","X-Sim-Client":OWNER}
                self.assertEqual(request("POST","/api/sim/camera/0",b"invalid",headers)[0],400)
                frame=bytes([255,216,255,217])
                self.assertEqual(request("POST","/api/sim/camera/0",frame,headers)[0],204)
                self.assertEqual(bus.take()[3],{0:frame})
            finally:
                server.shutdown()
                server.server_close()
                worker.join(2)


if __name__ == "__main__":
    unittest.main()
