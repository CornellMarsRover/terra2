"""Check the live sim graph. Open the operator station before camera checks."""
import argparse
import os
from time import monotonic


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--no-cameras", action="store_true")
    args = parser.parse_args()
    if os.environ.get("ROS_DOMAIN_ID") != "59" or os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST":
        parser.error("Run on isolated sim domain 59 with LOCALHOST discovery.")
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from nav_msgs.msg import Odometry
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import CameraInfo, JointState
    from gateway import CAMERAS
    if not args.no_cameras:
        from foxglove_msgs.msg import CompressedVideo

    rclpy.init()
    node = rclpy.create_node("terra_operator_sim_smoke")
    wanted = {}
    seen = set()

    def expect(topic, kind, valid):
        wanted[topic] = node.create_subscription(
            kind, topic, lambda msg: seen.add(topic) if valid(msg) else None, qos_profile_sensor_data)

    expect("/clock", Clock, lambda m: m.clock.sec or m.clock.nanosec)
    expect("/joint_states", JointState, lambda m: m.name == [f"joint_{i}" for i in range(1, 7)] and len(m.position) == 6)
    expect("/sim/odom", Odometry, lambda m: m.child_frame_id == "sim_chassis")
    expect("/sim/swerve_modules", JointState, lambda m: len(m.position) == len(m.velocity) == 4)
    if not args.no_cameras:
        for cam in CAMERAS:
            expect(f"/camera_{cam}/h264", CompressedVideo, lambda m: m.format=="h264" and len(m.data)>0)
            expect(f"/camera_{cam}/camera_info", CameraInfo, lambda m: m.width==640 and m.height==480 and m.k[0]>0.)
    try:
        end = monotonic() + 15
        while monotonic() < end and len(seen) < len(wanted):
            rclpy.spin_once(node, timeout_sec=.12)
        missing = wanted.keys() - seen
        if missing:
            raise SystemExit(f"Missing or malformed: {', '.join(sorted(missing))}")
        print(f"Received valid messages on {len(seen)} simulated ROS topics.")
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
