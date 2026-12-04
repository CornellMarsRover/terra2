"""Run the Terra operator station on a local, isolated ROS 2 Jazzy graph."""
import argparse
from math import cos, radians, sin, tan
import os
from pathlib import Path
from threading import Thread
from time import monotonic

from gateway import CAMERAS, Gateway, make_server
from model import ARM_MOUNT, ARM_MOUNT_YAW, MODULE_NAMES, RADII, Sim

WIDTH, HEIGHT = 640, 480

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8778)
    parser.add_argument("--no-cameras", action="store_true", help="Do not load GStreamer or publish camera feeds.")
    args = parser.parse_args()
    if not 1024 <= args.port <= 65535:
        parser.error("Port must be between 1024 and 65535.")
    if os.environ.get("ROS_DISTRO") != "jazzy":
        parser.error("Source the ROS 2 Jazzy setup first.")
    if (os.environ.get("ROS_DOMAIN_ID") != "59"
            or os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST"
            or os.environ.get("ROS_STATIC_PEERS")
            or os.environ.get("ROS_DISCOVERY_SERVER")):
        parser.error("Use simulation domain 59, LOCALHOST discovery, and no static peers or discovery server.")
    if not (Path(__file__).resolve().parents[1] / "dist" / "index.html").is_file():
        parser.error("Build the browser first with npm ci and npm run build.")

    import rclpy
    from builtin_interfaces.msg import Time
    from geometry_msgs.msg import TransformStamped
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import JointState
    from tf2_ros import TransformBroadcaster

    if not args.no_cameras:
        import gi
        gi.require_version("Gst", "1.0")
        from gi.repository import Gst
        from foxglove_msgs.msg import CompressedVideo
        from sensor_msgs.msg import CameraInfo
        Gst.init(None)
        for name in ("appsrc", "jpegdec", "x264enc", "h264parse", "appsink"):
            if Gst.ElementFactory.find(name) is None:
                parser.error(f"Missing GStreamer element {name}. Install the packages in the README.")

    class Rover(Node):
        def __init__(self):
            super().__init__("terra_operator_sim")
            self.sim = Sim()
            self.gateway = Gateway(self.sim.snapshot())
            self.clock_pub = self.create_publisher(Clock, "/clock", 10)
            self.joint_pub = self.create_publisher(JointState, "/joint_states", 10)
            self.wheel_pub = self.create_publisher(JointState, "/sim/swerve_modules", 10)
            self.odom_pub = self.create_publisher(Odometry, "/sim/odom", 10)
            self.tf = TransformBroadcaster(self)
            self.last_tick = monotonic()
            self.elapsed = 0.
            self.stamp = Time()
            self.cameras = {}
            if not args.no_cameras:
                for cam in CAMERAS:
                    self.add_camera(cam)
            self.timer = self.create_timer(1 / 30, self.tick)

        def add_camera(self, cam):
            video = self.create_publisher(CompressedVideo, f"/camera_{cam}/h264", 10)
            info = self.create_publisher(CameraInfo, f"/camera_{cam}/camera_info", 10)
            # Keep bounded queues and independently decodable keyframes on reconnect.
            pipe = Gst.parse_launch(
                "appsrc name=source is-live=true format=time do-timestamp=true block=false "
                "max-buffers=1 leaky-type=downstream caps=image/jpeg,framerate=4/1 ! jpegdec ! "
                "videoconvert ! video/x-raw,format=I420 ! "
                "x264enc tune=zerolatency speed-preset=ultrafast key-int-max=4 bitrate=600 ! "
                "h264parse config-interval=-1 ! video/x-h264,stream-format=byte-stream,alignment=au ! "
                "appsink name=sink emit-signals=true sync=false max-buffers=1 drop=true")
            sink = pipe.get_by_name("sink")
            sink.connect("new-sample", self.publish_frame, cam, video, info)
            if pipe.set_state(Gst.State.PLAYING) == Gst.StateChangeReturn.FAILURE:
                raise RuntimeError(f"Could not start simulated camera {cam}.")
            self.cameras[cam] = (pipe, pipe.get_by_name("source"))

        def publish_frame(self, sink, cam, video_pub, info_pub):
            sample = sink.emit("pull-sample")
            if sample is None:
                return Gst.FlowReturn.EOS
            buf = sample.get_buffer()
            stamp = self.stamp
            name = f"camera_{cam}"
            video = CompressedVideo()
            video.timestamp = stamp
            video.frame_id = name
            video.format = "h264"
            video.data = buf.extract_dup(0, buf.get_size())
            video_pub.publish(video)
            info = CameraInfo()
            info.header.stamp = stamp
            info.header.frame_id = name
            info.width, info.height = WIDTH, HEIGHT
            f = HEIGHT / (2 * tan(radians(CAMERAS[cam]) / 2))
            cx, cy = WIDTH / 2, HEIGHT / 2
            info.distortion_model = "plumb_bob"
            info.d = [0.] * 5
            info.k = [f, 0., cx, 0., f, cy, 0., 0., 1.]
            info.r = [1., 0., 0., 0., 1., 0., 0., 0., 1.]
            info.p = [f, 0., cx, 0., 0., f, cy, 0., 0., 0., 1., 0.]
            info_pub.publish(info)
            return Gst.FlowReturn.OK

        def tick(self):
            now = monotonic()
            dt = min(.05, now - self.last_tick)
            self.last_tick = now
            self.elapsed += dt
            sec = int(self.elapsed)
            self.stamp = Time(sec=sec, nanosec=int((self.elapsed - sec) * 1e9))
            self.clock_pub.publish(Clock(clock=self.stamp))
            mode, command, events, jpeg = self.gateway.take(now)
            for event in events:
                self.sim.event(event)
            self.sim.tick(command, mode, dt)
            state = self.sim.snapshot()
            state["cameras"] = not args.no_cameras
            js = JointState()
            js.header.stamp = self.stamp
            js.name, js.position = self.sim.arm.names, state["q"]
            self.joint_pub.publish(js)
            wheels = JointState()
            wheels.header.stamp = self.stamp
            wheels.name = list(MODULE_NAMES)
            wheels.position = [m["angle"] for m in state["wheels"]]
            wheels.velocity = [m["speed"] / radius for m, radius in zip(state["wheels"], RADII, strict=True)]
            self.wheel_pub.publish(wheels)
            odom = Odometry()
            odom.header.stamp = self.stamp
            odom.header.frame_id, odom.child_frame_id = "sim_odom", "sim_chassis"
            pos, quat = odom.pose.pose.position, odom.pose.pose.orientation
            pos.x, pos.y = state["x"], state["y"]
            quat.z, quat.w = sin(state["heading"] / 2), cos(state["heading"] / 2)
            odom.twist.twist.linear.x, odom.twist.twist.linear.y, odom.twist.twist.angular.z = state["twist"]
            self.odom_pub.publish(odom)
            transform = TransformStamped()
            transform.header, transform.child_frame_id = odom.header, odom.child_frame_id
            transform.transform.translation.x, transform.transform.translation.y = pos.x, pos.y
            transform.transform.rotation = quat
            mount = TransformStamped()
            mount.header.stamp = self.stamp
            mount.header.frame_id, mount.child_frame_id = "sim_chassis", "base_link"
            offset = mount.transform.translation
            offset.x, offset.y, offset.z = ARM_MOUNT
            mount.transform.rotation.z = sin(ARM_MOUNT_YAW / 2)
            mount.transform.rotation.w = cos(ARM_MOUNT_YAW / 2)
            self.tf.sendTransform([transform, mount])
            with self.gateway.lock:
                self.gateway.state = state
            for cam, data in jpeg.items():
                if cam in self.cameras:
                    buf = Gst.Buffer.new_wrapped(data)
                    self.cameras[cam][1].emit("push-buffer", buf)

    rclpy.init()
    rover = Rover()
    rover.gateway.state["cameras"] = not args.no_cameras
    server = make_server(rover.gateway, args.port)
    Thread(target=server.serve_forever, daemon=True).start()
    print(f"Terra ROS simulator: http://127.0.0.1:{args.port}/?ros=1", flush=True)
    try:
        rclpy.spin(rover)
    except KeyboardInterrupt:
        pass
    finally:
        server.shutdown()
        server.server_close()
        for pipe, _ in rover.cameras.values():
            pipe.set_state(Gst.State.NULL)
        rover.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
