"""Verify the rover stays on the real MDRS terrain and drives in the isolated sim."""
import json
import math
from pathlib import Path
from threading import Event, Thread
from time import monotonic, sleep
import rclpy
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image
from rosgraph_msgs.msg import Clock
from capture_frame import png
from test_controls_live import state, until, hold

def main(snapshot=None):
    rclpy.init()
    node = rclpy.create_node("mdrs_terrain_probe")
    z, frames, clocks = [], [], []
    node.create_subscription(Odometry, "/terra_gz/odom",
                             lambda m: z.append(m.pose.pose.position.z),qos_profile_sensor_data)
    latest = [None]
    def recv(msg):
        latest[0]=msg
        frames.append(monotonic())
    node.create_subscription(Image,"/camera_0/image_raw",recv,qos_profile_sensor_data)
    node.create_subscription(Clock,"/clock",lambda m: clocks.append((monotonic(),m.clock.sec+m.clock.nanosec*1e-9)),qos_profile_sensor_data)
    done=Event()
    def spin():
        while not done.is_set(): rclpy.spin_once(node,timeout_sec=.05)
    worker=Thread(target=spin,daemon=True)
    worker.start()
    try:
        until(lambda s:s.get("backend")=="gazebo", timeout=60)
        deadline=monotonic()+25
        while (len(frames)<6 or len(z)<12) and monotonic()<deadline: sleep(.1)
        assert len(frames)>=6 and len(z)>=12, "Terrain camera or odometry missing"
        start=hold("stop",{},1.2)
        start_z=z[-1]
        t=monotonic()
        forward=hold("drive",{"x":.36},3.0)
        piv=hold("drive",{"w":.55},1.8)
        stop=hold("stop",{},1.4)
        end=monotonic()
        dx=forward["x"]-start["x"];dy=forward["y"]-start["y"]
        c=[(a,b) for a,b in clocks if t<=a<=end]
        result=dict(drive_m=round(-(math.cos(start["heading"])*dx+math.sin(start["heading"])*dy),3),
                    yaw_deg=round(math.degrees(math.remainder(piv["heading"]-forward["heading"],math.tau)),1),
                    start_z_m=round(start_z,3),end_z_m=round(z[-1],3),
                    min_recent_z_m=round(min(z[-150:]),3),
                    camera_fps=round(sum(t<=a<=end for a in frames)/(end-t),2),
                    real_time_factor=round((c[-1][1]-c[0][1])/(c[-1][0]-c[0][0]),3),
                    end_speed_m_s=round(math.hypot(*stop["twist"][:2]),3))
        print("MDRS_RESULT="+json.dumps(result),flush=True)
        assert result["min_recent_z_m"]>-.7 and result["drive_m"]>.3 and result["yaw_deg"]>12 and result["end_speed_m_s"]<.08, result
        if snapshot:
            png(latest[0],Path(snapshot))
    finally:
        done.set()
        worker.join()
        node.destroy_node()
        rclpy.shutdown()

if __name__=="__main__":
    import os
    if os.getenv("ROS_DOMAIN_ID")!="180":
        raise SystemExit("Terrain validation requires isolated ROS domain 180.")
    main(os.getenv("TERRA_GZ_MDRS_SNAPSHOT"))
