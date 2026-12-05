"""Native Qt pilot for the isolated Gazebo front-camera test; no browser needed."""
import math
import os
import sys
from threading import Lock, Thread
from time import monotonic

from PyQt5.QtCore import QEvent, Qt, QTimer
from PyQt5.QtGui import QImage, QPixmap
from PyQt5.QtWidgets import QApplication, QLabel, QMainWindow, QVBoxLayout, QWidget
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


class PilotIO:
    def __init__(self, node):
        self.lock = Lock()
        self.frame = None
        self.stamp = -1.
        self.speed = 0.
        self.pub = node.create_publisher(Twist, "/terra_gz/pilot_input", qos_profile_sensor_data)
        node.create_subscription(Image, "/camera_0/image_raw", self.image, qos_profile_sensor_data)
        node.create_subscription(Odometry, "/terra_gz/odom", self.odom, qos_profile_sensor_data)

    def image(self, msg):
        if msg.encoding.lower() != "rgb8" or (msg.width, msg.height) != (320,240):
            return
        # Copy the pixels before handing the frame from the ROS worker to Qt.
        q = QImage(bytes(msg.data), msg.width, msg.height, msg.step, QImage.Format_RGB888).copy()
        with self.lock:
            self.frame, self.stamp = q, monotonic()

    def odom(self, msg):
        t = msg.twist.twist.linear
        with self.lock:
            self.speed = math.hypot(t.x,t.y)

    def drive(self, x=0., y=0., w=0.):
        cmd = Twist()
        cmd.linear.x, cmd.linear.y, cmd.angular.z = x,y,w
        self.pub.publish(cmd)


class PilotWindow(QMainWindow):
    KEYS = {Qt.Key_W,Qt.Key_A,Qt.Key_S,Qt.Key_D,Qt.Key_Q,Qt.Key_E}

    def __init__(self,io):
        super().__init__()
        self.io=io
        self.keys=set()
        self.shown=-1.
        title = "Terra Rover | MDRS Front Camera" if os.getenv("TERRA_GZ_TERRAIN") == "mdrs" else "Terra Rover | Gazebo Front Camera"
        self.setWindowTitle(title)
        self.resize(840,700)
        area=QWidget()
        area.setStyleSheet("background:#162029;color:#e6edf1;font-size:15px")
        layout=QVBoxLayout(area)
        self.camera=QLabel("Waiting for live Gazebo camera")
        self.camera.setAlignment(Qt.AlignCenter)
        self.camera.setMinimumSize(320,240)
        self.status=QLabel()
        self.hint=QLabel("W/S forward and reverse   A/D strafe   Q/E turn   Space stop")
        self.hint.setAlignment(Qt.AlignCenter)
        layout.addWidget(self.camera,1)
        layout.addWidget(self.status)
        layout.addWidget(self.hint)
        self.setCentralWidget(area)
        self.setFocusPolicy(Qt.StrongFocus)
        self.timer=QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.start(33)

    def stop(self):
        self.keys.clear()
        self.io.drive()

    def event(self,event):
        if event.type()==QEvent.WindowDeactivate and hasattr(self,"keys"):
            self.stop()
        return super().event(event)

    def keyPressEvent(self,event):
        k=event.key()
        if k==Qt.Key_Space:
            self.stop()
        elif k in self.KEYS:
            if not event.isAutoRepeat():
                self.keys.add(k)
        else:
            super().keyPressEvent(event)

    def keyReleaseEvent(self,event):
        if event.key() in self.KEYS:
            if not event.isAutoRepeat():
                self.keys.discard(event.key())
                if not self.keys:
                    self.io.drive()
        else:
            super().keyReleaseEvent(event)

    def closeEvent(self,event):
        self.stop()
        super().closeEvent(event)

    def tick(self):
        with self.io.lock:
            frame, stamp, speed=self.io.frame,self.io.stamp,self.io.speed
        # A frozen camera must not leave the rover driving blind.
        fresh=monotonic()-stamp < .4
        active=self.isActiveWindow() and fresh
        if frame is not None and stamp!=self.shown:
            self.camera.setPixmap(QPixmap.fromImage(frame).scaled(
                min(self.camera.width(),720),min(self.camera.height(),540),
                Qt.KeepAspectRatio,Qt.FastTransformation))
            self.shown=stamp
        if not active:
            self.stop()
        else:
            x=int(Qt.Key_W in self.keys)-int(Qt.Key_S in self.keys)
            y=int(Qt.Key_A in self.keys)-int(Qt.Key_D in self.keys)
            w=int(Qt.Key_Q in self.keys)-int(Qt.Key_E in self.keys)
            gain=.44/max(1.,math.hypot(x,y))
            self.io.drive(x*gain,y*gain,.65*w)
        self.status.setText(("SIMULATION ONLY  ·  "+("LIVE" if fresh else "STALE — drive inhibited")
                             +f"  ·  {speed:.2f} m/s  ·  "
                             +("keyboard active" if active else "click here to drive")))


def main():
    if os.getenv("ROS_DOMAIN_ID")!="181" or os.getenv("ROS_AUTOMATIC_DISCOVERY_RANGE")!="LOCALHOST":
        raise SystemExit("Launch only via the isolated Gazebo pilot")
    app=QApplication(sys.argv)
    rclpy.init()
    node=rclpy.create_node("terra_native_camera_pilot")
    io=PilotIO(node)
    def spin():
        try:
            rclpy.spin(node)
        except ExternalShutdownException:
            pass
    worker=Thread(target=spin,daemon=True)
    worker.start()
    ui=PilotWindow(io)
    ui.show()
    ui.activateWindow()
    ui.setFocus()
    print("Terra native front-camera window open",flush=True)
    try:
        app.exec_()
    finally:
        if rclpy.ok():
            io.drive()
            rclpy.shutdown()
        worker.join(timeout=2)
        node.destroy_node()


if __name__=="__main__":
    main()
