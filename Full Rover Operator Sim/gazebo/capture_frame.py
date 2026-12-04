"""Save a single measured Gazebo/ROS RGB frame without extra dependencies."""
import struct
import sys
import zlib
from pathlib import Path
from time import monotonic
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


def chunk(name, data):
    return (struct.pack(">I", len(data)) + name + data +
            struct.pack(">I", zlib.crc32(name + data)))


def png(msg, path):
    if msg.encoding not in ("rgb8", "bgr8", "rgba8", "bgra8"):
        raise ValueError(f"Unexpected Gazebo image encoding: {msg.encoding}")
    rgb = bytes(msg.data)
    width, height = msg.width, msg.height
    n = 4 if "a" in msg.encoding else 3
    if n == 4:
        pix = bytearray(width * height * 3)
        for row in range(height):
            for col in range(width):
                a, b = row * msg.step + col * n, (row * width + col) * 3
                pix[b:b+3] = rgb[a:a+3]
        rgb, step = bytes(pix), width * 3
    else:
        step = msg.step
    if msg.encoding.startswith("bgr"):
        pix = bytearray(rgb)
        for row in range(height):
            for col in range(width):
                pos = row * step + col * 3
                pix[pos], pix[pos+2] = pix[pos+2], pix[pos]
        rgb = bytes(pix)
    rows = b"".join(b"\0" + rgb[row*step:row*step+width*3] for row in range(height))
    path.write_bytes(b"\x89PNG\r\n\x1a\n" +
                     chunk(b"IHDR", struct.pack(">IIBBBBB", width, height, 8, 2, 0, 0, 0)) +
                     chunk(b"IDAT", zlib.compress(rows)) + chunk(b"IEND", b""))


def main(path, topic="/terra_gz/preview"):
    rclpy.init()
    node = rclpy.create_node("terra_overview_capture")
    frames = []
    node.create_subscription(Image, topic, frames.append, qos_profile_sensor_data)
    try:
        end = monotonic() + 18
        while not frames and monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.2)
        if not frames:
            raise RuntimeError("No actual image received from Gazebo")
        png(frames[-1], path)
        print(f"Captured actual Gazebo image: {frames[-1].width}×{frames[-1].height}")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main(Path(sys.argv[1]), *sys.argv[2:])
