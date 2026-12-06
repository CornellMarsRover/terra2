"""Drive the arm tip through points to test the IK.

    ros2 run moveit_servo test_ik                       print where the tip is
    ros2 run moveit_servo test_ik --square 0.05         5 cm upright square
    ros2 run moveit_servo test_ik --pitch 10            tool turns UP, tip stays put
    ros2 run moveit_servo test_ik --yaw 10              tool turns RIGHT, tip stays put
    ros2 run moveit_servo test_ik --points="0,0.55,0.25; 0.05,0.55,0.25"

Points are x,y,z in meters from the base: +x right, +y forward, +z up.
The square starts and ends at the current tip position.
"""

import argparse
import math
import sys

import rclpy
from rclpy.utilities import remove_ros_args

from moveit_servo.client import ArmClient, MoveFailed, show
from moveit_servo.kinematics import rotation


def parse_points(text):
    points = []
    for chunk in filter(str.strip, text.split(";")):
        values = tuple(float(v) for v in chunk.split(","))
        if len(values) != 3 or not all(math.isfinite(v) for v in values):
            raise argparse.ArgumentTypeError(f"'{chunk.strip()}' is not x,y,z")
        points.append(values)
    if not points:
        raise argparse.ArgumentTypeError("no points given")
    return points


def square(start, size):
    x, y, z = start
    return [(x + size, y, z), (x + size, y, z + size), (x, y, z + size), (x, y, z)]


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--square", type=float, metavar="SIZE", help="side in meters")
    group.add_argument("--points", type=parse_points, help='"x,y,z; x,y,z; ..."')
    group.add_argument("--pitch", type=float, metavar="DEG", help="turn the tool up")
    group.add_argument("--yaw", type=float, metavar="DEG", help="turn the tool right")
    parser.add_argument("--yes", action="store_true", help="do not ask before each move")
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])
    if args.square is not None and not 0.0 < args.square <= 0.3:
        parser.error("--square must be between 0 and 0.3 m")

    for angle in (args.pitch, args.yaw):
        if angle is not None and not abs(angle) <= 30.0:
            parser.error("--pitch and --yaw must be within 30 degrees")

    # Keep rclpy's own Ctrl-C handler off so that the stop request can still be sent.
    rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    node = ArmClient("test_ik")
    ok = False
    try:
        node.connect()
        tip = node.position
        print(f"Tip is at {show(tip)}")
        turn = None
        points = args.points or []
        if args.square:
            points = square(tip, args.square)
        elif args.pitch is not None:
            # About the tool's own right-hand axis.
            turn = rotation(node.rotation[:, 0], math.radians(args.pitch)) @ node.rotation
            points = [tip]
        elif args.yaw is not None:
            turn = rotation((0.0, 0.0, 1.0), math.radians(-args.yaw)) @ node.rotation
            points = [tip]
        for number, point in enumerate(points, 1):
            print(f"Point {number}/{len(points)}: {show(point)}")
            if not args.yes:
                input("  Enter to move, Ctrl-C to stop: ")
            print(f"  {node.move_to(point, turn)}   measured {show(node.position)}")
        if points:
            print("All points reached.")
        ok = True
    except MoveFailed as exc:
        print(f"  {exc}\nTest stopped.")
    except (KeyboardInterrupt, EOFError):
        print()
        stopped = node.stop()
        print("Arm stopped; holding." if stopped else "STOP NOT CONFIRMED. Use the e-stop.")
    finally:
        node.destroy_node()
        rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
