#!/usr/bin/env python3
"""ROS 2 astronaut command and ZED range perception node."""

from __future__ import annotations

import math
import threading
import time

import cv2
import message_filters
import numpy as np
import rclpy
from cmr_msgs.msg import AstronautCommand
from cv_bridge import CvBridge, CvBridgeError
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, PointCloud2, PointField
from std_msgs.msg import Float32, String
from ultralytics import YOLO

from astronaut_autonomy.depth_core import (
    TargetTracker,
    command_requires_distance,
    estimate_target_from_xyz,
    organized_xyz_from_buffer,
    safe_command_for,
)
from astronaut_autonomy.gesture_core import (
    LEFT_HIP,
    LEFT_SHOULDER,
    RIGHT_HIP,
    RIGHT_SHOULDER,
    GestureResult,
    GestureStabilizer,
    classify_pose,
)
from astronaut_autonomy.purple_core import is_purple_torso
from astronaut_autonomy.perception_runtime import (
    LatestSampleBuffer,
    PerformanceWindow,
    model_path_kind,
    require_model_file,
    result_is_fresh,
)


class HumanGestureDetectionNode(Node):
    def __init__(self):
        super().__init__("human_gesture_detection")

        self.declare_parameter("model_path", "yolo26n-pose.pt")
        self.declare_parameter("image_topic", "/zed/image")
        self.declare_parameter("pointcloud_topic", "/camera/points")
        self.declare_parameter("confidence_threshold", 0.50)
        self.declare_parameter("keypoint_threshold", 0.35)
        self.declare_parameter("confirmation_frames", 5)
        self.declare_parameter("clear_frames", 5)
        self.declare_parameter("sync_queue_size", 5)
        self.declare_parameter("sync_slop_seconds", 0.12)
        self.declare_parameter("minimum_distance_m", 0.30)
        self.declare_parameter("maximum_distance_m", 15.0)
        self.declare_parameter("depth_smoothing_alpha", 0.35)
        self.declare_parameter("depth_stale_after_seconds", 0.60)
        # When true, only people whose torso is purple can be the astronaut.
        self.declare_parameter("require_purple", False)
        self.declare_parameter("purple_min_fraction", 0.40)
        self.declare_parameter("inference_rate_hz", 7.5)
        self.declare_parameter("model_input_size", 640)
        self.declare_parameter("inference_device", "")
        self.declare_parameter("half_precision", False)
        self.declare_parameter("maximum_pose_result_age_s", 0.75)
        self.declare_parameter("camera_timeout_s", 0.75)
        self.declare_parameter("depth_timeout_s", 0.75)
        self.declare_parameter("freshness_check_rate_hz", 10.0)
        self.declare_parameter("enable_performance_logging", False)
        self.declare_parameter("metrics_interval_s", 10.0)
        self.declare_parameter("publish_debug_image", False)

        model_path = str(self.get_parameter("model_path").value)
        image_topic = str(self.get_parameter("image_topic").value)
        pointcloud_topic = str(self.get_parameter("pointcloud_topic").value)
        self.confidence_threshold = float(
            self.get_parameter("confidence_threshold").value
        )
        self.keypoint_threshold = float(
            self.get_parameter("keypoint_threshold").value
        )
        confirmation_frames = int(
            self.get_parameter("confirmation_frames").value
        )
        clear_frames = int(self.get_parameter("clear_frames").value)
        sync_queue_size = int(self.get_parameter("sync_queue_size").value)
        sync_slop_seconds = float(
            self.get_parameter("sync_slop_seconds").value
        )
        self.minimum_distance_m = float(
            self.get_parameter("minimum_distance_m").value
        )
        self.maximum_distance_m = float(
            self.get_parameter("maximum_distance_m").value
        )
        self.inference_rate_hz = float(
            self.get_parameter("inference_rate_hz").value
        )
        self.model_input_size = int(
            self.get_parameter("model_input_size").value
        )
        self.inference_device = str(
            self.get_parameter("inference_device").value
        ).strip()
        self.half_precision = bool(
            self.get_parameter("half_precision").value
        )
        self.maximum_pose_result_age_s = float(
            self.get_parameter("maximum_pose_result_age_s").value
        )
        self.camera_timeout_s = float(
            self.get_parameter("camera_timeout_s").value
        )
        self.depth_timeout_s = float(
            self.get_parameter("depth_timeout_s").value
        )
        self.publish_debug_image = bool(
            self.get_parameter("publish_debug_image").value
        )
        self.require_purple = bool(self.get_parameter("require_purple").value)
        self.purple_min_fraction = float(
            self.get_parameter("purple_min_fraction").value
        )
        if not 0.0 <= self.purple_min_fraction <= 1.0:
            raise ValueError("purple_min_fraction must be in [0, 1]")
        self.enable_performance_logging = bool(
            self.get_parameter("enable_performance_logging").value
        )
        self.metrics_interval_s = float(
            self.get_parameter("metrics_interval_s").value
        )

        for name, value in (
            ("inference_rate_hz", self.inference_rate_hz),
            (
                "freshness_check_rate_hz",
                float(self.get_parameter("freshness_check_rate_hz").value),
            ),
            ("metrics_interval_s", self.metrics_interval_s),
        ):
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(f"{name} must be finite and positive")
        for name, value in (
            ("maximum_pose_result_age_s", self.maximum_pose_result_age_s),
            ("camera_timeout_s", self.camera_timeout_s),
            ("depth_timeout_s", self.depth_timeout_s),
        ):
            if not math.isfinite(value) or value < 0.0:
                raise ValueError(f"{name} must be finite and nonnegative")
        if self.model_input_size < 32:
            raise ValueError("model_input_size must be at least 32 pixels")

        try:
            expanded_model_path = require_model_file(model_path)
        except FileNotFoundError as exc:
            raise RuntimeError(
                f"YOLO pose {exc}. "
                "Run ./run gesture-setup or set model_path."
            ) from exc
        try:
            self.model = YOLO(str(expanded_model_path))
        except Exception as exc:
            raise RuntimeError(
                f"YOLO pose model cannot be loaded: {expanded_model_path}: {exc}"
            ) from exc
        self.bridge = CvBridge()
        self.stabilizer = GestureStabilizer(
            confirmation_frames=confirmation_frames,
            clear_frames=clear_frames,
        )
        self.target_tracker = TargetTracker(
            smoothing_alpha=float(
                self.get_parameter("depth_smoothing_alpha").value
            ),
            stale_after_s=float(
                self.get_parameter("depth_stale_after_seconds").value
            ),
        )
        self.last_logged_state = None
        self.frame_buffer = LatestSampleBuffer()
        self.performance = PerformanceWindow()
        self.shutdown_event = threading.Event()
        self.started_monotonic_s = time.monotonic()
        self.last_image_monotonic_s = None
        self.last_depth_monotonic_s = None
        self.last_safety_reason = None
        self._safety_lock = threading.Lock()

        self.gesture_publisher = self.create_publisher(
            String, "/autonomy/human_gesture", 10
        )
        self.confidence_publisher = self.create_publisher(
            Float32, "/autonomy/human_gesture/confidence", 10
        )
        self.command_publisher = self.create_publisher(
            AstronautCommand, "/autonomy/astronaut/gesture_perception", 10
        )
        self.distance_publisher = self.create_publisher(
            Float32, "/autonomy/astronaut/distance", 10
        )
        self.target_publisher = self.create_publisher(
            PointStamped, "/autonomy/astronaut/target", 10
        )
        self.debug_publisher = self.create_publisher(
            Image, "/autonomy/human_gesture/debug_image", 2
        )

        self.image_subscriber = message_filters.Subscriber(
            self,
            Image,
            image_topic,
            qos_profile=qos_profile_sensor_data,
        )
        self.pointcloud_subscriber = message_filters.Subscriber(
            self,
            PointCloud2,
            pointcloud_topic,
            qos_profile=qos_profile_sensor_data,
        )
        self.image_subscriber.registerCallback(self._image_seen)
        self.pointcloud_subscriber.registerCallback(self._depth_seen)
        self.synchronizer = message_filters.ApproximateTimeSynchronizer(
            [self.image_subscriber, self.pointcloud_subscriber],
            queue_size=sync_queue_size,
            slop=sync_slop_seconds,
        )
        self.synchronizer.registerCallback(self.sensor_callback)

        freshness_rate_hz = float(
            self.get_parameter("freshness_check_rate_hz").value
        )
        self.freshness_timer = self.create_timer(
            1.0 / freshness_rate_hz, self._check_sensor_freshness
        )
        if self.enable_performance_logging:
            self.metrics_timer = self.create_timer(
                self.metrics_interval_s, self._log_performance
            )
        self.inference_thread = threading.Thread(
            target=self._inference_worker,
            name="astronaut-pose-inference",
            daemon=True,
        )
        self.inference_thread.start()

        self.get_logger().info(
            "Astronaut perception ready: "
            f"model={str(expanded_model_path)!r} "
            f"({model_path_kind(str(expanded_model_path))}), "
            f"image={image_topic!r}, pointcloud={pointcloud_topic!r}, "
            f"rate={self.inference_rate_hz:.1f} Hz, "
            f"imgsz={self.model_input_size}, debug={self.publish_debug_image}"
        )

    def _image_seen(self, _message: Image) -> None:
        self.last_image_monotonic_s = time.monotonic()
        self.performance.record_camera()

    def _depth_seen(self, _message: PointCloud2) -> None:
        self.last_depth_monotonic_s = time.monotonic()
        self.performance.record_depth()

    def sensor_callback(
        self,
        image_message: Image,
        pointcloud_message: PointCloud2,
    ) -> None:
        self.frame_buffer.put(
            (image_message, pointcloud_message),
            received_at_s=time.monotonic(),
        )

    def _inference_worker(self) -> None:
        interval_s = 1.0 / self.inference_rate_hz
        next_start_s = time.monotonic()
        while not self.shutdown_event.is_set():
            sample = self.frame_buffer.take(timeout_s=0.20)
            if sample is None:
                continue
            wait_s = max(0.0, next_start_s - time.monotonic())
            if self.shutdown_event.wait(wait_s):
                return
            # A newer synchronized pair may have arrived while throttling.
            while True:
                newer = self.frame_buffer.take(timeout_s=0.0)
                if newer is None:
                    break
                sample = newer
            started_s = time.monotonic()
            next_start_s = started_s + interval_s
            self._process_sample(sample.payload, sample.received_at_s, started_s)

    def _process_sample(
        self, payload, received_at_s: float, started_s: float
    ) -> None:
        image_message, pointcloud_message = payload
        try:
            frame = self.bridge.imgmsg_to_cv2(
                image_message, desired_encoding="bgr8"
            )
        except CvBridgeError as exc:
            self.get_logger().error(f"CvBridge input error: {exc}")
            self._publish_safety_stop("image_decode_failure")
            return

        try:
            predict_options = {
                "source": frame,
                "conf": self.confidence_threshold,
                "imgsz": self.model_input_size,
                "verbose": False,
            }
            if self.inference_device:
                predict_options["device"] = self.inference_device
            if self.half_precision:
                predict_options["half"] = True
            results = self.model.predict(
                **predict_options,
            )
        except Exception as exc:
            self.get_logger().error(
                f"Gesture inference failed: {exc!r}",
                throttle_duration_sec=2.0,
            )
            self._publish_safety_stop("inference_failure")
            return

        completed_s = time.monotonic()
        if not result_is_fresh(
            received_at_s,
            completed_s,
            self.maximum_pose_result_age_s,
        ):
            self.get_logger().warning(
                "Discarding stale pose inference result",
                throttle_duration_sec=2.0,
            )
            self._publish_safety_stop("stale_pose_result")
            return

        observation, target_pose = self._best_pose_and_gesture(
            results, frame
        )
        stable = self.stabilizer.update(observation)
        astronaut_detected = target_pose is not None

        estimate = None
        if target_pose is not None:
            try:
                xyz = self._pointcloud_xyz(pointcloud_message)
                estimate = estimate_target_from_xyz(
                    target_pose,
                    xyz,
                    image_size=(frame.shape[1], frame.shape[0]),
                    minimum_keypoint_confidence=self.keypoint_threshold,
                    minimum_distance_m=self.minimum_distance_m,
                    maximum_distance_m=self.maximum_distance_m,
                )
            except (TypeError, ValueError) as exc:
                self.get_logger().error(
                    f"Cannot decode ZED point cloud: {exc}",
                    throttle_duration_sec=2.0,
                )

        now = self.get_clock().now().nanoseconds / 1_000_000_000.0
        tracked = self.target_tracker.update(
            astronaut_detected=astronaut_detected,
            estimate=estimate,
            now=now,
        )
        distance_valid = tracked.depth_status == "VALID"
        # A held stable label can outlive one bad pose frame. Never pair a
        # lingering command label with another visible person's depth.
        depth_matches_gesture = observation.label == stable.label
        command = safe_command_for(
            stable.label,
            distance_valid and depth_matches_gesture,
        )

        self._publish_outputs(
            image_message,
            pointcloud_message,
            stable,
            command,
            tracked,
        )
        self.last_safety_reason = None
        message_age_s = self._message_age_s(image_message)
        self.performance.record_inference(
            inference_s=completed_s - started_s,
            command_latency_s=completed_s - received_at_s,
            message_age_s=message_age_s,
        )

        state = (stable.label, command, tracked.depth_status)
        if state != self.last_logged_state:
            distance_text = (
                f"{tracked.estimate.distance_m:.2f} m"
                if tracked.estimate is not None
                else "unavailable"
            )
            self.get_logger().info(
                f"Gesture={stable.label}, command={command}, "
                f"confidence={stable.confidence:.2f}, "
                f"distance={distance_text} ({tracked.depth_status})"
            )
            self.last_logged_state = state

        if self.publish_debug_image and results:
            debug_frame = results[0].plot()
            self._annotate_debug(
                debug_frame,
                stable,
                command,
                tracked.depth_status,
                tracked.estimate,
            )
            self._publish_debug_image(debug_frame, image_message)

    def _check_sensor_freshness(self) -> None:
        now_s = time.monotonic()
        uptime_s = now_s - self.started_monotonic_s
        image_age = (
            math.inf
            if self.last_image_monotonic_s is None
            else now_s - self.last_image_monotonic_s
        )
        depth_age = (
            math.inf
            if self.last_depth_monotonic_s is None
            else now_s - self.last_depth_monotonic_s
        )
        reason = None
        if uptime_s > self.camera_timeout_s and image_age > self.camera_timeout_s:
            reason = "camera_timeout"
        elif uptime_s > self.depth_timeout_s and depth_age > self.depth_timeout_s:
            reason = "depth_timeout"
        if reason is not None:
            self._publish_safety_stop(reason)
        elif self.last_safety_reason in ("camera_timeout", "depth_timeout"):
            self.last_safety_reason = None

    def _publish_safety_stop(self, reason: str) -> None:
        with self._safety_lock:
            if reason == self.last_safety_reason:
                return
            self.last_safety_reason = reason
            self.stabilizer.reset()
            message = AstronautCommand()
            message.header.stamp = self.get_clock().now().to_msg()
            message.header.frame_id = "astronaut_perception_watchdog"
            message.gesture = "NONE"
            message.command = "NONE"
            message.confidence = 1.0
            message.source = "GESTURE"
            message.decision_reason = reason
            message.safety_stop = True
            message.astronaut_detected = False
            message.distance_required = False
            message.distance_valid = False
            message.depth_status = "UNAVAILABLE"
            message.distance_m = math.nan
            message.direction = "UNKNOWN"
            message.horizontal_angle_deg = math.nan
            self.command_publisher.publish(message)
            self.gesture_publisher.publish(String(data="NONE"))
            self.confidence_publisher.publish(Float32(data=0.0))
            self.get_logger().warning(
                f"Perception safety stop: {reason}",
                throttle_duration_sec=2.0,
            )

    def _log_performance(self) -> None:
        _received, overwritten = self.frame_buffer.counters()
        values = self.performance.snapshot(overwritten)
        self.get_logger().info(
            "Perception metrics: "
            f"camera={values['camera_fps']:.1f} fps, "
            f"depth={values['depth_fps']:.1f} fps, "
            f"inference={values['inference_fps']:.1f} fps, "
            f"inference={values['inference_ms']:.1f} ms, "
            f"command={values['command_latency_ms']:.1f} ms, "
            f"ROS age={values['message_age_ms']:.1f} ms, "
            f"overwritten={values['overwritten_frames']}, "
            f"CPU={values['cpu_percent_one_core']:.1f}%, "
            f"RSS={values['rss_mib']:.1f} MiB"
        )

    def _message_age_s(self, message: Image) -> float:
        stamp_s = (
            float(message.header.stamp.sec)
            + float(message.header.stamp.nanosec) / 1_000_000_000.0
        )
        if stamp_s <= 0.0:
            return math.nan
        return max(0.0, self.get_clock().now().nanoseconds / 1e9 - stamp_s)

    def _best_pose_and_gesture(self, results, frame):
        best_gesture = GestureResult("NONE", 0.0)
        best_gesture_pose = None
        best_visible_pose = None
        best_visibility = 0.0

        for result in results:
            if result.keypoints is None or result.keypoints.data is None:
                continue
            poses = result.keypoints.data.detach().cpu().numpy()
            for pose in poses:
                # Bystanders are ignored entirely when purple is required.
                if self.require_purple and not is_purple_torso(
                    frame,
                    pose,
                    min_fraction=self.purple_min_fraction,
                    min_keypoint_confidence=self.keypoint_threshold,
                ):
                    continue
                visibility = self._torso_visibility(pose)
                if visibility > best_visibility:
                    best_visibility = visibility
                    best_visible_pose = pose
                candidate = classify_pose(
                    pose,
                    min_keypoint_confidence=self.keypoint_threshold,
                )
                if (
                    candidate.label != "NONE"
                    and math.isfinite(candidate.confidence)
                    and candidate.confidence > best_gesture.confidence
                ):
                    best_gesture = candidate
                    best_gesture_pose = pose

        if best_gesture_pose is not None:
            return best_gesture, best_gesture_pose
        if best_visibility >= self.keypoint_threshold:
            return best_gesture, best_visible_pose
        return best_gesture, None

    @staticmethod
    def _torso_visibility(pose) -> float:
        indices = (LEFT_SHOULDER, RIGHT_SHOULDER, LEFT_HIP, RIGHT_HIP)
        if pose is None or len(pose) <= max(indices):
            return 0.0
        return min(float(pose[index][2]) for index in indices)

    @staticmethod
    def _pointcloud_xyz(message: PointCloud2) -> np.ndarray:
        fields = {field.name: field for field in message.fields}
        missing = {"x", "y", "z"} - set(fields)
        if missing:
            raise ValueError(
                "missing PointCloud2 fields: " + ", ".join(sorted(missing))
            )
        for name in ("x", "y", "z"):
            field = fields[name]
            if field.datatype != PointField.FLOAT32 or field.count != 1:
                raise TypeError(f"{name} must be one FLOAT32 field")
        if message.height <= 1:
            raise ValueError("distance requires an organized point cloud")
        return organized_xyz_from_buffer(
            message.data,
            height=message.height,
            width=message.width,
            point_step=message.point_step,
            row_step=message.row_step,
            x_offset=fields["x"].offset,
            y_offset=fields["y"].offset,
            z_offset=fields["z"].offset,
            is_bigendian=message.is_bigendian,
        )

    def _publish_outputs(
        self,
        image_message,
        pointcloud_message,
        stable,
        command,
        tracked,
    ) -> None:
        self.gesture_publisher.publish(String(data=stable.label))
        self.confidence_publisher.publish(
            Float32(data=float(stable.confidence))
        )

        estimate = tracked.estimate
        perception = AstronautCommand()
        perception.header = image_message.header
        perception.gesture = stable.label
        perception.command = command
        perception.confidence = float(stable.confidence)
        perception.source = "GESTURE"
        perception.decision_reason = "gesture_perception"
        perception.safety_stop = False
        perception.astronaut_detected = bool(tracked.astronaut_detected)
        perception.distance_required = command_requires_distance(stable.label)
        perception.distance_valid = tracked.depth_status == "VALID"
        perception.depth_status = tracked.depth_status
        perception.distance_m = (
            float(estimate.distance_m) if estimate is not None else math.nan
        )
        perception.direction = estimate.direction if estimate else "UNKNOWN"
        perception.horizontal_angle_deg = (
            float(estimate.horizontal_angle_deg) if estimate else math.nan
        )
        perception.depth_samples = estimate.sample_count if estimate else 0
        if estimate is not None:
            perception.position.x = float(estimate.position_m[0])
            perception.position.y = float(estimate.position_m[1])
            perception.position.z = float(estimate.position_m[2])
        self.command_publisher.publish(perception)
        self.distance_publisher.publish(
            Float32(data=perception.distance_m)
        )

        if estimate is not None and tracked.depth_status == "VALID":
            target = PointStamped()
            target.header = pointcloud_message.header
            target.point = perception.position
            self.target_publisher.publish(target)

    @staticmethod
    def _annotate_debug(frame, stable, command, depth_status, estimate) -> None:
        color = (0, 220, 0) if command != "NONE" else (0, 80, 255)
        cv2.rectangle(frame, (0, 0), (frame.shape[1], 86), (0, 0, 0), -1)
        cv2.putText(
            frame,
            f"Gesture: {stable.label}  Command: {command}",
            (18, 34),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.82,
            color,
            2,
            cv2.LINE_AA,
        )
        if estimate is None:
            depth_text = f"ZED distance: unavailable ({depth_status})"
        else:
            depth_text = (
                f"ZED distance: {estimate.distance_m:.2f} m  "
                f"bearing: {estimate.direction} "
                f"{estimate.horizontal_angle_deg:+.1f} deg ({depth_status})"
            )
        cv2.putText(
            frame,
            depth_text,
            (18, 68),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.65,
            (230, 230, 230),
            2,
            cv2.LINE_AA,
        )

    def _publish_debug_image(self, frame, source_message: Image) -> None:
        try:
            output = self.bridge.cv2_to_imgmsg(frame, encoding="bgr8")
            output.header = source_message.header
            self.debug_publisher.publish(output)
        except CvBridgeError as exc:
            self.get_logger().error(f"CvBridge output error: {exc}")

    def destroy_node(self):
        self.shutdown_event.set()
        self.frame_buffer.close()
        if hasattr(self, "inference_thread"):
            self.inference_thread.join(timeout=2.0)
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = HumanGestureDetectionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
