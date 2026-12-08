"""Read live DDS sensor messages and capture-time transforms in the running simulator."""
import json
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, JointState
from tf2_ros import Buffer, TransformListener


CAMERAS = {"scene": ("/camera", "camera_optical_frame"),
           "wrist": ("/wrist_camera", "wrist_camera_optical_frame"),
           "j1_mount": ("/j1_camera", "j1_camera_optical_frame")}


def ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def main():
    rclpy.init()
    node = rclpy.create_node("rc10_ros_live_probe")
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    samples = {}
    subscriptions = []
    def save(key):
        return lambda msg: samples.__setitem__(key, msg)
    subscriptions.append(node.create_subscription(JointState, "/joint_states", save("joints"),
                                                  qos_profile_sensor_data))
    for name, (prefix, _) in CAMERAS.items():
        for kind, stream, message in (("rgb", "color/image_raw", Image),
                                      ("depth", "depth/image_raw", Image),
                                      ("rgb_info", "color/camera_info", CameraInfo),
                                      ("depth_info", "depth/camera_info", CameraInfo)):
            subscriptions.append(node.create_subscription(
                message, f"{prefix}/{stream}", save((name, kind)), qos_profile_sensor_data))
    deadline = time.monotonic() + 35
    result = {}
    try:
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            joints = samples.get("joints")
            if joints is None or not set([*(f"joint_{i}" for i in range(1, 7)),
                                          "pgc_finger", "pgc_finger_mimic"]).issubset(joints.name):
                continue
            ready = True
            for name, (_, frame) in CAMERAS.items():
                values = [samples.get((name, kind)) for kind in ("rgb", "depth", "rgb_info", "depth_info")]
                if any(value is None for value in values):
                    ready = False
                    continue
                rgb, depth, rgb_info, depth_info = values
                if ns(rgb.header.stamp) != ns(depth.header.stamp):
                    ready = False
                    continue
                if (rgb.width, rgb.height) != (depth.width, depth.height) or not all(
                    info.width == rgb.width and info.height == rgb.height and info.k[0] > 0 and info.k[4] > 0
                    for info in (rgb_info, depth_info)):
                    raise AssertionError(f"{name}: invalid RGB-D dimensions or calibration")
                try:
                    tf = buffer.lookup_transform("world", frame, Time.from_msg(rgb.header.stamp))
                except Exception:
                    ready = False
                    continue
                result[name] = {"stamp_ns": ns(rgb.header.stamp), "width": rgb.width,
                                "height": rgb.height, "rgb_bytes": len(rgb.data),
                                "depth_bytes": len(depth.data), "tf_stamp_ns": ns(tf.header.stamp)}
            if ready and len(result) == 3:
                print(json.dumps({"dds": "PASS", "joint_stamp_ns": ns(joints.header.stamp),
                                  "joint_names": list(joints.name), "cameras": result}))
                return
        raise TimeoutError(f"incomplete live RGB-D/TF probe: {sorted(map(str, samples))}")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
