"""Passive regression for 1feb8aa. Run in a sourced, running RC10 sim:

docker exec -i rc10_amp-rc10-1 bash -lc \
  'source /ws/install/setup.bash && cd /ws/tests/perception && python3 -' \
  < tests/perception/live_wrist_roll.py

Only subscriptions and TF lookups. No pixel data is written.
"""
import json
import time
from datetime import datetime, timezone

import numpy as np
import rclpy
from message_filters import Subscriber, TimeSynchronizer
from rclpy.qos import qos_profile_sensor_data
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from sensor_msgs_py.point_cloud2 import dtype_from_fields
from tf2_ros import Buffer, TransformListener

from live_cameras import gz_poses, matrix_from_tf, pose_vector

# Independent pre-roll baselines, from the parent of 1feb8aa.
BASE = {
    "wrist_camera": ("flange", [.125, 0, .100], [0, -.18583, 3.14159265]),
    "j1_camera": ("link_1", [0, 0, .610], [0, .34296, 1.5707963]),
    "camera": ("world", [1.65, 0, 1.55], [0, .82, 3.14159265]),
}
# Optical basis vectors expressed in camera-link coordinates: right, down, forward.
OPTICAL = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]])


def degrees(matrix):
    return float(np.degrees(Rotation.from_matrix(matrix).magnitude()))


def streams(node, camera):
    topics = [(Image, "color/image_raw"), (Image, "depth/image_raw"),
              (CameraInfo, "color/camera_info"), (PointCloud2, "points")]
    subs = [Subscriber(node, typ, f"/{camera}/{suffix}", qos_profile=qos_profile_sensor_data)
            for typ, suffix in topics]
    sync = TimeSynchronizer(subs, 5)
    sample = []
    sync.registerCallback(lambda *msgs: sample.extend(msgs) if not sample else None)
    try:
        deadline = time.monotonic() + 20
        while not sample and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.1)
        if not sample:
            raise RuntimeError("no exact-stamp RGB/depth/intrinsics/optical cloud bundle")
        rgb, depth, info, cloud = sample
        h, w = rgb.height, rgb.width
        frames = sorted({m.header.frame_id for m in sample})
        if (min(h, w) <= 0 or any((m.height, m.width) != (h, w) for m in sample)
                or rgb.encoding != "rgb8" or depth.encoding != "32FC1"):
            raise ValueError(f"unexpected registered stream formats: "
                             f"{[(m.width, m.height) for m in sample]} {rgb.encoding} {depth.encoding}")

        # An asymmetric grid exercises both axes away from the principal point.
        vs, us = np.mgrid[11:h:23, 7:w:29]
        pixels = np.ndarray((h, w, 3), np.uint8, rgb.data, strides=(rgb.step, 3, 1))[vs, us]
        z = np.ndarray((h, w), ">f4" if depth.is_bigendian else "<f4",
                       depth.data, strides=(depth.step, 4))[vs, us]
        dtype = dtype_from_fields(cloud.fields, point_step=cloud.point_step)
        pts = np.ndarray((h, w), dtype.newbyteorder(">" if cloud.is_bigendian else "<"),
                         cloud.data, strides=(cloud.row_step, cloud.point_step))[vs, us]
        # Packed PCL RGB uses bits 16..23 for red, 8..15 green and 0..7 blue.
        color = pts["rgb" if "rgb" in pts.dtype.names else "rgba"]
        packed = color.view(">u4" if cloud.is_bigendian else "<u4")
        cloud_rgb = np.stack([(packed >> n) & 255 for n in (16, 8, 0)], axis=-1)
        x, y, cz = (pts[f] for f in "xyz")
        valid = np.isfinite(z) & (z > 0) & np.isfinite(x) & np.isfinite(y) & np.isfinite(cz) & (cz > 0)
        if valid.sum() < 20:
            raise ValueError(f"too few depth/cloud correspondences ({valid.sum()})")
        fx, cx, fy, cy = (info.k[i] for i in [0, 2, 4, 5])
        du = x[valid] * fx / cz[valid] + cx - us[valid]
        dv = y[valid] * fy / cz[valid] + cy - vs[valid]
        px = float(np.percentile(np.maximum(abs(du), abs(dv)), 99))
        dz = float(np.percentile(abs(z[valid] - cz[valid]), 99))
        contrast = float(pixels.std(axis=0).max())
        color_match = float(np.all(pixels[valid] == cloud_rgb[valid], axis=-1).mean())
        stamp = rgb.header.stamp
        return dict(stamp_ns=int(stamp.sec * 10**9 + stamp.nanosec), frames=frames,
                    size=[w, h], encodings=[rgb.encoding, depth.encoding],
                    rgb_spatial_std=round(contrast, 3), matched_grid_points=int(valid.sum()),
                    cloud_rgb_match_fraction=round(color_match, 5),
                    p99_xy_reprojection_px=round(px, 4), p99_z_error_m=round(dz, 6),
                    passed=(frames == [camera + "_optical_frame"] and contrast > 2
                            and px <= 1.1 and dz < .002 and color_match >= .99))
    finally:
        for sub in subs:
            node.destroy_subscription(sub.sub)


def geometry(buffer, camera, models):
    def tf(parent, child):
        return matrix_from_tf(buffer.lookup_transform(parent, child, rclpy.time.Time()).transform)[0]

    parent, xyz, rpy = BASE[camera]
    link = camera + "_link"
    mount = tf(parent, link)
    optical = tf(link, camera + "_optical_frame")
    world = tf("world", link)
    old = Rotation.from_euler("xyz", rpy).as_matrix() @ OPTICAL
    change = old.T @ mount[:3, :3] @ optical[:3, :3]
    target = np.diag([-1, -1, 1]) if camera == "wrist_camera" else np.eye(3)
    roll_error = degrees(target.T @ change)
    optical_error = degrees(OPTICAL.T @ optical[:3, :3])
    origin_mm = float(1000 * np.linalg.norm(mount[:3, 3] - xyz))
    child_mm = float(1000 * np.linalg.norm(optical[:3, 3]))
    pos, quat = pose_vector(models[camera])
    sim_mm = float(1000 * np.linalg.norm(world[:3, 3] - pos))
    sim_deg = degrees(world[:3, :3].T @ Rotation.from_quat(quat).as_matrix())
    return dict(optical_axis_dots_vs_pre_roll=np.diag(change).round(8).tolist(),
                mount_origin_error_mm=round(origin_mm, 6), rotation_target_error_deg=round(roll_error, 6),
                optical_child_error_deg=round(optical_error, 6), optical_child_offset_mm=round(child_mm, 6),
                gazebo_to_link_mm=round(sim_mm, 5), gazebo_to_link_deg=round(sim_deg, 5),
                passed=max(roll_error, optical_error) < .001 and max(origin_mm, child_mm) < .01
                and sim_mm < 5 and sim_deg < 1.5)


def main():
    rclpy.init()
    node = rclpy.create_node("wrist_roll_regression")
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    report = dict(utc=datetime.now(timezone.utc).isoformat(), baseline="1feb8aa^", cameras={})
    try:
        for camera in BASE:
            row = report["cameras"][camera] = {}
            for key, measure in [("streams", lambda: streams(node, camera)),
                                 ("transform", lambda: geometry(buffer, camera, gz_poses()))]:
                try:
                    row[key] = measure()
                except Exception as exc:
                    row[key] = dict(passed=False, error=str(exc))
        report["passed"] = all(v["passed"] for row in report["cameras"].values() for v in row.values())
        print(json.dumps(report, indent=2, allow_nan=False))
        return 0 if report["passed"] else 1
    finally:
        listener.unregister()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
