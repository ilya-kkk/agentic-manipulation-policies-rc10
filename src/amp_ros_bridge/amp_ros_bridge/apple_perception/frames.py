"""CameraObservation to the CameraFrame Apple's fuse_frames already accepts."""
from __future__ import annotations

import numpy as np

from .runtime import ensure_apple


def observation_to_frame(observation):
    if observation.validity != "ok":
        raise ValueError(f"{observation.camera_id} is {observation.validity}: {observation.reason}")
    apple = ensure_apple()
    model_cls = apple["modules"]["amp.link.pointcloud"].CameraModel
    frame_cls = apple["modules"]["amp.link.obs"].CameraFrame
    image = np.array(observation.rgb[:, :, :3], dtype=np.uint8, copy=True)
    depth = np.array(observation.depth, dtype=np.float32, copy=True)
    pose = np.array(observation.camera_pose, dtype=np.float64, copy=True)
    height, width = depth.shape
    rgb_model = model_cls(observation.camera_id, image.shape[1], image.shape[0],
                          np.array(observation.rgb_intrinsics, copy=True), pose)
    depth_model = model_cls(observation.camera_id, width, height,
                            np.array(observation.depth_intrinsics, copy=True), pose.copy())
    return frame_cls(rgb_model, b"", "raw", depth_model, image, depth)
