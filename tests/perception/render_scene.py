"""Render axis-aligned boxes into pinhole RGB-D. No simulator poses."""
import numpy as np


def look_at(eye, target, world_up=(0.0, 0.0, 1.0)):
    eye = np.asarray(eye, np.float64)
    forward = np.asarray(target, np.float64) - eye
    forward = forward / np.linalg.norm(forward)
    right = np.cross(forward, np.asarray(world_up, np.float64))
    if np.linalg.norm(right) < 1e-8:
        right = np.cross(forward, np.array([0.0, 1.0, 0.0]))
    right = right / np.linalg.norm(right)
    down = np.cross(forward, right)
    pose = np.eye(4)
    pose[:3, :3] = np.column_stack((right, down, forward))
    pose[:3, 3] = eye
    return pose


def project(pose, k, points):
    local = (np.asarray(points, np.float64) - pose[:3, 3]) @ pose[:3, :3]
    pixels = local @ np.asarray(k, np.float64).T
    return pixels[:, :2] / pixels[:, 2:3], local[:, 2]


def _ray_aabb(eye, dirs, lo, hi):
    with np.errstate(divide="ignore", invalid="ignore"):
        inv = 1.0 / dirs
        t0 = (lo - eye) * inv
        t1 = (hi - eye) * inv
    tmin = np.minimum(t0, t1).max(axis=-1)
    tmax = np.maximum(t0, t1).min(axis=-1)
    entered = np.where(tmin > 0.0, tmin, tmax)
    ok = (tmax >= np.maximum(tmin, 0.0)) & (entered > 0.05) & (entered < 3.0)
    return np.where(ok, entered, np.inf)


def render(pose, k, width, height, boxes, table_z=0.30, table_color=(180, 180, 180)):
    us = np.arange(width)
    vs = np.arange(height)
    uu, vv = np.meshgrid(us, vs)
    k = np.asarray(k, np.float64)
    dirs_cam = np.stack(((uu - k[0, 2]) / k[0, 0], (vv - k[1, 2]) / k[1, 1], np.ones(uu.shape)), -1)
    dirs = dirs_cam @ pose[:3, :3].T
    eye = pose[:3, 3]
    depth = np.full(uu.shape, np.inf)
    color = np.zeros(uu.shape + (3,), np.uint8)
    with np.errstate(divide="ignore", invalid="ignore"):
        table_t = (table_z - eye[2]) / dirs[..., 2]
    table_hit = np.isfinite(table_t) & (table_t > 0.05) & (table_t < 3.0)
    depth = np.where(table_hit, table_t, depth)
    color[table_hit] = np.asarray(table_color, np.uint8)
    for box in boxes:
        center = np.asarray(box["center"], np.float64)
        half = np.asarray(box["size"], np.float64) / 2.0
        distance = _ray_aabb(eye, dirs, center - half, center + half)
        closer = distance < depth
        depth = np.where(closer, distance, depth)
        color[closer] = np.asarray(box["color"], np.uint8)
    image = np.where(np.isfinite(depth) & (depth < np.inf), depth, 0.0).astype(np.float32)
    return color, image


def splat(pose, k, width, height, rgb, depth, points, colors):
    """Write closer samples over an existing depth image. Returns copies."""
    image = np.array(rgb, copy=True)
    distances = np.array(depth, dtype=np.float32, copy=True)
    pixels, z = project(pose, k, points)
    ui = np.rint(pixels[:, 0]).astype(int)
    vi = np.rint(pixels[:, 1]).astype(int)
    ok = (z > 0.05) & (ui >= 0) & (ui < width) & (vi >= 0) & (vi < height)
    for index in np.flatnonzero(ok):
        row, col = int(vi[index]), int(ui[index])
        current = float(distances[row, col])
        if current <= 0.0 or z[index] < current:
            distances[row, col] = z[index]
            image[row, col] = np.asarray(colors[index], np.uint8)
    return image, distances
