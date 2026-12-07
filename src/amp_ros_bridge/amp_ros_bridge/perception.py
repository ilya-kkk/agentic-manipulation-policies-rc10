"""Depth-cloud perception. No simulator ground truth."""
import colorsys

import numpy as np

# Table top in the workcell is z=0.30. A 4 cm cube stands on it, so its
# sides run from 0.30 to 0.34. Cutting at 0.33 kept only the top face and
# reported the cube as 1 cm tall. 0.305 drops the table plane and keeps the sides.
WORK_XY = (0.38, 1.05, -0.48, 0.48)
SUPPORT_Z = 0.305
MAX_Z = 0.72


def color_name(rgb):
    r, g, b = (float(c) / 255.0 for c in np.asarray(rgb, float).reshape(3))
    h, sat, val = colorsys.rgb_to_hsv(r, g, b)
    h *= 360
    if val < 0.18:
        return "black"
    if sat < 0.22:
        return "white" if val > 0.8 else "grey"
    bins = [(15, "red"), (42, "orange"), (70, "yellow"), (165, "green"),
            (195, "cyan"), (255, "blue"), (290, "purple"), (340, "pink"), (361, "red")]
    return next(name for hi, name in bins if h < hi)


def _aabb(pts):
    lo, hi = pts.min(0), pts.max(0)
    return [lo.tolist(), hi.tolist()]


def as_object(index, pts, cols, source="perception"):
    color = np.median(cols, axis=0).round().astype(int)
    lo, hi = pts.min(0), pts.max(0)
    extent = hi - lo
    centre = (lo + hi) / 2
    name = color_name(color)
    cm = np.maximum(extent * 100, 1).round().astype(int)
    return {
        "id": f"obj{index}",
        "label": f"{name} · {cm[0]}x{cm[1]}x{cm[2]} cm",
        "color": color.tolist(),
        "centroid": pts.mean(0).tolist(),
        "aabb": _aabb(pts),
        "kind": "object",
        "source": source,
        "n_points": int(len(pts)),
        "obb": {"center": centre.tolist(), "size": extent.tolist(), "yaw_deg": 0.0},
        "points": pts.astype(np.float32),
        "colors": cols.astype(np.uint8),
    }


def cluster(xyz, rgb, voxel=0.015, min_points=40):
    """Connected components on a gravity-aligned grid, inside the table workspace."""
    pts = np.asarray(xyz, np.float32).reshape(-1, 3)
    cols = np.asarray(rgb, np.uint8).reshape(-1, 3)
    if not len(pts):
        return []
    x0, x1, y0, y1 = WORK_XY
    mask = ((pts[:, 0] > x0) & (pts[:, 0] < x1) & (pts[:, 1] > y0) & (pts[:, 1] < y1)
            & (pts[:, 2] > SUPPORT_Z) & (pts[:, 2] < MAX_Z))
    pts, cols = pts[mask], cols[mask]
    if len(pts) < min_points:
        return []
    keys = np.floor(pts / voxel).astype(np.int32)
    occupied = {}
    for i, key in enumerate(map(tuple, keys)):
        occupied.setdefault(key, []).append(i)
    seen, objects, index = set(), [], 1
    for start in occupied:
        if start in seen:
            continue
        stack, seen_local = [start], []
        seen.add(start)
        while stack:
            cell = stack.pop()
            seen_local.append(cell)
            cx, cy, cz = cell
            for dz in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    for dx in (-1, 0, 1):
                        nxt = (cx + dx, cy + dy, cz + dz)
                        if nxt in occupied and nxt not in seen:
                            seen.add(nxt)
                            stack.append(nxt)
        chosen = [i for cell in seen_local for i in occupied[cell]]
        if len(chosen) < min_points:
            continue
        objects.append(as_object(index, pts[chosen], cols[chosen]))
        index += 1
    objects.sort(key=lambda o: o["centroid"][0])
    for n, obj in enumerate(objects, start=1):
        obj["id"] = f"obj{n}"
    return objects


def region_grow(xyz, rgb, seed, radius=0.02, color_tol=None):
    pts = np.asarray(xyz, np.float32).reshape(-1, 3)
    cols = np.asarray(rgb, np.uint8).reshape(-1, 3)
    if not len(pts):
        return None
    origin = np.asarray(seed, np.float32)
    near = np.linalg.norm(pts - origin, axis=1) < radius
    if color_tol is not None and near.any():
        ref = cols[near].mean(0)
        dist = np.linalg.norm(cols.astype(np.float32) - ref, axis=1) / 255.0
        near &= dist <= float(color_tol)
    # One more hop so a click on a face collects the rest of a small cube.
    if near.any():
        centre = pts[near].mean(0)
        near = np.linalg.norm(pts - centre, axis=1) < max(radius * 3, 0.04)
        if color_tol is not None:
            ref = cols[np.linalg.norm(pts - origin, axis=1) < radius].mean(0)
            dist = np.linalg.norm(cols.astype(np.float32) - ref, axis=1) / 255.0
            near &= dist <= float(color_tol) + 0.05
    chosen = np.flatnonzero(near)
    if len(chosen) < 15:
        return None
    return as_object(0, pts[chosen], cols[chosen], source="agent")
