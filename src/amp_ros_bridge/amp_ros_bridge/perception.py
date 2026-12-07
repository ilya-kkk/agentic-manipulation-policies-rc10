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
        "obb": fit_obb(pts),
        "points": pts.astype(np.float32),
        "colors": cols.astype(np.uint8),
    }


def cluster(xyz, rgb, voxel=0.015, min_points=40, workspace=None):
    """Connected components on a gravity-aligned grid, inside the table workspace."""
    pts = np.asarray(xyz, np.float32).reshape(-1, 3)
    cols = np.asarray(rgb, np.uint8).reshape(-1, 3)
    if not len(pts):
        return []
    x0, x1, y0, y1, floor, ceiling = workspace or (*WORK_XY, SUPPORT_Z-.005, MAX_Z)
    mask = ((pts[:, 0] > x0) & (pts[:, 0] < x1) & (pts[:, 1] > y0) & (pts[:, 1] < y1)
            & (pts[:, 2] > floor+.005) & (pts[:, 2] < ceiling))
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


def fit_obb(pts):
    xy = pts[:, :2].astype(float)
    values, axes = np.linalg.eigh(np.cov(xy.T))
    axis = axes[:, -1]
    angle = np.arctan2(axis[1], axis[0]) % np.pi
    c, s = np.cos(angle), np.sin(angle)
    basis = np.array([[c, -s], [s, c]])
    aligned = xy @ basis
    lo, hi = aligned.min(0), aligned.max(0)
    z = pts[:, 2]
    return {"center": [*((lo + hi) / 2 @ basis.T), float((z.max() + z.min()) / 2)],
            "size": [*(hi - lo), float(np.ptp(z))], "yaw_deg": float(np.degrees(angle)),
            "orientation_ambiguous": bool(values[-1] <= 1.15 * max(values[0], 1e-12))}


def pixel_surface(depth, k, u, v):
    h, w = depth.shape
    if not (0 <= u < w and 0 <= v < h) or not np.isfinite(depth[v, u]) or depth[v, u] <= 0:
        raise ValueError("no depth at that pixel")
    z = float(depth[v, u])
    y, x = np.mgrid[max(v-3, 0):min(v+4, h), max(u-3, 0):min(u+4, w)]
    window = depth[y, x]
    good = np.isfinite(window) & (window > 0) & (np.abs(window-z) < max(.005, .012*z))
    def project(x, y, d):
        return np.stack(((x-k[0, 2])*d/k[0, 0], (y-k[1, 2])*d/k[1, 1], d), axis=-1)
    point = project(u, v, z)
    pts = project(x[good], y[good], window[good])
    normal = None
    if len(pts) >= 8:
        _, singular, vt = np.linalg.svd(pts - pts.mean(0), full_matrices=False)
        if singular[1] > 1e-6 and singular[2] < .25 * singular[1]:
            normal = vt[-1] if vt[-1] @ point <= 0 else -vt[-1]
    return point, normal


def select_definition(body, xyz, rgb):
    from scipy.spatial import cKDTree
    keys = [k for k in ("points", "aabb", "obb") if body.get(k) is not None]
    if len(keys) != 1 or body.get("kind", "object") not in {"object", "fixture"}:
        raise ValueError("expected one of points, aabb, obb and kind object or fixture")
    if keys == ["points"]:
        pts = np.asarray(body["points"], dtype=float)
        if pts.ndim != 2 or pts.shape[1] != 3 or not 3 <= len(pts) <= 200000 or not np.isfinite(pts).all():
            raise ValueError("points must be 3..200000 finite XYZ triples")
        colors = np.full(pts.shape, 128, np.uint8)
        if len(xyz):
            dist, idx = cKDTree(xyz).query(pts, distance_upper_bound=.015)
            ok = np.isfinite(dist)
            colors[ok] = rgb[idx[ok]]
    else:
        if keys == ["aabb"]:
            lo, hi = np.asarray(body["aabb"], float).reshape(2, 3)
            center, size, angle = (lo + hi) / 2, hi - lo, 0
        else:
            box = body["obb"]
            center = np.asarray(box["center"], float).reshape(3)
            size = np.asarray(box["size"], float).reshape(3)
            angle = np.radians(float(box["yaw_deg"]))
        if not np.isfinite([*center, *size, angle]).all() or np.any(size <= 0):
            raise ValueError("invalid box")
        c, s = np.cos(angle), np.sin(angle)
        local = (xyz-center) @ np.array([[c,-s,0], [s,c,0], [0,0,1]])
        inside = np.all(abs(local) <= size/2, axis=1)
        pts, colors = xyz[inside], rgb[inside]
        if len(pts) < 10:
            raise ValueError("fewer than ten observed points inside box")
    obj = as_object(0, pts, colors, "agent")
    obj["kind"] = body.get("kind", "object")
    if body.get("label") is not None:
        obj["label"] = str(body["label"])
    return obj
