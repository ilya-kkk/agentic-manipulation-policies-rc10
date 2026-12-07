"""Perception helpers have no ROS and no simulator state."""
import numpy as np

from amp_ros_bridge.perception import cluster, color_name, region_grow


def test_color_and_cluster():
    assert color_name((220, 20, 20)) == "red"
    rng = np.random.default_rng(0)
    red = np.column_stack([
        rng.normal(0.70, 0.005, 80),
        rng.normal(0.10, 0.005, 80),
        rng.normal(0.40, 0.005, 80),
    ])
    blue = np.column_stack([
        rng.normal(0.85, 0.005, 80),
        rng.normal(-0.10, 0.005, 80),
        rng.normal(0.42, 0.005, 80),
    ])
    table = np.column_stack([
        rng.uniform(0.5, 0.9, 100),
        rng.uniform(-0.2, 0.2, 100),
        np.full(100, 0.30),
    ])
    pts = np.vstack([red, blue, table]).astype(np.float32)
    cols = np.vstack([
        np.tile((220, 20, 20), (80, 1)),
        np.tile((20, 40, 220), (80, 1)),
        np.tile((180, 180, 180), (100, 1)),
    ]).astype(np.uint8)
    found = cluster(pts, cols, min_points=30)
    assert len(found) == 2, [o["label"] for o in found]
    assert {color_name(o["color"]) for o in found} == {"red", "blue"}
    grown = region_grow(pts, cols, red.mean(0), radius=0.03, color_tol=0.2)
    assert grown is not None
    assert color_name(grown["color"]) == "red"


if __name__ == "__main__":
    test_color_and_cluster()
    print("perception ok")
