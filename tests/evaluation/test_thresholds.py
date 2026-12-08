"""Thresholds are taken from the workcell, not from a trial outcome."""

import math
import unittest

from rc10_evals.metrics import container_deviation, still_held
from rc10_evals.scene_poses import conditions
from rc10_evals.thresholds import (
    MAX_OUTSIDE_M,
    PINCH_GAP_MAX_M,
    PINCH_GAP_MIN_M,
    container_bounds,
    geometry,
    model_boxes,
)
from rc10_evals.types import OutcomeMeasurement


class ThresholdTest(unittest.TestCase):
    def test_container_matches_the_bin_models(self):
        low, high = container_bounds()
        self.assertAlmostEqual(low[0], 0.535)
        self.assertAlmostEqual(high[0], 0.745)
        self.assertAlmostEqual(low[1], 0.175)
        self.assertAlmostEqual(high[1], 0.385)
        self.assertAlmostEqual(low[2], 0.32)
        self.assertAlmostEqual(high[2], 0.37)

    def test_tolerances_are_the_predeclared_constants(self):
        scene = geometry()
        self.assertEqual(scene.max_outside_m, MAX_OUTSIDE_M)
        self.assertEqual(scene.max_outside_m, 0.005)
        self.assertEqual(scene.pinch_gap_min_m, PINCH_GAP_MIN_M)
        self.assertEqual(scene.pinch_gap_max_m, PINCH_GAP_MAX_M)
        self.assertEqual((scene.pinch_gap_min_m, scene.pinch_gap_max_m), (0.032, 0.046))
        self.assertEqual(scene.cube_size_m, 0.04)
        self.assertEqual(scene.still_held_tcp_distance_m, scene.cube_size_m)
        self.assertEqual(scene.reset_position_tolerance_m, 0.01)
        self.assertEqual(scene.reset_orientation_tolerance_rad, 0.15)

    def test_pgc_open_and_empty_stops_are_not_a_cube_pinch(self):
        for gap, held in ((.0017, False), (.04, True), (.0517, False)):
            measured = OutcomeMeasurement((.6, 0., .4), (0., 0., 0., 1.), (.6, 0., .4), gap)
            self.assertEqual(still_held(measured), held)

    def test_cubes_share_one_size(self):
        models = model_boxes()
        sizes = [models[name]["size"] for name in ("cube_red", "cube_green", "cube_blue")]
        self.assertEqual(sizes, [(0.04, 0.04, 0.04)] * 3)

    def test_five_initial_poses_are_on_the_table_and_outside_the_bin(self):
        models = model_boxes()
        table = models["table"]
        half = 0.02
        x_center, y_center = table["pose"][0], table["pose"][1]
        sx, sy = table["size"][0], table["size"][1]
        x_lo, x_hi = x_center - sx / 2 + half, x_center + sx / 2 - half
        y_lo, y_hi = y_center - sy / 2 + half, y_center + sy / 2 - half
        rows = conditions()
        self.assertEqual([row.seed for row in rows], [1, 2, 3, 4, 5])
        target_xy = []
        for row in rows:
            positions = [pose.position for pose in row.poses.values()]
            for name, pose in row.poses.items():
                x, y, z = pose.position
                self.assertGreaterEqual(x, x_lo)
                self.assertLessEqual(x, x_hi)
                self.assertGreaterEqual(y, y_lo)
                self.assertLessEqual(y, y_hi)
                reference = models["cube_red"]["pose"][2] if row.seed > 3 and name == "cube_red" else models[name]["pose"][2]
                self.assertAlmostEqual(z, reference)
                outside, inside = container_deviation(OutcomeMeasurement(pose.position, pose.orientation))
                self.assertFalse(inside)
                self.assertGreater(outside, MAX_OUTSIDE_M)
            gaps = [
                math.dist(positions[i], positions[j])
                for i in range(len(positions))
                for j in range(i + 1, len(positions))
            ]
            self.assertGreaterEqual(min(gaps), 0.06)
            target_xy.append((round(row.poses[row.object_id].position[0], 4), round(row.poses[row.object_id].position[1], 4)))
        self.assertEqual(len(set(target_xy)), 5)

    def test_nominal_seeds_copy_the_world_file(self):
        models = model_boxes()
        for row in conditions():
            if row.seed > 3:
                continue
            model = models[row.object_id]
            self.assertAlmostEqual(row.poses[row.object_id].position[0], model["pose"][0])
            self.assertAlmostEqual(row.poses[row.object_id].position[1], model["pose"][1])
            self.assertAlmostEqual(row.poses[row.object_id].position[2], model["pose"][2])


if __name__ == "__main__":
    unittest.main()
