"""Run inside the AMP image against an isolated simulation bridge.

The bridge root is AMP_CONTRACT_ROOT. AMP_CONTROL_KEY is the lab credential used
only to open an episode. The SDK then uses the episode token, as the sandbox does.
"""
import json
import os
import unittest
import urllib.error
import urllib.request

import numpy as np
from robolab_harness.client import Episode, EpisodeOver, HarnessError


def begin(root, key):
    req = urllib.request.Request(
        root.rstrip("/") + "/_episode/begin",
        data=json.dumps({"instruction": "contract"}).encode(),
        method="POST",
    )
    req.add_header("Authorization", "Bearer " + key)
    req.add_header("Content-Type", "application/json")
    with urllib.request.urlopen(req, timeout=60) as response:
        payload = json.load(response)
    return payload["token"]


class Contract(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.root = os.environ["AMP_CONTRACT_ROOT"].rstrip("/")
        cls.key = os.environ["AMP_CONTROL_KEY"]
        token = begin(cls.root, cls.key)
        cls.ep = Episode(f"{cls.root}/s/{token}/")
        cls.ep.timeout_s = 180
        cls.obs = cls.ep.observe()

    def test_fk_and_geometry(self):
        q = self.obs["robot"]["q"]
        result = self.ep.fk(q)
        self.assertEqual(np.shape(result["links"])[1], 3)
        self.assertGreaterEqual(len(result["links"]), 8)
        expected = self.obs["robot"]["tcp_pose"]
        np.testing.assert_allclose(result["tcp_pose"][:3], expected[:3], atol=.002)
        self.assertGreater(abs(np.dot(result["tcp_pose"][3:], expected[3:])), .999)
        spheres = self.ep.robot(q, gripper=0)
        closed = self.ep.robot(q, gripper=1)
        self.assertEqual(np.shape(spheres["spheres"]), (len(spheres["sphere_links"]), 4))
        self.assertTrue(np.all(np.asarray(spheres["spheres"])[:, 3] > 0))
        self.assertGreater(np.max(np.abs(np.asarray(spheres["spheres"]) - np.asarray(closed["spheres"]))), .001)
        changed = np.asarray(q, float).copy()
        changed[0] += .1
        moved = np.asarray(self.ep.fk(changed.tolist())["tcp_pose"][:3])
        original = np.asarray(result["tcp_pose"][:3])
        self.assertAlmostEqual(moved[2], original[2], places=3)
        self.assertGreater(np.linalg.norm(moved - original), .01)
        shifted = np.asarray(self.ep.robot(changed.tolist())["spheres"])
        self.assertGreater(np.max(np.abs(shifted - np.asarray(spheres["spheres"]))), .01)

    def test_fk_matches_moveit(self):
        lo = np.asarray(self.obs["robot"]["q_min"], float)
        hi = np.asarray(self.obs["robot"]["q_max"], float)
        rng = np.random.default_rng(7)
        span = hi - lo
        samples = [list(map(float, self.obs["robot"]["q"]))]
        samples.extend((lo + 0.12 * span + rng.random(6) * 0.76 * span).tolist() for _ in range(19))
        worst = 0.0
        for q in samples:
            req = urllib.request.Request(
                self.root + "/api/dashboard/fk_check",
                data=json.dumps({"q": q}).encode(), method="POST")
            req.add_header("Authorization", "Bearer " + self.key)
            req.add_header("Content-Type", "application/json")
            with urllib.request.urlopen(req, timeout=30) as response:
                body = json.load(response)
            geom = np.asarray(body["geometry"], float)
            moveit = np.asarray(body["moveit"], float)
            error = float(np.linalg.norm(geom[:3] - moveit[:3]))
            worst = max(worst, error)
            self.assertLess(error, 0.002)
            self.assertGreater(abs(float(np.dot(geom[3:], moveit[3:]))), 0.999)
        print(f"worst tcp position error {worst * 1000:.3f} mm", flush=True)

    def test_state_validity(self):
        q = self.obs["robot"]["q"]
        bare = self.ep.check()
        single = self.ep.check(q)
        batch = self.ep.check_batch([q, q])
        self.assertIsInstance(bare["collision_free"], bool)
        self.assertIsInstance(single["in_limits"], bool)
        self.assertEqual([row["collision_free"] for row in batch], [single["collision_free"]] * 2)
        empty = self.ep.check(held=False)
        self.assertIsInstance(empty["collision_free"], bool)
        self.assertIsNone(empty["min_clearance_m"])
        with self.assertRaises(HarnessError) as caught:
            self.ep.check(held="unknown-contract-object")
        self.assertIn("unknown object", str(caught.exception).lower())

    def test_ik(self):
        pose = self.obs["robot"]["tcp_pose"]
        solved = self.ep.ik(pose, seed=self.obs["robot"]["q"], max=2)
        self.assertTrue(solved["reachable"], solved)
        self.assertLess(solved["solutions"][0]["pos_err_mm"], 5)
        self.assertLess(solved["solutions"][0]["rot_err_deg"], 3)
        missing = self.ep.ik([2.5, 2.5, 2.5, 1, 0, 0, 0], max=1)
        self.assertFalse(missing["reachable"], missing)
        self.assertFalse(any(item["pos_err_mm"] < 50 for item in missing["solutions"]))
        self.assertIn("limit_margin_rad", solved["solutions"][0])
        self.assertEqual([row["reachable"] for row in self.ep.ik_batch([pose, [2.5, 2.5, 2.5, 1, 0, 0, 0]])],
                         [True, False])

    def test_semantic_edit(self):
        points = np.array([[.70, .1, .34], [.71, .1, .34], [.70, .11, .34]])
        obj = self.ep.define_object(points=points, kind="fixture", label="contract fixture")
        xyz, rgb = self.ep.object_points(obj)
        np.testing.assert_allclose(xyz, points, atol=1e-5)
        self.assertEqual(rgb.dtype, np.uint8)
        self.ep.forget_object(obj)
        with self.assertRaises(HarnessError):
            self.ep.object_points(obj)

    def test_cameras(self):
        for cam in ("scene", "wrist", "j1_mount"):
            rgb, depth = self.ep.rgb(cam), self.ep.depth(cam)
            self.assertEqual(rgb.shape[:2], depth.shape)
            self.assertEqual(depth.dtype, np.float32)
            self.assertEqual(rgb.dtype, np.uint8)
            self.ep.camera(cam)
        cloud = self.ep.cloud(cams=["scene"], stride=12, crop=False)
        self.assertEqual(cloud.cams, ["scene"])
        self.assertGreater(len(cloud.xyz), 0)
        self.assertEqual(set(cloud.cam_index), {0})
        near = self.ep.cloud(cams=["scene"], stride=12, crop=False, max_depth=0.2)
        self.assertLess(len(near.xyz), len(cloud.xyz))

    def test_budget(self):
        budget = self.ep.budget()
        self.assertGreater(budget["motion_s_left"], 60)
        self.assertEqual(budget["max_steps"], int(round(120 / 0.05)))
        self.assertEqual(budget["steps_left"], budget["max_steps"])

    def test_motion(self):
        obs = self.ep.observe()
        before = np.asarray(obs["robot"]["q"], float)
        pose = obs["robot"]["tcp_pose"]
        waypoints = [
            {"pos": [pose[0], pose[1], pose[2] + 0.008], "quat": pose[3:], "t": 1.5, "gripper": 0},
            {"pos": [pose[0], pose[1], pose[2]], "quat": pose[3:], "t": 3.0, "gripper": 0},
        ]
        preview = self.ep.preview(waypoints)
        self.assertTrue(preview.get("ok"), preview.get("message"))
        self.assertGreaterEqual(preview["n_steps"], 3)
        self.assertEqual(len(preview["q"]), preview["n_steps"])
        self.assertEqual(len(preview["q"][0]), 6)
        self.assertEqual(len(preview["tcp_fk"]), preview["n_steps"])
        self.assertEqual(len(preview["t"]), preview["n_steps"])
        self.assertAlmostEqual(preview["duration"], preview["t"][-1], places=3)
        height = [row[2] for row in preview["tcp_fk"]]
        self.assertGreater(max(height) - height[0], 0.005)
        self.assertLess(max(preview["pos_err_mm"]), 5)
        np.testing.assert_allclose(self.ep.observe()["robot"]["q"], before, atol=1e-3)
        fast = self.ep.preview([
            {"pos": [pose[0], pose[1], pose[2] + 0.25], "quat": pose[3:], "t": 0.15, "gripper": 0}])
        self.assertFalse(fast.get("ok"), fast)
        if any(item.get("kind") == "velocity" for item in fast.get("issues") or []):
            self.assertGreater(fast.get("min_duration") or 0, 0.15)
        done = self.ep.execute(preview)
        self.assertTrue(done.get("reused"), done.get("message"))
        self.assertIn("executed", done.get("message", ""))
        self.assertLess(self.ep.budget()["steps_left"], self.ep.budget()["max_steps"])

    def test_isolation(self):
        with self.assertRaises(HarnessError) as caught:
            self.ep._get("api/dashboard/telemetry")
        self.assertEqual(caught.exception.status, 403)
        anonymous = urllib.request.Request(self.root + "/api/agent/observation")
        with self.assertRaises(urllib.error.HTTPError) as http:
            urllib.request.urlopen(anonymous, timeout=10)
        self.assertEqual(http.exception.code, 403)
        lab = urllib.request.Request(self.root + "/api/dashboard/telemetry")
        lab.add_header("Authorization", "Bearer " + self.key)
        with urllib.request.urlopen(lab, timeout=10) as response:
            payload = json.load(response)
        self.assertNotIn("world", payload)

    def test_zz_episode_over(self):
        self.assertEqual(self.ep.finish().get("state"), "over")
        with self.assertRaises(EpisodeOver):
            self.ep.observe()
        with self.assertRaises(EpisodeOver):
            self.ep.home()


if __name__ == "__main__":
    unittest.main()
