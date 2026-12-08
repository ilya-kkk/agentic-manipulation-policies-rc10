"""Dashboard contracts that do not need a browser.

Old sessions stay not_evaluated. Perception does not borrow simulator objects.
Stop cancels the episode instead of calling agent stop.
"""
import io
import json
import os
import sys
import tempfile
import unittest
import zipfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "dashboard"))
sys.path.insert(0, str(ROOT / "tests" / "frontend"))

from lab_stub import JPEG, LabStub
from perception_view import perception_view
from sessions import Library


def write_fixtures(root: Path):
    from rc10_evals.runner import run_batch
    for model in ("scripted-sdk", "offline-repeat"):
        run_batch(root / "evaluation" / "trials", model, journal_dir=root / "missing")
    bench = root / "sessions" / "20261207-145959"
    bench.mkdir(parents=True)
    (bench / "metadata.json").write_text(json.dumps({
        "prompt": "Fixed transfer task", "session_status": "failed", "seed": 4,
        "configuration": {"run_mode": "benchmark", "model_choice": "qwen3.8-flash",
                          "reasoning_level": "low", "turn_limit": 17, "wall_s": 300, "budget_usd": 1,
                          "benchmark": {"seed": 4, "policy": "fixture"}}
    }))
    session = root / "sessions" / "20261207-150000"
    cameras = session / "cameras" / "wrist"
    cameras.mkdir(parents=True)
    (cameras / "000000.jpg").write_bytes(JPEG)
    (session / "metadata.json").write_text(json.dumps({
        "prompt": "move the red cube",
        "session_status": "completed",
        "started": 1700000000,
        "ended": 1700000002,
        "elapsed_s": 2.0,
        "model": "qwen3.8-flash",
        "configuration": {"run_mode": "free_prompt", "model_choice": "qwen3.8-flash", "reasoning_level": "low"},
        "input_tokens": 1234,
        "termination_reason": "model_report",
        "runtime_status": "completed",
    }))
    (session / "state.jsonl").write_text(
        '{"t":0,"joints":{"joint1":0},"tcp":[0.4,0,0.3,0,0,0,1],"objects":{},"activity":"idle"}\n'
        '{"t":2.0,"joints":{"joint1":0.2},"tcp":[0.41,0,0.3,0,0,0,1],"objects":{},"activity":"idle"}\n'
    )
    (session / "frames.jsonl").write_text(
        '{"t":0,"cam":"wrist","file":"wrist/000000.jpg"}\n'
    )
    (session / "agent_events.jsonl").write_text(json.dumps({
        "id": 1, "t": 1700000001.0, "type": "agent.tool.result", "source": "trace",
        "status": "info", "summary": "tool result look", "detail": {"name": "look"},
    }) + "\n")
    episode = root / "episodes" / "20261207-150001"
    (episode / "trace").mkdir(parents=True)
    (episode / "episode.json").write_text(json.dumps({"instruction": "older run"}) + "\n")
    (episode / "trace" / "agent.jsonl").write_text(
        '{"seq":1,"t":1700000100,"kind":"agent.run.begin","src":"agent","lvl":"info","data":{}}\n'
        '{"seq":2,"t":1700000101,"kind":"agent.llm.thinking","src":"agent","lvl":"info","data":{"text":"the model decided to grasp"}}\n'
        '{"seq":3,"t":1700000102,"kind":"agent.run.end","src":"agent","lvl":"info","data":{}}\n'
    )


class PerceptionTests(unittest.TestCase):
    def test_missing_snapshot_is_absent(self):
        body = perception_view(None)
        self.assertFalse(body["available"])
        self.assertEqual(body["objects"], [])
        self.assertIsNone(body["revision"])
        self.assertNotIn("pose", json.dumps(body))

    def test_gazebo_payload_is_refused(self):
        body = perception_view({
            "available": True,
            "source": "gazebo",
            "revision": 4,
            "objects": [{"id": "cube_red", "pose": [9.87, 1, 2, 0, 0, 0, 1]}],
        })
        text = json.dumps(body)
        self.assertFalse(body["available"])
        self.assertNotIn("cube_red", text)
        self.assertNotIn("9.87", text)

    def test_snapshot_keeps_identity_without_pose(self):
        body = perception_view({
            "available": True,
            "source": "perception",
            "revision": 3,
            "freshness": "fresh",
            "objects": [{
                "id": "obj1", "label": "red", "semantic_id": "red-1",
                "uncertainty": 0.2, "pose": [9.87, 0, 0, 0, 0, 0, 1],
                "centroid": [9.87, 0, 0],
            }],
        })
        self.assertTrue(body["available"])
        self.assertEqual(body["revision"], 3)
        self.assertEqual(body["freshness"], "fresh")
        self.assertEqual(body["objects"], [{
            "id": "obj1", "label": "red", "semantic_id": "red-1", "uncertainty": 0.2,
        }])
        self.assertNotIn("9.87", json.dumps(body))


class SessionTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.root = Path(self.tmp.name)
        write_fixtures(self.root)
        self.library = Library(self.root)

    def tearDown(self):
        self.tmp.cleanup()

    def test_completed_runtime_stays_not_evaluated(self):
        rows = {item["id"]: item for item in self.library.list_sessions()}
        for item in rows.values():
            self.assertEqual(item["evaluation_result"], "not_evaluated")
            self.assertEqual(item["trial"]["evaluation_result"], "not_evaluated")
            self.assertNotIn(item["evaluation_result"], {"pass", "success", "completed"})
        self.assertEqual(rows["20261207-150000"]["status"], "completed")
        self.assertEqual(rows["20261207-150000"]["trial"]["runtime_status"], "completed")
        self.assertEqual(rows["20261207-150001"]["status"], "completed")
        self.assertIsNone(rows["20261207-150000"]["trial"]["scene_id"])
        self.assertIsNone(rows["20261207-150000"]["trial"]["measurements"])

    def test_replay_event_is_recorded_text_only(self):
        detail = self.library.detail("20261207-150000")
        self.assertEqual(detail["evaluation_result"], "not_evaluated")
        self.assertNotEqual(detail["evaluation_result"], detail["status"])
        events = self.library.events_for("20261207-150000")
        self.assertEqual(events[0]["summary"], "tool result look")
        blob = json.dumps(events)
        self.assertNotIn("the model decided", blob)
        self.assertNotIn("модель решила", blob)
        sample = self.library.sample("20261207-150000", 0)
        self.assertEqual(sample["frames"]["wrist"], "wrist/000000.jpg")

    def test_skipped_thinking_is_not_replaced(self):
        events = self.library.events_for("20261207-150001")
        blob = json.dumps(events)
        self.assertNotIn("the model decided", blob)
        self.assertNotIn("agent.llm.thinking", blob)
        self.assertTrue(any(event["type"] == "agent.run.end" for event in events))

    def test_export_preserves_multiline_prompt_and_numeric_usage(self):
        path = self.root / "sessions" / "20261207-150000" / "metadata.json"
        meta = json.loads(path.read_text())
        meta["prompt"] = "Read this:\n    print(42)"
        meta["configuration"]["access_token"] = "must-not-export"
        path.write_text(json.dumps(meta))
        with zipfile.ZipFile(io.BytesIO(self.library.logs_zip(path.parent.name))) as z:
            self.assertEqual(z.read("prompt.txt").decode(), meta["prompt"] + "\n")
            info = z.read("metadata.json")
            self.assertNotIn(b"must-not-export", info)
            self.assertEqual(json.loads(info)["usage"]["input_tokens"], 1234)

    def test_planning_export_preserves_stages_and_only_times_measurements(self):
        path = self.root / "sessions/20261207-150000"
        started = json.loads((path / "metadata.json").read_text())["started"]
        (path / "record.json").write_text(json.dumps({"started": started + 1}))
        rows = [{"t": 0, "activity": "executing", "joints": {"joint_1": .001}},
                {"t": 1, "joints": {"joint_1": .002}, "held": {"state": "CLOSING"}},
                {"t": 2, "joints": {"joint_1": .02}, "held": {"state": "GRASP_CANDIDATE"}},
                {"t": 3, "held": {"state": "HOLDING_CONFIRMED", "object": "red"}}]
        (path / "state.jsonl").write_text("".join(json.dumps(row) + "\n" for row in rows))
        (path / "phases.jsonl").write_text(json.dumps({"event": "complete", "t": 1.8,
                                                        "held": {"state": "GRASP_CANDIDATE"}}))
        (path / "planning.jsonl").write_text(json.dumps({"diagnostics": {"stages": list(range(50))},
                                                         "access_token": "must-not-export"}))
        with zipfile.ZipFile(io.BytesIO(self.library.logs_zip(path.name))) as bundle:
            data = json.loads(bundle.read("metadata.json"))
            self.assertEqual(data["first_observations"], {"first_motion_s": 3, "first_contact_s": 2.8,
                                                        "first_holding_s": 4, "recorder_offset_s": 1})
            self.assertEqual(json.loads(bundle.read("planning.jsonl")), {"diagnostics": {"stages": list(range(50))}})
            self.assertEqual(json.loads(bundle.read("phases.jsonl"))["event"], "complete")
        (path / "record.json").unlink()
        self.assertTrue(all(v is None for v in self.library.detail(path.name)["first_observations"].values()))


class DashboardHttpTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory()
        cls.root = Path(cls.tmp.name)
        write_fixtures(cls.root)
        cls.key = cls.root / "control-key"
        cls.key.write_text("frontend-test-key\n")
        cls.stub = LabStub()
        cls.stub.start()
        os.environ["BRIDGE_URL"] = cls.stub.base
        os.environ["AGENT_URL"] = cls.stub.base
        os.environ["ARTIFACTS"] = str(cls.root)
        os.environ["WORLD_SDF"] = str(ROOT / "src" / "rc10_simulation" / "worlds" / "workcell.sdf")
        os.environ["RC10_SRC"] = str(ROOT / "src")
        os.environ["RC10_CONTROL_KEY_FILE"] = str(cls.key)
        import app as app_module
        from fastapi.testclient import TestClient
        cls.client = TestClient(app_module.app)

    @classmethod
    def tearDownClass(cls):
        cls.stub.close()
        cls.tmp.cleanup()

    def test_perception_absent_while_scene_keeps_world_file(self):
        perception = self.client.get("/api/perception")
        self.assertEqual(perception.status_code, 200)
        body = perception.json()
        self.assertFalse(body["available"])
        self.assertEqual(body["reason"], "perception snapshot absent")
        self.assertNotIn("cube_red", perception.text)
        scene = self.client.get("/api/scene")
        self.assertEqual(scene.status_code, 200)
        names = [item["name"] for item in scene.json()["world_file"]]
        self.assertIn("cube_red", names)

    def test_perception_strips_a_real_snapshot_and_refuses_ground_truth(self):
        self.stub.perception = {
            "available": True, "source": "perception", "revision": 7, "freshness": "stale",
            "objects": [{"id": "obj2", "label": "blue", "pose": [9.87, 0, 0]}],
        }
        body = self.client.get("/api/perception").json()
        self.assertEqual(body["revision"], 7)
        self.assertEqual(body["objects"][0]["id"], "obj2")
        self.assertNotIn("pose", body["objects"][0])
        self.assertNotIn("9.87", json.dumps(body))
        self.stub.perception = {
            "available": True, "source": "gazebo", "revision": 8,
            "objects": [{"id": "cube_red", "pose": [1, 2, 3]}],
        }
        refused = self.client.get("/api/perception").json()
        self.assertFalse(refused["available"])
        self.assertNotIn("cube_red", json.dumps(refused))
        self.stub.perception = None

    def test_stop_cancels_the_episode(self):
        before = len(self.stub.paths("POST"))
        response = self.client.post("/api/stop")
        self.assertEqual(response.status_code, 200)
        body = response.json()
        self.assertEqual(body["action"], "episode_cancel")
        self.assertEqual(body["upstream"], "/_episode/cancel")
        self.assertEqual(body["motion"]["status"], "CANCELLED")
        posts = self.stub.paths("POST")[before:]
        self.assertIn("/_episode/cancel", posts)
        self.assertNotIn("/api/stop", posts)

    def test_history_label_is_not_a_success(self):
        rows = {item["id"]: item for item in self.client.get("/api/history").json()["sessions"]}
        completed = rows["20261207-150000"]
        self.assertEqual(completed["status"], "completed")
        self.assertEqual(completed["evaluation_result"], "not_evaluated")
        self.assertEqual(completed["trial"]["evaluation_result"], "not_evaluated")

    def test_recorded_benchmark_includes_each_unscored_repeat(self):
        attempts = self.client.get("/api/benchmark").json()["attempts"]
        self.assertEqual(len(attempts), 10)
        first = [a for a in attempts if a["seed"] == 1]
        self.assertEqual([a["model_configuration"] for a in first], ["scripted-sdk", "offline-repeat"])
        self.assertEqual([a["attempt"] for a in first], ["attempt-001", "attempt-002"])
        self.assertTrue(all(a["evaluation_result"] == "not_evaluated" for a in attempts))


class StaticTests(unittest.TestCase):
    def test_static_sources_have_no_key_or_ground_truth(self):
        root = ROOT / "dashboard" / "static"
        for path in root.rglob("*"):
            if path.suffix not in {".js", ".html", ".css"} or path.name == "bundle.js":
                continue
            text = path.read_text(errors="replace")
            self.assertNotIn("Bearer", text, path.name)
            self.assertNotIn("sk-", text, path.name)
            self.assertNotIn("cube_red", text, path.name)
            self.assertNotIn("/_episode/cancel", text, path.name)
            self.assertNotIn("the model decided", text, path.name)
            self.assertNotIn("модель решила", text, path.name)


if __name__ == "__main__":
    unittest.main()
