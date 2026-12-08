import io
import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from rc10_amp import readiness as r


class RuntimeTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.manifest = self.root / "identity.json"
        self.services = {name: {"container_id": "c" * 64, "image_id": "sha256:" + "d" * 64,
                                "baked_sha": None} for name in r.SERVICES}
        self.services["amp-agent"].update(mount_namespace=str(Path("/proc/self/ns/mnt").readlink()),
                                           isolation_sha256="b" * 64)
        self.services["amp-bridge"]["mount_namespace"] = "mnt:[1234]"
        self.write_manifest()
        self.enterContext(patch.object(r, "MANIFEST", self.manifest))
        self.health = {"bridge_mount_namespace": "mnt:[1234]", "bridge_apple_sha": r.APPLE_SHA,
                       "commit_sha": "a" * 40, "source_sha256": "1" * 64, "mounted_sha256": "1" * 64,
                       "bridge_configuration": {"max_motion_commands": 50}, "mode": "AMP-compatible"}
        self.enterContext(patch.object(r.urllib.request, "urlopen", side_effect=lambda *a, **k: io.BytesIO(
            json.dumps({"ok": True, "runtime": self.health}).encode())))
        self.enterContext(patch.object(r, "agent_identity", return_value={
            "apple_sha": r.APPLE_SHA, "sdk_sha256": "2" * 64, "harness": r.HARNESS,
            "agent_sha256": "3" * 64, "sandbox": {"backend": "bwrap"}}))
        self.runtime = r.runtime_identity("fixture")
        self.evidence = {"checks": dict.fromkeys(r.REQUIRED_CHECKS, "PASS"), "runtime": self.runtime,
                         "docker_images": self.runtime["docker_images"]}
        (self.root / "amp-fidelity").mkdir()

    def write_manifest(self):
        self.manifest.write_text(json.dumps({"mounted_git_sha": "a" * 40, "services": self.services,
                                             "unrelated_secret": "must-not-export"}))

    def admit(self):
        (self.root / "amp-fidelity/preflight.json").write_text(json.dumps(self.evidence))
        return r.require_preflight(self.root, "fixture")

    def test_revision_is_provenance_not_gate(self):
        self.health["commit_sha"] = "4" * 40
        self.services["amp-agent"]["baked_sha"] = "5" * 40
        self.write_manifest()
        admitted = self.admit()
        self.assertEqual(admitted["runtime"]["baked_sha"]["amp-agent"], "5" * 40)
        self.assertNotIn("must-not-export", json.dumps(admitted))

    def test_changed_mount_namespace_and_source_block(self):
        self.health["mounted_sha256"] = "0" * 64
        with self.assertRaisesRegex(RuntimeError, "loaded source"):
            self.admit()
        self.health["mounted_sha256"] = self.health["source_sha256"]
        self.services["amp-bridge"]["mount_namespace"] = "mnt:[4321]"
        self.write_manifest()
        with self.assertRaisesRegex(RuntimeError, "stale deployment"):
            self.admit()

    def test_no_old_evidence_image_or_failed_check_admitted(self):
        for key in ("docker_images", "source_sha256", "sdk_sha256", "agent_sha256", "bridge_configuration",
                    "isolation_sha256", "sandbox"):
            with self.subTest(key=key), patch.dict(self.runtime, {key: None}):
                with self.assertRaisesRegex(RuntimeError, key):
                    self.admit()
        for check in r.REQUIRED_CHECKS:
            with self.subTest(check=check), patch.dict(self.evidence["checks"], {check: "FAIL"}):
                with self.assertRaisesRegex(RuntimeError, check):
                    self.admit()
        self.services["rc10"]["image_id"] = "sha256:" + "8" * 64
        self.write_manifest()
        with self.assertRaisesRegex(RuntimeError, "docker_images"):
            self.admit()
