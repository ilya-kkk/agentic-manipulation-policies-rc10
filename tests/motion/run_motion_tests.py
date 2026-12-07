"""Run the motion unit tests and write JUnit XML from the result object."""
import importlib
import json
import os
import subprocess
import sys
import time
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(HERE))
os.chdir(ROOT)

import support  # noqa: E402


def _case(element, test, status, detail, elapsed):
    item = ET.SubElement(element, "testcase", {
        "classname": test.__class__.__name__ if hasattr(test, "__class__") else "subprocess",
        "name": getattr(test, "_testMethodName", str(test)),
        "time": f"{elapsed:.6f}",
    })
    if status == "fail":
        node = ET.SubElement(item, "failure", {"message": "failed"})
        node.text = detail
    elif status == "error":
        node = ET.SubElement(item, "error", {"message": "error"})
        node.text = detail
    elif status == "skip":
        ET.SubElement(item, "skipped", {"message": detail or "skipped"})


class Collect(unittest.TestResult):
    def __init__(self):
        super().__init__()
        self.rows = []

    def startTest(self, test):
        self._t = time.perf_counter()
        super().startTest(test)

    def _finish(self, test, status, detail=""):
        self.rows.append((test, status, detail, time.perf_counter() - self._t))

    def addSuccess(self, test):
        super().addSuccess(test)
        self._finish(test, "pass")

    def addFailure(self, test, err):
        super().addFailure(test, err)
        self._finish(test, "fail", self._exc_info_to_string(err, test))

    def addError(self, test, err):
        super().addError(test, err)
        self._finish(test, "error", self._exc_info_to_string(err, test))

    def addSkip(self, test, reason):
        super().addSkip(test, reason)
        self._finish(test, "skip", str(reason))


def run_module(name):
    module = importlib.import_module(name)
    suite = unittest.defaultTestLoader.loadTestsFromModule(module)
    result = Collect()
    started = time.perf_counter()
    suite.run(result)
    return result, time.perf_counter() - started


def run_script(path):
    env = os.environ.copy()
    env["PYTHONPATH"] = os.pathsep.join([
        str(ROOT / "src" / "amp_ros_bridge"),
        env.get("PYTHONPATH", ""),
    ])
    started = time.perf_counter()
    proc = subprocess.run([sys.executable, str(path)], cwd=ROOT, env=env, text=True, capture_output=True)
    elapsed = time.perf_counter() - started
    status = "pass" if proc.returncode == 0 else "fail"
    detail = (proc.stdout + "\n" + proc.stderr).strip()
    return path.name, status, proc.returncode, elapsed, detail


def main():
    support.ARTIFACTS.mkdir(parents=True, exist_ok=True)
    suite_node = ET.Element("testsuite", {"name": "motion-lifecycle"})
    modules = [
        "test_lifecycle",
        "test_preflight",
        "test_goal",
        "test_validate",
        "test_paths",
    ]
    summaries = []
    total = fails = errors = skipped = 0
    for name in modules:
        result, elapsed = run_module(name)
        for test, status, detail, case_elapsed in result.rows:
            _case(suite_node, test, status, detail, case_elapsed)
            total += 1
            fails += status == "fail"
            errors += status == "error"
            skipped += status == "skip"
            summaries.append({
                "test": f"{test.__class__.__name__}.{test._testMethodName}",
                "status": status,
                "seconds": case_elapsed,
                "detail": detail[-2000:] if detail else "",
            })
        summaries.append({"module": name, "elapsed_s": elapsed, "wasSuccessful": result.wasSuccessful()})

    legacy = []
    for relative in ("tests/test_episode.py", "tests/test_plans.py"):
        name, status, code, elapsed, detail = run_script(ROOT / relative)
        legacy.append({"command": f"{sys.executable} {relative}", "exit_code": code,
                       "status": status, "seconds": elapsed})
        fake = ScriptResult(name)
        _case(suite_node, fake, status, detail, elapsed)
        total += 1
        fails += status == "fail"
        summaries.append({"test": name, "status": status, "seconds": elapsed, "exit_code": code,
                          "detail": detail[-2000:] if status != "pass" else ""})

    suite_node.set("tests", str(total))
    suite_node.set("failures", str(fails))
    suite_node.set("errors", str(errors))
    suite_node.set("skipped", str(skipped))
    tree = ET.ElementTree(suite_node)
    ET.indent(tree, space="  ")
    xml_path = support.ARTIFACTS / "test-results.xml"
    tree.write(xml_path, encoding="unicode")
    summary = {
        "tests": total,
        "failures": fails,
        "errors": errors,
        "skipped": skipped,
        "cases": summaries,
        "legacy": legacy,
        "measurements": support.MEASUREMENTS,
    }
    (support.ARTIFACTS / "unit-summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    print(json.dumps({
        "tests": total, "failures": fails, "errors": errors, "skipped": skipped,
        "xml": str(xml_path),
    }))
    return 1 if fails or errors else 0


class ScriptResult:
    def __init__(self, name):
        self._testMethodName = name


if __name__ == "__main__":
    raise SystemExit(main())
