"""Offline regression for test-authored height; no SDK or ROS required."""
import ast
import unittest
from pathlib import Path
import numpy as np

source = Path(__file__).with_name("bin_transfer_program.py")
# The transfer program is sent as standalone source to the sandbox. Extract
# the pure numerical helper rather than importing its SDK dependencies.
module = ast.parse(source.read_text())
function = next(n for n in module.body if isinstance(n, ast.FunctionDef)
                and n.name == "top_down_contact_height")
ns = {"np": np}
exec(compile(ast.Module(body=[function], type_ignores=[]), str(source), "exec"), ns)
height = ns["top_down_contact_height"]


class ContactHeightTests(unittest.TestCase):
    def test_archived_observed_box(self):
        lo = [.5691561053470597, -.25204417331603873, .30049580335617065]
        hi = [.611110017511397, -.20851367048094724, .3408181369304657]
        z = height(lo, hi, .30049580335617065)
        self.assertAlmostEqual(z, .3290981369304657)
        self.assertGreaterEqual(z + .01272 - hi[2], .001 - 1e-12)
        self.assertLessEqual(z - (lo[2]+hi[2])/2, .010005-.0005)
        self.assertGreater(z-.010005, .30049580335617065)

    def test_tall_body_without_feasible_center_window_is_refused(self):
        with self.assertRaisesRegex(ValueError, "no top-down pad-only"):
            height([.57,-.25,.3], [.61,-.21,.36], .3)

    def test_invalid_bounds(self):
        with self.assertRaises(ValueError):
            height([0,0,0], [1,1,0], 0)


if __name__ == "__main__":
    unittest.main()
