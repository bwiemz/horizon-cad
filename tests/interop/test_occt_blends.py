"""The comparison of fillets and chamfers with OpenCASCADE itself (tools/interop/occt_blends.py):
what it compares and what it fails, run on readings a run kept (--kept), without OpenCASCADE."""

from __future__ import annotations

import contextlib
import copy
import io
import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from typing import Any

TOOL = Path(__file__).resolve().parents[2] / "tools" / "interop" / "occt_blends.py"
sys.path.insert(0, str(TOOL.parent))

import occt_blends as ob

# A cube 10 mm wide with one edge bevelled by 2: a volume of 980, and an area of 600 less 40 less
# 4 and the bevel's.
AREA = 556 + 10 * 8**0.5


def reading(**other: Any) -> dict[str, Any]:
    """What OpenCASCADE finds, as occt-blends.json gives it."""
    return {
        "solids": 1,
        "volume": 980.0,
        "area": AREA,
        "faces": 7,
        "valid": True,
        "error": "",
        "area_off": 0.0,
        "volume_off": 0.0,
        **other,
    }


BLEND = {
    "name": "cube",
    "file": "cube-part.step",
    "kind": "chamfer",
    "size": 2.0,
    "on": [[10.0, 5.0, 10.0]],
    "before": 1000.0,
    "after": 980.0,
    "faces": 7,
    "result": {
        "outcome": "made",
        "file": "cube.step",
        "volume": 980.0,
        "area": AREA,
        "faces": 7,
        "solids": 1,
    },
}


class Comparison(unittest.TestCase):
    def setUp(self) -> None:
        self.blend: dict[str, Any] = copy.deepcopy(BLEND)
        self.found: dict[str, Any] = {"theirs": reading(), "ours": reading()}

    def check(self, known: dict[str, dict[str, str]] | None = None) -> tuple[int, str]:
        said = io.StringIO()
        with contextlib.redirect_stdout(said):
            failed = ob.check([self.blend], {"cube": self.found}, known or {})
        return failed, said.getvalue()

    def kinds(self) -> list[str]:
        return [kind for kind, _ in ob.differences(self.blend, self.found)]

    def test_the_same_from_both(self) -> None:
        failed, said = self.check()
        self.assertEqual(failed, 0)
        self.assertEqual(
            said, "1 blends compared, 1 of them Horizon CAD's too, 0 differences not known\n"
        )

    def test_each_of_the_comparisons(self) -> None:
        for whose, key, value, kinds in (
            ("theirs", "volume", 980.01, ["theirs"]),
            ("theirs", "area", AREA + 0.01, ["area"]),
            ("theirs", "valid", False, ["theirs"]),
            ("theirs", "solids", 2, ["theirs"]),
            ("theirs", "faces", 8, ["faces"]),
            ("theirs", "error", "its blend failed", ["theirs"]),
            ("ours", "volume", 980.01, ["result"]),
            ("ours", "area", AREA + 0.01, ["result"]),
            ("ours", "solids", 2, ["result"]),
            ("ours", "error", "not read", ["result"]),
            ("ours", "valid", False, ["valid"]),
        ):
            with self.subTest(whose=whose, key=key):
                self.found = {"theirs": reading(), "ours": reading()}
                self.found[whose][key] = value
                self.assertEqual(self.kinds(), kinds)
                self.assertEqual(self.check()[0], 1)

    def test_one_still_to_come_holds_the_formula_to_opencascade(self) -> None:
        del self.blend["result"], self.found["ours"]
        failed, said = self.check()
        self.assertEqual(failed, 0)
        self.assertIn("0 of them Horizon CAD's", said)
        self.blend["after"] = 981.0
        self.assertEqual(self.kinds(), ["theirs"])

    def test_horizon_cads_volume_is_held_to_the_formula(self) -> None:
        # OpenCASCADE reads from its file what Horizon CAD says, and both are wrong.
        self.blend["result"]["volume"] = self.found["ours"]["volume"] = 981.0
        self.assertEqual(self.kinds(), ["ours"])

    def test_a_random_one_is_counted_and_its_file_compared(self) -> None:
        self.blend["random"] = True
        self.found["part"] = reading()
        self.assertEqual(self.check()[0], 0)
        self.assertIn("1 the same in OpenCASCADE, 0 of another volume, 0 not made", self.check()[1])
        # One OpenCASCADE makes otherwise is no failure of its own; but half are to be the same.
        for key, value, said in (
            ("volume", 980.01, "1 of another volume"),
            ("valid", False, "1 not made by it"),
            ("error", "its blend failed", "1 not made by it"),
        ):
            with self.subTest(key=key):
                self.found["theirs"] = reading(**{key: value})
                self.assertEqual(self.kinds(), [])
                failed, text = self.check()
                self.assertEqual(failed, 1)
                self.assertIn(said, text)
                self.assertIn("fewer than half", text)
        self.found["theirs"] = reading()
        for key, value, kind in (
            ("volume", 980.01, "result"),
            ("area", AREA + 0.01, "result"),
            ("solids", 2, "result"),
            ("valid", False, "valid"),
        ):
            with self.subTest(key=key):
                self.found["ours"] = reading(**{key: value})
                self.assertEqual(self.kinds(), [kind])
        # A part that is not valid to it is not made so by a blend.
        self.found["part"]["valid"] = False
        self.assertEqual(self.kinds(), [])

    def test_a_known_random_one_is_looked_for_where_it_is_run(self) -> None:
        self.assertEqual(self.check({"random-7": {"result": "why"}})[0], 0)
        self.assertEqual(self.check({"tetrahedron": {"result": "why"}})[0], 1)

    def test_a_refusal_is_a_difference(self) -> None:
        self.blend["result"] = {"outcome": "refused", "reason": "too large"}
        del self.found["ours"]
        failed, said = self.check()
        self.assertEqual(failed, 1)
        self.assertIn("FAILED cube, refused: refused: too large", said)

    def test_what_edges_laid_off_can_come_to_is_allowed(self) -> None:
        self.found["ours"].update(
            volume=980.01, area=AREA + 0.01, volume_off=0.02, area_off=0.02
        )
        self.assertEqual(self.check()[0], 0)
        self.found["ours"]["volume"] = 980.03
        self.assertEqual(self.kinds(), ["result"])

    def test_areas_are_compared_where_the_shapes_are_the_same(self) -> None:
        # A corner OpenCASCADE cuts off, known: its area says nothing of Horizon CAD's.
        self.found["theirs"].update(volume=979.0, area=AREA - 1.0, faces=8)
        self.assertEqual(self.kinds(), ["theirs", "faces"])
        self.assertEqual(self.check({"cube": {"theirs": "a patch", "faces": "a patch"}})[0], 0)

    def test_a_known_difference_that_is_gone_fails(self) -> None:
        failed, said = self.check({"cube": {"valid": "it touches itself"}})
        self.assertEqual(failed, 1)
        self.assertIn("take it off KNOWN", said)


class CommandLine(unittest.TestCase):
    def test_kept_readings_need_no_opencascade(self) -> None:
        with tempfile.TemporaryDirectory() as folder:
            work = Path(folder)
            (work / "blends.json").write_text(json.dumps({"blends": [BLEND]}))
            kept = work / "kept.json"
            kept.write_text(json.dumps({"cube": {"theirs": reading(), "ours": reading()}}))
            run = subprocess.run(
                [sys.executable, str(TOOL), str(work), "--kept", str(kept)],
                capture_output=True,
                text=True,
                check=False,
            )
        # The cube is the same; what KNOWN says of others is not found.
        self.assertEqual(run.returncode, 1, run.stderr)
        self.assertNotIn("FAILED cube", run.stdout)
        for name in ob.KNOWN:
            look = self.assertNotIn if name.startswith(ob.RANDOM) else self.assertIn
            look(f"FAILED {name}, ", run.stdout)


if __name__ == "__main__":
    unittest.main()
