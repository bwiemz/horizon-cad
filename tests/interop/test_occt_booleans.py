"""The comparison of Booleans with OpenCASCADE itself (tools/interop/occt_booleans.py):
what it compares and what it fails, run on readings a run kept (--kept), without
OpenCASCADE."""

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

TOOL = Path(__file__).resolve().parents[2] / "tools" / "interop" / "occt_booleans.py"
sys.path.insert(0, str(TOOL.parent))

import occt_booleans as ob


def made(volume: float, area: float, solids: int = 1) -> dict[str, Any]:
    """A result of Horizon CAD's, as cases.json gives it."""
    return {
        "outcome": "made",
        "file": "result.step",
        "volume": volume,
        "area": area,
        "faces": 6,
        "solids": solids,
    }


def reading(volume: float, area: float, solids: int = 1, **other: Any) -> dict[str, Any]:
    """What OpenCASCADE finds, as occt.json gives it."""
    return {
        "solids": solids,
        "volume": volume,
        "area": area,
        "faces": 6,
        "valid": True,
        "error": "",
        "area_off": 0.0,
        "volume_off": 0.0,
        **other,
    }


# Two cubes 2 mm wide, one moved 1 mm: their closed forms.
VALUES = {"union": (12.0, 32.0), "subtract": (4.0, 16.0), "intersect": (4.0, 16.0)}
PAIR = {
    "name": "cubes",
    "a": {"file": "a.step", "is": "box a", "volume": 8.0},
    "b": {"file": "b.step", "is": "box b", "volume": 8.0},
    "results": {o: made(*values) for o, values in VALUES.items()},
}
FOUND = {o: {"theirs": reading(*v), "ours": reading(*v)} for o, v in VALUES.items()}


class Comparison(unittest.TestCase):
    def setUp(self) -> None:
        self.pair: dict[str, Any] = copy.deepcopy(PAIR)
        self.found: dict[str, Any] = copy.deepcopy(FOUND)

    def check(self, known: dict[str, dict[str, str]] | None = None) -> tuple[int, str]:
        said = io.StringIO()
        with contextlib.redirect_stdout(said):
            failed = ob.check([self.pair], {"cubes": self.found}, known or {})
        return failed, said.getvalue()

    def kinds(self, operation: str) -> list[str]:
        return [kind for kind, _ in ob.differences(self.pair, operation, self.found[operation])]

    def test_the_same_from_both(self) -> None:
        failed, said = self.check()
        self.assertEqual(failed, 0)
        self.assertEqual(said, "3 Booleans compared, 0 differences not known\n")

    def test_each_of_the_comparisons(self) -> None:
        for whose, key, value, kinds in (
            ("theirs", "volume", 12.001, ["theirs"]),
            ("theirs", "area", 32.001, ["theirs"]),
            ("theirs", "valid", False, ["theirs"]),
            ("theirs", "error", "its Boolean failed", ["theirs"]),
            ("theirs", "solids", 2, ["solids"]),
            ("theirs", "faces", 7, ["faces"]),
            ("ours", "volume", 12.001, ["result"]),
            ("ours", "area", 32.001, ["result"]),
            ("ours", "solids", 2, ["result"]),
            ("ours", "error", "not read", ["result"]),
            ("ours", "valid", False, ["valid"]),
        ):
            with self.subTest(whose=whose, key=key):
                self.found = copy.deepcopy(FOUND)
                self.found["union"][whose][key] = value
                self.assertEqual(self.kinds("union"), kinds)
                self.assertEqual(self.check()[0], 1)

    def test_what_edges_laid_off_can_come_to_is_allowed(self) -> None:
        ours = self.found["union"]["ours"]
        ours.update(volume=12.001, area=32.001, volume_off=0.002, area_off=0.002)
        self.assertEqual(self.check()[0], 0)
        ours["volume"] = 12.003
        self.assertEqual(self.kinds("union"), ["result"])

    def test_a_refusal_is_a_difference(self) -> None:
        self.pair["results"]["union"] = {"outcome": "refused", "reason": "too thin"}
        del self.found["union"]["ours"]
        failed, said = self.check()
        self.assertEqual(failed, 1)
        self.assertIn("FAILED cubes union, refused: refused: too thin", said)

    def test_nothing_left_is_the_same_from_both(self) -> None:
        self.pair["results"]["union"] = made(16.0, 48.0, 2)
        self.pair["results"]["subtract"] = made(8.0, 24.0)
        self.pair["results"]["intersect"] = {"outcome": "empty"}
        self.found = {
            "union": {"theirs": reading(16.0, 48.0, 2), "ours": reading(16.0, 48.0, 2)},
            "subtract": {"theirs": reading(8.0, 24.0), "ours": reading(8.0, 24.0)},
            "intersect": {"theirs": reading(0.0, 0.0, 0, faces=0)},
        }
        self.assertEqual(self.check()[0], 0)
        self.found["intersect"]["theirs"] = reading(4.0, 16.0)
        self.assertEqual(self.kinds("intersect"), ["theirs", "theirs", "solids"])

    def test_horizon_cads_volumes_are_held_to_the_closed_forms(self) -> None:
        # Both kernels say the same, and both are wrong.
        self.pair["results"]["intersect"]["volume"] = 5.0
        for whose in ("theirs", "ours"):
            self.found["intersect"][whose]["volume"] = 5.0
        failed, said = self.check()
        self.assertEqual(failed, 2)
        self.assertIn("Horizon CAD's |A or B| + |A and B| is 17, not 16", said)
        self.assertIn("Horizon CAD's |A less B| + |A and B| is 9, not 8", said)

    def test_the_volumes_say_which_is_wrong(self) -> None:
        self.found["union"]["theirs"]["volume"] = -12.0
        said = self.check()[1]
        self.assertIn("OpenCASCADE's |A or B| + |A and B| is -8, not 16", said)
        self.assertIn("A: box a", said)

    def test_a_known_difference_is_said_and_not_failed(self) -> None:
        known = {"cubes union": {"valid": "it touches itself"}}
        self.found["union"]["ours"]["valid"] = False
        failed, said = self.check(known)
        self.assertEqual(failed, 0)
        self.assertIn("known  cubes union, valid: not valid (it touches itself)", said)
        # Another of the same case is not known, nor is the same of another.
        self.found["union"]["theirs"]["solids"] = 2
        self.found["subtract"]["ours"]["valid"] = False
        self.assertEqual(self.check(known)[0], 2)

    def test_a_known_difference_that_is_gone_fails(self) -> None:
        failed, said = self.check({"cubes union": {"valid": "it touches itself"}})
        self.assertEqual(failed, 1)
        self.assertIn("take it off KNOWN", said)


class CommandLine(unittest.TestCase):
    def test_kept_readings_need_no_opencascade(self) -> None:
        names = {case.split()[0] for case in ob.KNOWN}
        with tempfile.TemporaryDirectory() as folder:
            work = Path(folder)
            (work / "cases.json").write_text(json.dumps({"pairs": [PAIR]}))
            kept = work / "kept.json"
            kept.write_text(json.dumps({"cubes": FOUND}))
            run = subprocess.run(
                [sys.executable, str(TOOL), str(work), "--kept", str(kept)],
                capture_output=True,
                text=True,
                check=False,
            )
        # The pairs are the same; what KNOWN says of others is not found.
        self.assertEqual(run.returncode, 1, run.stderr)
        self.assertNotIn("FAILED cubes", run.stdout)
        for name in names:
            self.assertIn(f"FAILED {name} ", run.stdout)


if __name__ == "__main__":
    unittest.main()
