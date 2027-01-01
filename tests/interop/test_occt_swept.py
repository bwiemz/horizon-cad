"""The comparison of lofts and sweeps with OpenCASCADE itself (tools/interop/occt_swept.py): what is
its own, on readings a run kept (--kept), without OpenCASCADE. The comparisons it shares with the
shells are tested with those (test_occt_shells.py)."""

from __future__ import annotations

import copy
import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from typing import Any

TOOL = Path(__file__).resolve().parents[2] / "tools" / "interop" / "occt_swept.py"
sys.path.insert(0, str(TOOL.parent))

import occt_swept as oc
from occt_booleans import Reading

# A square 10 mm wide, and one of 5 mm 6 mm over it.
VOLUME = 6.0 / 3.0 * (100.0 + 25.0 + 50.0)
AREA = 125.0 + 4 * 7.5 * (36.0 + 6.25) ** 0.5


def square(wide: float, up: float) -> dict[str, Any]:
    half = wide / 2
    at = [[-half, -half], [half, -half], [half, half], [-half, half]]
    lines = [{"line": [at[i], at[(i + 1) % 4]]} for i in range(4)]
    return {"origin": [0, 0, up], "normal": [0, 0, 1], "x": [1, 0, 0], "outlines": [lines]}


LOFT = {
    "name": "frustum",
    "kind": "loft",
    "smooth": False,
    "sections": [square(10.0, 0.0), square(5.0, 6.0)],
    "after": VOLUME,
    "result": {
        "outcome": "made",
        "file": "swept-0.step",
        "volume": VOLUME,
        "area": AREA,
        "faces": 6,
        "solids": 1,
    },
}


def reading(**other: Any) -> dict[str, Any]:
    """What OpenCASCADE finds, as occt-swept.json gives it."""
    return {
        "solids": 1,
        "volume": VOLUME,
        "area": AREA,
        "faces": 6,
        "valid": True,
        "error": "",
        "area_off": 0.0,
        "volume_off": 0.0,
        **other,
    }


class AskedFor(unittest.TestCase):
    def test_a_loft_with_the_same_curves_round_each_section(self) -> None:
        loft: dict[str, Any] = copy.deepcopy(LOFT)
        self.assertTrue(oc.asked_for(loft))
        loft["smooth"] = True
        self.assertFalse(oc.asked_for(loft))
        loft["smooth"] = False
        outline = loft["sections"][1]["outlines"][0]
        outline[2] = {"arc": [0, 0], "radius": 3.5, "from": 0.8, "to": 2.3}
        self.assertFalse(oc.asked_for(loft))
        loft["sections"][0]["outlines"][0][2] = {"arc": [0, 0], "radius": 7, "from": 1, "to": 2}
        self.assertTrue(oc.asked_for(loft))
        outline.pop()
        self.assertFalse(oc.asked_for(loft))

    def test_a_loft_to_a_point_that_is_sharp(self) -> None:
        loft: dict[str, Any] = copy.deepcopy(LOFT)
        loft["sections"].pop()
        loft["end"] = {"at": [0, 0, 6], "rounded": False}
        self.assertTrue(oc.asked_for(loft))
        loft["start"] = {"at": [0, 0, -5], "rounded": True}
        self.assertFalse(oc.asked_for(loft))

    def test_a_sweep_whose_profile_is_square_to_its_path(self) -> None:
        self.assertTrue(oc.asked_for({"kind": "sweep", "slanted": False}))
        self.assertFalse(oc.asked_for({"kind": "sweep", "slanted": True}))


class Comparison(unittest.TestCase):
    def setUp(self) -> None:
        self.swept: dict[str, Any] = copy.deepcopy(LOFT)
        self.found: dict[str, Any] = {"theirs": reading(), "ours": reading(), "off": 1e-7}

    def kinds(self) -> list[str]:
        return [kind for kind, _ in oc.differences(self.swept, self.found)]

    def test_the_same_from_both(self) -> None:
        self.assertEqual(self.kinds(), [])

    def test_each_of_the_comparisons(self) -> None:
        for whose, key, value, kinds in (
            ("theirs", "volume", VOLUME + 0.01, ["theirs"]),
            ("theirs", "area", AREA + 0.01, ["area"]),
            ("theirs", "valid", False, ["theirs"]),
            ("theirs", "error", "it was not made", ["theirs"]),
            ("ours", "volume", VOLUME + 0.01, ["result"]),
            ("ours", "area", AREA + 0.01, ["result"]),
            ("ours", "solids", 2, ["result"]),
            ("ours", "error", "not read", ["result"]),
            ("ours", "valid", False, ["valid"]),
        ):
            with self.subTest(whose=whose, key=key):
                self.found = {"theirs": reading(), "ours": reading()}
                self.found[whose][key] = value
                self.assertEqual(self.kinds(), kinds)

    def test_what_is_drawn_is_on_it(self) -> None:
        self.found["off"] = 1e-4
        self.assertEqual(self.kinds(), ["on"])

    def test_horizon_cads_is_held_to_the_formula(self) -> None:
        # OpenCASCADE reads from its file what Horizon CAD says, and both are wrong.
        self.swept["result"]["volume"] = self.found["ours"]["volume"] = VOLUME + 1
        self.assertEqual(self.kinds(), ["ours"])
        self.swept["result"] = {"outcome": "refused", "reason": "the loft runs into itself"}
        del self.found["ours"], self.found["off"]
        self.assertEqual(self.kinds(), ["refused"])

    def test_one_that_is_not_asked_for_has_its_file_read(self) -> None:
        del self.found["theirs"]
        self.assertEqual(self.kinds(), [])
        self.found["ours"]["volume"] += 1
        self.assertEqual(self.kinds(), ["result"])

    def test_a_random_one_is_counted(self) -> None:
        self.swept["random"] = True
        self.found["theirs"]["volume"] += 1
        self.assertEqual(self.kinds(), [])
        self.assertEqual(oc.counts(self.swept, self.found), "of another volume")
        self.found["theirs"] = reading()
        self.assertEqual(oc.counts(self.swept, self.found), "the same")
        self.found["theirs"] = {**reading(), "error": "it was not made"}
        self.assertEqual(oc.counts(self.swept, self.found), "not made")
        del self.found["theirs"]
        self.assertIsNone(oc.counts(self.swept, self.found))

    def test_a_reading_is_what_the_tools_share(self) -> None:
        self.assertEqual(set(reading()), set(Reading.__dataclass_fields__))


class CommandLine(unittest.TestCase):
    def test_kept_readings_need_no_opencascade(self) -> None:
        with tempfile.TemporaryDirectory() as folder:
            work = Path(folder)
            (work / "swept.json").write_text(json.dumps({"swept": [LOFT]}))
            kept = work / "kept.json"
            kept.write_text(json.dumps({"frustum": {"theirs": reading(), "ours": reading()}}))
            run = subprocess.run(
                [sys.executable, str(TOOL), str(work), "--kept", str(kept)],
                capture_output=True,
                text=True,
                check=False,
            )
        # The frustum is the same; what KNOWN says of others is not found.
        self.assertEqual(run.returncode, 1, run.stderr)
        self.assertNotIn("FAILED frustum", run.stdout)
        self.assertIn("1 lofts and sweeps compared", run.stdout)
        for name in oc.KNOWN:
            look = self.assertNotIn if name.startswith("random-") else self.assertIn
            look(f"FAILED {name}, ", run.stdout)


if __name__ == "__main__":
    unittest.main()
