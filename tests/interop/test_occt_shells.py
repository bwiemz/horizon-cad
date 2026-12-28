"""The comparison of shells with OpenCASCADE itself (tools/interop/occt_shells.py): what it
compares and what it fails, run on readings a run kept (--kept), without OpenCASCADE."""

from __future__ import annotations

import contextlib
import copy
import io
import json
import os
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path
from typing import Any
from unittest import mock

TOOL = Path(__file__).resolve().parents[2] / "tools" / "interop" / "occt_shells.py"
sys.path.insert(0, str(TOOL.parent))

import occt_shells as oc
from occt_booleans import Reading

# A cube 10 mm wide hollowed to a wall of 1, open at the top: a volume of 1000 less 8 x 8 x 9, and
# an area of 6 x 100 and 4 x 8 x 9 inside.
AREA = 888.0


def reading(**other: Any) -> dict[str, Any]:
    """What OpenCASCADE finds, as occt-shells.json gives it."""
    return {
        "solids": 1,
        "volume": 424.0,
        "area": AREA,
        "faces": 11,
        "valid": True,
        "error": "",
        "area_off": 0.0,
        "volume_off": 0.0,
        **other,
    }


SHELL = {
    "name": "cube",
    "file": "cube-solid.step",
    "thickness": 1.0,
    "open": [[5.0, 5.0, 10.0]],
    "before": 1000.0,
    "after": 424.0,
    "solids": 1,
    "result": {
        "outcome": "made",
        "file": "cube-shell.step",
        "volume": 424.0,
        "area": AREA,
        "faces": 11,
        "solids": 1,
    },
}


class Comparison(unittest.TestCase):
    def setUp(self) -> None:
        self.shell: dict[str, Any] = copy.deepcopy(SHELL)
        self.found: dict[str, Any] = {"theirs": reading(), "ours": reading()}

    def check(self, known: dict[str, dict[str, str]] | None = None) -> tuple[int, str]:
        said = io.StringIO()
        with contextlib.redirect_stdout(said):
            failed = oc.check([self.shell], {"cube": self.found}, known or {})
        return failed, said.getvalue()

    def kinds(self) -> list[str]:
        return [kind for kind, _ in oc.differences(self.shell, self.found)]

    def test_the_same_from_both(self) -> None:
        failed, said = self.check()
        self.assertEqual(failed, 0)
        self.assertEqual(said, "1 shells compared, 0 differences not known\n")

    def test_each_of_the_comparisons(self) -> None:
        for whose, key, value, kinds in (
            ("theirs", "volume", 424.01, ["theirs"]),
            ("theirs", "area", AREA + 0.01, ["area"]),
            ("theirs", "valid", False, ["theirs"]),
            ("theirs", "solids", 2, ["theirs"]),
            ("theirs", "error", "its shell failed", ["theirs"]),
            ("ours", "volume", 424.01, ["result"]),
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

    def test_horizon_cads_shell_is_held_to_the_formula(self) -> None:
        # OpenCASCADE reads from its file what Horizon CAD says, and both are wrong.
        self.shell["result"]["volume"] = self.found["ours"]["volume"] = 425.0
        self.assertEqual(self.kinds(), ["ours"])
        self.shell["result"]["volume"] = self.found["ours"]["volume"] = 424.0
        self.shell["result"]["solids"] = self.found["ours"]["solids"] = 2
        self.assertEqual(self.kinds(), ["ours"])

    def test_a_refusal_is_a_difference(self) -> None:
        self.shell["result"] = {"outcome": "refused", "reason": "too thick"}
        del self.found["ours"]
        failed, said = self.check()
        self.assertEqual(failed, 1)
        self.assertIn("FAILED cube, refused: refused: too thick", said)

    def test_a_random_one_is_counted_and_its_file_compared(self) -> None:
        self.shell["random"] = True
        self.found["part"] = reading()
        self.assertEqual(self.check()[0], 0)
        self.assertIn("1 the same in OpenCASCADE, 0 of another volume, 0 not made", self.check()[1])
        # One OpenCASCADE makes otherwise is no failure of its own; but a third are to be the same.
        self.found["theirs"] = reading(volume=1000.0)
        self.assertEqual(self.kinds(), [])
        failed, said = self.check()
        self.assertEqual(failed, 1)
        self.assertIn("1 of another volume", said)
        self.assertIn("fewer than a third", said)
        self.found["theirs"] = reading()
        self.found["ours"] = reading(volume=424.01)
        self.assertEqual(self.kinds(), ["result"])

    def test_a_known_difference_that_is_gone_fails(self) -> None:
        failed, said = self.check({"cube": {"valid": "it touches itself"}})
        self.assertEqual(failed, 1)
        self.assertIn("take it off KNOWN", said)

    def test_a_known_random_one_is_looked_for_where_it_is_run(self) -> None:
        self.assertEqual(self.check({"random-7": {"result": "why"}})[0], 0)
        self.assertEqual(self.check({"tetrahedron": {"result": "why"}})[0], 1)


class Ways(unittest.TestCase):
    def their(self, volumes: list[float], **shell: Any) -> tuple[float, int]:
        """The volume OpenCASCADE's shell is given, where its ways make @volumes, and how many of
        them were asked for."""
        made = [Reading(**reading(volume=volume)) for volume in volumes]
        with (
            mock.patch.object(oc, "read", return_value="the part"),
            mock.patch.object(oc, "hollowed", side_effect=made) as asked,
        ):
            return oc.their(Path("cube.step"), {**SHELL, **shell}).volume, asked.call_count

    def test_the_first_that_is_right_is_taken(self) -> None:
        self.assertEqual(self.their([424.0]), (424.0, 1))
        self.assertEqual(self.their([1000.0, 424.0]), (424.0, 2))
        self.assertEqual(self.their([1000.0, 990.0, 424.0]), (424.0, 3))

    def test_the_first_is_reported_where_none_is(self) -> None:
        self.assertEqual(self.their([1000.0, 990.0, 980.0]), (1000.0, 3))

    def test_a_random_one_is_asked_for_once(self) -> None:
        self.assertEqual(self.their([1000.0], random=True), (1000.0, 1))

    def test_a_part_that_is_not_read_has_failed(self) -> None:
        with mock.patch.object(oc, "read", return_value=None):
            self.assertEqual(oc.their(Path("cube.step"), SHELL).error, "the part not read")


def finds(volume: float) -> Reading:
    return Reading(**reading(volume=volume))


def dies(_volume: float) -> Reading:
    os._exit(11)


def never_ends(_volume: float) -> Reading:
    while True:
        time.sleep(1.0)


class ProcessOfItsOwn(unittest.TestCase):
    def test_what_it_finds_is_given(self) -> None:
        self.assertEqual(oc.apart(finds, 7.0), finds(7.0))

    def test_one_that_dies_has_failed(self) -> None:
        found = oc.apart(dies, 7.0)
        self.assertFalse(found.valid)
        self.assertEqual(found.error, "making it ended the process")

    def test_one_that_never_ends_has_failed(self) -> None:
        found = oc.apart(never_ends, 7.0, seconds=0.2)
        self.assertFalse(found.valid)
        self.assertEqual(found.error, "it was not made in 0.2 seconds")


class CommandLine(unittest.TestCase):
    def test_kept_readings_need_no_opencascade(self) -> None:
        with tempfile.TemporaryDirectory() as folder:
            work = Path(folder)
            (work / "shells.json").write_text(json.dumps({"shells": [SHELL]}))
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
        for name in oc.KNOWN:
            look = self.assertNotIn if name.startswith(oc.RANDOM) else self.assertIn
            look(f"FAILED {name}, ", run.stdout)


if __name__ == "__main__":
    unittest.main()
