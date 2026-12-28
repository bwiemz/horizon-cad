"""The comparison of drafts with OpenCASCADE itself (tools/interop/occt_drafts.py): what is its own,
on readings a run kept (--kept), without OpenCASCADE. The comparisons it shares with the shells are
tested with those (test_occt_shells.py)."""

from __future__ import annotations

import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from typing import Any

TOOL = Path(__file__).resolve().parents[2] / "tools" / "interop" / "occt_drafts.py"
sys.path.insert(0, str(TOOL.parent))

import occt_drafts as od

# A cube 10 mm wide, its sides leaning out by 0.1: 12 mm wide at the top.
VOLUME = (1000.0 + 1440.0 + 1200.0) / 3.0
AREA = 100.0 + 144.0 + 4 * 11.0 * 101.0**0.5


def reading(**other: Any) -> dict[str, Any]:
    """What OpenCASCADE finds, as occt-drafts.json gives it."""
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


DRAFT = {
    "name": "cube",
    "file": "cube-upright.step",
    "pull": [0.0, 0.0, 1.0],
    "neutral": [0.0, 0.0, 0.0],
    "angle": 0.09966865249116204,
    "before": 1000.0,
    "after": VOLUME,
    "solids": 1,
    "result": {
        "outcome": "made",
        "file": "cube-draft.step",
        "volume": VOLUME,
        "area": AREA,
        "faces": 6,
        "solids": 1,
    },
}


class CommandLine(unittest.TestCase):
    def run_with(self, theirs: dict[str, Any]) -> subprocess.CompletedProcess[str]:
        with tempfile.TemporaryDirectory() as folder:
            work = Path(folder)
            (work / "drafts.json").write_text(json.dumps({"drafts": [DRAFT]}))
            kept = work / "kept.json"
            kept.write_text(json.dumps({"cube": {"theirs": theirs, "ours": reading()}}))
            return subprocess.run(
                [sys.executable, str(TOOL), str(work), "--kept", str(kept)],
                capture_output=True,
                text=True,
                check=False,
            )

    def test_kept_readings_need_no_opencascade(self) -> None:
        run = self.run_with(reading())
        # The cube is the same; what KNOWN says of others is not found.
        self.assertEqual(run.returncode, 1, run.stderr)
        self.assertNotIn("FAILED cube", run.stdout)
        self.assertIn("1 drafts compared", run.stdout)
        for name in od.KNOWN:
            look = self.assertNotIn if name.startswith("random-") else self.assertIn
            look(f"FAILED {name}, ", run.stdout)

    def test_another_volume_is_a_difference(self) -> None:
        run = self.run_with(reading(volume=VOLUME + 0.01))
        self.assertEqual(run.returncode, 1, run.stderr)
        self.assertIn("FAILED cube, theirs: volume", run.stdout)


if __name__ == "__main__":
    unittest.main()
