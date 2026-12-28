#!/usr/bin/env python3
"""Compare Horizon CAD's exact drafts with OpenCASCADE's.

    occt_drafts.py <work dir> [--jobs n] [--out occt.json] [--kept occt.json]

hz_boolean_cases wrote the catalogue of drafts to <work dir>: each part, the
way it is pulled, the neutral plane, the angle its sides lean by, the volume
it has then worked out by formula, and what Horizon CAD makes of it. This (it
needs OpenCASCADE's Python binding, OCP: `pip install cadquery-ocp`) reads the
parts with OpenCASCADE, leans every face there that is a side, and compares:
"theirs", "ours", "area", "result" and "valid" are what they are for the
shells (occt_shells.py), and so are the random drafts of random parts.

OpenCASCADE takes the angle a side is to have from the way it is pulled, and
Horizon CAD how much more it is to lean: it is asked for the sum. It leans
planes, cylinders and cones alone, and no round over the end of a side: those
of the catalogue are in KNOWN, and held to the formula. On some parts, a cone
with its tip among them, it ends the process.

The differences in KNOWN, by case and which of the above, are reported with
why and not failed, and fail once they are gone. Exits 1 on any other, or a
refusal by Horizon CAD.

--out writes what OpenCASCADE found; --kept takes that in place of reading
with it: the same comparison on a machine without OCP.
"""

# OCP is installed in CI's STEP interop job alone, and imported only where OpenCASCADE works:
# elsewhere its imports cannot be resolved, by design.
# pyright: reportMissingImports=false

from __future__ import annotations

import argparse
import json
import math
import os
import sys
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict
from pathlib import Path
from typing import Any

from occt_booleans import Reading, explore, measure, read
from occt_check import static
from occt_shells import apart, check

ROUNDS = "OpenCASCADE leans no side that a round goes over into at its end"
TIP = "OpenCASCADE's draft of a cone with its tip ends the process"
CORNER = "OpenCASCADE keeps a corner in one that comes apart, and its solid is not valid"
BY_A_POLE = "OpenCASCADE takes the wrong side of a border that passes 0.0005 mm from a ball's pole"
KNOWN: dict[str, dict[str, str]] = {
    "BoxByAHair": {"theirs": "OpenCASCADE takes an angle of 1e-5 for none"},
    "ConeThatIsARodThen": {"theirs": "OpenCASCADE leaves a side as it is that is to be upright"},
    "SpikeWhoseTipGoesUp": {"theirs": TIP},
    "SpikeWhoseTipGoesDown": {"theirs": TIP},
    "RoundedRodOut": {"theirs": ROUNDS},
    "RoundedRodIn": {"theirs": ROUNDS},
    "RoundedFootOfAPostOut": {"theirs": ROUNDS},
    "RoundedFootOfAPostIn": {"theirs": ROUNDS},
    "RoundedRimOfABoxOut": {"theirs": ROUNDS},
    "RoundedRimOfABoxIn": {"theirs": ROUNDS},
    "RoundedAllOver": {"theirs": ROUNDS},
    "HalfRoundTop": {"theirs": "OpenCASCADE leans no side that a flat round goes over into"},
    "HoleWithRoundedRimsOut": {"theirs": ROUNDS},
    "HoleWithRoundedRimsIn": {"theirs": ROUNDS},
    "RoundedBlindHoleOut": {"theirs": ROUNDS},
    "RoundedBlindHoleIn": {"theirs": ROUNDS},
    "RoundedFromTheNeutralPlane": {"theirs": ROUNDS},
    **{
        f"{name}{mirrored}{which}": {"theirs": CORNER}
        for name, each in (("BossWithChamferedFoot", ("Out", "In")), ("TwoAtACorner", range(1, 7)))
        for mirrored in ("", "Mirrored")
        for which in each
    },
    "random-66": {"result": BY_A_POLE},
}


# A side is a face that is nowhere farther from upright than this: the sine of 30 degrees.
STEEP = 0.5


def lean_of(face: Any, pull: Any) -> float | None:
    """How far out @face, of a part pulled along @pull, goes for each millimetre up; None where it
    is no side, or none that OpenCASCADE can lean."""
    from OCP.BRepAdaptor import BRepAdaptor_Surface
    from OCP.BRepGProp import BRepGProp_Face
    from OCP.GeomAbs import GeomAbs_SurfaceType
    from OCP.gp import gp_Pnt, gp_Vec

    surface = BRepAdaptor_Surface(face)
    kind = surface.GetType()
    if kind == GeomAbs_SurfaceType.GeomAbs_Cylinder:
        about = surface.Cylinder().Axis()
    elif kind == GeomAbs_SurfaceType.GeomAbs_Cone:
        about = surface.Cone().Axis()
    elif kind == GeomAbs_SurfaceType.GeomAbs_Plane:
        about = None
    else:
        return None
    if about is not None and not about.Direction().IsParallel(pull, 1e-9):
        return None
    # The way out is the same up or down all over it.
    at, out = gp_Pnt(), gp_Vec()
    BRepGProp_Face(face).Normal(
        0.5 * (surface.FirstUParameter() + surface.LastUParameter()),
        0.5 * (surface.FirstVParameter() + surface.LastVParameter()),
        at,
        out,
    )
    up = out.Dot(gp_Vec(pull)) / out.Magnitude()
    return None if abs(up) > STEEP else -up / math.sqrt(1.0 - up * up)


def leaning(shape: Any, draft: dict[str, Any]) -> Reading:
    """What OpenCASCADE makes of @draft on @shape."""
    from OCP.BRepOffsetAPI import BRepOffsetAPI_DraftAngle
    from OCP.gp import gp_Dir, gp_Pln, gp_Pnt
    from OCP.TopAbs import TopAbs_FACE
    from OCP.TopoDS import TopoDS

    pull = gp_Dir(*draft["pull"])
    neutral = gp_Pln(gp_Pnt(*draft["neutral"]), pull)
    maker = BRepOffsetAPI_DraftAngle(shape)
    try:
        for each in explore(shape, TopAbs_FACE):
            face = static(TopoDS, "Face")(each)
            lean = lean_of(face, pull)
            if lean is None:
                continue
            # Its angle is from upright, and in where it is more than none.
            maker.Add(face, pull, -math.atan(lean + math.tan(draft["angle"])), neutral)
            if not maker.AddDone():
                return Reading(valid=False, error="a side could not be leaned")
        maker.Build()
        if not maker.IsDone():
            return Reading(valid=False, error="its draft failed")
        return measure(maker.Shape())
    except Exception as error:  # OpenCASCADE's have no base of their own in Python
        return Reading(valid=False, error=f"its draft failed: {error}".split("\n")[0])


def their(file: Path, draft: dict[str, Any]) -> Reading:
    """What OpenCASCADE makes of @draft on the part in @file."""
    part = read(file)
    return Reading(valid=False, error="the part not read") if part is None else leaning(part, draft)


def of_draft(work: Path, draft: dict[str, Any]) -> dict[str, Any]:
    """OpenCASCADE's own @draft, and its reading of Horizon CAD's."""
    out = {"theirs": asdict(apart(their, work / draft["file"], draft))}
    if draft.get("random"):
        part = read(work / draft["file"])
        out["part"] = asdict(Reading(valid=False) if part is None else measure(part))
    if draft["result"]["outcome"] == "made":
        shape = read(work / draft["result"]["file"])
        out["ours"] = asdict(
            Reading(valid=False, error="not read") if shape is None else measure(shape)
        )
    return out


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("work", type=Path)
    parser.add_argument("--jobs", type=int, default=os.cpu_count() or 1)
    parser.add_argument("--out", type=Path)
    parser.add_argument("--kept", type=Path)
    args = parser.parse_args()
    drafts = json.loads((args.work / "drafts.json").read_text())["drafts"]
    if args.kept:
        found = json.loads(args.kept.read_text())
    else:
        with ProcessPoolExecutor(args.jobs) as pool:
            all_found = pool.map(of_draft, [args.work] * len(drafts), drafts)
            found = {draft["name"]: one for draft, one in zip(drafts, all_found)}
    if args.out:
        args.out.write_text(json.dumps(found, indent=1) + "\n")
    return 1 if check(drafts, found, KNOWN, "drafts") else 0


if __name__ == "__main__":
    sys.exit(main())
