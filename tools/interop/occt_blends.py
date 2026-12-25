#!/usr/bin/env python3
"""Compare Horizon CAD's exact fillets and chamfers with OpenCASCADE's.

    occt_blends.py <work dir> [--jobs n] [--out occt.json] [--kept occt.json]

hz_boolean_cases wrote the catalogue of blends to <work dir>: each part, a
point on each edge chosen, the volume afterwards worked out by formula, and
what Horizon CAD makes of it, for the blends it makes. This (it needs
OpenCASCADE's Python binding, OCP: `pip install cadquery-ocp`) reads the
parts with OpenCASCADE, blends the same edges there, and compares:

- "theirs": the volume of what OpenCASCADE makes with the formula's, to a
  millionth of the part, and that it is valid. So the formulas are held to a
  kernel that is not ours, for the blends still to come too;
- "faces": how many it has, those side by side on one surface counted once;
- "ours": Horizon CAD's volume with the formula's;
- "area": its area with that of what OpenCASCADE makes;
- "result": Horizon CAD's result file read by OpenCASCADE, with the volume,
  area and solids Horizon CAD found (and what OpenCASCADE's laying the edges
  on the faces can come to allowed for, as occt_booleans.py does);
- "valid": that OpenCASCADE finds that file's solids valid.

The differences in KNOWN, by case and which of the above, are reported with
why and not failed, and fail once they are gone. Exits 1 on any other, or a
refusal by Horizon CAD of a blend it is to make.

--out writes what OpenCASCADE found; --kept takes that in place of reading
with it: the same comparison on a machine without OCP.
"""

# OCP is installed in CI's STEP interop job alone, and imported only where OpenCASCADE works:
# elsewhere its imports cannot be resolved, by design.
# pyright: reportMissingImports=false

from __future__ import annotations

import argparse
import json
import os
import sys
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict
from pathlib import Path
from typing import Any

from occt_booleans import TOLERANCE, Reading, explore, measure, read
from occt_check import static

PATCHED = (
    "three chamfers at a corner run on here until they cut one another, as they always have; "
    "OpenCASCADE cuts the corner off with a flat patch"
)
ROLLED = (
    "OpenCASCADE's own blend where rods cross is off, by up to a twentieth of itself: what a ball "
    "cannot reach, counted place by place with neither program, is what the formula says"
)
BENT = (
    "OpenCASCADE's own blend along a B-spline face is off: of the same slot with planes and "
    "cylinders for faces it makes what the formula says"
)
OVAL = (
    "OpenCASCADE's own blend along a B-spline face is off: what it takes is a closed form in the "
    "oval's length and area"
)
ONE_FACE = "OpenCASCADE lays one face over both stretches of the edge"
UNEVEN = (
    "OpenCASCADE's radius does not run evenly with the length of a round edge: the one its own law "
    "has an eighth of the way to the middle, at 22.5 degrees, is at 22.33"
)
KNOWN: dict[str, dict[str, str]] = {
    "BoxThreeAtACornerChamfer": {"theirs": PATCHED, "faces": PATCHED},
    "BoxAllTwelveChamfer": {"theirs": PATCHED, "faces": PATCHED},
    "NotchThreeInsideChamfer": {"theirs": PATCHED, "faces": PATCHED},
    "PyramidTipFillet": {
        "area": "OpenCASCADE lays a fitted patch where four edges meet, 0.0016 short of the piece "
        "of a ball that is here; by hand the whole is 1006.370946877"
    },
    "FrustumRimChamfer": {"theirs": "OpenCASCADE makes no chamfer of a cone's rim here"},
    "RodsAt60Fillet": {"theirs": ROLLED},
    "RodsAt30Fillet": {"theirs": ROLLED},
    "RodThroughRodAt90Fillet": {"theirs": ROLLED},
    "RodThroughRodAt60Fillet": {"theirs": ROLLED},
    "RodThroughRodAt30Fillet": {"theirs": ROLLED},
    "RodCutAslantFillet": {"area": ROLLED},
    "RodOutOfConeFillet": {"area": ROLLED},
    "RodOutOfBallFillet": {"theirs": ROLLED},
    "HoleThroughAFilletFillet": {"theirs": ROLLED},
    "BoxEdgeUpAndDownFillet": {"faces": ONE_FACE},
    "RodRimChangingFillet": {"theirs": UNEVEN, "faces": ONE_FACE},
    "HoleRimChangingFillet": {"area": UNEVEN, "faces": ONE_FACE},
    "RodsAt60ChangingFillet": {"area": UNEVEN, "faces": ONE_FACE},
    "OvalRimFillet": {"theirs": OVAL},
    "OvalFootFillet": {"theirs": OVAL},
    "OvalRimChamfer": {"theirs": OVAL},
    "OvalFootChamfer": {"theirs": OVAL},
    "SlotRimFilletOfSplines": {"theirs": BENT},
    "SlotRimChamferOfSplines": {"theirs": BENT},
    "BoxThreeAtACornerChamferOfSplines": {"theirs": PATCHED, "faces": PATCHED},
}


# How many places along an edge OpenCASCADE is given a radius that changes at. It lays a smooth law
# through them, which runs off a straight one by less the more there are.
PLACES = 256


def radii_of(blend: dict[str, Any]) -> Any:
    """The radii along an edge, straight between those of @blend."""
    from OCP.collections import Array1_gp_Pnt2d
    from OCP.gp import gp_Pnt2d

    radii = Array1_gp_Pnt2d(1, PLACES + 1)
    for k in range(PLACES + 1):
        at = k / PLACES
        for (start, first), (end, last) in zip(blend["radii"], blend["radii"][1:]):
            if start <= at <= end:
                radius = first + (last - first) * (at - start) / (end - start)
                radii.SetValue(k + 1, gp_Pnt2d(at, radius))
                break
    return radii


def edge_at(shape: Any, at: list[float]) -> Any:
    """The edge of @shape that passes through @at; None where there is not one."""
    from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeVertex
    from OCP.BRepExtrema import BRepExtrema_DistShapeShape
    from OCP.gp import gp_Pnt
    from OCP.TopAbs import TopAbs_EDGE
    from OCP.TopoDS import TopoDS

    vertex = BRepBuilderAPI_MakeVertex(gp_Pnt(*at)).Vertex()
    found: list[Any] = []
    for each in explore(shape, TopAbs_EDGE):
        edge = static(TopoDS, "Edge")(each)
        if any(edge.IsSame(other) for other in found):
            continue  # the other of its two faces has it too
        off = BRepExtrema_DistShapeShape(vertex, edge)
        if off.IsDone() and off.Value() < 1e-6:
            found.append(edge)
    return found[0] if len(found) == 1 else None


def blended(shape: Any, blend: dict[str, Any]) -> Reading:
    """What OpenCASCADE makes of @blend on @shape."""
    from OCP.BRepFilletAPI import BRepFilletAPI_MakeChamfer, BRepFilletAPI_MakeFillet

    fillet = blend["kind"] == "fillet"
    maker = (BRepFilletAPI_MakeFillet if fillet else BRepFilletAPI_MakeChamfer)(shape)
    for at in blend["on"]:
        edge = edge_at(shape, at)
        if edge is None:
            return Reading(valid=False, error=f"not one edge at {at}")
        # It takes in the edges that carry on smoothly; one that it has already is not added.
        if maker.Contour(edge) == 0:
            maker.Add(radii_of(blend) if "radii" in blend else blend["size"], edge)
    try:
        maker.Build()
        if not maker.IsDone():
            return Reading(valid=False, error="its blend failed")
        return measure(maker.Shape())
    except RuntimeError as error:  # what OpenCASCADE throws comes as one
        return Reading(valid=False, error=f"its blend failed: {error}".split("\n")[0])


def of_blend(work: Path, blend: dict[str, Any]) -> dict[str, Any]:
    """OpenCASCADE's own @blend, and its reading of Horizon CAD's."""
    part = read(work / blend["file"])
    theirs = Reading(valid=False, error="the part not read") if part is None else blended(part, blend)
    out = {"theirs": asdict(theirs)}
    if blend.get("result", {}).get("outcome") == "made":
        shape = read(work / blend["result"]["file"])
        out["ours"] = asdict(
            Reading(valid=False, error="not read") if shape is None else measure(shape)
        )
    return out


def differences(blend: dict[str, Any], found: dict[str, Any]) -> list[tuple[str, str]]:
    """Where @found, OpenCASCADE's of @blend, is not the formula's or Horizon CAD's: which of the
    comparisons, and what it says."""
    volume = blend["after"]
    least = TOLERANCE * blend["before"]
    off: list[tuple[str, str]] = []
    theirs = Reading(**found["theirs"])
    if theirs.error:
        off.append(("theirs", theirs.error))
    else:
        if abs(theirs.volume - volume) > least:
            off.append(("theirs", f"volume {theirs.volume:.12g}, not {volume:.12g}"))
        if not theirs.valid:
            off.append(("theirs", "not valid"))
        if theirs.solids != 1:
            off.append(("theirs", f"{theirs.solids} solids, not 1"))
        if theirs.faces != blend["faces"]:
            off.append(("faces", f"{theirs.faces}, not {blend['faces']}"))
    ours = blend.get("result")
    if ours is None:
        return off
    if ours["outcome"] != "made":
        return [*off, ("refused", f"refused: {ours.get('reason', ours['outcome'])}")]
    if abs(ours["volume"] - volume) > least:
        off.append(("ours", f"volume {ours['volume']:.12g}, not {volume:.12g}"))
    small = TOLERANCE * ours["area"]
    same = not theirs.error and abs(theirs.volume - volume) <= least  # they make the same shape
    if same and abs(theirs.area - ours["area"]) > small + theirs.area_off:
        off.append(("area", f"{ours['area']:.12g}, not {theirs.area:.12g}"))
    result = Reading(**found["ours"])
    if result.error:
        return [*off, ("result", result.error)]
    if abs(result.volume - ours["volume"]) > least + result.volume_off:
        off.append(("result", f"volume {result.volume:.12g}, not {ours['volume']:.12g}"))
    if abs(result.area - ours["area"]) > small + result.area_off:
        off.append(("result", f"area {result.area:.12g}, not {ours['area']:.12g}"))
    if result.solids != ours["solids"]:
        off.append(("result", f"{result.solids} solids, not {ours['solids']}"))
    if not result.valid:
        off.append(("valid", "not valid"))
    return off


def check(
    blends: list[dict[str, Any]], found: dict[str, Any], known: dict[str, dict[str, str]]
) -> int:
    """Prints every difference; how many are not @known."""
    failed = 0
    gone = {(name, kind) for name, kinds in known.items() for kind in kinds}
    for blend in blends:
        name = blend["name"]
        for kind, text in differences(blend, found[name]):
            why = known.get(name, {}).get(kind)
            gone.discard((name, kind))
            if why is not None:
                print(f"known  {name}, {kind}: {text} ({why})")
            else:
                failed += 1
                print(f"FAILED {name}, {kind}: {text}")
    for name, kind in sorted(gone):
        failed += 1
        print(f"FAILED {name}, {kind}: no such difference now; take it off KNOWN")
    made = sum("result" in blend for blend in blends)
    print(
        f"{len(blends)} blends compared, {made} of them Horizon CAD's too, "
        f"{failed} differences not known"
    )
    return failed


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("work", type=Path)
    parser.add_argument("--jobs", type=int, default=os.cpu_count() or 1)
    parser.add_argument("--out", type=Path)
    parser.add_argument("--kept", type=Path)
    args = parser.parse_args()
    blends = json.loads((args.work / "blends.json").read_text())["blends"]
    if args.kept:
        found = json.loads(args.kept.read_text())
    else:
        with ProcessPoolExecutor(args.jobs) as pool:
            all_found = pool.map(of_blend, [args.work] * len(blends), blends)
            found = {blend["name"]: one for blend, one in zip(blends, all_found)}
    if args.out:
        args.out.write_text(json.dumps(found, indent=1) + "\n")
    return 1 if check(blends, found, KNOWN) else 0


if __name__ == "__main__":
    sys.exit(main())
