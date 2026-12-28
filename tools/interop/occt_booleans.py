#!/usr/bin/env python3
"""Compare Horizon CAD's exact Booleans with OpenCASCADE's.

    occt_booleans.py <work dir> [--jobs n] [--out occt.json] [--kept occt.json]

hz_boolean_cases wrote pairs of solids to <work dir>, and what Horizon CAD's
exact Boolean makes of each pair joined, cut and intersected. This (it needs
OpenCASCADE's Python binding, OCP: `pip install cadquery-ocp`) reads the
solids with OpenCASCADE, does the same there, and compares:

- "theirs": the volume and the area of what OpenCASCADE makes, to a
  millionth, and that it is valid;
- "solids": how many there are;
- "faces": how many, those side by side on one surface counted once: each
  kernel cuts a face where its surface closes in its own places;
- "result": Horizon CAD's result file read by OpenCASCADE, with the volume,
  area and solids Horizon CAD found. How far the edges are off the faces as
  OpenCASCADE reads them, and what that can come to, is measured, edge by
  edge, and allowed for (it was up to 0.07 mm for a circle on a ball while the
  files gave an edge as a curve in space alone, and it had to lay them out);
- "valid": that OpenCASCADE finds that file's solids valid.

Where the two differ, the volumes say which is right: |A or B| + |A and B| is
|A| + |B|, and |A less B| + |A and B| is |A|, whose closed forms cases.json
gives, and Horizon CAD's are held to them in every case. The differences in
KNOWN, by case and which of the above, are reported with why and not failed,
and fail once they are gone. Exits 1 on any other, or a refusal by Horizon
CAD.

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
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any

from occt_check import static

TOLERANCE = 1e-6
# Volumes and areas integrated adaptively, to this relative error.
INTEGRATION_EPS = 1e-9
OPERATIONS = ("union", "subtract", "intersect")

TOUCHES = (
    "a face that comes back to a corner of its own, where the solid touches itself at a point: "
    "OpenCASCADE's reader or its check takes its loops to cross there"
)
KNOWN: dict[str, dict[str, str]] = {
    "grid-23 subtract": {"valid": TOUCHES},
    "grid-35 union": {"valid": TOUCHES},
    "grid-59 intersect": {"valid": TOUCHES},
    "grid-85 union": {
        "theirs": "two rods that touch: the volume is that of both, 80 pi, and none is negative",
        "solids": "two rods that touch are two solids, as OpenCASCADE has them elsewhere",
    },
    "grid-87 union": {"valid": TOUCHES},
}


@dataclass
class Reading:
    """What OpenCASCADE finds a shape to be."""

    solids: int = 0
    volume: float = 0.0
    area: float = 0.0
    faces: int = 0  # those side by side on one surface counted once
    valid: bool = True
    error: str = ""
    # How far off the area may be, and the volume, for where OpenCASCADE lays the edges on faces.
    area_off: float = 0.0
    volume_off: float = 0.0


def explore(shape: Any, kind: Any) -> list[Any]:
    """The parts of @shape of one kind, in OpenCASCADE's order."""
    from OCP.TopExp import TopExp_Explorer

    found: list[Any] = []
    explorer = TopExp_Explorer(shape, kind)
    while explorer.More():
        found.append(explorer.Current())
        explorer.Next()
    return found


def surface_numbers(face: Any) -> tuple[str, list[float]]:
    """The kind of @face's surface, and numbers that are the same for the same surface however it
    is placed on it: none for one that is not flat, round, a cone, a ball or a ring."""
    from OCP.BRepAdaptor import BRepAdaptor_Surface

    surface = BRepAdaptor_Surface(face)
    kind = str(surface.GetType()).rsplit("_", 1)[-1]
    if kind not in ("Plane", "Cylinder", "Cone", "Sphere", "Torus"):
        return kind, []
    shape = getattr(surface, kind)()
    place = shape.Position()
    at = [place.Location().X(), place.Location().Y(), place.Location().Z()]
    way = [place.Direction().X(), place.Direction().Y(), place.Direction().Z()]
    if next(x for x in way if abs(x) > 1e-6) < 0.0:
        way = [-x for x in way]
    along = sum(x * y for x, y in zip(at, way))
    if kind == "Plane":
        return kind, [*way, along]
    if kind == "Cylinder":
        return kind, [*way, *(x - along * y for x, y in zip(at, way)), shape.Radius()]
    if kind == "Cone":
        apex = shape.Apex()
        return kind, [*way, apex.X(), apex.Y(), apex.Z(), abs(shape.SemiAngle())]
    if kind == "Sphere":
        return kind, [*at, shape.Radius()]
    return kind, [*way, *at, shape.MajorRadius(), shape.MinorRadius()]


def whole_faces(solid: Any) -> int:
    """How many faces @solid has, those that share an edge and lie on one surface counted once."""
    from OCP.TopAbs import TopAbs_EDGE, TopAbs_FACE
    from OCP.TopoDS import TopoDS

    faces = [static(TopoDS, "Face")(face) for face in explore(solid, TopAbs_FACE)]
    edges = [explore(face, TopAbs_EDGE) for face in faces]
    surfaces = [surface_numbers(face) for face in faces]
    one = list(range(len(faces)))

    def first(i: int) -> int:
        while one[i] != i:
            i = one[i]
        return i

    for i in range(len(faces)):
        for j in range(i):
            same = (
                surfaces[i][0] == surfaces[j][0]
                and surfaces[i][1] != []
                and all(abs(x - y) <= 1e-5 for x, y in zip(surfaces[i][1], surfaces[j][1]))
            )
            if same and any(e.IsSame(f) for e in edges[i] for f in edges[j]):
                one[first(i)] = first(j)
    return sum(first(i) == i for i in range(len(faces)))


def laid_off(solid: Any) -> tuple[float, float]:
    """How far off the area and the volume of @solid may be measured for where its edges' courses
    on its faces run, beside the edges themselves."""
    from OCP.BRepAdaptor import BRepAdaptor_Curve, BRepAdaptor_Curve2d, BRepAdaptor_Surface
    from OCP.TopAbs import TopAbs_EDGE, TopAbs_FACE
    from OCP.TopoDS import TopoDS

    samples = 200
    area = volume = 0.0
    for face in explore(solid, TopAbs_FACE):
        face = static(TopoDS, "Face")(face)
        surface = BRepAdaptor_Surface(face)
        for edge in explore(face, TopAbs_EDGE):
            edge = static(TopoDS, "Edge")(edge)
            curve = BRepAdaptor_Curve(edge)
            if not curve.Is3DCurve():
                continue
            course = BRepAdaptor_Curve2d(edge, face)
            start, end = curve.FirstParameter(), curve.LastParameter()
            before = None
            for i in range(samples + 1):
                t = start + (end - start) * i / samples
                point, uv = curve.Value(t), course.Value(t)
                off = point.Distance(surface.Value(uv.X(), uv.Y()))
                if before is not None:
                    strip = 0.5 * (off + before[1]) * point.Distance(before[0])
                    area += strip
                    volume += strip * math.hypot(point.X(), point.Y(), point.Z())
                before = point, off
    return area, volume


def measure(shape: Any) -> Reading:
    """@shape's solids measured, and their faces counted."""
    from OCP.BRepCheck import BRepCheck_Analyzer
    from OCP.BRepGProp import BRepGProp
    from OCP.GProp import GProp_GProps
    from OCP.TopAbs import TopAbs_SOLID

    found = Reading(valid=BRepCheck_Analyzer(shape).IsValid())
    for solid in explore(shape, TopAbs_SOLID):
        props = GProp_GProps()
        static(BRepGProp, "VolumeProperties")(solid, props, INTEGRATION_EPS)
        found.volume += props.Mass()
        props = GProp_GProps()
        static(BRepGProp, "SurfaceProperties")(solid, props, INTEGRATION_EPS)
        found.area += props.Mass()
        area, volume = laid_off(solid)
        found.area_off += area
        found.volume_off += volume
        found.faces += whole_faces(solid)
        found.solids += 1
    return found


def read(path: Path) -> Any:
    """The shape in @path, in millimetres; None when it cannot be read."""
    from OCP.IFSelect import IFSelect_RetDone
    from OCP.Interface import Interface_Static
    from OCP.STEPControl import STEPControl_Reader

    static(Interface_Static, "SetCVal")("xstep.cascade.unit", "MM")
    reader = STEPControl_Reader()
    if reader.ReadFile(str(path)) != IFSelect_RetDone:
        return None
    reader.TransferRoots()
    shape = reader.OneShape()
    return None if shape.IsNull() else shape


def combined(a: Any, b: Any, operation: str) -> Reading:
    """What OpenCASCADE makes of @a and @b."""
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Common, BRepAlgoAPI_Cut, BRepAlgoAPI_Fuse

    maker = {
        "union": BRepAlgoAPI_Fuse,
        "subtract": BRepAlgoAPI_Cut,
        "intersect": BRepAlgoAPI_Common,
    }[operation](a, b)
    if not maker.IsDone():
        return Reading(valid=False, error="its Boolean failed")
    return measure(maker.Shape())


def of_pair(work: Path, pair: dict[str, Any]) -> dict[str, Any]:
    """OpenCASCADE's own Booleans of @pair, and its readings of Horizon CAD's."""
    a, b = (read(work / pair[side]["file"]) for side in "ab")
    out: dict[str, Any] = {}
    for operation in OPERATIONS:
        ours = pair["results"][operation]
        entry: dict[str, Any] = {}
        if a is None or b is None:
            entry["theirs"] = asdict(Reading(valid=False, error="the solids not read"))
        else:
            entry["theirs"] = asdict(combined(a, b, operation))
        if ours["outcome"] == "made":
            shape = read(work / ours["file"])
            entry["ours"] = asdict(
                Reading(valid=False, error="not read") if shape is None else measure(shape)
            )
        out[operation] = entry
    return out


def differences(
    pair: dict[str, Any], operation: str, found: dict[str, Any]
) -> list[tuple[str, str]]:
    """Where @found, OpenCASCADE's of @operation on @pair, is not Horizon CAD's: which of the
    comparisons, and what it says."""
    ours = pair["results"][operation]
    if ours["outcome"] == "refused":
        return [("refused", f"refused: {ours['reason']}")]
    size = pair["a"]["volume"] + pair["b"]["volume"]
    volume, area = ours.get("volume", 0.0), ours.get("area", 0.0)
    solids = ours.get("solids", 0)
    off: list[tuple[str, str]] = []

    def measures(kind: str, them: Reading) -> None:
        if abs(them.volume - volume) > TOLERANCE * size + them.volume_off:
            off.append((kind, f"volume {them.volume:.12g}, not {volume:.12g}"))
        if abs(them.area - area) > TOLERANCE * max(area, size ** (2 / 3)) + them.area_off:
            off.append((kind, f"area {them.area:.12g}, not {area:.12g}"))

    theirs = Reading(**found["theirs"])
    result = Reading(**found["ours"]) if "ours" in found else Reading()
    if theirs.error:
        off.append(("theirs", theirs.error))
    else:
        measures("theirs", theirs)
        if not theirs.valid:
            off.append(("theirs", "not valid"))
        if theirs.solids != solids:
            off.append(("solids", f"{theirs.solids}, not {solids}"))
        elif theirs.faces != result.faces:
            off.append(("faces", f"{theirs.faces}, not {result.faces}"))
    if result.error:
        off.append(("result", result.error))
    else:
        measures("result", result)
        if result.solids != solids:
            off.append(("result", f"{result.solids} solids, not {solids}"))
        if not result.valid:
            off.append(("valid", "not valid"))
    return off


def sums_off(pair: dict[str, Any], volumes: dict[str, float]) -> list[str]:
    """By how much @volumes, of @pair's three operations, do not add up."""
    a, b = pair["a"]["volume"], pair["b"]["volume"]
    both = volumes["intersect"]
    return [
        f"{what} is {got:.12g}, not {want:.12g}"
        for what, got, want in (
            ("|A or B| + |A and B|", volumes["union"] + both, a + b),
            ("|A less B| + |A and B|", volumes["subtract"] + both, a),
        )
        if abs(got - want) > TOLERANCE * (a + b)
    ]


def check(
    pairs: list[dict[str, Any]], found: dict[str, Any], known: dict[str, dict[str, str]]
) -> int:
    """Prints every difference; how many are not @known."""
    failed = 0
    gone = {(case, kind) for case, kinds in known.items() for kind in kinds}
    for pair in pairs:
        name = pair["name"]
        differ = False
        for operation in OPERATIONS:
            case = f"{name} {operation}"
            for kind, text in differences(pair, operation, found[name][operation]):
                why = known.get(case, {}).get(kind)
                gone.discard((case, kind))
                if why is not None:
                    print(f"known  {case}, {kind}: {text} ({why})")
                else:
                    failed += 1
                    differ = True
                    print(f"FAILED {case}, {kind}: {text}")
        ours = {o: pair["results"][o].get("volume", 0.0) for o in OPERATIONS}
        refused = any(pair["results"][o]["outcome"] == "refused" for o in OPERATIONS)
        for text in [] if refused else sums_off(pair, ours):
            failed += 1
            print(f"FAILED {name}: Horizon CAD's {text}")
        if differ:
            theirs = sums_off(pair, {o: found[name][o]["theirs"]["volume"] for o in OPERATIONS})
            print(f"       OpenCASCADE's {'; '.join(theirs) or 'volumes add up'}")
            print(f"       A: {pair['a']['is']}\n       B: {pair['b']['is']}")
    for case, kind in sorted(gone):
        failed += 1
        print(f"FAILED {case}, {kind}: no such difference now; take it off KNOWN")
    print(f"{len(pairs) * len(OPERATIONS)} Booleans compared, {failed} differences not known")
    return failed


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("work", type=Path)
    parser.add_argument("--jobs", type=int, default=os.cpu_count() or 1)
    parser.add_argument("--out", type=Path)
    parser.add_argument("--kept", type=Path)
    args = parser.parse_args()
    pairs = json.loads((args.work / "cases.json").read_text())["pairs"]
    if args.kept:
        found = json.loads(args.kept.read_text())
    else:
        with ProcessPoolExecutor(args.jobs) as pool:
            all_found = pool.map(of_pair, [args.work] * len(pairs), pairs)
            found = {pair["name"]: one for pair, one in zip(pairs, all_found)}
    if args.out:
        args.out.write_text(json.dumps(found, indent=1) + "\n")
    return 1 if check(pairs, found, KNOWN) else 0


if __name__ == "__main__":
    sys.exit(main())
