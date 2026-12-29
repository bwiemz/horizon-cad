#!/usr/bin/env python3
"""Compare Horizon CAD's exact shells with OpenCASCADE's.

    occt_shells.py <work dir> [--jobs n] [--out occt.json] [--kept occt.json]

hz_boolean_cases wrote the catalogue of shells to <work dir>: each part, a
point on each face to open, how thick the wall is, the volume left worked out
by formula, and what Horizon CAD makes of it. This (it needs OpenCASCADE's
Python binding, OCP: `pip install cadquery-ocp`) reads the parts with
OpenCASCADE, hollows them there, and compares, as occt_blends.py does:

- "theirs": the volume of what OpenCASCADE makes with the formula's, to a
  millionth of the part, and that it is valid. Which shells it makes depends
  on how it is asked to join the sides inside (WAYS): a shell is the first
  that comes to the formula's volume, or else what the first way makes;
- "ours": Horizon CAD's volume with the formula's, and its number of solids;
- "area": its area with that of what OpenCASCADE makes;
- "result": Horizon CAD's result file read by OpenCASCADE, with the volume,
  area and solids Horizon CAD found;
- "valid": that OpenCASCADE finds that file's solids valid.

Each shell is made in a process of its own, as OpenCASCADE ends that on some
parts, and on others does not come to an end in minutes: those have failed.

After the catalogue come random shells of random parts, which have no formula.
What OpenCASCADE makes of those is counted, and fails only where fewer than
a third of them are the same in both; what it reads in Horizon CAD's files is
held to what Horizon CAD measures as before.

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
import multiprocessing
import os
import sys
from collections.abc import Callable
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict
from pathlib import Path
from typing import Any

from occt_blends import RANDOM, counted, reads_otherwise
from occt_booleans import TOLERANCE, Reading, explore, measure, read
from occt_check import static

# How OpenCASCADE is asked for a shell: the sides inside go on until they meet, or are joined by a
# round, which is the same where they turn in nowhere; whether it looks for where any two of them
# cut one another, which it has to where a side has gone; and its tolerance. The last ends the
# process on some of the parts the second makes. A random shell is asked for in the first alone.
WAYS = (
    ("GeomAbs_Intersection", False, 1e-7),
    ("GeomAbs_Arc", True, 1e-7),
    ("GeomAbs_Intersection", True, 1e-4),
)

ALL_ROUND = "OpenCASCADE makes no shell open all round, of which two plates are left"
WHOLE = "OpenCASCADE gives the part back as it was"
THROUGH = "OpenCASCADE makes no shell open where a hole comes out"
KNOWN: dict[str, dict[str, str]] = {
    "BoxOpenAllRound": {"theirs": ALL_ROUND},
    "RodOpenAllRound": {"theirs": ALL_ROUND},
    "RoundedRodOpenAtTheTop": {"theirs": WHOLE},
    "RoundedRodOpenAtTheTopThicker": {"theirs": WHOLE},
    "Cone": {"theirs": WHOLE},
    "DrilledBoxOpenAtBothEnds": {"theirs": THROUGH},
    "BlindHoleOpenAtTheTop": {"theirs": THROUGH},
    "BlindHole": {
        "theirs": "OpenCASCADE makes no shell with a hole's foot in it but by a round over the "
        "foot's edge, which leaves 5.1 less"
    },
    "VoidWithWallsOfItsOwn": {"theirs": "OpenCASCADE makes no shell of a part with a void in it"},
}


# How many seconds OpenCASCADE is given for one: most take a few hundredths, and some never end.
SECONDS = 60.0


def run_and_tell(make: Callable[..., Reading], args: tuple[Any, ...], tell: Any) -> None:
    """Sends what @make finds for @args to the pipe @tell."""
    tell.send(make(*args))


def apart(make: Callable[..., Reading], *args: Any, seconds: float = SECONDS) -> Reading:
    """What @make finds for @args in a process of its own: OpenCASCADE ends that on some parts, and
    comes to no end on others."""
    hear, tell = multiprocessing.Pipe(duplex=False)
    process = multiprocessing.Process(target=run_and_tell, args=(make, args, tell))
    process.start()
    tell.close()  # so that the pipe ends with the process
    try:
        if not hear.poll(seconds):
            return Reading(valid=False, error=f"it was not made in {seconds:g} seconds")
        return hear.recv()
    except EOFError:
        return Reading(valid=False, error="making it ended the process")
    finally:
        process.kill()
        process.join()


def face_at(shape: Any, at: list[float]) -> Any:
    """The face of @shape that @at is on; None where there is not one."""
    from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeVertex
    from OCP.BRepExtrema import BRepExtrema_DistShapeShape
    from OCP.gp import gp_Pnt
    from OCP.TopAbs import TopAbs_FACE
    from OCP.TopoDS import TopoDS

    vertex = BRepBuilderAPI_MakeVertex(gp_Pnt(*at)).Vertex()
    found: list[Any] = []
    for each in explore(shape, TopAbs_FACE):
        off = BRepExtrema_DistShapeShape(vertex, each)
        if off.IsDone() and off.Value() < 1e-6:
            found.append(static(TopoDS, "Face")(each))
    return found[0] if len(found) == 1 else None


def hollowed(shape: Any, shell: dict[str, Any], way: tuple[str, bool, float]) -> Reading:
    """What OpenCASCADE makes of @shell on @shape, asked in @way."""
    from OCP.BRepOffset import BRepOffset_Mode
    from OCP.BRepOffsetAPI import BRepOffsetAPI_MakeThickSolid
    from OCP.collections import List_TopoDS_Shape
    from OCP.GeomAbs import GeomAbs_JoinType

    gone = List_TopoDS_Shape()
    for at in shell["open"]:
        face = face_at(shape, at)
        if face is None:
            return Reading(valid=False, error=f"not one face at {at}")
        gone.Append(face)
    join, across, tolerance = way
    maker = BRepOffsetAPI_MakeThickSolid()
    try:
        maker.MakeThickSolidByJoin(
            shape,
            gone,
            -shell["thickness"],
            tolerance,
            BRepOffset_Mode.BRepOffset_Skin,
            across,
            False,
            getattr(GeomAbs_JoinType, join),
        )
        if not maker.IsDone():
            return Reading(valid=False, error="its shell failed")
        return measure(maker.Shape())
    except Exception as error:  # OpenCASCADE's have no base of their own in Python
        return Reading(valid=False, error=f"its shell failed: {error}".split("\n")[0])


def is_off(shell: dict[str, Any], theirs: Reading) -> bool:
    """Whether @theirs is no solid of the volume @shell is to have."""
    return (
        bool(theirs.error)
        or not theirs.valid
        or abs(theirs.volume - shell["after"]) > TOLERANCE * shell["before"]
    )


def their(file: Path, shell: dict[str, Any]) -> Reading:
    """What OpenCASCADE makes of @shell on the part in @file, in the first of the ways that is
    right."""
    part = read(file)
    if part is None:
        return Reading(valid=False, error="the part not read")
    first = hollowed(part, shell, WAYS[0])
    if shell.get("random") or not is_off(shell, first):
        return first
    for way in WAYS[1:]:
        found = hollowed(part, shell, way)
        if not is_off(shell, found):
            return found
    return first


def of_shell(work: Path, shell: dict[str, Any]) -> dict[str, Any]:
    """OpenCASCADE's own @shell, and its reading of Horizon CAD's."""
    out = {"theirs": asdict(apart(their, work / shell["file"], shell))}
    if shell.get("random"):
        part = read(work / shell["file"])
        out["part"] = asdict(Reading(valid=False) if part is None else measure(part))
    if shell["result"]["outcome"] == "made":
        shape = read(work / shell["result"]["file"])
        out["ours"] = asdict(
            Reading(valid=False, error="not read") if shape is None else measure(shape)
        )
    return out


def differences(shell: dict[str, Any], found: dict[str, Any]) -> list[tuple[str, str]]:
    """Where @found, OpenCASCADE's of @shell, is not the formula's or Horizon CAD's: which of the
    comparisons, and what it says."""
    if shell.get("random"):
        return reads_otherwise(shell, found)
    volume = shell["after"]
    least = TOLERANCE * shell["before"]
    off: list[tuple[str, str]] = []
    theirs = Reading(**found["theirs"])
    if theirs.error:
        off.append(("theirs", theirs.error))
    else:
        if abs(theirs.volume - volume) > least:
            off.append(("theirs", f"volume {theirs.volume:.12g}, not {volume:.12g}"))
        if not theirs.valid:
            off.append(("theirs", "not valid"))
        if theirs.solids != shell["solids"]:
            off.append(("theirs", f"{theirs.solids} solids, not {shell['solids']}"))
    ours = shell["result"]
    if ours["outcome"] != "made":
        return [*off, ("refused", f"refused: {ours.get('reason', ours['outcome'])}")]
    if abs(ours["volume"] - volume) > least:
        off.append(("ours", f"volume {ours['volume']:.12g}, not {volume:.12g}"))
    if ours["solids"] != shell["solids"]:
        off.append(("ours", f"{ours['solids']} solids, not {shell['solids']}"))
    small = TOLERANCE * ours["area"]
    if not is_off(shell, theirs) and abs(theirs.area - ours["area"]) > small + theirs.area_off:
        off.append(("area", f"{ours['area']:.12g}, not {theirs.area:.12g}"))
    return [*off, *reads_otherwise(shell, found)]


def counts(shell: dict[str, Any], found: dict[str, Any]) -> str | None:
    """What came of the random @shell in OpenCASCADE."""
    return counted(shell, Reading(**found["theirs"]))


def check(
    shells: list[dict[str, Any]],
    found: dict[str, Any],
    known: dict[str, dict[str, str]],
    what: str = "shells",
    differ: Callable[[dict[str, Any], dict[str, Any]], list[tuple[str, str]]] = differences,
    count: Callable[[dict[str, Any], dict[str, Any]], str | None] = counts,
) -> int:
    """Prints every difference that @differ finds; how many are not @known. @what they are, in the
    plural. @count says what came of a random one in OpenCASCADE, or None where it was not asked."""
    failed = 0
    names = {shell["name"] for shell in shells}
    gone = {
        (name, kind)
        for name, kinds in known.items()
        for kind in kinds
        if name in names or not name.startswith(RANDOM)
    }
    for shell in shells:
        name = shell["name"]
        for kind, text in differ(shell, found[name]):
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
    came = [count(shell, found[shell["name"]]) for shell in shells if shell.get("random")]
    random = [each for each in came if each is not None]
    if random:
        same, other = random.count("the same"), random.count("of another volume")
        print(
            f"{len(random)} of them random: {same} the same in OpenCASCADE, {other} of another "
            f"volume, {random.count('not made')} not made by it"
        )
        if 3 * same < len(random):
            failed += 1
            print("FAILED fewer than a third of the random ones are the same in both")
    print(f"{len(shells)} {what} compared, {failed} differences not known")
    return failed


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("work", type=Path)
    parser.add_argument("--jobs", type=int, default=os.cpu_count() or 1)
    parser.add_argument("--out", type=Path)
    parser.add_argument("--kept", type=Path)
    args = parser.parse_args()
    shells = json.loads((args.work / "shells.json").read_text())["shells"]
    if args.kept:
        found = json.loads(args.kept.read_text())
    else:
        with ProcessPoolExecutor(args.jobs) as pool:
            all_found = pool.map(of_shell, [args.work] * len(shells), shells)
            found = {shell["name"]: one for shell, one in zip(shells, all_found)}
    if args.out:
        args.out.write_text(json.dumps(found, indent=1) + "\n")
    return 1 if check(shells, found, KNOWN) else 0


if __name__ == "__main__":
    sys.exit(main())
