"""Check on paper that the rig's printed parts fit the build in hardware/rig/build.md.

Reads the STL files (not the OpenSCAD sources), puts them where the build guide puts them
and measures: the guard around the propeller, the bolt holes that must line up, the pot on
the axle, and the room the swinging beam has. With OpenSCAD available it also renders the
overlaps of parts/assembly.scad, which must be empty.

    python tools/check_rig_fit.py            # OPENSCAD=/path/to/openscad if not on the PATH

This is geometry with assumed sizes for the bought parts. It does not replace a test print.
"""

from __future__ import annotations

import os
import re
import shutil
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

PARTS = Path(__file__).resolve().parents[1] / "hardware" / "rig" / "parts"

# from build.md and bom.md (mm); origin on the axle, x along the beam, y along the axle, z up
ARM = 250.0  # pivot to motor axis
FACE = 30.0 + 18.0  # axle centre to an upright's outside face
ROD = 150.0
UPRIGHT_HALF_W, UPRIGHT_TOP = 40.0, 40.0
AXLE_ABOVE_BASE, BASE_T = 280.0, 18.0
CAGE = (900.0 - 50.0, 450.0 - 50.0, 600.0 - 25.0)  # inside the 25 mm strips
STOP_DEG = 30.0
BLOCK_T, NUT_AND_WASHER, END_PLAY = 10.0, 8.0 + 1.6, 0.5  # M8 lock-nut and washer

# assumed for the bought parts
SCREW_HEAD = 3.0  # motor screws, between the mount's plate and the beam
BLADE_HALF = 5.0  # half the height the turning blades take
MOTOR_R = 14.0
POT_SHAFTS = (15.0, 20.0)  # mounting face to the end of the shaft


def params(name: str) -> dict[str, float]:
    text = (PARTS / name).read_text(encoding="utf-8")
    return {k: float(v) for k, v in re.findall(r"^(\w+)\s*=\s*([\d.]+)\s*;", text, re.M)}


def load(name: str) -> np.ndarray:
    text = (PARTS / "stl" / f"{name}.stl").read_text(encoding="ascii")
    rows = re.findall(r"vertex\s+(\S+)\s+(\S+)\s+(\S+)", text)
    return np.array(rows, dtype=float)


def rot_z(p: np.ndarray, deg: float) -> np.ndarray:
    c, s = np.cos(np.radians(deg)), np.sin(np.radians(deg))
    return p @ np.array([[c, s, 0], [-s, c, 0], [0, 0, 1]])


def hole(p: np.ndarray, at, axis, d: float) -> tuple[float, float] | None:
    """Where a round hole of diameter d around the line (at, axis) starts and ends."""
    axis = np.asarray(axis, float) / np.linalg.norm(axis)
    rel = p - np.asarray(at, float)
    along = rel @ axis
    out = rel - along[:, None] * axis
    u = np.cross(axis, [0, 0, 1.0] if abs(axis[2]) < 0.9 else [1.0, 0, 0])
    u /= np.linalg.norm(u)
    on = np.isclose(np.linalg.norm(out, axis=1), d / 2, atol=0.02) & (np.abs(along) < 15)
    turn = np.degrees(np.arctan2(out[on] @ np.cross(axis, u), out[on] @ u)).round()
    if len(np.unique(turn)) < 32:  # the wall must go all the way round
        return None
    return float(along[on].min()), float(along[on].max())


def spoke_in_place() -> np.ndarray:
    """The spoke is drawn lying on its side: stand it up along x, centred on its width."""
    x, y, z = load("prop_guard_spoke").T
    return np.column_stack([x, 5.0 - z, y])


def measure() -> list[tuple[bool, str]]:
    c, b = params("common.scad"), params("pot_bracket.scad")
    prop_r, prop_z, m3 = c["prop_d"] / 2, c["prop_z"], c["m3"]
    bolt_r, ring_mid = c["guard_bolt_r"], c["ring_h"] / 2
    ring_r_in = prop_r + c["guard_gap"]
    out: list[tuple[bool, str]] = []

    def say(ok, text: str) -> None:
        out.append((bool(ok), text))

    # --- the guard, in the motor's frame: z = 0 on top of the mount's plate
    segment, spoke = load("prop_guard_segment"), spoke_in_place()
    mount = load("motor_mount") - [0, 0, 5.0]
    ring = segment + [0, 0, prop_z - ring_mid]
    low, high = ring[:, 2].min(), ring[:, 2].max()
    say(
        low <= prop_z - BLADE_HALF and high >= prop_z + BLADE_HALF,
        f"ring covers {low:.0f}-{high:.0f} mm above the plate; "
        f"the blades turn at {prop_z - BLADE_HALF:.0f}-{prop_z + BLADE_HALF:.0f} mm",
    )
    gap = np.hypot(ring[:, 0], ring[:, 1]).min() - prop_r
    say(gap >= 10, f"prop tips to ring: {gap:.1f} mm")
    under = spoke[np.hypot(spoke[:, 0], spoke[:, 1]) < ring_r_in - 0.01]
    gap = prop_z - BLADE_HALF - under[:, 2].max()
    say(gap >= 8, f"blades to the spokes under them: {gap:.1f} mm")
    gap = spoke[:, 0].min() - MOTOR_R
    say(gap >= 3, f"motor to the spokes' feet: {gap:.1f} mm")

    # --- bolts
    foot = hole(spoke, (bolt_r, 0, 0), (0, 0, 1), m3)
    ears = [hole(rot_z(mount, -a), (bolt_r, 0, 0), (0, 0, 1), m3) for a in (45, 135, 225, 315)]
    say(
        foot and all(ears),
        f"spoke's foot and the mount's four ears share a hole {bolt_r:.0f} mm from the motor axis",
    )
    middle = hole(rot_z(ring, -45), (ring_r_in, 0, prop_z), (1, 0, 0), m3)
    slot = spoke[(spoke[:, 0] > ring_r_in) & (np.abs(np.abs(spoke[:, 1]) - m3 / 2) < 0.02)]
    slot = slot[slot[:, 2] > 15]
    play = (slot[:, 2].min(), slot[:, 2].max()) if len(slot) else (0.0, 0.0)
    say(
        middle and play[0] <= prop_z - 4 and play[1] >= prop_z + 4,
        f"ring's bolt is at {prop_z:.0f} mm, the spoke's slot takes it from "
        f"{play[0]:.0f} to {play[1]:.0f} mm",
    )
    at = (ring_r_in + c["ring_t"] + 5.5, 0, ring_mid)
    here, there = hole(segment, at, (0, 1, 0), m3), hole(rot_z(segment, -90), at, (0, 1, 0), m3)
    say(
        here and there and there[1] <= here[0],
        "two quarters meet flange to flange, their holes on one line across the joint",
    )

    # --- the pot
    bracket, pot_r = load("pot_bracket"), c["pot_bush_d"] + c["fit"]
    coupler = params("pot_coupler.scad")
    pot_hole = hole(bracket - [0, 50, 0], (0, 0, 0), (0, 1, 0), pot_r)
    say(
        pot_hole and abs(bracket[:, 1].min()) < 0.01,
        "pot's hole is on the axle's line, square to the upright its feet stand on",
    )
    coupler_start = b["axle_out"] - b["grip"]
    if pot_hole:
        inside, outside = pot_hole[0] + 50, pot_hole[1] + 50
        coupler_end = coupler_start + coupler["len_axle"] + coupler["len_pot"]
        gap = outside - b["pot_bush"] - coupler_end
        say(gap >= 0.9, f"pot's bushing to the coupler: {gap:.1f} mm (plate at {inside:.0f} mm)")
        for shaft in POT_SHAFTS:
            depth, apart = coupler_end - (outside - shaft), outside - shaft - b["axle_out"]
            say(
                depth > coupler["len_pot"] / 2 and apart >= 0.9,
                f"a {shaft:.0f} mm pot shaft goes {depth:.0f} mm into the coupler (set screw at "
                f"{coupler['len_pot'] / 2:.0f} mm) and stops {apart:.0f} mm short of the axle",
            )
    room = coupler_start - BLOCK_T - NUT_AND_WASHER
    say(room >= 0, f"coupler to the axle's lock-nut, bearing block fitted: {room:.1f} mm")
    room = ROD - 2 * FACE - b["axle_out"] - BLOCK_T - NUT_AND_WASHER - END_PLAY
    say(room >= 0, f"rod left past the lock-nut on the other side: {room:.1f} mm")
    half = np.abs(bracket[bracket[:, 1] < 45, 0]).min()
    block = np.abs(load("bearing_block")[:, 0]).max()
    say(half >= block, f"bracket's legs to a bearing block: {half - block:.1f} mm each side")

    # --- the swing: both ends, every degree between the stops
    plate_top = c["beam_w"] / 2 + SCREW_HEAD + 5.0
    guard = np.vstack(
        [rot_z(ring, a) for a in (0, 90, 180, 270)] + [rot_z(spoke, a) for a in (45, 135, 225, 315)]
    )
    x, y, z = (guard + [ARM, 0, plate_top]).T
    reach = top = -np.inf
    post = bottom = np.inf
    for deg in np.arange(-STOP_DEG, STOP_DEG + 1):
        co, si = np.cos(np.radians(deg)), np.sin(np.radians(deg))
        xx, zz = x * co - z * si, x * si + z * co
        beside = zz < UPRIGHT_TOP
        if beside.any():
            post = min(post, xx[beside].min() - UPRIGHT_HALF_W)
        reach, top, bottom = max(reach, xx.max()), max(top, zz.max()), min(bottom, zz.min())
    say(post > 10, f"guard to the uprights and the pot bracket: {post:.0f} mm at the closest")
    say(bottom + AXLE_ABOVE_BASE > 20, f"guard to the base: {bottom + AXLE_ABOVE_BASE:.0f} mm")
    spare = (
        CAGE[0] / 2 - reach,
        CAGE[1] / 2 - np.abs(y).max(),
        CAGE[2] - BASE_T - AXLE_ABOVE_BASE - top,
    )
    say(
        min(spare) > 10,
        "guard to the cage: {:.0f} mm at the ends, {:.0f} mm at the sides, "
        "{:.0f} mm at the top".format(*spare),
    )
    return out


def overlap(openscad: str, clash: str, tilt: int, blocks: str) -> tuple[bool, str]:
    with tempfile.TemporaryDirectory() as tmp:
        stl = Path(tmp) / "overlap.stl"
        run = subprocess.run(
            [openscad, "-D", f'clash="{clash}"', "-D", f"tilt={tilt}", "-D", f"blocks={blocks}"]
            + ["-o", str(stl), str(PARTS / "assembly.scad")],
            capture_output=True,
            text=True,
        )
        # OpenSCAD has nothing to export when the parts do not overlap
        empty = "top level object is empty" in run.stderr and not stl.exists()
    note = "none" if empty else (run.stderr.strip().splitlines() or ["overlap"])[-1].strip()
    return empty, f"overlap '{clash}', tilt {tilt}, bearing blocks {blocks}: {note}"


def overlaps(openscad: str) -> list[tuple[bool, str]]:
    """Render the overlap of the parts that must not touch, four at a time."""
    cases = [("guard", 0), ("mount", 0), ("pot", 0), ("swing", 0), ("swing", 30), ("swing", -30)]
    with ThreadPoolExecutor(max_workers=4) as pool:
        jobs = [pool.submit(overlap, openscad, *c, b) for b in ("true", "false") for c in cases]
        return [job.result() for job in jobs]


def main() -> int:
    results = measure()
    openscad = os.environ.get("OPENSCAD") or shutil.which("openscad")
    if openscad:
        results += overlaps(openscad)
    for ok, text in results:
        print("ok  " if ok else "FAIL", text)
    if not openscad:
        print("(OpenSCAD not found: the overlaps in parts/assembly.scad were not rendered)")
    return 0 if all(ok for ok, _ in results) else 1


if __name__ == "__main__":
    sys.exit(main())
