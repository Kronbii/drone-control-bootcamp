# 3D-printable parts

Parametric OpenSCAD sources; every dimension that depends on what you bought (beam size,
bearing, pot shaft, motor hole pattern, prop diameter) is a variable at the top of the
file or in `common.scad`. Measure your parts and edit before printing.

| file | qty per rig | purpose | print notes |
|---|---|---|---|
| `bearing_block.scad` | 2 | holds a 608 bearing on each upright | 4 walls, 40 % infill; press fit, sand if tight |
| `pot_coupler.scad` | 1 | 8 mm axle to 6 mm pot shaft, M3 set screws | print upright, 100 % infill |
| `pot_bracket.scad` | 1 | bridge over the axle's end, holds the pot coaxial with it | print on its side; set `axle_out` and `pot_bush` to your build |
| `motor_mount.scad` | 2 | A2212 on the 20 mm beam, two M3 clamp bolts, four ears for the guard's spokes | PETG, 6 walls, 60 % infill |
| `imu_mount.scad` | 1 | GY-521 centred over the pivot axis | cable tie through the saddle |
| `prop_guard_segment.scad` | 8 | quarter ring around a 10-inch prop | 4 per guard, flat on the bed (152 x 152 mm) |
| `prop_guard_spoke.scad` | 8 | holds the ring level with the prop, from the motor mount | 4 per guard, on the side, no supports; **measure `prop_z` first** |

**The guard's height.** The ring has to stand around the propeller, and how high that is
depends on your motor and prop adapter. Measure from the top of the motor mount's plate to
the middle of the prop's hub before printing the spokes. The default, `prop_z = 34` in
`common.scad`, is an assumption; the slot in the spokes takes 5 mm more or less. Only the
spokes change with it. Each guard needs 12 M3 x 16 bolts with lock-nuts.

`stl/` holds the files rendered with OpenSCAD 2026.10.05 from the default parameters (all
render as closed volumes). Re-render after changing a parameter:

```bash
tools/render_parts.sh            # needs openscad on the PATH, or OPENSCAD=/path/to/openscad
```

`assembly.scad` puts the printed parts on the rig, with plain stand-ins for the bought ones:
open it to see where each part goes. This measures the same assembly from the STL files
(ring around the prop, bolt holes in line, pot on the axle, room to swing in the cage):

```bash
python tools/check_rig_fit.py    # also renders the overlaps if it finds OpenSCAD
```

Material: PETG is preferred for the motor mounts and guards (tougher, does not shatter);
PLA is fine for the rest. About 350 g per rig in total.

These designs have been rendered but not yet printed and fitted on a real rig; the check
above is on paper, with assumed sizes for the bought parts. Check the fits on the first
print (see the [pilot plan](../../../cohort/pilot-plan.md)).
