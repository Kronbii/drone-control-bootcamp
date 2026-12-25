# Building the rig

About 3 hours per rig for two people with basic tools (drill, saw, files, screwdriver,
soldering iron). Plan a **build evening before session 3** (volunteers, the instructor
team or the cohort itself, see the [cohort plan](../../cohort/plan.md)): session 3 is for
wiring checks, thrust measurements and the first closed loop, not for carpentry.

Tools: drill with 4, 6.5, 8.5 mm bits (and a 22 mm Forstner bit if you do not print the
bearing blocks), hacksaw, file, square, tape measure, screwdrivers, 13 mm spanners (M8),
soldering iron, multimeter, G-clamps.

## 1. Base and uprights

1. Cut the base (400 x 250 mm) and two uprights (320 x 80 mm) from 18 mm plywood.
2. Mark the axle centre on each upright, 280 mm above the base surface and centred across
   the width. Either drill a 22 mm hole 7 mm deep for the 608 bearing (press fit) and an
   8.5 mm through hole, or print two `bearing_block`s and screw them to the outside faces,
   centred on the mark, bearing outwards.
3. Screw the uprights to the base 60 mm apart (inside faces), square to the base, with the
   holes aligned: push the threaded rod through both before tightening the screws.

## 2. Beam and axle

1. Cut the aluminium tube to 600 mm; deburr. Mark the exact centre and the motor positions
   at 250 mm either side.
2. Drill an 8.5 mm hole through the centre (both walls), square to the tube.
3. Thread an M8 nut and washer onto the rod, slide on the beam, add washer and nut, and
   tighten so the beam is clamped and turns with the rod. Pass the rod through both
   bearings; lock-nuts on the outside faces leave 0.5 mm end play. Leave 32 mm of rod
   standing out of the upright that gets the pot (22 mm on the other side).
4. The beam must swing freely: with no motors it should rock for many seconds.

## 3. Motors, guards and the CG adjusters

1. Fit the motors with `motor_mount`s (or a wooden block and two hose clamps), axes
   vertical, 250 mm from the pivot. Run the motor wires along the beam to the centre
   with cable ties, leaving slack at the pivot.
2. Fit props later (lab 3, part B) -- not now.
3. Build a guard around each motor, with 12 M3 x 16 bolts and lock-nuts:
   - Bolt a `prop_guard_spoke` to each of the motor mount's four ears: the head in the
     pocket of the foot, the nut under the ear.
   - Bolt four `prop_guard_segment`s into a ring, flange to flange.
   - Bolt the ring to the inside of the spokes' posts, nuts and washers outside, on the
     slots. The middle of the ring must be level with the middle of the prop's hub. The
     spokes are made for a hub 34 mm above the mount's plate and take 29 to 39 mm; hold a
     prop on the adapter to measure, then take it off again. For any other height, change
     `prop_z` in `parts/common.scad` and re-render the spokes.
   - When the props go on (lab 3), with the supply unplugged, turn each one by hand: the
     blades must run inside the ring all the way round, about 12 mm from it, and well
     above the spokes (about 19 mm).
4. Drill two 6.5 mm holes in the bottom face of the beam, 30 mm either side of the axle,
   and hang an M6 x 60 mm bolt (head inside the tube, held with a nut) in each. Nuts on
   the bolts lower the centre of gravity. Start with four nuts on each.
5. Check the balance: with the beam level, it should return to level slowly when released.
   If it falls to one side, add nuts until it does not (or move a motor mount 1-2 mm).
   The motors and guards sit above the pivot. By estimate (nothing has been weighed) that
   puts the centre of gravity about 2 cm above it, more than these nuts can correct: expect
   to need about 150 g more, hung 10 cm below the axle, or 220 g at 7 cm.

## 4. Sensors

1. Slide `pot_coupler` 12 mm onto the end of the rod. Fix the pot in the top plate of
   `pot_bracket` (or a bent strip): body outside, nut inside, tab in the small slot. Set the
   bracket over the rod's end, guide the pot's shaft into the coupler, and screw the
   two feet to the outside face of the upright, left and right of the rod, so that the pot
   is coaxial with it. Tighten the coupler's set screws through the open sides. Turn the
   beam by hand: the pot must turn smoothly, without forcing the shaft sideways. If your rod
   stands out by other than 32 mm, or the pot's bushing is not 7 mm long, change `axle_out`
   or `pot_bush` in `pot_bracket.scad` and re-render it.
2. Mount the GY-521 with `imu_mount` on top of the beam **centred over the axle**, x axis
   (silk-screen arrow) along the beam towards motor 1.
3. Wire both to the Arduino (wiring.md). Run `s04_imu_check` with the motors unpowered and
   tilt the beam by hand: `pot`, `acc` and `comp` must agree in sign and roughly in value.
   If `acc` has the wrong sign, the board is rotated: fix the mounting, or change
   `BEAM_GYRO_SIGN` and the axes in `beam_imu.h`.

## 5. Stops, cage, power

1. Glue or screw rubber stops on the base under each end of the beam so it stops at
   about 30° (the tip of the beam about 150 mm lower than level).
2. Build the cage: a 900 x 450 x 600 mm (long x wide x high) timber frame of 25 x 25 mm
   strips (it must clear the guards with the beam at 30°), welded mesh
   stapled on all sides and the top. It drops over the clamped rig and stands on the
   bench; cut notches in its bottom rails for the G-clamps and the cables.
3. Mount the supply, fuse and e-stop on a separate board **outside** the cage. Wire the
   power chain (wiring.md). Leave the ESC red BEC wires disconnected and taped.

## 6. Commissioning (props off)

Follow lab 3, part A: ESC start-up beeps, arming test, each motor at 1150 µs, direction
check (motor 1 and 2 must spin so that their props, once fitted, push up), disarm tests
(switch off, pot unplugged, `x`). Then -- and only then -- fit props and guards.

Record the measured mass, the free-swing period and the thrust curve in the rig's log
sheet; notebook 3 turns them into the model parameters.
