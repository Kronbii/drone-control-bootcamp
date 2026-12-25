// pot_bracket.scad -- bridge that holds the pot body still, coaxial with the axle.
// Screw its two feet to the outside face of an upright, left and right of the axle. The
// axle, its lock-nut and pot_coupler stand inside the bridge (a bearing_block fits there
// too); the pot's bushing goes through the top plate from outside, its nut inside, the
// anti-rotation tab of the pot into the small slot. Print it on its side, as drawn.
include <common.scad>

// Measure these two on your build:
axle_out = 32;     // upright's outside face to the end of the axle
pot_bush = 7;      // length of the pot's threaded bushing

grip     = 12;     // length of axle inside the coupler (its bore is 14 mm deep)
coupler  = 26;     // length of pot_coupler
span    = 47;      // between the legs: clears a 46 mm bearing_block
width   = 24;
leg_t   = 4;
foot    = 12.5;    // the feet end 40 mm from the axle, the half-width of an upright
plate_t = 3;

// Height of the plate's inside above the upright: the bushing stays 1 mm clear of the
// coupler. Pots whose shaft ends 15 to 20 mm from the mounting face reach into the coupler.
stand = axle_out - grip + coupler + 1 + pot_bush - plate_t;

// Drawn lying on its side: x across the upright, y out of the upright, z = width.
translate([0, 0, -width / 2]) difference() {
  union() {
    translate([-span / 2 - leg_t, stand, 0]) cube([span + 2 * leg_t, plate_t, width]);
    for (m = [0, 1]) mirror([m, 0, 0]) {
      translate([span / 2, 0, 0]) cube([leg_t, stand + plate_t, width]);
      translate([span / 2, 0, 0]) cube([leg_t + foot, leg_t, width]);
    }
  }
  // the pot's bushing, on the axle's line
  translate([0, stand - 1, width / 2]) rotate([-90, 0, 0])
    cylinder(d = pot_bush_d + fit, h = plate_t + 2);
  // anti-rotation tab slot, 8 mm from the shaft centre
  translate([8 - 1.2, stand - 1, width / 2 - 1.5]) cube([2.4, plate_t + 2, 3]);
  // wood screws (4 mm) into the upright
  for (sx = [-1, 1]) translate([sx * (span / 2 + leg_t + foot / 2 + 0.5), -1, width / 2])
    rotate([-90, 0, 0]) cylinder(d = 4.5, h = leg_t + 2);
}
