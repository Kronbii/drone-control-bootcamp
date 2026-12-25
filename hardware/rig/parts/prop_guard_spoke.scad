// prop_guard_spoke.scad -- L-shaped arm that holds the ring guard level with the propeller.
// Print four per motor (eight per rig), on the side as drawn: no supports, and the layers
// run along the arm. The foot bolts to an ear of motor_mount, the arm passes under the
// propeller, and the post bolts to the middle of a prop_guard_segment. The slot in the post
// sets the ring's height: put the middle of the ring level with the middle of the prop.
include <common.scad>

// Drawn lying down: x = distance from the motor axis, y = height above the mount's plate.
spoke_w  = 10;     // width of the foot and the post
arm_w    = 4;      // width of the arm under the propeller (narrow: less air blocked)
foot_in  = 20;     // the foot starts here, clear of a 28 mm motor
foot_out = guard_bolt_r + 6;
foot_h   = 10;
seat     = 5;      // the bolt's head sits this high, below the top of the foot
arm_h    = 7;      // arm height at the ring end
post_t   = 5;
post_h   = prop_z + prop_z_play + 6;
under    = prop_z - prop_z_play - ring_h / 2 - 1;   // stay below the ring's lowest position

difference() {
  union() {
    translate([foot_in, 0, 0]) cube([foot_out - foot_in, foot_h, spoke_w]);
    translate([ring_r_out, 0, 0]) cube([post_t, post_h, spoke_w]);
    linear_extrude(arm_w)
      polygon([[foot_out - 1, 0], [ring_r_out + 1, 0], [ring_r_out + 1, under],
               [ring_r_out, under], [ring_r_out - (under - arm_h), arm_h],
               [foot_out - 1, foot_h]]);
  }
  // bolt to the motor mount, with a pocket for its head
  translate([guard_bolt_r, 0, spoke_w / 2]) rotate([-90, 0, 0]) {
    translate([0, 0, -1]) cylinder(d = m3, h = foot_h + 2);
    translate([0, 0, seat]) cylinder(d = 6.4, h = foot_h);
  }
  // slot for the bolt to the ring
  hull() for (y = [-1, 1] * prop_z_play)
    translate([ring_r_out - 1, prop_z + y, spoke_w / 2]) rotate([0, 90, 0])
      cylinder(d = m3, h = post_t + 2);
}
