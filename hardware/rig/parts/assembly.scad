// assembly.scad -- the printed parts on the rig of build.md, to look at and to check.
// Not a part to print. The printed parts are the files in stl/; the bought parts (beam,
// motor, propeller, pot ...) are plain stand-ins with assumed sizes. Origin: the axle, in
// the middle of the beam; x along the beam, y along the axle, z up.
// tools/check_rig_fit.py measures the same assembly.
include <common.scad>

tilt   = 0;       // beam angle, degrees (the stops are at about 30)
blocks = true;    // bearing_block prints on the uprights (false: bearings in the plywood)
clash  = "";      // "guard", "mount", "swing" or "pot": show only the overlap of that pair

arm        = 250;                    // pivot to motor axis
plate_z    = beam_w / 2 + 3 + 5;     // mount's plate, top: the beam sits 3 mm under it
upright_in = 30;                     // axle centre to an upright's inside face
upright_t  = 18;
face       = upright_in + upright_t; // upright's outside face
axle_out   = 32;                     // as in pot_bracket.scad, and so is the coupler's grip
grip       = 12;
blade      = 5;                      // half the height the turning blades take

module at_motors() for (m = [0, 180]) rotate([0, 0, m]) translate([arm, 0, plate_z]) children();

module mounts() at_motors() translate([0, 0, -5]) rotate([0, 0, 90]) import("stl/motor_mount.stl");
module spokes() at_motors() for (a = [45:90:315]) rotate([0, 0, a])
  translate([0, 5, 0]) rotate([90, 0, 0]) import("stl/prop_guard_spoke.stl");
module rings() at_motors() for (a = [0:90:270]) rotate([0, 0, a])
  translate([0, 0, prop_z - ring_h / 2]) import("stl/prop_guard_segment.stl");
module motors() at_motors() {
  cylinder(d = 28, h = 27);
  cylinder(d = 6, h = prop_z + 12);
}
module props() at_motors() translate([0, 0, prop_z - blade]) cylinder(d = prop_d, h = 2 * blade);
module beam() cube([600, beam_w, beam_w], center = true);

module uprights() for (s = [0, 180]) rotate([0, 0, s]) {
  translate([-40, upright_in, -280]) cube([80, upright_t, 320]);
  if (blocks) translate([0, face, 0]) rotate([-90, 0, 0]) import("stl/bearing_block.stl");
}
module axle() {
  far = 150 - 2 * face - axle_out;   // what is left of the 150 mm rod on the other side
  translate([0, -face - far, 0]) rotate([-90, 0, 0]) cylinder(d = axle_d, h = 150);
  // lock-nuts and washers
  for (s = [0, 180]) rotate([0, 0, s]) translate([0, face + (blocks ? 10 : 0), 0])
    rotate([-90, 0, 0]) cylinder(d = 15, h = 9.6, $fn = 6);
}
module coupler() translate([0, face + axle_out - grip, 0]) rotate([-90, 0, 0])
  import("stl/pot_coupler.stl");
// 0.01 mm off the plywood, so that touching does not count as overlapping
module bracket() translate([0, face + 0.01, 0]) import("stl/pot_bracket.stl");
module pot() translate([0, face + 54, 0]) rotate([90, 0, 0]) {
  cylinder(d = 6, h = 15);                                    // shaft
  cylinder(d = pot_bush_d, h = 7);                            // bushing
  translate([0, 0, 3]) cylinder(d = 11.5, h = 2, $fn = 6);    // nut
  translate([0, 0, -10]) cylinder(d = 17, h = 10);            // body
}

module moving() rotate([0, -tilt, 0]) children();

if (clash == "guard") intersection() { union() { spokes(); rings(); } union() { props(); motors(); } }
else if (clash == "mount") intersection() { union() { spokes(); mounts(); } union() { beam(); rings(); } }
else if (clash == "swing") intersection() {
  moving() { mounts(); spokes(); rings(); props(); }
  union() { uprights(); bracket(); pot(); }
}
else if (clash == "pot") {
  intersection() { union() { bracket(); pot(); } union() { uprights(); axle(); coupler(); } }
  intersection() { coupler(); union() { uprights(); axle(); } }
}
else {
  moving() {
    color("silver") beam();
    color("olive") mounts();
    color("darkseagreen") spokes();
    color("seagreen") rings();
    color("dimgray") motors();
    color("black", 0.25) props();
    color("gray") axle();
    color("steelblue") coupler();
  }
  color("burlywood") uprights();
  color("orange") bracket();
  color("dimgray") pot();
}
