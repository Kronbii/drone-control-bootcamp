// prop_guard_segment.scad -- one quarter of the ring guard around a 10-inch propeller.
// Print four per motor (eight per rig), flat on the bed. The flanges at the ends bolt the
// quarters into a ring; the hole in the middle of each quarter bolts it to a
// prop_guard_spoke, which holds the ring level with the propeller. A guard does not make a
// spinning prop safe: the mesh cage, the e-stop and the rules in safety.md do. It stops
// casual contact and keeps a loose prop blade from flying out sideways.
include <common.scad>

flange_t = 4;      // one flange; an M3 x 16 bolt goes through two
flange_w = 10;     // how far the flanges stand out from the ring
joint    = 0.15;   // left off each end, so that four quarters close without forcing

// flange at the end on the x axis: outside the ring, bolt along y (across the joint)
module flange() {
  difference() {
    translate([ring_r_in + 1, 0, 0]) cube([ring_t - 1 + flange_w, flange_t, ring_h]);
    translate([ring_r_out + 5.5, -1, ring_h / 2]) rotate([-90, 0, 0])
      cylinder(d = m3, h = flange_t + 2);
  }
}

difference() {
  union() {
    // render(): without it OpenSCAD's quick preview leaves the ring out
    render() rotate_extrude(angle = 90, $fn = 160)
      translate([ring_r_in, 0]) square([ring_t, ring_h]);
    flange();
    mirror([1, -1, 0]) flange();
  }
  // the gap at both joints
  translate([0, -1, -1]) cube([ring_r_out + flange_w + 1, 1 + joint, ring_h + 2]);
  translate([-1, 0, -1]) cube([1 + joint, ring_r_out + flange_w + 1, ring_h + 2]);
  // bolt to the spoke, radial, in the middle of the quarter
  rotate([0, 0, 45]) translate([ring_r_in - 1, 0, ring_h / 2]) rotate([0, 90, 0])
    cylinder(d = m3, h = ring_t + 2);
}
