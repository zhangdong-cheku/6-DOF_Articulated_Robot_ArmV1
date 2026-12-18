// ============================================================================
// 6-DOF_Articulated_Robot_ArmV1 — Universal 6th-DOF End-Effector Adapter Flange
// Bridges the 5-DOF arm wrist to Rotary_Gripper_EE or Multi-Finger Dexterous Hand
// ============================================================================

$fn = 72;

flange_od          = 64.0;
flange_thickness   = 10.0;
center_cable_bore  = 18.0;   // Pass-through for gripper/hand servo harness
arm_bolt_pcd       = 46.0;   // 6x M3 mounting bolts to Joint 5 output plate
arm_bolt_count     = 6;
ee_bolt_pcd        = 34.0;   // 4x M3 heat-set brass inserts (M3x4x5 -> 4.3 mm bore)
ee_insert_bore     = 4.3;
m3_clearance       = 3.4;
m3_cbore_d         = 6.2;
m3_cbore_depth     = 3.5;

difference() {
    cylinder(h = flange_thickness, d = flange_od);

    // Central wire harness pass-through
    translate([0, 0, -1])
        cylinder(h = flange_thickness + 2, d = center_cable_bore);

    // Joint-5 mounting counterbored holes
    for (i = [0 : arm_bolt_count - 1]) {
        a = i * 360 / arm_bolt_count;
        translate([(arm_bolt_pcd / 2) * cos(a), (arm_bolt_pcd / 2) * sin(a), -1]) {
            cylinder(h = flange_thickness + 2, d = m3_clearance);
            translate([0, 0, flange_thickness - m3_cbore_depth + 1])
                cylinder(h = m3_cbore_depth + 1, d = m3_cbore_d);
        }
    }

    // End-effector M3 heat-set insert bores (top face)
    for (i = [0 : 3]) {
        a = 45 + i * 90;
        translate([(ee_bolt_pcd / 2) * cos(a), (ee_bolt_pcd / 2) * sin(a), flange_thickness - 5.5])
            cylinder(h = 6.5, d = ee_insert_bore);
    }
}
