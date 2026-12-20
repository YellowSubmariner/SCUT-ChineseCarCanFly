// V2-CN Rev6.1 Competition-Compliant Assembly (SCUT <= 250 x 200 x 200 mm! Actual: 216.0 x 161.0 x 93.9 mm!)
// Wheeltec MG310 Hall Motor (Ø25x48.5mm, Z_axle=24.0mm, belly sinks cleanly into 27x50mm FR4 windows -> 11.5mm ground clr!)
// Direct-fit Wheeltec Ø48x19mm Rubber Wheels (NO coupler needed!): |Y|=61.5..80.5 (3.55mm gap + Ø6.2x1.8mm M3 counterbore!), Track B=142.0mm, W=161.0mm!
// Bottom FR4 216x124mm, Upper FR4 134x124mm, 6x M3x35 standoffs @(54/38/-66, +-56), KCD1 10A switch @(30,-34) over 35mm clear void!
$fn = 48;
Z_BOT = 16.0; Z_TOP = 18.0; Z_UP = 53.0; Z_AXLE = 24.0;
module bottom_plate() { color([0.10,0.42,0.22]) translate([0,0,Z_BOT]) import("STL_3D打印结构件/V2CN_Bottom_Plate_FR4.stl"); }
module upper_deck()   { color([0.12,0.48,0.26]) translate([0,0,Z_UP])  import("STL_3D打印结构件/V2CN_Upper_Deck_FR4.stl"); }
module motor_bracket(sy) {
    color([0.18,0.22,0.28]) translate([0, sy*43.0, Z_TOP]) rotate([0, 0, sy > 0 ? 0 : 180])
        import("STL_3D打印结构件/Motor_Dual_Cradle_6p0mm.stl");
}
module wheel_assembly(sy) {
    // Wheeltec MG310 (48.5mm body, Ø25mm, Ø3x14mm D-shaft) + Direct-Fit Ø48x19mm Rubber Wheel (|Y|=61.5..80.5, B=142.0mm!)
    color([0.75,0.78,0.82]) translate([0, sy*(54.95 - 24.25), Z_AXLE]) rotate([90, 0, 0]) cylinder(h=48.5, d=25, center=true);
    color([0.85,0.88,0.92]) translate([0, sy*61.95, Z_AXLE]) rotate([90, 0, 0]) cylinder(h=14.0, d=3.0, center=true);
    color([0.15,0.16,0.18]) translate([0, sy*71.0,  Z_AXLE]) rotate([90, 0, 0]) cylinder(h=19.0, d=48.0, center=true);
    color([0.22,0.48,0.86]) translate([0, sy*71.0,  Z_AXLE]) rotate([90, 0, 0]) cylinder(h=19.4, d=28.0, center=true);
}
module casters() {
    // Rear CY-12A (-76, +-17.5) + 1.0mm washer = 16.0mm ground touch; Front CY-12A (50, +-17.5) bare = 15.0mm (1.0mm anti-dive gap!)
    color([0.80,0.82,0.86]) translate([-76, 0, 8.0]) cylinder(h=16, d=24, center=true);
    color([0.80,0.82,0.86]) translate([ 50, 0, 8.5]) cylinder(h=15, d=24, center=true);
}
module battery_pack() {
    // Wheeltec E326S 12V 2550mAh 3C Battery (60x93x24mm) inside Rev6.1 2-layer M4-relief cradle (64x96.6 cavity, top Z=47.0 -> +6.0mm headroom!)
    color([0.18,0.22,0.28]) translate([-57.5, 0, Z_TOP]) import("STL_3D打印结构件/Battery_Cradle_3S_CN.stl");
    color([0.12,0.16,0.22]) translate([-57.5, 0, Z_TOP+5.0+12.0]) cube([60.0, 93.0, 24.0], center=true);
}
module front_sensors() {
    // Ganwei V3 on 3.0mm bridges + M3x5 standoffs (PCB bottom Z=26.0mm -> optical probes Z=19.5mm) + 3x VL53L1X +3.5deg mount!
    color([0.12,0.32,0.62]) translate([82.0, 0, Z_TOP+8.8]) cube([37.0, 90.3, 1.6], center=true);
    color([0.18,0.22,0.28]) translate([108.0, 0, Z_TOP]) import("STL_3D打印结构件/ToF_Triple_Mount_3p5deg_CN.stl");
}
module upper_electronics() {
    // Blue Pill + Dual AT8236 + KCD1 10A/15A switch @(30,-34) + MG90S servo @(42,0) + US-100 Pan Bracket (top Z=93.9mm!)
    color([0.12,0.28,0.58]) translate([-9.0, 0, Z_UP+5.6]) cube([53.3, 22.8, 8.0], center=true);
    color([0.55,0.14,0.22]) translate([-13.0, -34.0, Z_UP+6.6]) cube([34.0, 26.0, 10.0], center=true);
    color([0.12,0.12,0.14]) translate([30.0, -34.0, Z_UP-9.5]) cube([19.0, 12.8, 19.0], center=true);
    color([0.85,0.15,0.15]) translate([30.0, -34.0, Z_UP+3.5]) cube([17.0, 10.8, 5.0], center=true);
    color([0.15,0.45,0.72]) translate([42.0, 0, Z_UP-3.0]) cube([12.2, 22.6, 26.0], center=true);
    color([0.18,0.22,0.28]) translate([45.0, 0, Z_UP+14.0]) import("STL_3D打印结构件/US100_MG90S_Pan_Bracket.stl");
}
module standoffs() {
    for (sx = [54, 38, -66]) for (sy = [-56, 56])
        color([0.85,0.70,0.22]) translate([sx, sy, Z_TOP]) cylinder(h=35.0, d=6.4, $fn=6);
}
bottom_plate(); upper_deck(); standoffs(); motor_bracket(1); motor_bracket(-1);
wheel_assembly(1); wheel_assembly(-1); casters(); battery_pack(); front_sensors(); upper_electronics();
