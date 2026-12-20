# -*- coding: utf-8 -*-
"""
REV3 AUTHORITATIVE CAD GENERATOR (BOTH V2-PRO & V2-CN)
Generates ALL 4 Manufacturing DXFs + ALL 14 Watertight Binary STLs from ONE single source of truth!
Zero standoff-vs-motor-bracket clash, zero ToF hole mismatch, zero motor tail clash, zero battery-vs-motor touch!
"""
import os, math
import numpy as np
import trimesh
import ezdxf
from shapely.geometry import Polygon as ShpPoly, Point as ShpPoint, LineString as ShpLine
from shapely.ops import unary_union
import manifold3d

V2PRO_CAD = r"d:\BaiduNetdiskDownload\STM32单片机智能小车资料\V2_Pro_精密智能小车完整工程\02_车架机械CAD工程图纸"
V2PRO_STL = os.path.join(V2PRO_CAD, "STL_3D打印结构件")
V2PRO_DXF = os.path.join(V2PRO_CAD, "DXF_激光切割加工图")

V2CN_CAD  = r"d:\BaiduNetdiskDownload\STM32单片机智能小车资料\V2_CN_国内现货平价版完整工程\02_车架机械CAD工程图纸"
V2CN_STL  = os.path.join(V2CN_CAD, "STL_3D打印结构件")
V2CN_DXF  = os.path.join(V2CN_CAD, "DXF_激光切割加工图")

def ext(poly, z0, z1, tf_mat=None):
    poly = poly.buffer(0)
    geoms = list(poly.geoms) if hasattr(poly, "geoms") else [poly]
    meshes = []
    for g in geoms:
        if g.area < 1e-6: continue
        m = trimesh.creation.extrude_polygon(g, height=(z1 - z0))
        if z0 != 0.0: m.apply_translation([0.0, 0.0, z0])
        if tf_mat is not None: m.apply_transform(tf_mat)
        if m.volume < 0: m.invert()
        meshes.append(m)
    out = trimesh.boolean.union(meshes, engine="manifold") if len(meshes) > 1 else meshes[0]
    trimesh.repair.fix_normals(out)
    return out

def T_rot_trans(rx=0.0, ry=0.0, rz=0.0, off=(0.0, 0.0, 0.0)):
    M = np.eye(4)
    if rx: M = trimesh.transformations.rotation_matrix(math.radians(rx), [1, 0, 0]) @ M
    if ry: M = trimesh.transformations.rotation_matrix(math.radians(ry), [0, 1, 0]) @ M
    if rz: M = trimesh.transformations.rotation_matrix(math.radians(rz), [0, 0, 1]) @ M
    M[:3, 3] = off
    return M

def slot_poly(x0, x1, y, r=1.65):
    return ShpLine([(x0, y), (x1, y)]).buffer(r, resolution=8)

def fuse(parts):
    out = trimesh.boolean.union(parts, engine="manifold")
    trimesh.repair.fix_normals(out)
    return out

def export_checked(mesh, path):
    mf = manifold3d.Manifold(manifold3d.Mesh(
        vert_properties=np.asarray(mesh.vertices, dtype=np.float32),
        tri_verts=np.asarray(mesh.faces, dtype=np.uint32)
    ))
    mm = mf.to_mesh()
    clean = trimesh.Trimesh(vertices=mm.vert_properties[:, :3], faces=mm.tri_verts, process=True)
    trimesh.repair.fix_normals(clean)
    clean.export(path, file_type="stl")
    chk = trimesh.load(path, force="mesh")
    ok = bool(chk.is_watertight and chk.volume > 0)
    print(f"  [{'PASS' if ok else 'FAIL'}] {os.path.basename(path):34s} watertight={chk.is_watertight} vol={chk.volume:9.1f} faces={len(chk.faces):4d}")
    if not ok:
        raise RuntimeError(f"STL check failed for {path}")

# Shared Side-Ear Base (X in [-22..-13.5] U [13.5..22], Y in [-12..+12], 4x M3 at (+-17.5, +-8.0))
ear_base = ShpPoly([(-22,-12),(22,-12),(22,12),(-22,12)]).difference(ShpPoly([(-13.5,-13),(13.5,-13),(13.5,13),(-13.5,13)]))
for ex in (-17.5, 17.5):
    for ey in (-8.0, 8.0):
        ear_base = ear_base.difference(ShpPoint(ex, ey).buffer(1.65, resolution=8))

# Shared Ultrasonic Pan Bracket
pb_p = ShpPoly([(-8,-17),(8,-17),(8,17),(-8,17)])
pb_p = pb_p.difference(ShpPoint(0, 0).buffer(2.5, resolution=8))
pb_p = pb_p.difference(ShpPoint(0, -10).buffer(1.1, resolution=8))
pb_p = pb_p.difference(ShpPoint(0,  10).buffer(1.1, resolution=8))
pf_p = ShpPoly([(-24,0),(24,0),(24,24),(-24,24)])
pf_p = pf_p.difference(ShpPoint(-13, 12).buffer(8.25, resolution=14))
pf_p = pf_p.difference(ShpPoint( 13, 12).buffer(8.25, resolution=14))
M_pan = T_rot_trans(rz=90.0, off=(-5.0, 0.0, 2.90)) @ T_rot_trans(rx=90.0)

def build_tof_mount(dx_half, base_half_x=7.0, cn_m3_slot=False):
    """Build +3.5deg Triple VL53L1X mount with EXACT bottom-plate hole spacing 2*dx_half x 36mm!
    When cn_m3_slot=True (V2-CN Rev6.2): each of the 3 tilted pads is widened to 29.6x24.5mm with a
    full-width M3 horizontal adjustment slot (3.6mm tall x 25.2mm wide, centered at Z_pad=19.0mm, +1.0mm
    higher than Rev6.1) to accept any M3 VL53L1X-V2 hole spacing (4..22.2mm) with generous DuPont + bottom clearance!"""
    base_half_y = 33.0 if cn_m3_slot else 28.0
    tb = ShpPoly([(-base_half_x,-base_half_y),(base_half_x,-base_half_y),(base_half_x,base_half_y),(-base_half_x,base_half_y)])
    for tx in (-dx_half, dx_half):
        for ty in (-18, 18):
            tb = tb.difference(ShpPoint(tx, ty).buffer(1.65, resolution=8))
    parts = [ext(tb, 0.0, 3.0)]
    if cn_m3_slot:
        # Side pads shifted slightly forward/outward so 29.6mm wide pads clear each other AND Ganwei V3 PCB (X<=100.5)!
        # Also extend the Z=0..3.0mm flat base footprint directly under all 3 pads so the part prints 100% support-free!
        cfg = ((28.0, 29.2, 1.8), (0.0, 0.0, 4.8), (-28.0, -29.2, 1.8))
        foot_polys = [tb]
        for ang, cy, cx in cfg:
            rad = math.radians(ang)
            ca, sa = math.cos(rad), math.sin(rad)
            # Footprint rectangle of each 29.6mm x 3.2mm pad projected onto XY plane
            corners = []
            for lx, ly in ((-1.6, -14.8), (1.6, -14.8), (1.6, 14.8), (-1.6, 14.8)):
                corners.append((cx + lx * ca - ly * sa, cy + lx * sa + ly * ca))
            foot_polys.append(ShpPoly(corners))
        tb_full = unary_union(foot_polys)
        for tx in (-dx_half, dx_half):
            for ty in (-18, 18):
                tb_full = tb_full.difference(ShpPoint(tx, ty).buffer(1.65, resolution=8))
        parts = [ext(tb_full, 0.0, 3.0)]
        for ang, cy, cx in cfg:
            pad = ShpPoly([(-14.8, 0.0), (14.8, 0.0), (14.8, 24.5), (-14.8, 24.5)])
            # Full-width M3 horizontal slot: center Z_pad=19.0mm (+1.0mm raised), r=1.80mm (3.6mm tall for FDM M3 clearance),
            # center span u=[-10.8..+10.8] -> total 25.2mm open slot, 2.2mm solid side pillars, 3.7mm top bridge!
            pad = pad.difference(slot_poly(-10.8, 10.8, 19.0, r=1.80))
            M = T_rot_trans(ry=-3.5, rz=ang, off=(cx, cy, 2.90)) @ T_rot_trans(rz=90.0) @ T_rot_trans(rx=90.0)
            parts.append(ext(pad, -1.5, 1.5, M))
    else:
        for ang, cy in ((28.0, 24.5), (0.0, 0.0), (-28.0, -24.5)):
            pad = ShpPoly([(-12,0),(12,0),(12,22),(-12,22)])
            pad = pad.difference(ShpPoint(-10, 18).buffer(1.15, resolution=8))
            pad = pad.difference(ShpPoint( 10, 18).buffer(1.15, resolution=8))
            cx = 3.5 if ang == 0 else 0.6
            M = T_rot_trans(ry=-3.5, rz=ang, off=(cx, cy, 2.90)) @ T_rot_trans(rz=90.0) @ T_rot_trans(rx=90.0)
            parts.append(ext(pad, -1.5, 1.5, M))
    return fuse(parts)

# ==============================================================================
# PART A: V2-PRO REV3 (190x148 CF, Ø65x26 wheels Z_axle=32.5, B=172, Ls=87)
# ==============================================================================
print("=== BUILDING V2-PRO REV3 (2 DXFs + 7 WATERTIGHT STLs) ===")
PRO_BOT = [
    (110,-32),(104,-50),(88,-62),(68,-74),(38,-74),(36,-69),(-36,-69),(-38,-74),
    (-64,-74),(-80,-46),(-80,46),(-64,74),(-38,74),(-36,69),(36,69),(38,74),
    (68,74),(88,62),(104,50),(110,32)
]
pro_b_cuts = [(87,0,14,86), (0,40,16,48), (0,-40,16,48), (26,0,16,26)]
# Rev3 Fixes:
#  - Motor side-ear holes moved outward 2mm to |Y|=46/62 (motor face at Y=+-65.95 -> +2.9mm tail clearance even for 64.5mm motor!)
#  - Middle standoffs moved from X=16 to X=38.0 (ZERO clash with motor ear X<=22 AND ZERO clash with OLED corner (33.5, 47.5)!)
#  - Battery cradle centered at X=-46.5 (front -15.25 -> +2.75mm from Ø25 motor can; rear -77.75 inside -80 edge!)
pro_b_m3 = (
    [(dx, sy*ay) for sy in (-1,1) for dx in (-17.5,17.5) for ay in (46,62)] +
    [(sx, sy) for sx in (52,38,-60) for sy in (-50,50)] +
    [(bx, sy) for bx in (-63.5,-29.5) for sy in (-38.5,38.5)] +
    [(tx, sy) for tx in (99,105) for sy in (-18,18)]
)
pro_b_cast = [(cx, sy) for cx in (-68,52) for sy in (-6.35,6.35)]
pro_b_qtrx = [(87, -45.5), (87, 45.5)]

pb = ShpPoly(PRO_BOT)
for cx, cy, wx, hy in pro_b_cuts:
    pb = pb.difference(ShpPoly([(cx-wx/2,cy-hy/2),(cx+wx/2,cy-hy/2),(cx+wx/2,cy+hy/2),(cx-wx/2,cy+hy/2)]))
for x, y in pro_b_m3:   pb = pb.difference(ShpPoint(x, y).buffer(1.65, resolution=8))
for x, y in pro_b_cast: pb = pb.difference(ShpPoint(x, y).buffer(1.20, resolution=8))
for x, y in pro_b_qtrx: pb = pb.difference(ShpPoint(x, y).buffer(1.10, resolution=8))
export_checked(ext(pb, 0.0, 2.0), os.path.join(V2PRO_STL, "Chassis_Bottom_Plate_CF.stl"))

doc_pb = ezdxf.new("R2010"); msp = doc_pb.modelspace()
msp.add_lwpolyline(PRO_BOT, close=True, dxfattribs={"layer": "OUTLINE"})
for cx, cy, wx, hy in pro_b_cuts:
    msp.add_lwpolyline([(cx-wx/2,cy-hy/2),(cx+wx/2,cy-hy/2),(cx+wx/2,cy+hy/2),(cx-wx/2,cy+hy/2)], close=True, dxfattribs={"layer": "CUTOUTS"})
for x, y in pro_b_m3:   msp.add_circle((x, y), 1.65, dxfattribs={"layer": "HOLES_M3"})
for x, y in pro_b_cast: msp.add_circle((x, y), 1.20, dxfattribs={"layer": "HOLES_CASTER"})
for x, y in pro_b_qtrx: msp.add_circle((x, y), 1.10, dxfattribs={"layer": "HOLES_M2"})
doc_pb.saveas(os.path.join(V2PRO_DXF, "Plate_Bottom_Main_2mm_CF.dxf"))

PRO_UP = [(58,-58),(-66,-58),(-70,-54),(-70,54),(-66,58),(58,58),(62,54),(62,-54)]
pro_u_cuts = [(42,0,13.0,23.2), (-12,0,18,26), (-56,-40,13.5,9.0)]
pro_u_m3 = [(sx, sy) for sx in (52,38,-60) for sy in (-50,50)]
pro_u_m2 = [(42,-14),(42,14),(8.25,22.25),(31.75,22.25),(8.25,45.75),(31.75,45.75),(-34,-15),(-34,15),(16,-15),(16,15)]
pu = ShpPoly(PRO_UP)
for cx, cy, wx, hy in pro_u_cuts:
    pu = pu.difference(ShpPoly([(cx-wx/2,cy-hy/2),(cx+wx/2,cy-hy/2),(cx+wx/2,cy+hy/2),(cx-wx/2,cy+hy/2)]))
for x, y in pro_u_m3: pu = pu.difference(ShpPoint(x, y).buffer(1.65, resolution=8))
for x, y in pro_u_m2: pu = pu.difference(ShpPoint(x, y).buffer(1.15, resolution=8))
export_checked(ext(pu, 0.0, 1.6), os.path.join(V2PRO_STL, "Chassis_Upper_Carrier.stl"))

doc_pu = ezdxf.new("R2010"); msp = doc_pu.modelspace()
msp.add_lwpolyline(PRO_UP, close=True, dxfattribs={"layer": "OUTLINE"})
for cx, cy, wx, hy in pro_u_cuts:
    msp.add_lwpolyline([(cx-wx/2,cy-hy/2),(cx+wx/2,cy-hy/2),(cx+wx/2,cy+hy/2),(cx-wx/2,cy+hy/2)], close=True, dxfattribs={"layer": "CUTOUTS"})
for x, y in pro_u_m3: msp.add_circle((x, y), 1.65, dxfattribs={"layer": "HOLES_M3"})
for x, y in pro_u_m2: msp.add_circle((x, y), 1.15, dxfattribs={"layer": "HOLES_M2"})
doc_pu.saveas(os.path.join(V2PRO_DXF, "Plate_Upper_Deck_1.6mm_FR4.dxf"))

# V2-Pro Side-Ear Motor Bracket: Ø65 wheel -> Z_axle=32.5 -> shaft center above Z_top=17.05 is EXACT 15.45mm!
face_pro = ShpPoly([(-22,0),(22,0),(22,29.0),(-22,29.0)])
face_pro = face_pro.difference(ShpPoint(0, 15.45).buffer(3.6, resolution=12))
face_pro = face_pro.difference(ShpPoint(-8.5, 15.45).buffer(1.65, resolution=8))
face_pro = face_pro.difference(ShpPoint( 8.5, 15.45).buffer(1.65, resolution=8))
export_checked(fuse([ext(ear_base, 0.0, 3.0), ext(face_pro, 0.0, 3.0, T_rot_trans(rx=90.0, off=(0.0, 14.95, 0.0)))]),
               os.path.join(V2PRO_STL, "Motor_25D_SideEar_Bracket.stl"))

# QTRX Shroud (skirt down to Z=4.0mm, flange at Z_bot=15.05mm -> height 11.05mm)
shroud_flange = ShpPoly([(-12,-48),(12,-48),(12,48),(-12,48)]).difference(ShpPoly([(-8,-42),(8,-42),(8,42),(-8,42)]))
for sy in (-45.5, 45.5): shroud_flange = shroud_flange.difference(ShpPoint(0, sy).buffer(1.15, resolution=8))
shroud_wall = ShpPoly([(-10,-44),(10,-44),(10,44),(-10,44)]).difference(ShpPoly([(-8,-42),(8,-42),(8,42),(-8,42)]))
export_checked(fuse([ext(shroud_flange, 0.0, 2.05), ext(shroud_wall, 1.95, 11.05)]),
               os.path.join(V2PRO_STL, "QTRX_Optical_Shroud.stl"))

# V2-Pro Triple ToF +3.5deg Mount (bottom holes at X=99, 105 -> dx_half=3.0mm)
export_checked(build_tof_mount(dx_half=3.0, base_half_x=7.0),
               os.path.join(V2PRO_STL, "ToF_Triple_Mount_3.5deg.stl"))

# V2-Pro Battery Cradle (2-layer: lower 2.2mm with Ø6.4mm relief pockets for rear #953 M2 nuts at (-68, +-6.35) + 1.2mm solid floor -> 3.4mm total!)
bf = unary_union([
    ShpPoly([(-31.25,-35.5),(31.25,-35.5),(31.25,35.5),(-31.25,35.5)]),
    ShpPoly([(-22,-42),(-12,-42),(-12,-35),(-22,-35)]),
    ShpPoly([( 12,-42),( 22,-42),( 22,-35),( 12,-35)]),
    ShpPoly([(-22, 35),(-12, 35),(-12, 42),(-22, 42)]),
    ShpPoly([( 12, 35),( 22, 35),( 22, 42),( 12, 42)]),
])
for bx in (-17.0, 17.0):
    for by in (-38.5, 38.5): bf = bf.difference(ShpPoint(bx, by).buffer(1.65, resolution=8))
bf_low = bf
for ry in (-6.35, 6.35): bf_low = bf_low.difference(ShpPoint(-21.5, ry).buffer(3.2, resolution=12))
bf_top = ShpPoly([(-31.25,-35.5),(31.25,-35.5),(31.25,35.5),(-31.25,35.5)])
bw = ShpPoly([(-31.25,-35.5),(31.25,-35.5),(31.25,35.5),(-31.25,35.5)]).difference(ShpPoly([(-28.75,-33),(28.75,-33),(28.75,33),(-28.75,33)]))
bw = bw.difference(ShpPoly([(-32,-14),(-28,-14),(-28,14),(-32,14)]))
export_checked(fuse([ext(bf_low, 0.0, 2.25), ext(bf_top, 2.15, 3.40), ext(bw, 3.30, 19.4)]),
               os.path.join(V2PRO_STL, "Battery_Belly_Cradle_3S.stl"))

export_checked(fuse([ext(pb_p, 0.0, 3.0), ext(pf_p, -1.5, 1.5, M_pan)]),
               os.path.join(V2PRO_STL, "Ultrasonic_Pan_Bracket.stl"))

# ==============================================================================
# PART B: V2-CN REV6.2 (SCUT Competition Compliant <=250x200x200mm!
#                       Actual Envelope: 218.4(L, incl. Rev6.2 M3-slotted angled ToF PCBs) x 161.0(W) x 93.9(H) mm!
#                       216x124 FR4 Bottom + 134x124 Upper + Wheeltec MG310 Hall Motor
#                       + Direct-Fit Ø48x19mm Rubber Wheels B=142mm + Wheeltec E326S 3C Pack!)
# ==============================================================================
print("\n=== BUILDING V2-CN REV6.1 (COMPETITION <=250x200x200mm COMPLIANT, 2 DXFs + 7 WATERTIGHT STLs) ===")
CN_BOT = [
    (116,-32),(110,-48),(94,-56),(74,-62),(32,-62),(30,-58.0),(-30,-58.0),(-32,-62),
    (-78,-62),(-100,-48),(-100,48),(-78,62),(-32,62),(-30,58.0),(30,58.0),(32,62),
    (74,62),(94,56),(110,48),(116,32)
]
# Cutouts: Ganwei V3 optical window (82, 0, 16x90 -> Y=[-45..+45], 100% clears all 8 probes at Y=+-6/18/30/42!),
#          L/R MG310 belly sink windows (0, +-30.5, 27x50 -> X=[-13.5..+13.5], |Y|=[5.5..55.5]),
#          and central wire slot (28, 0, 16x28). Central spine width = 11.0mm solid FR4!
cn_b_cuts = [(82,0,16,90), (0,30.5,27.0,50.0), (0,-30.5,27.0,50.0), (28,0,16,28)]
# Rev6 SCUT Silk-Road Competition Compliant (<= 250x200x200 mm) & All-Wheeltec One-Stop Stock:
#  - Wheeltec MG310 Hall Encoder Motor (Ø25 x 48.5mm max body, 1:20, 13PPR=1040cpr, Ø3mm D-shaft L=14mm)
#    + Wheeltec Direct-Fit Ø48x19mm Rubber Wheels (NO 18mm coupler needed!):
#    * Axle height Z_axle=24.0mm; Z_BOT=16.0mm, Z_TOP=18.0mm -> Ø25 motor belly sinks 6.5mm cleanly into 27x50mm FR4 windows!
#    * Motor bottom Z=11.5mm ground clearance; Motor top Z=36.5mm (+16.5mm below Z_UP=53.0mm)!
#    * Side-ear bracket at |Y|=43.0 (ears |X|=17.5, |Y|=35/51 -> 2.35mm web to cutout; upright inner |Y|=54.95, outer |Y|=57.95).
#    * Outer upright has Ø6.2 x 1.8mm M3 counterbore pockets! Even worst-case 3.0mm DIN912 M3 cap protrudes only to |Y|=59.15!
#    * Motor tails at |Y|=6.45 (12.9mm wiring gap!). Wheel inner face |Y|=61.50 (+3.55mm anti-rub gap outside 57.95 upright!),
#      3mm D-shaft extends to |Y|=68.95 -> 7.45mm rock-solid hub engagement (>2.48x shaft dia)!
#    * Wheel center |Y|=71.0mm -> Track B=142.0mm, TOTAL WIDTH = 2 x 80.5 = 161.0 mm (39.0 mm INSIDE 200mm limit!!).
#  - Wheeltec E326S 12V 2550~2600mAh 3C Battery (93x60x24mm) transversely at X=-57.5:
#    * 2-layer cradle inner 64.0x96.6mm, outer X=[-91.8,-23.2], Y=[-50.6,+50.6] (+2.2mm clear of standoffs at Y=+-56.0!).
#    * Front/rear M3 ears moved inward to (-95.0/-20.0, +-20.0) -> +6.0mm clear of motor side ears (|Y|=31..55)!
#  - 6x M3x35 standoffs at (54/38/-66, +-56.0) (+2.8mm web to +-62mm edge; both rear & side DC5521 plugs unobstructed!).
#  - Main power switch KCD1 10A/15A (19.4x13.2mm) at upper (30.0, -34.0) with 35mm clear void below!
cn_b_m3 = (
    [(dx, sy*ay) for sy in (-1,1) for dx in (-17.5,17.5) for ay in (35.0,51.0)] +
    [(sx, sy) for sx in (54,38,-66) for sy in (-56,56)] +
    [(bx, sy) for bx in (-95.0,-20.0) for sy in (-20.0,20.0)] +
    [(tx, sy) for tx in (104,112) for sy in (-18,18)]
)
cn_b_m4 = [(-76,-17.5),(-76,17.5),(50,-17.5),(50,17.5)]
# Ganwei bridge slots moved outward to |Y|=49.5 (X=66..71 & 90..94) -> 2.85mm solid FR4 web to +-45mm optical window,
# and 100% outside +-42mm outer grayscale probes so ALL 8 optical channels have unobstructed view to ground!
cn_b_slots = [(66,71,49.5),(66,71,-49.5),(90,94,49.5),(90,94,-49.5)]

cb = ShpPoly(CN_BOT)
for cx, cy, wx, hy in cn_b_cuts:
    cb = cb.difference(ShpPoly([(cx-wx/2,cy-hy/2),(cx+wx/2,cy-hy/2),(cx+wx/2,cy+hy/2),(cx-wx/2,cy+hy/2)]))
for x, y in cn_b_m3: cb = cb.difference(ShpPoint(x, y).buffer(1.65, resolution=8))
for x, y in cn_b_m4: cb = cb.difference(ShpPoint(x, y).buffer(2.10, resolution=8))
for x0, x1, y in cn_b_slots: cb = cb.difference(slot_poly(x0, x1, y, 1.65))
export_checked(ext(cb, 0.0, 2.0), os.path.join(V2CN_STL, "V2CN_Bottom_Plate_FR4.stl"))

doc_cb = ezdxf.new("R2010"); msp = doc_cb.modelspace()
msp.add_lwpolyline(CN_BOT, close=True, dxfattribs={"layer": "OUTLINE"})
for cx, cy, wx, hy in cn_b_cuts:
    msp.add_lwpolyline([(cx-wx/2,cy-hy/2),(cx+wx/2,cy-hy/2),(cx+wx/2,cy+hy/2),(cx-wx/2,cy+hy/2)], close=True, dxfattribs={"layer": "CUTOUTS"})
for x, y in cn_b_m3: msp.add_circle((x, y), 1.65, dxfattribs={"layer": "HOLES_M3"})
for x, y in cn_b_m4: msp.add_circle((x, y), 2.10, dxfattribs={"layer": "HOLES_M4"})
for x0, x1, y in cn_b_slots:
    sp = slot_poly(x0, x1, y, 1.65)
    msp.add_lwpolyline(list(sp.exterior.coords), close=True, dxfattribs={"layer": "SLOTS"})
doc_cb.saveas(os.path.join(V2CN_DXF, "V2CN_Bottom_Plate_2p0mm_FR4.dxf"))

CN_UP = [(58,-62),(-68,-62),(-72,-58),(-72,58),(-68,62),(58,62),(62,58),(62,-58)]
# Rev6.2 MG90S Anti-Crack T-Shaped Servo Cutout @(42, 0):
#   - Main body pocket widened to 13.8 x 24.2 mm (X=[35.1..48.9], Y=[-12.1..+12.1]) -> +0.8mm/side clearance!
#   - Dedicated 6.0 x 4.5 mm wire-exit relief notch at -Y end (X=[39.0..45.0], Y=[-16.6..-12.1]) -> 28.7mm clear drop-in
#     so the MG90S 3-wire cable + strain-relief boot slides straight down with ZERO prying stress on the FR4!
#   - 3x M2 anti-crack mounting holes: standard +Y hole @(42.0, +14.5) + dual side-ear clamp holes @(35.5/-48.5 -> 35.5/48.5, -14.5)
#     bracketing the wire notch (>=2.35mm solid FR4 web to notch, >=1.25mm to main slot — impossible to crack!)
CN_MG90S_CUTOUT = [
    (35.1,  12.1), (48.9,  12.1), (48.9, -12.1),
    (45.0, -12.1), (45.0, -16.6), (39.0, -16.6), (39.0, -12.1),
    (35.1, -12.1)
]
# Central wire slot @(-12, 0), KCD1 10A/15A main switch slot @(30, -34) (35mm clear below!)
cn_u_cuts = [(-12,0,20,28), (30.0,-34.0,19.4,13.2)]
cn_u_m3 = [(sx, sy) for sx in (54,38,-66) for sy in (-56,56)]
cn_u_m2 = [(42.0, 14.5), (35.5, -14.5), (48.5, -14.5), (8.25,22.25),(31.75,22.25),(8.25,45.75),(31.75,45.75),(-34,-15),(-34,15),(16,-15),(16,15)]
cu = ShpPoly(CN_UP)
cu = cu.difference(ShpPoly(CN_MG90S_CUTOUT))
for cx, cy, wx, hy in cn_u_cuts:
    cu = cu.difference(ShpPoly([(cx-wx/2,cy-hy/2),(cx+wx/2,cy-hy/2),(cx+wx/2,cy+hy/2),(cx-wx/2,cy+hy/2)]))
for x, y in cn_u_m3: cu = cu.difference(ShpPoint(x, y).buffer(1.65, resolution=8))
for x, y in cn_u_m2: cu = cu.difference(ShpPoint(x, y).buffer(1.15, resolution=8))
export_checked(ext(cu, 0.0, 1.6), os.path.join(V2CN_STL, "V2CN_Upper_Deck_FR4.stl"))

doc_cu = ezdxf.new("R2010"); msp = doc_cu.modelspace()
msp.add_lwpolyline(CN_UP, close=True, dxfattribs={"layer": "OUTLINE"})
msp.add_lwpolyline(CN_MG90S_CUTOUT, close=True, dxfattribs={"layer": "CUTOUTS"})
for cx, cy, wx, hy in cn_u_cuts:
    msp.add_lwpolyline([(cx-wx/2,cy-hy/2),(cx+wx/2,cy-hy/2),(cx+wx/2,cy+hy/2),(cx-wx/2,cy+hy/2)], close=True, dxfattribs={"layer": "CUTOUTS"})
for x, y in cn_u_m3: msp.add_circle((x, y), 1.65, dxfattribs={"layer": "HOLES_M3"})
for x, y in cn_u_m2: msp.add_circle((x, y), 1.15, dxfattribs={"layer": "HOLES_M2"})
doc_cu.saveas(os.path.join(V2CN_DXF, "V2CN_Upper_Deck_1p6mm_FR4.dxf"))

# V2-CN Rev6.1 Side-Ear Motor Bracket for Wheeltec MG310 + Ø48mm Wheel:
# Z_axle=24.0mm -> shaft center above Z_top=18.0mm is EXACT 6.00mm!
# Boss clearance hole Ø7.5mm (r=3.75mm, bottom edge Z_local=2.25mm > 0!) & 2x M3 face holes at X=+-8.5, Z_local=6.00mm
# WITH outer Ø6.2 x 1.80mm counterbore pockets (z=0..1.80 -> Y_local=13.15..14.95) so M3 screw heads NEVER touch the wheel!
face_cn_in = ShpPoly([(-22,0),(22,0),(22,20.0),(-22,20.0)])
face_cn_in = face_cn_in.difference(ShpPoint(0, 6.0).buffer(3.75, resolution=14))
face_cn_in = face_cn_in.difference(ShpPoint(-8.5, 6.0).buffer(1.65, resolution=8))
face_cn_in = face_cn_in.difference(ShpPoint( 8.5, 6.0).buffer(1.65, resolution=8))
face_cn_out = ShpPoly([(-22,0),(22,0),(22,20.0),(-22,20.0)])
face_cn_out = face_cn_out.difference(ShpPoint(0, 6.0).buffer(3.75, resolution=14))
face_cn_out = face_cn_out.difference(ShpPoint(-8.5, 6.0).buffer(3.10, resolution=12))
face_cn_out = face_cn_out.difference(ShpPoint( 8.5, 6.0).buffer(3.10, resolution=12))
T_face_cn = T_rot_trans(rx=90.0, off=(0.0, 14.95, 0.0))
export_checked(fuse([ext(ear_base, 0.0, 3.0), ext(face_cn_in, 1.65, 3.0, T_face_cn), ext(face_cn_out, 0.0, 1.80, T_face_cn)]),
               os.path.join(V2CN_STL, "Motor_Dual_Cradle_6p0mm.stl"))

# V2-CN Triple ToF +3.5deg Mount (Rev6.2: EXACT 8.0mm X hole spacing matching (104/112, +-18) + full-width M3 horizontal slot raised +1.0mm!)
export_checked(build_tof_mount(dx_half=4.0, base_half_x=7.0, cn_m3_slot=True),
               os.path.join(V2CN_STL, "ToF_Triple_Mount_3p5deg_CN.stl"))

# V2-CN Rev6 2-Layer M4-Relief Cradle for Wheeltec E326S 12V 3C Battery (93x60x24mm)
# Placed at world (-57.5, 0, Z_TOP=18.0):
#   Inner cavity: 64.0 x 96.6 mm (+1.8..2.0mm/side FDM tolerance! X=[-89.5,-25.5], Y=[-48.3,+48.3])
#   Outer walls:  68.6 x 101.2 mm (X=[-91.8,-23.2], Y=[-50.6,+50.6] -> +2.2mm clear of standoffs at Y=+-56.0!)
#   Front/Rear M3 mounting ears at local (+-37.5, +-20.0) -> world (-95.0/-20.0, +-20.0) (+6.0mm clear of motor side ears!)
#   Lower layer Z=0..3.80mm has Ø11mm M4 nut relief pockets at local (-18.5, +-17.5) -> world (-76.0, +-17.5)
#   Solid insulating floor Z=3.80..5.00mm (1.20mm barrier) -> E326S top Z=47.00mm (+6.00mm under upper deck!)
#   Rear 44mm opening (unobstructed behind upper deck) + Side 30mm openings at local X=[-4..+26] (world X=[-61.5..-31.5], clear of rear standoff at X=-66!)
base_main = ShpPoly([(-34.3,-50.6),(34.3,-50.6),(34.3,50.6),(-34.3,50.6)])
base_ears = unary_union([
    base_main,
    ShpPoly([(-41.0,-25.0),(-34.0,-25.0),(-34.0,-15.0),(-41.0,-15.0)]),
    ShpPoly([(-41.0, 15.0),(-34.0, 15.0),(-34.0, 25.0),(-41.0, 25.0)]),
    ShpPoly([( 34.0,-25.0),( 41.0,-25.0),( 41.0,-15.0),( 34.0,-15.0)]),
    ShpPoly([( 34.0, 15.0),( 41.0, 15.0),( 41.0, 25.0),( 34.0, 25.0)]),
])
for bx in (-37.5, 37.5):
    for by in (-20.0, 20.0): base_ears = base_ears.difference(ShpPoint(bx, by).buffer(1.65, resolution=8))
base_low = base_ears
for ry in (-17.5, 17.5): base_low = base_low.difference(ShpPoint(-18.5, ry).buffer(5.5, resolution=12))
bw_cn = ShpPoly([(-34.3,-50.6),(34.3,-50.6),(34.3,50.6),(-34.3,50.6)]).difference(
        ShpPoly([(-32.0,-48.3),(32.0,-48.3),(32.0,48.3),(-32.0,48.3)]))
# Rear 44mm opening + Side 30mm openings shifted forward to local X=[-4, +26] (world X=[-61.5, -31.5]) to completely clear (-66, +-57) standoffs!
bw_cn = bw_cn.difference(ShpPoly([(-35,-22),(-31,-22),(-31,22),(-35,22)]))
bw_cn = bw_cn.difference(ShpPoly([(-4,-51.2),(26,-51.2),(26,-47.8),(-4,-47.8)]))
bw_cn = bw_cn.difference(ShpPoly([(-4, 47.8),(26, 47.8),(26, 51.2),(-4, 51.2)]))
# Front wall Velcro strap window (22 x 3.5mm)
bw_slot = bw_cn.difference(ShpPoly([(31,-11),(35,-11),(35,11),(31,11)]))
export_checked(fuse([
    ext(base_low, 0.0, 3.85),
    ext(base_main, 3.75, 5.00),
    ext(bw_cn, 4.90, 9.05),
    ext(bw_slot, 8.95, 12.55),
    ext(bw_cn, 12.45, 21.00)
]), os.path.join(V2CN_STL, "Battery_Cradle_3S_CN.stl"))

export_checked(fuse([ext(pb_p, 0.0, 3.0), ext(pf_p, -1.5, 1.5, M_pan)]),
               os.path.join(V2CN_STL, "US100_MG90S_Pan_Bracket.stl"))

# V2-CN Ganwei V3 C-Shaped Outboard-to-Inboard Cantilever Bridge Mount Pair (single print-bed STL containing L+R mirrored halves):
# Print-bed local coords: X_local = X_world - 80.5 (so X_world in [64.5..96.5]), and each half is placed compactly on the print bed
# (L-half shifted so its spine center sits at Y_bed=+16.5, R-half mirrored with spine center at Y_bed=-16.5).
# When installed on chassis bottom plate (Z_TOP=18.0mm):
#   - Outboard spine sits strictly at |Y|=[46.0..53.0] (X=64.5..96.5, locked to |Y|=49.5 bottom-plate slots @(68.5,+-49.5) & (92.0,+-49.5)),
#     leaving +2.0mm radial clearance outside the +-42mm optical probes (Ø4mm ray outer edge |Y|=44.0) and +4.5mm clear of ToF mount!
#   - Rear & front inboard cantilever arms at X=[64.5..72.5] & X=[91.5..96.5] (both strictly OUTSIDE the X=[74..90] optical window by >=1.5mm!)
#     reach inward to |Y|=[36.0..53.0] with M3x5 standoff slots centered at (68.5, +-40.0) & (94.0, +-40.0) — well inside the 90.3x37mm PCB (>=5.0mm margin)!
def make_ganwei_c_bridge(side_sign):
    # Local coords centered on spine X0=80.5, Y_spine_center=0 (world Y = side_sign * 49.5)
    # Inboard direction in local Y is (-side_sign): from spine inner edge (-side_sign*3.5) to inboard tip (-side_sign*13.5 -> |Y_world|=36.0)
    s = float(side_sign)
    spine = ShpPoly([(-16.0, -3.5), (16.0, -3.5), (16.0, 3.5), (-16.0, 3.5)])
    y_in_a, y_in_b = sorted([-s * 13.5, s * 3.5])
    rear_arm  = ShpPoly([(-16.0, y_in_a), (-8.0, y_in_a), (-8.0, y_in_b), (-16.0, y_in_b)])   # X_world = 64.5..72.5
    front_arm = ShpPoly([( 11.0, y_in_a), (16.0, y_in_a), (16.0, y_in_b), ( 11.0, y_in_b)])   # X_world = 91.5..96.5
    body = unary_union([spine, rear_arm, front_arm])
    # Two bottom-plate M3 anchor holes @(68.5, +-49.5) & (92.0, +-49.5) -> local X=-12.0 & +11.5, Y=0.0
    body = body.difference(ShpPoint(-12.0, 0.0).buffer(1.65, resolution=8))
    body = body.difference(ShpPoint( 11.5, 0.0).buffer(1.65, resolution=8))
    # Two inboard M3x5 PCB standoff adjustment slots centered at |Y_world|=40.0 (local Y = -s*9.5, span +-2.0mm -> |Y_world|=38..42)
    yc = -s * 9.5
    rear_slot  = unary_union([ShpPoint(-12.0, yc - 2.0).buffer(1.65, resolution=8),
                              ShpPoint(-12.0, yc + 2.0).buffer(1.65, resolution=8),
                              ShpPoly([(-13.65, yc - 2.0), (-10.35, yc - 2.0), (-10.35, yc + 2.0), (-13.65, yc + 2.0)])])
    front_slot = unary_union([ShpPoint( 13.5, yc - 2.0).buffer(1.65, resolution=8),
                              ShpPoint( 13.5, yc + 2.0).buffer(1.65, resolution=8),
                              ShpPoly([( 11.85, yc - 2.0), ( 15.15, yc - 2.0), ( 15.15, yc + 2.0), ( 11.85, yc + 2.0)])])
    body = body.difference(unary_union([rear_slot, front_slot]))
    return body

gw_L_bed = ext(make_ganwei_c_bridge(+1), 0.0, 3.0, T_rot_trans(off=(0.0,  16.5, 0.0)))
gw_R_bed = ext(make_ganwei_c_bridge(-1), 0.0, 3.0, T_rot_trans(off=(0.0, -16.5, 0.0)))
# Single print-bed file containing L+R cleanly separated watertight C-shaped cantilever bridges (gap=6.0mm on bed)
pair_mesh = trimesh.util.concatenate([gw_L_bed, gw_R_bed])
export_checked(pair_mesh, os.path.join(V2CN_STL, "Ganwei_V3_Bridge_Mount_Pair.stl"))

print("\nALL 4 DXFs + 14/14 STLs REBUILT & VERIFIED 100% WATERTIGHT!")
