#!/usr/bin/env python3
"""
Build Act 1 ("The Proving Ground") Phase 1 3D Assets in Blender 4.2+:
  1. Modular 8-Stage Electromagnetic Gauss Carbine (real-world GR-1 Anvil / open-source coilgun architecture)
  2. DELY-G2 Dual-Gauss 6-Wheel Autonomous Rover (DelyBot URDF geometry + Clearpath Jackal CAD wheels + DelyBot LDS + sculpted hull + twin flank Gauss pods)
  3. H1-POLICY Field-Modified Unitree H1 Player Robot (all 21 official mujoco_menagerie/unitree_h1 STL meshes assembled from h1.xml + tactical mods + Gauss carbine)

Outputs .blend, .glb, and studio Cycles preview renders into:
  /home/mosal/_dev/Project IGI/remaster_work/robotics_act1/
"""

import math
import os
import xml.etree.ElementTree as ET
import bpy
import bmesh
from mathutils import Vector, Matrix, Quaternion, Euler

WORKSPACE = "/home/mosal/_dev/Project IGI"
SOURCES_DIR = os.path.join(WORKSPACE, "remaster_work/robotics_act1/sources")
OUT_DIR = os.path.join(WORKSPACE, "remaster_work/robotics_act1/phase1_assets")
PREVIEW_DIR = os.path.join(WORKSPACE, "remaster_work/robotics_act1/previews")

H1_DIR = os.path.join(SOURCES_DIR, "mujoco_menagerie/unitree_h1")
H1_XML = os.path.join(H1_DIR, "h1.xml")
H1_MESH_DIR = os.path.join(H1_DIR, "assets")
JACKAL_WHEEL_STL = os.path.join(SOURCES_DIR, "jackal/jackal_description/meshes/jackal-wheel.stl")
DELYBOT_LDS_STL = os.path.join(SOURCES_DIR, "DelyBot/delybot_description/sensors/lds.stl")
TEX_DIR = os.path.join(WORKSPACE, "remaster_work/robotics_act1/textures")
TIRE_ALBEDO_PNG = os.path.join(TEX_DIR, "tire_tread_albedo.png")
TIRE_BUMP_PNG = os.path.join(TEX_DIR, "tire_tread_bump.png")
TIRE_ROUGH_PNG = os.path.join(TEX_DIR, "tire_tread_roughness.png")

os.makedirs(OUT_DIR, exist_ok=True)
os.makedirs(PREVIEW_DIR, exist_ok=True)


# ---------------------------------------------------------------------------
# Utility helpers
# ---------------------------------------------------------------------------

def reset_scene():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.unit_settings.system = 'METRIC'
    scene.unit_settings.scale_length = 1.0


def make_mat(name, base_color, metallic=0.0, roughness=0.5, emission=None, emission_strength=0.0,
             coat_weight=0.0, coat_roughness=0.1, alpha=1.0):
    if name in bpy.data.materials:
        return bpy.data.materials[name]
    mat = bpy.data.materials.new(name=name)
    mat.use_nodes = True
    nt = mat.node_tree
    bsdf = nt.nodes.get("Principled BSDF")
    bsdf.inputs["Base Color"].default_value = (*base_color, 1.0)
    bsdf.inputs["Metallic"].default_value = metallic
    bsdf.inputs["Roughness"].default_value = roughness
    if "Coat Weight" in bsdf.inputs:
        bsdf.inputs["Coat Weight"].default_value = coat_weight
        bsdf.inputs["Coat Roughness"].default_value = coat_roughness
    if emission is not None and emission_strength > 0.0:
        bsdf.inputs["Emission Color"].default_value = (*emission, 1.0)
        bsdf.inputs["Emission Strength"].default_value = emission_strength
    if alpha < 1.0:
        bsdf.inputs["Alpha"].default_value = alpha
    return mat


def make_tire_tread_material():
    """Creates a realistic vulcanized rubber PBR shader driven by Nano Banana tread maps."""
    name = "Tire_Rubber_Tread_PBR"
    if name in bpy.data.materials:
        return bpy.data.materials[name]
    mat = bpy.data.materials.new(name=name)
    mat.use_nodes = True
    nt = mat.node_tree
    nodes = nt.nodes
    links = nt.links
    bsdf = nodes.get("Principled BSDF")

    tex_coord = nodes.new("ShaderNodeTexCoord")
    mapping = nodes.new("ShaderNodeMapping")
    links.new(tex_coord.outputs["UV"], mapping.inputs["Vector"])

    # Albedo from Nano Banana seamless tread
    img_alb = bpy.data.images.load(TIRE_ALBEDO_PNG, check_existing=True)
    img_alb.pack()
    n_alb = nodes.new("ShaderNodeTexImage")
    n_alb.image = img_alb
    n_alb.extension = 'REPEAT'
    links.new(mapping.outputs["Vector"], n_alb.inputs["Vector"])

    # Slight darken & contrast balance for authentic dark vulcanized rubber
    n_bc = nodes.new("ShaderNodeBrightContrast")
    n_bc.inputs["Bright"].default_value = -0.05
    n_bc.inputs["Contrast"].default_value = 0.08
    links.new(n_alb.outputs["Color"], n_bc.inputs["Color"])
    links.new(n_bc.outputs["Color"], bsdf.inputs["Base Color"])

    # Roughness from Nano Banana derived map
    img_rgh = bpy.data.images.load(TIRE_ROUGH_PNG, check_existing=True)
    img_rgh.colorspace_settings.name = 'Non-Color'
    img_rgh.pack()
    n_rgh = nodes.new("ShaderNodeTexImage")
    n_rgh.image = img_rgh
    n_rgh.extension = 'REPEAT'
    links.new(mapping.outputs["Vector"], n_rgh.inputs["Vector"])
    links.new(n_rgh.outputs["Color"], bsdf.inputs["Roughness"])

    # Micro-detail Bump from Nano Banana height map
    img_bmp = bpy.data.images.load(TIRE_BUMP_PNG, check_existing=True)
    img_bmp.colorspace_settings.name = 'Non-Color'
    img_bmp.pack()
    n_bmp_tex = nodes.new("ShaderNodeTexImage")
    n_bmp_tex.image = img_bmp
    n_bmp_tex.extension = 'REPEAT'
    links.new(mapping.outputs["Vector"], n_bmp_tex.inputs["Vector"])

    n_bump = nodes.new("ShaderNodeBump")
    n_bump.inputs["Strength"].default_value = 0.85
    n_bump.inputs["Distance"].default_value = 0.004
    links.new(n_bmp_tex.outputs["Color"], n_bump.inputs["Height"])
    links.new(n_bump.outputs["Normal"], bsdf.inputs["Normal"])

    bsdf.inputs["Metallic"].default_value = 0.0
    if "Specular IOR Level" in bsdf.inputs:
        bsdf.inputs["Specular IOR Level"].default_value = 0.35
    return mat


def make_tire_sidewall_material():
    """Matte dusty vulcanized rubber with procedural fine micro-grain for sidewalls."""
    name = "Tire_Rubber_Sidewall"
    if name in bpy.data.materials:
        return bpy.data.materials[name]
    mat = bpy.data.materials.new(name=name)
    mat.use_nodes = True
    nt = mat.node_tree
    nodes = nt.nodes
    links = nt.links
    bsdf = nodes.get("Principled BSDF")
    bsdf.inputs["Base Color"].default_value = (0.024, 0.025, 0.026, 1.0)
    bsdf.inputs["Metallic"].default_value = 0.0
    bsdf.inputs["Roughness"].default_value = 0.80

    tc = nodes.new("ShaderNodeTexCoord")
    noise = nodes.new("ShaderNodeTexNoise")
    noise.inputs["Scale"].default_value = 180.0
    noise.inputs["Detail"].default_value = 8.0
    noise.inputs["Roughness"].default_value = 0.65
    links.new(tc.outputs["Object"], noise.inputs["Vector"])

    bump = nodes.new("ShaderNodeBump")
    bump.inputs["Strength"].default_value = 0.16
    bump.inputs["Distance"].default_value = 0.001
    links.new(noise.outputs["Fac"], bump.inputs["Height"])
    links.new(bump.outputs["Normal"], bsdf.inputs["Normal"])
    return mat


def get_materials():
    return {
        "polymer_dark": make_mat("Polymer_Dark", (0.07, 0.075, 0.08), metallic=0.05, roughness=0.52),
        "polymer_grip": make_mat("Polymer_Grip", (0.04, 0.042, 0.045), metallic=0.0, roughness=0.78),
        "gunmetal": make_mat("Gunmetal", (0.14, 0.15, 0.16), metallic=0.82, roughness=0.34),
        "steel_brushed": make_mat("Steel_Brushed", (0.42, 0.44, 0.46), metallic=0.92, roughness=0.28),
        "copper_coil": make_mat("Copper_Coil", (0.76, 0.34, 0.14), metallic=0.95, roughness=0.22),
        "laminate_iron": make_mat("Laminate_Iron", (0.11, 0.11, 0.12), metallic=0.78, roughness=0.45),
        "hv_orange": make_mat("HV_Orange", (0.85, 0.28, 0.04), metallic=0.0, roughness=0.42),
        "safety_yellow": make_mat("Safety_Yellow", (0.90, 0.82, 0.10), metallic=0.04, roughness=0.32),
        "rover_white": make_mat("Rover_White", (0.86, 0.87, 0.85), metallic=0.02, roughness=0.32, coat_weight=0.25),
        "rover_lid": make_mat("Rover_Lid_Gloss", (0.035, 0.04, 0.048), metallic=0.1, roughness=0.14, coat_weight=0.85, coat_roughness=0.06),
        "visor_glass": make_mat("Visor_Smoked", (0.02, 0.025, 0.032), metallic=0.05, roughness=0.08, coat_weight=0.9),
        "tire_rubber": make_tire_sidewall_material(),
        "tire_tread": make_tire_tread_material(),
        "hub_grey": make_mat("Hub_Grey", (0.24, 0.25, 0.26), metallic=0.05, roughness=0.68),
        "h1_tactical": make_mat("H1_Tactical_Charcoal", (0.09, 0.10, 0.095), metallic=0.22, roughness=0.48),
        "h1_olive": make_mat("H1_Tactical_Olive", (0.16, 0.19, 0.14), metallic=0.18, roughness=0.52),
        "h1_accent": make_mat("H1_Accent_White", (0.78, 0.78, 0.74), metallic=0.05, roughness=0.42),
        "led_red": make_mat("LED_Red", (0.95, 0.08, 0.05), emission=(1.0, 0.08, 0.05), emission_strength=6.0),
        "led_white": make_mat("LED_White", (0.95, 0.97, 1.0), emission=(0.95, 0.97, 1.0), emission_strength=8.0),
        "led_amber": make_mat("LED_Amber", (1.0, 0.62, 0.08), emission=(1.0, 0.62, 0.08), emission_strength=5.0),
        "oled_cyan": make_mat("OLED_Cyan", (0.05, 0.82, 0.92), emission=(0.05, 0.85, 0.95), emission_strength=3.5),
        "lens_dark": make_mat("Lens_Dark", (0.015, 0.02, 0.04), metallic=0.2, roughness=0.04, coat_weight=1.0),
    }


def add_mesh_obj(name, bm, mat, parent=None, location=(0, 0, 0), rotation=(0, 0, 0), smooth=False):
    mesh = bpy.data.meshes.new(name)
    bm.normal_update()
    bm.to_mesh(mesh)
    bm.free()
    obj = bpy.data.objects.new(name, mesh)
    bpy.context.scene.collection.objects.link(obj)
    obj.location = location
    obj.rotation_euler = rotation
    if mat is not None:
        obj.data.materials.append(mat)
    if smooth:
        for p in obj.data.polygons:
            p.use_smooth = True
    if parent is not None:
        obj.parent = parent
    return obj


def make_beveled_box(name, size, mat, parent=None, location=(0, 0, 0), rotation=(0, 0, 0), bevel=0.004, segments=2):
    bm = bmesh.new()
    bmesh.ops.create_cube(bm, size=1.0)
    bmesh.ops.scale(bm, vec=size, verts=bm.verts)
    if bevel > 0:
        bmesh.ops.bevel(bm, geom=list(bm.edges), offset=bevel, segments=segments,
                        affect='EDGES', clamp_overlap=True)
    return add_mesh_obj(name, bm, mat, parent=parent, location=location, rotation=rotation, smooth=False)


def make_cylinder(name, radius, depth, mat, parent=None, location=(0, 0, 0), rotation=(0, 0, 0),
                  segments=24, smooth=True, bevel=0.0):
    bm = bmesh.new()
    bmesh.ops.create_cone(bm, cap_ends=True, cap_tris=False, segments=segments,
                          radius1=radius, radius2=radius, depth=depth)
    if bevel > 0:
        cap_edges = [e for e in bm.edges if abs(e.verts[0].co.z - e.verts[1].co.z) < 1e-5]
        bmesh.ops.bevel(bm, geom=cap_edges, offset=bevel, segments=2, affect='EDGES', clamp_overlap=True)
    return add_mesh_obj(name, bm, mat, parent=parent, location=location, rotation=rotation, smooth=smooth)


def make_tube_curve(name, points, radius, mat, parent=None):
    curve_data = bpy.data.curves.new(name=name, type='CURVE')
    curve_data.dimensions = '3D'
    curve_data.bevel_depth = radius
    curve_data.bevel_resolution = 4
    spline = curve_data.splines.new('POLY')
    spline.points.add(len(points) - 1)
    for i, pt in enumerate(points):
        spline.points[i].co = (pt[0], pt[1], pt[2], 1.0)
    obj = bpy.data.objects.new(name, curve_data)
    bpy.context.scene.collection.objects.link(obj)
    obj.data.materials.append(mat)
    if parent is not None:
        obj.parent = parent
    return obj


def import_stl(filepath, name, mat=None, parent=None, location=(0, 0, 0), rotation=(0, 0, 0), scale=(1, 1, 1)):
    bpy.ops.object.select_all(action='DESELECT')
    bpy.ops.wm.stl_import(filepath=filepath)
    obj = bpy.context.active_object
    obj.name = name
    obj.location = location
    obj.rotation_euler = rotation
    obj.scale = scale
    if mat is not None:
        obj.data.materials.clear()
        obj.data.materials.append(mat)
    if parent is not None:
        obj.parent = parent
    return obj


# ---------------------------------------------------------------------------
# 1. Modular 8-Stage Electromagnetic Gauss Carbine (GR-1 / open-source style)
# ---------------------------------------------------------------------------

def build_gauss_carbine(name_prefix, mats, parent=None, location=(0, 0, 0), rotation=(0, 0, 0),
                        scale=1.0, add_flank_bracket=False, bracket_side=1):
    """
    Builds a realistic 8-stage handheld Gauss rifle / coilgun:
      - Forward barrel: +X
      - Up: +Z
      - Left: +Y
      - Origin: near grip/receiver balance center
      - Total length: ~0.56 m
    """
    root = bpy.data.objects.new(f"{name_prefix}_Root", None)
    bpy.context.scene.collection.objects.link(root)
    root.location = location
    root.rotation_euler = rotation
    root.scale = (scale, scale, scale)
    if parent is not None:
        root.parent = parent

    # Dimensions (meters): rear x=-0.26 to muzzle x=+0.30 (total 0.56m)
    # 1) Central ferromagnetic launch barrel + inner core
    make_cylinder(f"{name_prefix}_InnerBarrel", radius=0.0085, depth=0.46, mat=mats["steel_brushed"],
                  parent=root, location=(0.065, 0.0, 0.048), rotation=(0, math.pi / 2, 0), segments=20)
    make_cylinder(f"{name_prefix}_BoreDark", radius=0.0055, depth=0.025, mat=mats["polymer_grip"],
                  parent=root, location=(0.292, 0.0, 0.048), rotation=(0, math.pi / 2, 0), segments=16)

    # 2) 8 Exposed Copper Electromagnetic Solenoid Coils + laminated stator spacers
    n_stages = 8
    x_start = -0.055
    stage_pitch = 0.039  # 8 * 0.039 = 0.312 m coil array
    for i in range(n_stages):
        cx = x_start + i * stage_pitch
        # Wound copper solenoid coil (slightly taller than barrel, clearly visible through side slots)
        make_cylinder(f"{name_prefix}_CopperCoil_{i+1}", radius=0.0195, depth=0.025,
                      mat=mats["copper_coil"], parent=root,
                      location=(cx, 0.0, 0.048), rotation=(0, math.pi / 2, 0), segments=24, bevel=0.0015)
        # Subtle copper winding rings on each coil for close-up detail
        for r_off in (-0.006, 0.0, 0.006):
            make_cylinder(f"{name_prefix}_CoilRib_{i+1}_{r_off:.3f}", radius=0.0204, depth=0.0022,
                          mat=mats["copper_coil"], parent=root,
                          location=(cx + r_off, 0.0, 0.048), rotation=(0, math.pi / 2, 0), segments=20)
        # Dark laminated iron magnetic spacer between stages
        make_beveled_box(f"{name_prefix}_Stator_{i+1}", (0.011, 0.046, 0.046), mats["laminate_iron"],
                         parent=root, location=(cx + stage_pitch * 0.5, 0.0, 0.048), bevel=0.0015)

    # 3) Slotted Upper/Lower Shroud Frame (leaves clear rectangular side windows exposing the 8 copper coils!)
    # Upper rail spine
    make_beveled_box(f"{name_prefix}_TopSpine", (0.48, 0.046, 0.022), mats["polymer_dark"],
                     parent=root, location=(0.045, 0.0, 0.082), bevel=0.003)
    # Lower barrel channel / capacitor bus
    make_beveled_box(f"{name_prefix}_LowerChannel", (0.41, 0.048, 0.028), mats["polymer_dark"],
                     parent=root, location=(0.075, 0.0, 0.013), bevel=0.003)
    # Side window framing bars (upper & lower cheek rails on both Y sides)
    for side in (-1, 1):
        make_beveled_box(f"{name_prefix}_SideRailTop_{side}", (0.34, 0.008, 0.012), mats["gunmetal"],
                         parent=root, location=(0.082, side * 0.024, 0.072), bevel=0.0015)
        make_beveled_box(f"{name_prefix}_SideRailBot_{side}", (0.34, 0.008, 0.012), mats["gunmetal"],
                         parent=root, location=(0.082, side * 0.024, 0.024), bevel=0.0015)

    # 4) Full-length Top Picatinny 1913 Rail
    make_beveled_box(f"{name_prefix}_PicatinnyBase", (0.44, 0.021, 0.008), mats["gunmetal"],
                     parent=root, location=(0.045, 0.0, 0.095), bevel=0.001)
    for t in range(28):
        tx = -0.165 + t * 0.0155
        make_beveled_box(f"{name_prefix}_PicTooth_{t}", (0.008, 0.022, 0.005), mats["gunmetal"],
                         parent=root, location=(tx, 0.0, 0.1005), bevel=0.0006)

    # 5) Heavy Front Muzzle Block + Dual Laser/Chronograph Diodes + Red Warning LED
    make_beveled_box(f"{name_prefix}_MuzzleBlock", (0.048, 0.056, 0.118), mats["polymer_dark"],
                     parent=root, location=(0.278, 0.0, 0.034), bevel=0.004)
    # Lower dual laser / optical chronograph lenses
    for lz in (-0.004, 0.016):
        make_cylinder(f"{name_prefix}_LaserBezel_{lz:.3f}", radius=0.008, depth=0.014, mat=mats["steel_brushed"],
                      parent=root, location=(0.301, 0.0, lz), rotation=(0, math.pi / 2, 0), segments=16)
        make_cylinder(f"{name_prefix}_LaserLens_{lz:.3f}", radius=0.0055, depth=0.004, mat=mats["lens_dark"],
                      parent=root, location=(0.307, 0.0, lz), rotation=(0, math.pi / 2, 0), segments=16)
    # Small red status LED indicators on left/right front cheeks (matching concept image!)
    for side in (-1, 1):
        make_beveled_box(f"{name_prefix}_FrontLED_{side}", (0.014, 0.004, 0.006), mats["led_red"],
                         parent=root, location=(0.278, side * 0.028, 0.068), bevel=0.0005)

    # 6) Rear Capacitor Bank Housing + Cooling Louvers + OLED Charge Readout
    make_beveled_box(f"{name_prefix}_RearHousing", (0.185, 0.056, 0.098), mats["polymer_dark"],
                     parent=root, location=(-0.168, 0.0, 0.044), bevel=0.005)
    # Slanted rear louver vents (matching concept image)
    for side in (-1, 1):
        for v in range(5):
            vx = -0.225 + v * 0.016
            make_beveled_box(f"{name_prefix}_Vent_{side}_{v}", (0.005, 0.006, 0.036), mats["polymer_grip"],
                             parent=root, location=(vx, side * 0.028, 0.058),
                             rotation=(0, 0.35, 0), bevel=0.0008)
    # Small OLED charge readout screen on left rear side
    make_beveled_box(f"{name_prefix}_OLEDFrame", (0.044, 0.005, 0.022), mats["gunmetal"],
                     parent=root, location=(-0.120, 0.028, 0.055), bevel=0.001)
    make_beveled_box(f"{name_prefix}_OLEDScreen", (0.036, 0.002, 0.015), mats["oled_cyan"],
                     parent=root, location=(-0.120, 0.0305, 0.055), bevel=0.0)

    # 7) Ergonomic Pistol Grip + Trigger Guard + Magazine/Battery Module
    make_beveled_box(f"{name_prefix}_Grip", (0.044, 0.034, 0.115), mats["polymer_grip"],
                     parent=root, location=(-0.052, 0.0, -0.052), rotation=(0, -0.28, 0), bevel=0.005)
    # Lower buttstock / battery pack tie-in
    make_beveled_box(f"{name_prefix}_BatteryPack", (0.145, 0.046, 0.068), mats["gunmetal"],
                     parent=root, location=(-0.178, 0.0, -0.028), bevel=0.004)
    # Guard connecting battery bottom -> grip -> forend
    make_beveled_box(f"{name_prefix}_TriggerGuardBot", (0.132, 0.022, 0.014), mats["polymer_dark"],
                     parent=root, location=(0.016, 0.0, -0.095), bevel=0.002)
    make_beveled_box(f"{name_prefix}_TriggerGuardFront", (0.020, 0.024, 0.106), mats["polymer_dark"],
                     parent=root, location=(0.080, 0.0, -0.044), rotation=(0, 0.22, 0), bevel=0.002)
    # Trigger blade (anchored cleanly into lower receiver channel)
    make_beveled_box(f"{name_prefix}_TriggerBase", (0.024, 0.016, 0.014), mats["gunmetal"],
                     parent=root, location=(-0.010, 0.0, -0.002), bevel=0.001)
    make_beveled_box(f"{name_prefix}_Trigger", (0.010, 0.008, 0.036), mats["steel_brushed"],
                     parent=root, location=(-0.008, 0.0, -0.020), rotation=(0, 0.24, 0), bevel=0.001)
    # Forend angled stabilizer under barrel
    make_beveled_box(f"{name_prefix}_Forend", (0.145, 0.040, 0.032), mats["polymer_grip"],
                     parent=root, location=(0.175, 0.0, -0.012), bevel=0.004)

    # 8) Optional Rover Flank Mounting Bracket + HV Lead
    if add_flank_bracket:
        inward = -bracket_side  # points toward rover centerline
        make_beveled_box(f"{name_prefix}_MountClamp", (0.24, 0.036, 0.052), mats["gunmetal"],
                         parent=root, location=(0.02, inward * 0.038, 0.045), bevel=0.003)
        for bx in (-0.075, 0.115):
            make_cylinder(f"{name_prefix}_MountBolt_{bx:.3f}", radius=0.007, depth=0.048,
                          mat=mats["steel_brushed"], parent=root,
                          location=(bx, inward * 0.036, 0.045), rotation=(math.pi / 2, 0, 0), segments=12)
        # Orange HV cable curving from rear capacitor block into rover flank
        cable_pts = [
            (-0.18, inward * 0.022, 0.015),
            (-0.22, inward * 0.055, -0.005),
            (-0.20, inward * 0.078, -0.035),
        ]
        make_tube_curve(f"{name_prefix}_HVCable", cable_pts, radius=0.0065, mat=mats["hv_orange"], parent=root)

    return root


# ---------------------------------------------------------------------------
# 2. DELY-G2 Dual-Gauss 6-Wheel Autonomous Rover
#    (DelyBot 6-wheel spec + Clearpath Jackal CAD wheels + DelyBot LDS + sculpted hull + twin Gauss pods)
# ---------------------------------------------------------------------------

def make_curved_rover_shell(name, z_bottom, z_top, x_half_bot, y_half_bot, x_half_top, y_half_top,
                            mat, parent, corner_r=0.08, dome_h=0.0, taper_front=0.0):
    """Creates a smooth, rounded Starship-style delivery rover lofted hull section."""
    bm = bmesh.new()
    n_ring = 40
    levels = [
        (z_bottom, x_half_bot, y_half_bot, 0.0),
        (z_bottom + (z_top - z_bottom) * 0.15, x_half_bot * 1.02, y_half_bot * 1.02, 0.0),
        (z_bottom + (z_top - z_bottom) * 0.82, x_half_top * 1.01, y_half_top * 1.01, taper_front * 0.5),
        (z_top, x_half_top, y_half_top, taper_front),
    ]
    if dome_h > 0:
        levels.append((z_top + dome_h * 0.62, x_half_top * 0.72, y_half_top * 0.72, taper_front * 0.8))
        levels.append((z_top + dome_h, x_half_top * 0.28, y_half_top * 0.28, taper_front * 0.9))

    rings = []
    for z, hx, hy, x_shift in levels:
        ring = []
        # Rounded rectangle superellipse (p=3.2 gives authentic sleek delivery-bot curvature!)
        p = 3.2
        for i in range(n_ring):
            ang = 2.0 * math.pi * i / n_ring
            ca, sa = math.cos(ang), math.sin(ang)
            sx = math.copysign(abs(ca) ** (2.0 / p), ca)
            sy = math.copysign(abs(sa) ** (2.0 / p), sa)
            v = bm.verts.new((sx * hx + x_shift, sy * hy, z))
            ring.append(v)
        rings.append(ring)

    # Connect rings
    for r_idx in range(len(rings) - 1):
        r0, r1 = rings[r_idx], rings[r_idx + 1]
        for i in range(n_ring):
            ni = (i + 1) % n_ring
            bm.faces.new((r0[i], r0[ni], r1[ni], r1[i]))

    # Cap bottom and top
    bm.faces.new(list(reversed(rings[0])))
    bm.faces.new(rings[-1])
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    return add_mesh_obj(name, bm, mat, parent=parent, smooth=True)


def make_slim_rubber_wheel(w_name, mats, parent, location, side):
    """
    Builds a crisp, narrow solid-rubber urban rover wheel matching the reference photo:
      - Outer radius: 0.112 m, NARROW width: 0.044 m (flat-crowned scooter/Starship profile, NOT inflated!)
      - Clean cylindrical UVs mapped to the Nano Banana seamless rubber tread texture
      - Real 3D Displace relief on the tread crown (using Nano Banana height map) so grooves catch light
      - Large flat matte-grey hubcap (~73% diameter) + thin 3.8 mm crisp yellow rim pinstripe
      - Slim inner Clearpath Jackal CAD hub core tucked inside axle face
    """
    w_root = bpy.data.objects.new(f"{w_name}_Root", None)
    bpy.context.scene.collection.objects.link(w_root)
    w_root.parent = parent
    w_root.location = location

    # Revolution cross-section profile: (y_offset_along_axle, radius, is_tread_band, u_coord)
    # Axle is along Y; wheel spins in XZ plane.
    # Total width = 0.044 m (y from -0.022 to +0.022), flat crown from y=-0.014 to +0.014.
    profile = [
        # Inner rim bead & flat taut sidewall (not ballooned!)
        (-0.0185, 0.0840, False, 0.0),
        (-0.0215, 0.0865, False, 0.0),
        (-0.0220, 0.0970, False, 0.0),
        (-0.0212, 0.1045, False, 0.0),
        # Tread shoulder -> dense flat-crowned tread band -> opposite shoulder (15 points across tread for crisp displacement!)
        (-0.0195, 0.1082, True, 0.00),
        (-0.0168, 0.1105, True, 0.08),
        (-0.0135, 0.1114, True, 0.17),
        (-0.0100, 0.1118, True, 0.26),
        (-0.0065, 0.1120, True, 0.35),
        (-0.0032, 0.1121, True, 0.43),
        ( 0.0000, 0.1122, True, 0.50),
        ( 0.0032, 0.1121, True, 0.57),
        ( 0.0065, 0.1120, True, 0.65),
        ( 0.0100, 0.1118, True, 0.74),
        ( 0.0135, 0.1114, True, 0.83),
        ( 0.0168, 0.1105, True, 0.92),
        ( 0.0195, 0.1082, True, 1.00),
        # Outer flat taut sidewall & rim bead
        ( 0.0212, 0.1045, False, 1.0),
        ( 0.0220, 0.0970, False, 1.0),
        ( 0.0215, 0.0865, False, 1.0),
        ( 0.0185, 0.0840, False, 1.0),
    ]

    n_circ = 128
    v_repeats = 5.0  # 5 seamless tread repeats around 0.70m circumference

    bm = bmesh.new()
    uv_layer = bm.loops.layers.uv.new("UVMap")
    rings = []
    tread_vert_indices = set()

    for i in range(n_circ):
        ang = 2.0 * math.pi * i / n_circ
        ca, sa = math.cos(ang), math.sin(ang)
        ring = []
        for p_idx, (py, pr, is_tread, u_val) in enumerate(profile):
            v = bm.verts.new((ca * pr, py, sa * pr))
            ring.append(v)
        rings.append(ring)

    bm.verts.ensure_lookup_table()
    # Create quads & assign material slot (0=sidewall, 1=tread) + exact UVs
    for i in range(n_circ):
        ni = (i + 1) % n_circ
        v0 = (i / n_circ) * v_repeats
        v1 = ((i + 1) / n_circ) * v_repeats
        for p_idx in range(len(profile) - 1):
            is_t0 = profile[p_idx][2]
            is_t1 = profile[p_idx + 1][2]
            u0 = profile[p_idx][3]
            u1 = profile[p_idx + 1][3]
            f = bm.faces.new((
                rings[i][p_idx],
                rings[ni][p_idx],
                rings[ni][p_idx + 1],
                rings[i][p_idx + 1],
            ))
            f.smooth = True
            f.material_index = 1 if (is_t0 and is_t1) else 0
            # Assign UVs
            uvs = [(u0, v0), (u0, v1), (u1, v1), (u1, v0)]
            for loop, uv in zip(f.loops, uvs):
                loop[uv_layer].uv = uv

    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    mesh = bpy.data.meshes.new(f"{w_name}_TireMesh")
    bm.to_mesh(mesh)
    bm.free()

    tire_obj = bpy.data.objects.new(f"{w_name}_Tire", mesh)
    bpy.context.scene.collection.objects.link(tire_obj)
    tire_obj.parent = w_root
    tire_obj.data.materials.append(mats["tire_rubber"])  # slot 0: sidewall
    tire_obj.data.materials.append(mats["tire_tread"])   # slot 1: Nano Banana tread PBR

    # Vertex group weighting for crisp 3D tread displacement strictly on the tread crown
    vg = tire_obj.vertex_groups.new(name="TreadCrown")
    n_prof = len(profile)
    for i in range(n_circ):
        for p_idx, (_, _, is_tread, u_val) in enumerate(profile):
            v_idx = i * n_prof + p_idx
            if is_tread:
                # Smooth fade at very edge shoulders so displacement blends seamlessly into sidewall
                edge_fade = min(1.0, min(u_val, 1.0 - u_val) / 0.12)
                vg.add([v_idx], edge_fade, 'REPLACE')

    # Real 3D tread groove displacement driven by Nano Banana height map!
    disp_tex = bpy.data.textures.get("TireTreadDispTex")
    if disp_tex is None:
        disp_tex = bpy.data.textures.new("TireTreadDispTex", type='IMAGE')
        disp_img = bpy.data.images.load(TIRE_BUMP_PNG, check_existing=True)
        disp_img.colorspace_settings.name = 'Non-Color'
        disp_img.pack()
        disp_tex.image = disp_img
        disp_tex.extension = 'REPEAT'

    mod = tire_obj.modifiers.new(name="TreadDisplace", type='DISPLACE')
    mod.texture = disp_tex
    mod.texture_coords = 'UV'
    mod.uv_layer = "UVMap"
    mod.direction = 'NORMAL'
    mod.vertex_group = "TreadCrown"
    mod.mid_level = 0.85   # raised blocks stay at R=0.112, grooves carve inward!
    mod.strength = 0.0036  # realistic 3.6mm physical tread depth!

    # Large flat matte-grey hubcap (~73% of diameter, flat-shaded face matching reference photo!)
    make_cylinder(f"{w_name}_Hubcap", radius=0.0805, depth=0.036, mat=mats["hub_grey"],
                  parent=w_root, location=(0.0, side * 0.001, 0.0),
                  rotation=(math.pi / 2, 0, 0), segments=48, smooth=False, bevel=0.0025)
    # Subtle dark recessed groove separating hubcap & yellow pinstripe
    make_cylinder(f"{w_name}_RimRecess", radius=0.0855, depth=0.034, mat=mats["polymer_grip"],
                  parent=w_root, location=(0.0, 0.0, 0.0),
                  rotation=(math.pi / 2, 0, 0), segments=48)

    # Crisp THIN neon-yellow rim pinstripe (3.5 mm wide, matching the reference photo!)
    bm_ring = bmesh.new()
    n_seg = 48
    r_in, r_out, half_w = 0.0808, 0.0846, 0.0022
    for i in range(n_seg):
        a0 = 2.0 * math.pi * i / n_seg
        a1 = 2.0 * math.pi * (i + 1) / n_seg
        c0, s0, c1, s1 = math.cos(a0), math.sin(a0), math.cos(a1), math.sin(a1)
        v0 = bm_ring.verts.new((c0 * r_in, -half_w, s0 * r_in))
        v1 = bm_ring.verts.new((c1 * r_in, -half_w, s1 * r_in))
        v2 = bm_ring.verts.new((c1 * r_out, -half_w, s1 * r_out))
        v3 = bm_ring.verts.new((c0 * r_out, -half_w, s0 * r_out))
        v4 = bm_ring.verts.new((c0 * r_in, half_w, s0 * r_in))
        v5 = bm_ring.verts.new((c1 * r_in, half_w, s1 * r_in))
        v6 = bm_ring.verts.new((c1 * r_out, half_w, s1 * r_out))
        v7 = bm_ring.verts.new((c0 * r_out, half_w, s0 * r_out))
        bm_ring.faces.new((v0, v1, v2, v3))
        bm_ring.faces.new((v7, v6, v5, v4))
        bm_ring.faces.new((v3, v2, v6, v7))
        bm_ring.faces.new((v0, v4, v5, v1))
    bmesh.ops.recalc_face_normals(bm_ring, faces=bm_ring.faces)
    add_mesh_obj(f"{w_name}_YellowPinStripe", bm_ring, mats["safety_yellow"],
                 parent=w_root, location=(0.0, side * 0.0192, 0.0), smooth=True)

    # Open-source Clearpath Jackal CAD hub core slimmed & recessed on inner drive face
    import_stl(
        JACKAL_WHEEL_STL,
        name=f"{w_name}_JackalCore",
        mat=mats["gunmetal"],
        parent=w_root,
        location=(0.0, -side * 0.012, 0.0),
        rotation=(math.pi / 2, 0, 0),
        scale=(0.76, 0.76, 0.34),
    )

    # Axle strut connecting wheel hub into lower chassis
    make_cylinder(f"{w_name}_Axle", radius=0.015, depth=0.095, mat=mats["gunmetal"],
                  parent=w_root, location=(0.0, -side * 0.048, 0.0),
                  rotation=(math.pi / 2, 0, 0), segments=16)
    return w_root


def build_dely_g2_rover(mats):
    """
    DELY-G2 Dual-Gauss 6-Wheel Autonomous Rover:
      - Based on gmeidk/DelyBot dimensions (0.63m L x 0.45m W x 0.54m H, 6 wheels r=0.112m)
      - Slim realistic solid-rubber tires (0.044m wide) with Nano Banana seamless tread PBR & 3D groove relief
      - Open-source Clearpath Jackal inner hub cores + DelyBot LiDAR mesh (lds.stl)
      - Twin side-mounted 8-Stage Gauss Guns matching user concept image
    """
    root = bpy.data.objects.new("DELY_G2_Rover_Root", None)
    bpy.context.scene.collection.objects.link(root)

    # DelyBot spec dimensions with slim 44mm wheels hugging lower chassis cleanly
    wheel_r = 0.112
    wheel_z = wheel_r  # ground contact strictly at Z=0.0
    wheel_xs = (0.235, 0.0, -0.235)
    wheel_y = 0.236

    # 1) 6 Slim Solid-Rubber Wheels with Nano Banana tread texture & thin yellow pinstripes
    for side in (-1, 1):
        side_name = "R" if side < 0 else "L"
        for w_idx, wx in enumerate(wheel_xs):
            w_name = f"Wheel_{side_name}_{w_idx}"
            make_slim_rubber_wheel(w_name, mats, root, location=(wx, side * wheel_y, wheel_z), side=side)

    # 2) Lower Matte-Black Chassis Tub & Front Bumper Skirt (z=0.10 to z=0.27)
    make_curved_rover_shell(
        "Chassis_LowerTub", z_bottom=0.095, z_top=0.275,
        x_half_bot=0.335, y_half_bot=0.195, x_half_top=0.325, y_half_top=0.222,
        mat=mats["polymer_dark"], parent=root, taper_front=0.0
    )
    # Front protruding matte bumper lip
    make_curved_rover_shell(
        "Front_BumperLip", z_bottom=0.098, z_top=0.165,
        x_half_bot=0.355, y_half_bot=0.205, x_half_top=0.342, y_half_top=0.215,
        mat=mats["polymer_grip"], parent=root
    )
    # Lower front dual white LED headlight bars (matching concept image!)
    for side in (-1, 1):
        make_beveled_box(f"Headlight_Frame_{side}", (0.014, 0.058, 0.018), mats["gunmetal"],
                         parent=root, location=(0.346, side * 0.105, 0.132),
                         rotation=(0, 0, -side * 0.18), bevel=0.002)
        make_beveled_box(f"Headlight_LED_{side}", (0.006, 0.048, 0.010), mats["led_white"],
                         parent=root, location=(0.352, side * 0.106, 0.132),
                         rotation=(0, 0, -side * 0.18), bevel=0.001)

    # 3) Main White/Off-White Composite Upper Body Shell (z=0.265 to z=0.445)
    make_curved_rover_shell(
        "Hull_WhiteBody", z_bottom=0.260, z_top=0.455,
        x_half_bot=0.328, y_half_bot=0.224, x_half_top=0.318, y_half_top=0.218,
        mat=mats["rover_white"], parent=root, taper_front=-0.008
    )

    # 4) Recessed Panoramic Dark Smoked Camera Visor Band (z=0.445 to z=0.515)
    make_curved_rover_shell(
        "Sensor_VisorBand", z_bottom=0.448, z_top=0.518,
        x_half_bot=0.314, y_half_bot=0.214, x_half_top=0.318, y_half_top=0.216,
        mat=mats["visor_glass"], parent=root
    )
    # Visible flush-mounted front stereo & wide-angle optical camera lenses along visor front
    for idx, ly in enumerate((-0.115, -0.058, 0.0, 0.058, 0.115)):
        # Follow superellipse front curve so lenses sit cleanly proud of visor glass
        u = min(0.95, abs(ly) / 0.215)
        lx = 0.316 * ((1.0 - (u ** 3.2)) ** (1.0 / 3.2))
        yaw = -ly * 1.15
        make_cylinder(f"FrontCamera_Ring_{idx}", radius=0.017, depth=0.014, mat=mats["steel_brushed"],
                      parent=root, location=(lx + 0.002, ly, 0.483), rotation=(0, math.pi / 2, yaw), segments=20)
        make_cylinder(f"FrontCamera_Lens_{idx}", radius=0.012, depth=0.006, mat=mats["lens_dark"],
                      parent=root, location=(lx + 0.008, ly, 0.483), rotation=(0, math.pi / 2, yaw), segments=20)

    # Ultrasonic / short-range obstacle bumper sensors below visor
    for side in (-1, 1):
        make_cylinder(f"Ultrasonic_{side}", radius=0.012, depth=0.012, mat=mats["polymer_grip"],
                      parent=root, location=(0.314, side * 0.115, 0.395),
                      rotation=(0, math.pi / 2, -side * 0.22), segments=16)

    # 5) High-Vis Yellow Perimeter Trim Stripe (z=0.516 to z=0.528)
    make_curved_rover_shell(
        "Trim_YellowStripe", z_bottom=0.515, z_top=0.529,
        x_half_bot=0.323, y_half_bot=0.220, x_half_top=0.324, y_half_top=0.221,
        mat=mats["safety_yellow"], parent=root
    )

    # 6) Glossy Dark Domed Top Lid (z=0.528 to z=0.610)
    make_curved_rover_shell(
        "Lid_GlossDark", z_bottom=0.528, z_top=0.562,
        x_half_bot=0.322, y_half_bot=0.220, x_half_top=0.295, y_half_top=0.198,
        mat=mats["rover_lid"], parent=root, dome_h=0.052
    )
    # Tiny red status/hatch indicator on top front lid (visible in user's concept image!)
    make_beveled_box("Lid_StatusLED", (0.022, 0.028, 0.008), mats["led_red"],
                     parent=root, location=(0.245, 0.0, 0.578), rotation=(0, 0.24, 0), bevel=0.001)

    # 7) Real Open-Source DelyBot LiDAR Sensor (lds.stl) mounted cleanly on rear top deck
    import_stl(
        DELYBOT_LDS_STL,
        name="DelyBot_LDS_LiDAR",
        mat=mats["gunmetal"],
        parent=root,
        location=(-0.18, 0.0, 0.595),
        rotation=(0, 0, 0),
        scale=(0.001, 0.001, 0.001),
    )

    # 8) Tall Flexible Black RF Whip Antenna (rear-left upper shoulder, angled back & up)
    make_cylinder("Antenna_Base", radius=0.014, depth=0.036, mat=mats["gunmetal"],
                  parent=root, location=(-0.18, 0.165, 0.555), rotation=(0.10, -0.18, 0), segments=16)
    antenna_pts = [
        (-0.18, 0.165, 0.565),
        (-0.22, 0.185, 0.78),
        (-0.27, 0.205, 1.05),
        (-0.33, 0.225, 1.32),
    ]
    make_tube_curve("Antenna_Whip", antenna_pts, radius=0.0045, mat=mats["polymer_grip"], parent=root)
    make_cylinder("Antenna_Tip", radius=0.007, depth=0.016, mat=mats["hv_orange"],
                  parent=root, location=(-0.33, 0.225, 1.32), segments=12)

    # 9) Twin Side-Mounted 8-Stage Gauss Guns (exact layout from user's concept image!)
    # Scaled 0.78x (~0.44m long) so they hug the 0.63m rover cheeks cleanly
    for side, sname in ((1, "Left"), (-1, "Right")):
        build_gauss_carbine(
            f"DELY_Gauss_{sname}",
            mats=mats,
            parent=root,
            location=(0.045, side * 0.258, 0.375),
            rotation=(0, 0, 0),
            scale=0.78,
            add_flank_bracket=True,
            bracket_side=side,
        )

    return root


# ---------------------------------------------------------------------------
# 3. H1-POLICY Field-Modified Unitree H1 Player Robot
#    (Assembled directly from official mujoco_menagerie/unitree_h1/h1.xml + 21 STLs)
# ---------------------------------------------------------------------------

def parse_vec(s, default=(0.0, 0.0, 0.0)):
    if not s:
        return Vector(default)
    return Vector(tuple(float(v) for v in s.split()))


def parse_quat(s):
    if not s:
        return Quaternion((1.0, 0.0, 0.0, 0.0))
    vals = [float(v) for v in s.split()]
    return Quaternion((vals[0], vals[1], vals[2], vals[3]))


def build_h1_policy(mats, joint_angles=None, armed=True):
    """
    Parses mujoco_menagerie/unitree_h1/h1.xml and assembles all 21 official Unitree H1 STLs
    with exact forward kinematics, tactical retexturing, head LiDAR cage, rear HV capacitor pack,
    and the 8-stage Gauss Carbine mounted in the right forearm/wrist coupler.
    """
    if joint_angles is None:
        joint_angles = {}

    tree = ET.parse(H1_XML)
    xml_root = tree.getroot()
    worldbody = xml_root.find("worldbody")

    h1_root = bpy.data.objects.new("H1_POLICY_Root", None)
    bpy.context.scene.collection.objects.link(h1_root)

    body_nodes = {}

    def walk_body(elem, parent_obj):
        bname = elem.attrib.get("name", "body")
        pos = parse_vec(elem.attrib.get("pos"))
        quat = parse_quat(elem.attrib.get("quat"))

        # Check joint inside this body
        joint_el = elem.find("joint")
        j_rot = Quaternion((1.0, 0.0, 0.0, 0.0))
        if joint_el is not None:
            jname = joint_el.attrib.get("name", "")
            axis = parse_vec(joint_el.attrib.get("axis"), (0.0, 0.0, 1.0))
            ang = joint_angles.get(jname, 0.0)
            if abs(ang) > 1e-6:
                j_rot = Quaternion(axis.normalized(), ang)

        node = bpy.data.objects.new(f"H1_{bname}", None)
        bpy.context.scene.collection.objects.link(node)
        node.parent = parent_obj
        node.location = pos
        node.rotation_mode = 'QUATERNION'
        node.rotation_quaternion = quat @ j_rot
        body_nodes[bname] = node

        # Import visual STL geoms belonging to this body
        for g in elem.findall("geom"):
            if g.attrib.get("class") == "visual" or "mesh" in g.attrib:
                mesh_name = g.attrib.get("mesh")
                if not mesh_name:
                    continue
                stl_path = os.path.join(H1_MESH_DIR, f"{mesh_name}.stl")
                if not os.path.exists(stl_path):
                    continue
                # Assign tactical PBR material based on part
                if mesh_name == "logo_link":
                    m = mats["h1_accent"]
                elif "torso" in mesh_name or "pelvis" in mesh_name:
                    m = mats["h1_olive"]
                elif "hip_pitch" in mesh_name or "knee" in mesh_name:
                    m = mats["h1_tactical"]
                elif "ankle" in mesh_name or "elbow" in mesh_name:
                    m = mats["gunmetal"]
                else:
                    m = mats["gunmetal"]
                import_stl(stl_path, name=f"H1_Mesh_{mesh_name}", mat=m, parent=node)

        for child in elem.findall("body"):
            walk_body(child, node)

    pelvis_el = worldbody.find("body")
    walk_body(pelvis_el, h1_root)

    # --- Tactical Field-Modifications on H1 Torso ---
    torso = body_nodes["torso_link"]

    # 1) Head Sensor Detail: Intel RealSense D435i stereo depth bar + Livox Mid-360 LiDAR protective cage
    # In torso_link local space: head top is around z=0.68..0.75, front x=+0.08..0.11
    make_beveled_box("H1_RealSense_D435i", (0.026, 0.092, 0.026), mats["steel_brushed"],
                     parent=torso, location=(0.105, 0.0, 0.618), bevel=0.003)
    for ly in (-0.028, 0.0, 0.028):
        make_cylinder(f"H1_RealSense_Lens_{ly:.3f}", radius=0.007, depth=0.008, mat=mats["lens_dark"],
                      parent=torso, location=(0.118, ly, 0.618), rotation=(0, math.pi / 2, 0), segments=14)
    # Livox Mid-360 LiDAR dome accent + protective roll cage bars around head crown
    make_cylinder("H1_Livox_Mid360", radius=0.036, depth=0.048, mat=mats["visor_glass"],
                  parent=torso, location=(0.048, 0.0, 0.728), rotation=(0, 0.12, 0), segments=24)
    make_cylinder("H1_Livox_Cap", radius=0.037, depth=0.008, mat=mats["gunmetal"],
                  parent=torso, location=(0.051, 0.0, 0.752), rotation=(0, 0.12, 0), segments=24)
    # Protective tubular roll-cage hoop over LiDAR
    cage_pts_1 = [
        (0.015, -0.068, 0.665),
        (0.025, -0.068, 0.772),
        (0.068, -0.048, 0.784),
        (0.068, 0.048, 0.784),
        (0.025, 0.068, 0.772),
        (0.015, 0.068, 0.665),
    ]
    make_tube_curve("H1_LiDAR_RollCage", cage_pts_1, radius=0.0055, mat=mats["gunmetal"], parent=torso)

    # Front lower-chest tactical sensor/IFF beacon LED (below Unitree H1 logo, zero overlap!)
    make_beveled_box("H1_ChestIFF_Bezel", (0.014, 0.052, 0.018), mats["gunmetal"],
                     parent=torso, location=(0.104, 0.0, 0.245), bevel=0.002)
    make_beveled_box("H1_ChestIFF_LED", (0.005, 0.038, 0.007), mats["oled_cyan"],
                     parent=torso, location=(0.111, 0.0, 0.245), bevel=0.0)

    # 2) Rear High-Voltage Auxiliary Capacitor Backpack (powers the Gauss Carbine!)
    cap_pack = bpy.data.objects.new("H1_CapacitorPack_Root", None)
    bpy.context.scene.collection.objects.link(cap_pack)
    cap_pack.parent = torso
    cap_pack.location = (-0.118, 0.0, 0.275)

    make_beveled_box("H1_CapPack_Frame", (0.095, 0.215, 0.285), mats["h1_tactical"],
                     parent=cap_pack, location=(0.0, 0.0, 0.0), bevel=0.008)
    # Twin heavy exposed HV capacitor cylinders + copper busbar bridge
    for side in (-1, 1):
        make_cylinder(f"H1_HV_CapCyl_{side}", radius=0.038, depth=0.225, mat=mats["gunmetal"],
                      parent=cap_pack, location=(-0.038, side * 0.056, 0.0), segments=22, bevel=0.003)
        make_cylinder(f"H1_HV_CapRing_{side}", radius=0.040, depth=0.014, mat=mats["safety_yellow"],
                      parent=cap_pack, location=(-0.038, side * 0.056, 0.075), segments=22)
        make_cylinder(f"H1_HV_CapTop_{side}", radius=0.022, depth=0.016, mat=mats["copper_coil"],
                      parent=cap_pack, location=(-0.038, side * 0.056, 0.118), segments=16)
    make_beveled_box("H1_HV_Busbar", (0.016, 0.132, 0.014), mats["copper_coil"],
                     parent=cap_pack, location=(-0.038, 0.0, 0.128), bevel=0.002)
    # Rear amber HV warning beacon
    make_beveled_box("H1_HV_StatusLED", (0.008, 0.044, 0.012), mats["led_amber"],
                     parent=cap_pack, location=(-0.052, 0.0, -0.105), bevel=0.001)
    # Dual tactical comms antennas on backpack shoulders
    for side, h in ((-1, 0.34), (1, 0.22)):
        make_cylinder(f"H1_PackAntenna_{side}", radius=0.0035, depth=h, mat=mats["polymer_grip"],
                      parent=cap_pack, location=(-0.02, side * 0.095, 0.14 + h * 0.5), segments=10)

    # Braided orange HV feed cable routed tightly along right rear shoulder
    cable_pts = [
        (-0.040, -0.072, 0.075),
        (-0.045, -0.102, 0.105),
        (-0.005, -0.118, 0.132),
        (0.055, -0.120, 0.138),
    ]
    make_tube_curve("H1_Backpack_HVCable", cable_pts, radius=0.0065, mat=mats["hv_orange"], parent=cap_pack)

    # 3) Right-Forearm Coupler + Modular 8-Stage Gauss Carbine
    if armed:
        r_elbow = body_nodes["right_elbow_link"]
        # CNC forearm/wrist weapon mount coupler (bolts onto H1's spherical wrist at x=0.28, z=-0.015)
        make_cylinder("H1_WristCoupler", radius=0.036, depth=0.072, mat=mats["gunmetal"],
                      parent=r_elbow, location=(0.258, 0.0, -0.012), rotation=(0, math.pi / 2, 0), segments=20)
        make_beveled_box("H1_WristClamp", (0.058, 0.048, 0.054), mats["steel_brushed"],
                         parent=r_elbow, location=(0.285, 0.0, 0.018), bevel=0.003)
        # Mount the 8-Stage Gauss Carbine so pistol grip seats squarely into wrist clamp
        build_gauss_carbine(
            "H1_GaussCarbine",
            mats=mats,
            parent=r_elbow,
            location=(0.338, 0.0, 0.068),
            rotation=(0, 0, 0),
            scale=0.95,
            add_flank_bracket=False,
        )

    # Ground-snap so lowest foot vertex sits cleanly at Z = 0.0
    bpy.context.view_layer.update()
    min_z = 1e9
    for obj in bpy.data.objects:
        if obj.type == 'MESH':
            for corner in obj.bound_box:
                wz = (obj.matrix_world @ Vector(corner)).z
                if wz < min_z:
                    min_z = wz
    if min_z < 1e8:
        h1_root.location.z -= min_z

    return h1_root


# ---------------------------------------------------------------------------
# Studio Lighting & Cycles Preview Renderer
# ---------------------------------------------------------------------------

def setup_studio_and_render(out_png, cam_loc, cam_target, lens=50.0, res=(1280, 900), samples=48):
    scene = bpy.context.scene
    scene.render.engine = 'CYCLES'
    # Try GPU (OPTIX/CUDA), fall back to CPU cleanly
    prefs = bpy.context.preferences.addons['cycles'].preferences
    device_set = False
    for backend in ('OPTIX', 'CUDA'):
        try:
            prefs.compute_device_type = backend
            prefs.get_devices()
            gpu_devs = [d for d in prefs.devices if d.type == backend]
            if gpu_devs:
                for d in prefs.devices:
                    d.use = (d.type == backend)
                scene.cycles.device = 'GPU'
                device_set = True
                break
        except Exception:
            pass
    if not device_set:
        scene.cycles.device = 'CPU'

    scene.cycles.samples = samples
    scene.cycles.use_denoising = True
    scene.render.resolution_x = res[0]
    scene.render.resolution_y = res[1]
    scene.render.resolution_percentage = 100
    scene.render.image_settings.file_format = 'PNG'
    scene.render.filepath = out_png

    # Clean neutral studio world
    world = bpy.data.worlds.new("StudioWorld")
    scene.world = world
    world.use_nodes = True
    bg = world.node_tree.nodes.get("Background")
    bg.inputs["Color"].default_value = (0.14, 0.155, 0.175, 1.0)
    bg.inputs["Strength"].default_value = 0.85

    # Ground studio floor plane
    floor_mat = make_mat("Studio_Floor", (0.20, 0.21, 0.22), metallic=0.0, roughness=0.72)
    bpy.ops.mesh.primitive_plane_add(size=12.0, location=(0, 0, -0.001))
    floor = bpy.context.active_object
    floor.name = "StudioFloor"
    floor.data.materials.append(floor_mat)

    # 3-point studio area lighting
    def add_area_light(name, loc, rot_target, energy, size, color=(1, 1, 1)):
        ldata = bpy.data.lights.new(name=name, type='AREA')
        ldata.energy = energy
        ldata.size = size
        ldata.color = color
        lobj = bpy.data.objects.new(name=name, object_data=ldata)
        scene.collection.objects.link(lobj)
        lobj.location = loc
        direction = Vector(rot_target) - Vector(loc)
        lobj.rotation_euler = direction.to_track_quat('-Z', 'Y').to_euler()

    add_area_light("KeyLight", (2.6, -2.4, 3.0), cam_target, energy=360.0, size=2.2, color=(1.0, 0.96, 0.90))
    add_area_light("FillLight", (-2.5, -2.0, 1.8), cam_target, energy=150.0, size=2.8, color=(0.82, 0.90, 1.0))
    add_area_light("RimLight", (-1.8, 2.8, 2.4), cam_target, energy=260.0, size=1.8, color=(0.95, 0.97, 1.0))

    # Camera
    cam_data = bpy.data.cameras.new("PreviewCam")
    cam_data.lens = lens
    cam_obj = bpy.data.objects.new("PreviewCam", cam_data)
    scene.collection.objects.link(cam_obj)
    cam_obj.location = cam_loc
    direction = Vector(cam_target) - Vector(cam_loc)
    cam_obj.rotation_euler = direction.to_track_quat('-Z', 'Y').to_euler()
    scene.camera = cam_obj

    # Filmic / AgX tone mapping
    scene.view_settings.view_transform = 'AgX'
    scene.view_settings.exposure = 0.25

    bpy.ops.render.render(write_still=True)


def export_clean_glb(filepath):
    """Exports all objects except StudioFloor / lights / cameras."""
    bpy.ops.object.select_all(action='DESELECT')
    for obj in bpy.data.objects:
        if obj.name != "StudioFloor" and obj.type in ('MESH', 'EMPTY', 'CURVE'):
            obj.select_set(True)
    bpy.ops.export_scene.gltf(
        filepath=filepath,
        export_format='GLB',
        use_selection=True,
        export_apply=True,
    )


# ---------------------------------------------------------------------------
# Main build pipeline
# ---------------------------------------------------------------------------

def main():
    # ===== ASSET 1: Standalone Modular 8-Stage Gauss Carbine =====
    print("[1/4] Building Modular 8-Stage Gauss Carbine...")
    reset_scene()
    mats = get_materials()
    gun = build_gauss_carbine("Gauss_8Stage", mats, location=(0, 0, 0.12))
    bpy.ops.wm.save_as_mainfile(filepath=os.path.join(OUT_DIR, "gauss_carbine_8stage.blend"))
    export_clean_glb(os.path.join(OUT_DIR, "gauss_carbine_8stage.glb"))
    setup_studio_and_render(
        os.path.join(PREVIEW_DIR, "01_gauss_carbine_8stage.png"),
        cam_loc=(0.32, -1.06, 0.30),
        cam_target=(0.02, 0.0, 0.13),
        lens=60.0,
        samples=48,
    )

    # ===== ASSET 2: DELY-G2 Dual-Gauss 6-Wheel Rover =====
    print("[2/4] Building DELY-G2 Dual-Gauss 6-Wheel Rover...")
    reset_scene()
    mats = get_materials()
    build_dely_g2_rover(mats)
    bpy.ops.wm.save_as_mainfile(filepath=os.path.join(OUT_DIR, "dely_g2_rover.blend"))
    export_clean_glb(os.path.join(OUT_DIR, "dely_g2_rover.glb"))
    setup_studio_and_render(
        os.path.join(PREVIEW_DIR, "02_dely_g2_rover_hero.png"),
        cam_loc=(1.42, -1.32, 0.68),
        cam_target=(0.0, 0.0, 0.39),
        lens=48.0,
        samples=64,
    )
    # Close-up wheel tread & slim profile inspection render
    cam_obj = bpy.data.objects.get("PreviewCam")
    cam_obj.location = (0.72, -0.58, 0.24)
    cam_obj.rotation_euler = (Vector((0.06, -0.23, 0.12)) - Vector((0.72, -0.58, 0.24))).to_track_quat('-Z', 'Y').to_euler()
    bpy.context.scene.render.filepath = os.path.join(PREVIEW_DIR, "05_dely_g2_wheel_closeup.png")
    bpy.ops.render.render(write_still=True)

    # ===== ASSET 3A: H1-POLICY Clean Rest Pose (for rigging/export) =====
    print("[3/4] Building H1-POLICY (Rest Pose GLB)...")
    reset_scene()
    mats = get_materials()
    build_h1_policy(mats, joint_angles={}, armed=True)
    export_clean_glb(os.path.join(OUT_DIR, "h1_policy_rest.glb"))

    # ===== ASSET 3B: H1-POLICY Armed Tactical Ready Pose =====
    print("[3/4] Building H1-POLICY (Tactical Armed Pose)...")
    reset_scene()
    mats = get_materials()
    tactical_pose = {
        "torso": 0.14,
        "left_hip_pitch": -0.22,
        "left_knee": 0.44,
        "left_ankle": -0.22,
        "right_hip_pitch": -0.14,
        "right_knee": 0.32,
        "right_ankle": -0.18,
        "right_shoulder_pitch": -0.35,
        "right_shoulder_roll": -0.10,
        "right_shoulder_yaw": 0.12,
        "right_elbow": 0.32,
        "left_shoulder_pitch": -0.25,
        "left_shoulder_roll": 0.18,
        "left_shoulder_yaw": -0.62,
        "left_elbow": 0.15,
    }
    build_h1_policy(mats, joint_angles=tactical_pose, armed=True)
    bpy.ops.wm.save_as_mainfile(filepath=os.path.join(OUT_DIR, "h1_policy_player.blend"))
    export_clean_glb(os.path.join(OUT_DIR, "h1_policy_armed.glb"))
    setup_studio_and_render(
        os.path.join(PREVIEW_DIR, "03_h1_policy_front.png"),
        cam_loc=(3.10, -2.55, 1.32),
        cam_target=(0.10, 0.0, 0.92),
        lens=48.0,
        samples=56,
    )

    # ===== ASSET 4: Side-by-Side Scale Comparison Sheet (H1-POLICY vs DELY-G2) =====
    print("[4/4] Rendering Scale Lineup (H1-POLICY vs DELY-G2)...")
    reset_scene()
    mats = get_materials()
    h1 = build_h1_policy(mats, joint_angles=tactical_pose, armed=True)
    h1.location.y = 0.55
    rover = build_dely_g2_rover(mats)
    rover.location = (0.35, -0.68, 0.0)
    rover.rotation_euler = (0.0, 0.0, 0.42)
    bpy.ops.wm.save_as_mainfile(filepath=os.path.join(OUT_DIR, "act1_phase1_lineup.blend"))
    setup_studio_and_render(
        os.path.join(PREVIEW_DIR, "04_act1_phase1_lineup.png"),
        cam_loc=(3.45, -2.35, 1.36),
        cam_target=(0.12, -0.05, 0.85),
        lens=46.0,
        samples=56,
    )
    print("DONE! All Phase 1 assets exported and rendered.")


if __name__ == "__main__":
    main()
