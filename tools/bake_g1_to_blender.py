#!/usr/bin/env python3
"""
Builds dressed G1-PATROL (Unitree G1 Light COTS Perimeter Humanoid) in Blender 4.2+:
  - Parses official mujoco_menagerie/unitree_g1/g1.xml (29-DoF real humanoid)
  - Builds a 30-bone rigid mechanical armature & binds all official Unitree G1 STLs
  - Applies proving-ground tactical paint (weathered depot-grey, high-vis yellow/orange
    security shoulder bands, glowing amber/red forehead optical sensor bar)
  - Mounts a compact 4-Stage Gauss PDW (shortened 4-coil modular variant!) on right_wrist_yaw_link
  - Bakes G1_Patrol_Walk and G1_Combat_Aim from MuJoCo IK into g1_patrol_sim_rigged.glb
"""

import json
import math
import os
import sys
import xml.etree.ElementTree as ET

import bpy
import numpy as np
from mathutils import Vector, Matrix, Quaternion

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from build_act1_phase1_assets import (
    SOURCES_DIR,
    OUT_DIR,
    PREVIEW_DIR,
    reset_scene,
    get_materials,
    make_mat,
    import_stl,
    make_beveled_box,
    make_cylinder,
    setup_studio_and_render,
    parse_vec,
    parse_quat,
)

WORKSPACE = "/home/mosal/_dev/Project IGI"
G1_DIR = os.path.join(SOURCES_DIR, "mujoco_menagerie/unitree_g1")
G1_XML = os.path.join(G1_DIR, "g1.xml")
G1_MESH_DIR = os.path.join(G1_DIR, "assets")
SIM_DIR = os.path.join(WORKSPACE, "remaster_work/robotics_act1/sim_clips")
NPZ_PATH = os.path.join(SIM_DIR, "g1_ik_clips.npz")
META_PATH = os.path.join(SIM_DIR, "g1_ik_clips_meta.json")


def build_gauss_pdw_4stage(name_prefix, mats, parent, location=(0, 0, 0), rotation=(0, 0, 0)):
    """Compact 4-Stage Gauss PDW (~0.34m long) carried by G1-PATROL security humanoids."""
    root = bpy.data.objects.new(f"{name_prefix}_Root", None)
    bpy.context.scene.collection.objects.link(root)
    root.parent = parent
    root.location = location
    root.rotation_euler = rotation

    make_cylinder(f"{name_prefix}_Barrel", radius=0.007, depth=0.28, mat=mats["steel_brushed"],
                  parent=root, location=(0.08, 0.0, 0.036), rotation=(0, math.pi / 2, 0), segments=14)
    # 4 exposed copper solenoid stages
    for i in range(4):
        cx = 0.01 + i * 0.040
        make_cylinder(f"{name_prefix}_Coil_{i+1}", radius=0.017, depth=0.024, mat=mats["copper_coil"],
                      parent=root, location=(cx, 0.0, 0.036), rotation=(0, math.pi / 2, 0), segments=18)
        make_beveled_box(f"{name_prefix}_Stator_{i+1}", (0.010, 0.040, 0.040), mats["laminate_iron"],
                         parent=root, location=(cx + 0.020, 0.0, 0.036), bevel=0.001)
    # Compact dark shroud, top rail, rear battery block, and pistol grip
    make_beveled_box(f"{name_prefix}_Top", (0.28, 0.040, 0.018), mats["polymer_dark"],
                     parent=root, location=(0.06, 0.0, 0.064), bevel=0.002)
    make_beveled_box(f"{name_prefix}_Bot", (0.24, 0.042, 0.022), mats["polymer_dark"],
                     parent=root, location=(0.08, 0.0, 0.008), bevel=0.002)
    make_beveled_box(f"{name_prefix}_Muzzle", (0.036, 0.048, 0.085), mats["gunmetal"],
                     parent=root, location=(0.21, 0.0, 0.026), bevel=0.003)
    make_beveled_box(f"{name_prefix}_LED", (0.010, 0.050, 0.006), mats["led_amber"],
                     parent=root, location=(0.21, 0.0, 0.052), bevel=0.0)
    make_beveled_box(f"{name_prefix}_Rear", (0.11, 0.046, 0.078), mats["polymer_dark"],
                     parent=root, location=(-0.08, 0.0, 0.030), bevel=0.003)
    make_beveled_box(f"{name_prefix}_Grip", (0.036, 0.028, 0.088), mats["polymer_grip"],
                     parent=root, location=(-0.01, 0.0, -0.038), rotation=(0, -0.25, 0), bevel=0.003)
    return root


def parse_g1_hierarchy():
    tree = ET.parse(G1_XML)
    root = tree.getroot()
    mesh_map = {}
    for m_el in root.find("asset").findall("mesh"):
        fname = m_el.attrib["file"]
        mname = m_el.attrib.get("name", os.path.splitext(fname)[0])
        mesh_map[mname] = fname

    bodies = []

    def walk(elem, parent_name, parent_wmat):
        bname = elem.attrib["name"]
        pos = parse_vec(elem.attrib.get("pos"))
        quat = parse_quat(elem.attrib.get("quat"))
        wmat = parent_wmat @ (Matrix.Translation(pos) @ quat.to_matrix().to_4x4())
        j_el = elem.find("joint")
        jname = j_el.attrib["name"] if j_el is not None else None
        jaxis = parse_vec(j_el.attrib.get("axis"), (0, 0, 1)).normalized() if j_el is not None else None

        meshes = []
        for g in elem.findall("geom"):
            if g.attrib.get("class") == "visual":
                mref = g.attrib.get("mesh")
                if mref and mref in mesh_map:
                    gpos = parse_vec(g.attrib.get("pos"))
                    gquat = parse_quat(g.attrib.get("quat"))
                    meshes.append((mref, mesh_map[mref], g.attrib.get("material", "metal"), gpos, gquat))

        bodies.append({
            "name": bname, "parent": parent_name, "local_pos": pos, "local_quat": quat,
            "world_mat": wmat, "joint_name": jname, "joint_axis": jaxis, "meshes": meshes,
        })
        for ch in elem.findall("body"):
            walk(ch, bname, wmat)

    pelvis = root.find("worldbody").find("body")
    walk(pelvis, None, Matrix.Identity(4))
    return bodies


def main():
    reset_scene()
    mats = get_materials()
    mats["g1_shell"] = make_mat("G1_Depot_Grey", (0.44, 0.46, 0.48), metallic=0.25, roughness=0.46)
    mats["g1_dark"] = make_mat("G1_Joint_Dark", (0.10, 0.11, 0.12), metallic=0.65, roughness=0.40)
    mats["g1_security_orange"] = make_mat("G1_Security_Band", (0.90, 0.42, 0.06), metallic=0.05, roughness=0.38)

    bodies = parse_g1_hierarchy()
    arm_data = bpy.data.armatures.new("G1_Patrol_Armature")
    arm_obj = bpy.data.objects.new("G1_PATROL_SimRig", arm_data)
    bpy.context.scene.collection.objects.link(arm_obj)
    bpy.context.view_layer.objects.active = arm_obj
    bpy.ops.object.mode_set(mode='EDIT')

    edit_bones = {}
    bone_len = 0.06
    for b in bodies:
        eb = arm_data.edit_bones.new(b["name"])
        wm = b["world_mat"]
        head = wm.to_translation()
        rot3 = wm.to_3x3()
        eb.head = head
        eb.tail = head + rot3 @ Vector((0.0, bone_len, 0.0))
        eb.align_roll(rot3 @ Vector((0.0, 0.0, 1.0)))
        if b["parent"] is not None:
            eb.parent = edit_bones[b["parent"]]
            eb.use_connect = False
        edit_bones[b["name"]] = eb
    bpy.ops.object.mode_set(mode='OBJECT')

    def bind_to_bone(obj, bone_name):
        bone = arm_obj.data.bones[bone_name]
        obj.matrix_world = bone.matrix_local @ obj.matrix_basis
        obj.parent = arm_obj
        obj.parent_type = 'BONE'
        obj.parent_bone = bone_name
        obj.matrix_parent_inverse = (arm_obj.matrix_world @ bone.matrix_local @ Matrix.Translation((0.0, bone_len, 0.0))).inverted()

    # Bind official Unitree G1 STLs (with exact per-geom pos/quat offsets + light decimation for fast WebGL!)
    for b in bodies:
        for mref, fname, mat_hint, gpos, gquat in b["meshes"]:
            stl_path = os.path.join(G1_MESH_DIR, fname)
            if not os.path.exists(stl_path):
                continue
            if "shoulder_roll" in mref or "logo" in mref:
                mat = mats["g1_security_orange"]  # High-vis proving-ground security shoulder bands!
            elif mat_hint == "black" or "ankle" in mref or "rubber_hand" in mref or "head" in mref:
                mat = mats["g1_dark"]
            else:
                mat = mats["g1_shell"]
            obj = import_stl(stl_path, name=f"G1_{mref}", mat=mat, location=gpos)
            obj.rotation_mode = 'QUATERNION'
            obj.rotation_quaternion = gquat
            bpy.context.view_layer.update()
            # Keep WebGL polycount fast & crisp (~35% decimate on dense raw CAD STLs)
            if len(obj.data.polygons) > 1200:
                dec = obj.modifiers.new(name="WebGLDecimate", type='DECIMATE')
                dec.ratio = 0.35
                bpy.context.view_layer.objects.active = obj
                bpy.ops.object.modifier_apply(modifier="WebGLDecimate")
            bind_to_bone(obj, b["name"])

    # Add glowing red security visor lens tucked cleanly inside G1 head cavity + rear battery pack on torso_link
    torso_anchor = bpy.data.objects.new("G1_TorsoMods", None)
    bpy.context.scene.collection.objects.link(torso_anchor)
    bind_to_bone(torso_anchor, "torso_link")
    make_beveled_box("G1_VisorBar", (0.014, 0.056, 0.014), mats["led_red"],
                     parent=torso_anchor, location=(0.048, 0.0, 0.422), bevel=0.002)
    make_beveled_box("G1_SecurityPack", (0.075, 0.165, 0.215), mats["g1_dark"],
                     parent=torso_anchor, location=(-0.095, 0.0, 0.185), bevel=0.006)
    make_beveled_box("G1_SecurityStripe", (0.078, 0.168, 0.022), mats["safety_yellow"],
                     parent=torso_anchor, location=(-0.095, 0.0, 0.245), bevel=0.002)

    # Mount Compact 4-Stage Gauss PDW to right_wrist_yaw_link!
    w_anchor = bpy.data.objects.new("G1_PDW_Anchor", None)
    bpy.context.scene.collection.objects.link(w_anchor)
    bind_to_bone(w_anchor, "right_wrist_yaw_link")
    build_gauss_pdw_4stage("G1_GaussPDW", mats, parent=w_anchor, location=(0.09, 0.0, 0.045))

    # Bake MuJoCo IK clips (G1_Patrol_Walk & G1_Combat_Aim) into NLA tracks
    npz = np.load(NPZ_PATH, allow_pickle=True)
    with open(META_PATH, "r") as f:
        meta = json.load(f)

    joint_names = list(meta["joint_names"])
    j_to_bone = {b["joint_name"]: (b["name"], b["joint_axis"]) for b in bodies if b["joint_name"]}
    pelvis_rest = bodies[0]["local_pos"]

    arm_obj.animation_data_create()
    for pb in arm_obj.pose.bones:
        pb.rotation_mode = 'QUATERNION'

    for cname, cmeta in meta["clips"].items():
        traj = npz[f"{cname}_qpos"]
        act = bpy.data.actions.new(name=cname)
        arm_obj.animation_data.action = act
        for f_idx, q in enumerate(traj):
            fnum = f_idx + 1
            pb_p = arm_obj.pose.bones["pelvis"]
            pb_p.location = Vector((0.0, float(q[1]), float(q[2]))) - pelvis_rest
            pb_p.rotation_quaternion = Quaternion((float(q[3]), float(q[4]), float(q[5]), float(q[6])))
            pb_p.keyframe_insert(data_path="location", frame=fnum)
            pb_p.keyframe_insert(data_path="rotation_quaternion", frame=fnum)
            for j_i, jn in enumerate(joint_names):
                bname, axis = j_to_bone[jn]
                pb = arm_obj.pose.bones[bname]
                pb.rotation_quaternion = Quaternion(axis, float(q[7 + j_i]))
                pb.keyframe_insert(data_path="rotation_quaternion", frame=fnum)
        tr = arm_obj.animation_data.nla_tracks.new()
        tr.name = cname
        tr.strips.new(cname, 1, act).name = cname
        print(f"  Baked G1 Action '{cname}' ({len(traj)} frames)")

    arm_obj.animation_data.action = None
    bpy.context.scene.render.fps = 30

    blend_out = os.path.join(OUT_DIR, "g1_patrol_sim_rigged.blend")
    glb_out = os.path.join(OUT_DIR, "g1_patrol_sim_rigged.glb")
    bpy.ops.wm.save_as_mainfile(filepath=blend_out)
    bpy.ops.object.select_all(action='SELECT')
    bpy.ops.export_scene.gltf(
        filepath=glb_out,
        export_format='GLB',
        export_animations=True,
        export_animation_mode='NLA_TRACKS',
        export_apply=False,
    )
    print("Exported G1-PATROL animated GLB:", glb_out)

    # Render crisp studio preview of G1-PATROL!
    arm_obj.animation_data.nla_tracks[0].mute = True
    arm_obj.animation_data.nla_tracks[1].mute = True
    arm_obj.animation_data.action = bpy.data.actions["G1_Patrol_Walk"]
    bpy.context.scene.frame_set(8)
    setup_studio_and_render(
        os.path.join(PREVIEW_DIR, "08_g1_patrol_hero.png"),
        cam_loc=(2.15, -1.75, 1.02),
        cam_target=(0.05, 0.0, 0.72),
        lens=50.0,
        res=(960, 820),
        samples=44,
    )


if __name__ == "__main__":
    main()
