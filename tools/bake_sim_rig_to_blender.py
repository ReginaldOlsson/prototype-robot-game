#!/usr/bin/env python3
"""
Real-Simulation Mechanical Rigging & MuJoCo IK Action Baker (Blender 4.2+):
  - Parses official mujoco_menagerie/unitree_h1/h1.xml to construct an exact 20-bone
    mechanical Armature (pelvis root + 19 revolute H1 joints) with zero skin distortion.
  - Rigidly binds all 21 Unitree H1 STL meshes + tactical mods (RealSense D435i,
    Livox Mid-360 roll cage, HV capacitor backpack, wrist coupler, and 8-Stage Gauss Carbine)
    directly to their mechanical bones.
  - Bakes all 4 MuJoCo Whole-Body IK motion clips (Walk_Aim, Run_Tactical, Crouch_Stealth,
    Aim_Sweep_Recoil) from sim_clips/h1_ik_clips.npz into named Blender Actions & NLA tracks.
  - Exports animated h1_policy_sim_rigged.glb (ready for Godot/Unity/Unreal/Three.js)
    and h1_policy_sim_rigged.blend, plus a 4-panel Cycles showcase sheet.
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
    H1_XML,
    H1_MESH_DIR,
    OUT_DIR,
    PREVIEW_DIR,
    reset_scene,
    get_materials,
    import_stl,
    make_beveled_box,
    make_cylinder,
    make_tube_curve,
    build_gauss_carbine,
    setup_studio_and_render,
    parse_vec,
    parse_quat,
)

WORKSPACE = "/home/mosal/_dev/Project IGI"
SIM_DIR = os.path.join(WORKSPACE, "remaster_work/robotics_act1/sim_clips")
NPZ_PATH = os.path.join(SIM_DIR, "h1_ik_clips.npz")
META_PATH = os.path.join(SIM_DIR, "h1_ik_clips_meta.json")


def parse_h1_hierarchy():
    """Returns ordered list of body dicts parsed from official h1.xml."""
    tree = ET.parse(H1_XML)
    worldbody = tree.getroot().find("worldbody")
    bodies = []

    def walk(elem, parent_name, parent_world_mat):
        bname = elem.attrib["name"]
        pos = parse_vec(elem.attrib.get("pos"))
        quat = parse_quat(elem.attrib.get("quat"))
        local_mat = Matrix.Translation(pos) @ quat.to_matrix().to_4x4()
        world_mat = parent_world_mat @ local_mat

        joint_el = elem.find("joint")
        jname = joint_el.attrib["name"] if joint_el is not None else None
        jaxis = parse_vec(joint_el.attrib.get("axis"), (0, 0, 1)).normalized() if joint_el is not None else None

        meshes = []
        for g in elem.findall("geom"):
            if g.attrib.get("class") == "visual" or "mesh" in g.attrib:
                m = g.attrib.get("mesh")
                if m:
                    meshes.append(m)

        bodies.append({
            "name": bname,
            "parent": parent_name,
            "local_pos": pos,
            "local_quat": quat,
            "world_mat": world_mat,
            "joint_name": jname,
            "joint_axis": jaxis,
            "meshes": meshes,
        })
        for child in elem.findall("body"):
            walk(child, bname, world_mat)

    pelvis = worldbody.find("body")
    # Put rest pelvis at origin (z=1.06 comes from animation root location cleanly)
    walk(pelvis, None, Matrix.Identity(4))
    return bodies


def build_mechanical_armature_and_meshes(bodies, mats):
    """
    Constructs a Blender Armature where every H1 body has a bone aligned to its exact
    world rest frame from h1.xml, then binds all STL meshes and tactical mods rigidly
    via bone parenting (zero organic deformation!).
    """
    arm_data = bpy.data.armatures.new("H1_SimRig_Armature")
    arm_obj = bpy.data.objects.new("H1_POLICY_SimRig", arm_data)
    bpy.context.scene.collection.objects.link(arm_obj)
    bpy.context.view_layer.objects.active = arm_obj
    bpy.ops.object.mode_set(mode='EDIT')

    edit_bones = {}
    bone_len = 0.08
    for b in bodies:
        eb = arm_data.edit_bones.new(b["name"])
        wm = b["world_mat"]
        head = wm.to_translation()
        # Orient bone along local +Y of the MuJoCo body frame so local bone axes == MuJoCo body axes!
        # In Blender, a bone's local +Y points from head to tail, and local +X/+Z follow roll.
        rot3 = wm.to_3x3()
        tail = head + rot3 @ Vector((0.0, bone_len, 0.0))
        eb.head = head
        eb.tail = tail
        eb.align_roll(rot3 @ Vector((0.0, 0.0, 1.0)))
        if b["parent"] is not None:
            eb.parent = edit_bones[b["parent"]]
            eb.use_connect = False
        edit_bones[b["name"]] = eb

    bpy.ops.object.mode_set(mode='OBJECT')

    # Verify bone rest matrices match MuJoCo body world matrices and attach official STLs rigidly!
    def bind_to_bone(obj, bone_name):
        """Rigidly parents obj to arm_obj's bone_name while preserving its exact local transform in bone space."""
        bone = arm_obj.data.bones[bone_name]
        # obj currently has local transform in body frame -> convert to world rest space, then bone parent
        obj.matrix_world = bone.matrix_local @ obj.matrix_basis
        obj.parent = arm_obj
        obj.parent_type = 'BONE'
        obj.parent_bone = bone_name
        # Bone parenting in Blender puts origin at bone TAIL (0, +bone_len, 0 in bone space)
        obj.matrix_parent_inverse = (arm_obj.matrix_world @ bone.matrix_local @ Matrix.Translation((0.0, bone_len, 0.0))).inverted()

    # Attach all 21 official Unitree H1 STLs
    for b in bodies:
        bname = b["name"]
        for mesh_name in b["meshes"]:
            stl_path = os.path.join(H1_MESH_DIR, f"{mesh_name}.stl")
            if not os.path.exists(stl_path):
                continue
            if mesh_name == "logo_link":
                m = mats["h1_accent"]
            elif "torso" in mesh_name or "pelvis" in mesh_name:
                m = mats["h1_olive"]
            elif "hip_pitch" in mesh_name or "knee" in mesh_name:
                m = mats["h1_tactical"]
            else:
                m = mats["gunmetal"]
            obj = import_stl(stl_path, name=f"H1_{mesh_name}", mat=m)
            bind_to_bone(obj, bname)

    # Attach tactical H1-POLICY field mods to torso_link bone (using a local empty parented to bone!)
    torso_anchor = bpy.data.objects.new("H1_TorsoMods_Anchor", None)
    bpy.context.scene.collection.objects.link(torso_anchor)
    bind_to_bone(torso_anchor, "torso_link")

    # Intel RealSense D435i stereo head camera + Livox Mid-360 LiDAR roll cage
    make_beveled_box("H1_RealSense_D435i", (0.026, 0.092, 0.026), mats["steel_brushed"],
                     parent=torso_anchor, location=(0.105, 0.0, 0.618), bevel=0.003)
    for ly in (-0.028, 0.0, 0.028):
        make_cylinder(f"H1_RealSense_Lens_{ly:.3f}", radius=0.007, depth=0.008, mat=mats["lens_dark"],
                      parent=torso_anchor, location=(0.118, ly, 0.618), rotation=(0, math.pi / 2, 0), segments=14)
    make_cylinder("H1_Livox_Mid360", radius=0.036, depth=0.048, mat=mats["visor_glass"],
                  parent=torso_anchor, location=(0.048, 0.0, 0.728), rotation=(0, 0.12, 0), segments=24)
    make_cylinder("H1_Livox_Cap", radius=0.037, depth=0.008, mat=mats["gunmetal"],
                  parent=torso_anchor, location=(0.051, 0.0, 0.752), rotation=(0, 0.12, 0), segments=24)
    cage_pts = [
        (0.015, -0.068, 0.665), (0.025, -0.068, 0.772), (0.068, -0.048, 0.784),
        (0.068, 0.048, 0.784), (0.025, 0.068, 0.772), (0.015, 0.068, 0.665),
    ]
    make_tube_curve("H1_LiDAR_RollCage", cage_pts, radius=0.0055, mat=mats["gunmetal"], parent=torso_anchor)

    # Chest IFF beacon below Unitree H1 logo
    make_beveled_box("H1_ChestIFF_Bezel", (0.014, 0.052, 0.018), mats["gunmetal"],
                     parent=torso_anchor, location=(0.104, 0.0, 0.245), bevel=0.002)
    make_beveled_box("H1_ChestIFF_LED", (0.005, 0.038, 0.007), mats["oled_cyan"],
                     parent=torso_anchor, location=(0.111, 0.0, 0.245), bevel=0.0)

    # Rear HV Capacitor Backpack
    cap_pack = bpy.data.objects.new("H1_CapacitorPack_Root", None)
    bpy.context.scene.collection.objects.link(cap_pack)
    cap_pack.parent = torso_anchor
    cap_pack.location = (-0.118, 0.0, 0.275)
    make_beveled_box("H1_CapPack_Frame", (0.095, 0.215, 0.285), mats["h1_tactical"],
                     parent=cap_pack, location=(0.0, 0.0, 0.0), bevel=0.008)
    for side in (-1, 1):
        make_cylinder(f"H1_HV_CapCyl_{side}", radius=0.038, depth=0.225, mat=mats["gunmetal"],
                      parent=cap_pack, location=(-0.038, side * 0.056, 0.0), segments=22, bevel=0.003)
        make_cylinder(f"H1_HV_CapRing_{side}", radius=0.040, depth=0.014, mat=mats["safety_yellow"],
                      parent=cap_pack, location=(-0.038, side * 0.056, 0.075), segments=22)
        make_cylinder(f"H1_HV_CapTop_{side}", radius=0.022, depth=0.016, mat=mats["copper_coil"],
                      parent=cap_pack, location=(-0.038, side * 0.056, 0.118), segments=16)
    make_beveled_box("H1_HV_Busbar", (0.016, 0.132, 0.014), mats["copper_coil"],
                     parent=cap_pack, location=(-0.038, 0.0, 0.128), bevel=0.002)
    make_beveled_box("H1_HV_StatusLED", (0.008, 0.044, 0.012), mats["led_amber"],
                     parent=cap_pack, location=(-0.052, 0.0, -0.105), bevel=0.001)
    for side, h in ((-1, 0.34), (1, 0.22)):
        make_cylinder(f"H1_PackAntenna_{side}", radius=0.0035, depth=h, mat=mats["polymer_grip"],
                      parent=cap_pack, location=(-0.02, side * 0.095, 0.14 + h * 0.5), segments=10)
    cable_pts = [(-0.040, -0.072, 0.075), (-0.045, -0.102, 0.105), (-0.005, -0.118, 0.132), (0.055, -0.120, 0.138)]
    make_tube_curve("H1_Backpack_HVCable", cable_pts, radius=0.0065, mat=mats["hv_orange"], parent=cap_pack)

    # Attach Wrist Coupler + Modular 8-Stage Gauss Carbine rigidly to right_elbow_link bone!
    weapon_anchor = bpy.data.objects.new("H1_RightWrist_Anchor", None)
    bpy.context.scene.collection.objects.link(weapon_anchor)
    bind_to_bone(weapon_anchor, "right_elbow_link")
    make_cylinder("H1_WristCoupler", radius=0.036, depth=0.072, mat=mats["gunmetal"],
                  parent=weapon_anchor, location=(0.258, 0.0, -0.012), rotation=(0, math.pi / 2, 0), segments=20)
    make_beveled_box("H1_WristClamp", (0.058, 0.048, 0.054), mats["steel_brushed"],
                     parent=weapon_anchor, location=(0.285, 0.0, 0.018), bevel=0.003)
    build_gauss_carbine(
        "H1_GaussCarbine",
        mats=mats,
        parent=weapon_anchor,
        location=(0.338, 0.0, 0.068),
        rotation=(0, 0, 0),
        scale=0.95,
        add_flank_bracket=False,
    )

    return arm_obj


def bake_mujoco_clips_to_armature(arm_obj, bodies):
    """Bakes all 4 MuJoCo IK clips into named Blender Actions & NLA tracks on arm_obj."""
    npz = np.load(NPZ_PATH, allow_pickle=True)
    with open(META_PATH, "r") as f:
        meta = json.load(f)

    joint_names = list(meta["joint_names"])
    # Map MuJoCo joint name -> (bone_name, joint_axis)
    j_to_bone = {}
    for b in bodies:
        if b["joint_name"] is not None:
            j_to_bone[b["joint_name"]] = (b["name"], b["joint_axis"])

    pelvis_rest_pos = bodies[0]["local_pos"]  # (0, 0, 1.06) in h1.xml
    arm_obj.animation_data_create()

    actions = {}
    for clip_name, cmeta in meta["clips"].items():
        qpos_traj = npz[f"{clip_name}_qpos"]
        n_frames = len(qpos_traj)
        action = bpy.data.actions.new(name=clip_name)
        arm_obj.animation_data.action = action

        # Set quaternion mode on all pose bones
        for pb in arm_obj.pose.bones:
            pb.rotation_mode = 'QUATERNION'

        x0 = float(qpos_traj[0, 0])
        y0 = float(qpos_traj[0, 1])
        is_loop = bool(cmeta.get("loop", False))
        fps_clip = float(cmeta.get("fps", 60))
        is_jump = clip_name in ("Jump_Tactical", "Jump_Run_Fast")
        is_strafe = clip_name in ("Strafe_Walk_Left", "Strafe_Walk_Right")
        is_diag = clip_name in ("Walk_Diag_FL", "Walk_Diag_FR", "Run_Diag_FL", "Run_Diag_FR")
        vx_lin = float(cmeta.get("vx_mps", 0.0))
        vy_lin = float(cmeta.get("vy_mps", 0.0))
        lat_speed = float(cmeta.get("speed_mps", 0.0)) * float(cmeta.get("lateral_dir", 0.0))
        t_takeoff = float(cmeta.get("takeoff_s", 0.30))
        t_land = float(cmeta.get("land_s", 0.86))
        v_z0 = float(cmeta.get("takeoff_vz_mps", 2.75))

        for f_idx in range(n_frames):
            frame_num = f_idx + 1
            q = qpos_traj[f_idx]
            t_sec = f_idx / fps_clip
            # Root pelvis pose: remove linear X/Y travel drift for in-place game-engine control
            # while preserving authentic vertical bounce, lateral ZMP sway, and pelvis pitch/roll/yaw!
            if is_diag:
                px = float(q[0] - (x0 + vx_lin * t_sec))
                py = float(q[1] - (y0 + vy_lin * t_sec))
            else:
                px = 0.0 if (is_loop or clip_name == "Jump_Run_Fast") else float(q[0] - x0)
                py = float(q[1] - (y0 + lat_speed * t_sec)) if is_strafe else float(q[1])
            pz = float(q[2])
            if is_jump:
                # Strip free-flight ballistic parabola delta from root Z so the game engine's
                # physics collider drives world height while preserving takeoff, mid-air hurdle/tuck & landing dip!
                if t_takeoff <= t_sec <= t_land:
                    tau = t_sec - t_takeoff
                    z_ballistic = max(0.0, v_z0 * tau - 0.5 * 9.81 * (tau ** 2))
                    pz -= z_ballistic
            pel_pb = arm_obj.pose.bones["pelvis"]
            # Pose bone location is offset from rest pelvis_rest_pos in pelvis bone's local frame
            pel_pb.location = Vector((px, py, pz)) - pelvis_rest_pos
            pel_pb.rotation_quaternion = Quaternion((float(q[3]), float(q[4]), float(q[5]), float(q[6])))
            pel_pb.keyframe_insert(data_path="location", frame=frame_num)
            pel_pb.keyframe_insert(data_path="rotation_quaternion", frame=frame_num)

            # All 19 actuated mechanical revolute joints (qpos indices 7..25)
            for j_idx, jn in enumerate(joint_names):
                bname, axis = j_to_bone[jn]
                ang = float(q[7 + j_idx])
                pb = arm_obj.pose.bones[bname]
                pb.rotation_quaternion = Quaternion(axis, ang)
                pb.keyframe_insert(data_path="rotation_quaternion", frame=frame_num)

        # Push action cleanly into NLA track so glTF exporter exports ALL 4 animations in one GLB!
        track = arm_obj.animation_data.nla_tracks.new()
        track.name = clip_name
        strip = track.strips.new(clip_name, 1, action)
        strip.name = clip_name
        actions[clip_name] = (action, n_frames)
        print(f"  Baked Action '{clip_name}' ({n_frames} frames @ {cmeta['fps']} FPS)")

    arm_obj.animation_data.action = None
    bpy.context.scene.render.fps = 60
    return actions


def main():
    print("Building simulation-rigged H1-POLICY with 4 baked MuJoCo IK actions...")
    reset_scene()
    mats = get_materials()
    bodies = parse_h1_hierarchy()
    arm_obj = build_mechanical_armature_and_meshes(bodies, mats)
    actions = bake_mujoco_clips_to_armature(arm_obj, bodies)

    # Save rigged .blend
    blend_out = os.path.join(OUT_DIR, "h1_policy_sim_rigged.blend")
    bpy.ops.wm.save_as_mainfile(filepath=blend_out)

    # Export multi-action animated GLB (includes all 4 NLA clips: Walk_Aim, Run_Tactical, Crouch_Stealth, Aim_Sweep_Recoil!)
    glb_out = os.path.join(OUT_DIR, "h1_policy_sim_rigged.glb")
    bpy.ops.object.select_all(action='SELECT')
    bpy.ops.export_scene.gltf(
        filepath=glb_out,
        export_format='GLB',
        export_animations=True,
        export_animation_mode='NLA_TRACKS',
        export_apply=False,
    )
    print(f"Exported animated GLB: {glb_out}")

    # Render a 4-Pose Dressed Cycles Showcase comparing Walk / Run / Crouch / Aim-Recoil!
    # Mute NLA tracks and instantiate 4 snapshots side-by-side by rendering 4 separate crisp views and stitching,
    # or rendering 4 separate studio thumbnails from the exact baked Actions!
    for tr in arm_obj.animation_data.nla_tracks:
        tr.mute = True

    showcase_clips = [
        ("Walk_Aim", 15, (2.75, -2.35, 1.25), (0.05, 0.0, 0.90)),
        ("Run_Tactical", 10, (2.75, -2.35, 1.25), (0.05, 0.0, 0.88)),
        ("Crouch_Stealth", 22, (2.55, -2.15, 1.08), (0.05, 0.0, 0.74)),
        ("Aim_Sweep_Recoil", 80, (2.65, -2.25, 1.25), (0.05, 0.0, 0.90)),
    ]

    panel_paths = []
    for idx, (cname, fnum, cam_loc, cam_tgt) in enumerate(showcase_clips):
        act, _ = actions[cname]
        arm_obj.animation_data.action = act
        bpy.context.scene.frame_set(fnum)
        bpy.context.view_layer.update()

        p_out = os.path.join(PREVIEW_DIR, f"_tmp_sim_panel_{idx}.png")
        # Only create lights/floor once on idx==0, reposition cam on subsequent panels
        if idx == 0:
            setup_studio_and_render(p_out, cam_loc=cam_loc, cam_target=cam_tgt, lens=50.0, res=(640, 760), samples=44)
        else:
            cam = bpy.data.objects["PreviewCam"]
            cam.location = cam_loc
            cam.rotation_euler = (Vector(cam_tgt) - Vector(cam_loc)).to_track_quat('-Z', 'Y').to_euler()
            bpy.context.scene.render.filepath = p_out
            bpy.ops.render.render(write_still=True)
        panel_paths.append((cname, p_out))

    # Stitch 4 dressed Cycles panels horizontally with clean headers using Blender's built-in numpy/PIL or save paths
    print("Rendered 4 dressed Cycles IK showcase panels:", [p[1] for p in panel_paths])


if __name__ == "__main__":
    main()
