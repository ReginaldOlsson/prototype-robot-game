#!/usr/bin/env python3
"""
Renders a smooth 90-frame (24 FPS, 3.75s) dressed Blender 4.2 Cycles OptiX showcase reel
of H1-POLICY (executing baked MuJoCo Whole-Body IK Walk_Aim, Run_Tactical, Aim_Sweep_Recoil)
alongside DELY-G2 Dual-Gauss 6-Wheel Rover (with spinning slim Nano Banana rubber wheels!).
"""

import math
import os
import sys

import bpy
from mathutils import Vector

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from build_act1_phase1_assets import (
    OUT_DIR,
    PREVIEW_DIR,
    reset_scene,
    get_materials,
    make_mat,
    build_dely_g2_rover,
)
from bake_sim_rig_to_blender import (
    parse_h1_hierarchy,
    build_mechanical_armature_and_meshes,
    bake_mujoco_clips_to_armature,
)

FRAME_DIR = os.path.join(PREVIEW_DIR, "_reel_frames")
os.makedirs(FRAME_DIR, exist_ok=True)


def setup_fast_cycles(res=(768, 512), samples=18):
    scene = bpy.context.scene
    scene.render.engine = 'CYCLES'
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
    scene.cycles.max_bounces = 4
    scene.cycles.diffuse_bounces = 2
    scene.cycles.glossy_bounces = 2
    scene.render.resolution_x = res[0]
    scene.render.resolution_y = res[1]
    scene.render.resolution_percentage = 100
    scene.render.image_settings.file_format = 'PNG'
    scene.view_settings.view_transform = 'AgX'
    scene.view_settings.exposure = 0.25

    world = bpy.data.worlds.new("ReelWorld")
    scene.world = world
    world.use_nodes = True
    bg = world.node_tree.nodes.get("Background")
    bg.inputs["Color"].default_value = (0.12, 0.14, 0.16, 1.0)
    bg.inputs["Strength"].default_value = 0.85

    # Ground floor with procedural subtle concrete/grid lines so motion & speed read vividly!
    floor_mat = bpy.data.materials.new("ProvingGround_Floor")
    floor_mat.use_nodes = True
    nt = floor_mat.node_tree
    nodes = nt.nodes
    links = nt.links
    bsdf = nodes.get("Principled BSDF")
    bsdf.inputs["Roughness"].default_value = 0.78

    tc = nodes.new("ShaderNodeTexCoord")
    mapping = nodes.new("ShaderNodeMapping")
    mapping.name = "FloorScrollMap"
    links.new(tc.outputs["Object"], mapping.inputs["Vector"])

    checker = nodes.new("ShaderNodeTexChecker")
    checker.inputs["Scale"].default_value = 18.0
    checker.inputs["Color1"].default_value = (0.16, 0.17, 0.18, 1.0)
    checker.inputs["Color2"].default_value = (0.21, 0.22, 0.23, 1.0)
    links.new(mapping.outputs["Vector"], checker.inputs["Vector"])
    links.new(checker.outputs["Color"], bsdf.inputs["Base Color"])

    bpy.ops.mesh.primitive_plane_add(size=18.0, location=(0, 0, -0.002))
    floor = bpy.context.active_object
    floor.name = "ProvingGroundFloor"
    floor.data.materials.append(floor_mat)

    def add_light(name, loc, tgt, energy, size, color=(1, 1, 1)):
        ldata = bpy.data.lights.new(name=name, type='AREA')
        ldata.energy = energy
        ldata.size = size
        ldata.color = color
        lobj = bpy.data.objects.new(name=name, object_data=ldata)
        scene.collection.objects.link(lobj)
        lobj.location = loc
        lobj.rotation_euler = (Vector(tgt) - Vector(loc)).to_track_quat('-Z', 'Y').to_euler()

    add_light("Key", (2.8, -2.5, 3.2), (0, 0, 0.8), 400.0, 2.4, (1.0, 0.96, 0.90))
    add_light("Fill", (-2.6, -2.2, 2.0), (0, 0, 0.8), 165.0, 3.0, (0.80, 0.89, 1.0))
    add_light("Rim", (-2.0, 3.0, 2.5), (0, 0, 0.8), 280.0, 2.0, (0.95, 0.98, 1.0))

    cam_data = bpy.data.cameras.new("ReelCam")
    cam_data.lens = 46.0
    cam_obj = bpy.data.objects.new("ReelCam", cam_data)
    scene.collection.objects.link(cam_obj)
    scene.camera = cam_obj
    return cam_obj, mapping


def main():
    reset_scene()
    mats = get_materials()
    bodies = parse_h1_hierarchy()
    arm_obj = build_mechanical_armature_and_meshes(bodies, mats)
    actions = bake_mujoco_clips_to_armature(arm_obj, bodies)

    # Mute NLA so we drive active Action cleanly per segment
    for tr in arm_obj.animation_data.nla_tracks:
        tr.mute = True

    arm_obj.location = (0.0, 0.42, 0.0)

    # Build DELY-G2 Dual-Gauss 6-Wheel Rover alongside H1-POLICY
    rover = build_dely_g2_rover(mats)
    rover.location = (0.28, -0.56, 0.0)

    # Grab all 6 wheel root empties so we spin them physically at omega = v / r!
    wheel_roots = [o for o in bpy.data.objects if o.name.startswith("Wheel_") and o.name.endswith("_Root")]

    cam_obj, floor_map = setup_fast_cycles(res=(768, 512), samples=18)

    # 3 showcase segments @ 24 FPS (total 90 frames = 3.75s):
    #   0..29 : Walk_Aim (1.15 m/s)
    #   30..59: Run_Tactical (2.85 m/s)
    #   60..89: Aim_Sweep_Recoil (standing combat sweep + recoil)
    n_total = 90
    dt = 1.0 / 24.0
    floor_x = 0.0
    wheel_angle = 0.0
    wheel_r = 0.112

    for k in range(n_total):
        if k < 30:
            clip_name = "Walk_Aim"
            act, nf = actions[clip_name]
            arm_obj.animation_data.action = act
            # 1.25s = 1.25 walk cycles -> map cleanly onto 60-frame action
            src_f = int(((k / 24.0) * 60.0) % nf) + 1
            speed = 1.15
            rover.rotation_euler.z = 0.06 * math.sin(2.0 * math.pi * k / 30.0)
        elif k < 60:
            clip_name = "Run_Tactical"
            act, nf = actions[clip_name]
            arm_obj.animation_data.action = act
            src_f = int((((k - 30) / 24.0) * 60.0) % nf) + 1
            speed = 2.85
            rover.rotation_euler.z = 0.0
        else:
            clip_name = "Aim_Sweep_Recoil"
            act, nf = actions[clip_name]
            arm_obj.animation_data.action = act
            # Span full 144-frame aim sweep + 3 Gauss shots across frames 60..89 (30 frames)
            u = (k - 60) / 29.0
            src_f = min(nf, max(1, int(round(u * (nf - 1))) + 1))
            speed = 0.0
            # Rover pivots cleanly on its 6 wheels to track the same target!
            rover.rotation_euler.z = 0.28 * math.sin(math.pi * u)

        bpy.context.scene.frame_set(src_f)

        # Scroll ground texture opposite to forward speed + spin all 6 slim rubber wheels physically!
        floor_x += speed * dt
        wheel_angle += (speed * dt) / wheel_r
        floor_map.inputs["Location"].default_value = (floor_x * 0.16, 0.0, 0.0)
        for wr in wheel_roots:
            wr.rotation_euler = (0.0, wheel_angle, 0.0)

        # Smooth subtle camera orbit across the 90 frames
        az = -0.68 + 0.34 * math.sin(math.pi * k / (n_total - 1))
        dist = 3.65
        cam_loc = Vector((dist * math.cos(az), dist * math.sin(az), 1.32))
        cam_tgt = Vector((0.12, -0.04, 0.78))
        cam_obj.location = cam_loc
        cam_obj.rotation_euler = (cam_tgt - cam_loc).to_track_quat('-Z', 'Y').to_euler()

        bpy.context.scene.render.filepath = os.path.join(FRAME_DIR, f"frame_{k:04d}.png")
        bpy.ops.render.render(write_still=True)

    print("Rendered all 90 dressed animation frames!")


if __name__ == "__main__":
    main()
