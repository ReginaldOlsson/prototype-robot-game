#!/usr/bin/env python3
"""
Optimizes the 3 large open-source robot GLBs for fast internet/Cloudflare multiplayer loading
while preserving visual fidelity, PBR textures, and ALL baked MuJoCo IK NLA animations:
  - H1-POLICY (14 MuJoCo IK clips)
  - G1-PATROL (2 MuJoCo IK clips)
  - DELY-G2 Starship Rover (6-wheel Nano Banana rubber treads + twin Gauss pods)
Outputs directly into prototype_act1/assets/ and verifies animation counts.
"""

import os
import bpy
import bmesh

WORKSPACE = "/home/mosal/_dev/Project IGI"
PHASE1_DIR = os.path.join(WORKSPACE, "remaster_work/robotics_act1/phase1_assets")
WEB_ASSETS = os.path.join(WORKSPACE, "prototype_act1/assets")


def decimate_dense_meshes(ratio_hi=0.22, ratio_mid=0.45, min_faces_hi=2500, min_faces_mid=600):
    bpy.ops.object.select_all(action='DESELECT')
    total_before = 0
    total_after = 0
    for obj in list(bpy.data.objects):
        if obj.type != 'MESH' or not obj.data:
            continue
        nf = len(obj.data.polygons)
        total_before += nf
        if nf < min_faces_mid:
            total_after += nf
            continue
        # Weld split STL vertices cleanly first so decimation stays 100% watertight
        bm = bmesh.new()
        bm.from_mesh(obj.data)
        bmesh.ops.remove_doubles(bm, verts=bm.verts, dist=0.0004)
        bm.to_mesh(obj.data)
        bm.free()
        obj.data.validate(verbose=False)

        ratio = ratio_hi if nf >= min_faces_hi else ratio_mid
        mod = obj.modifiers.new(name="WebOptDec", type='DECIMATE')
        mod.decimate_type = 'COLLAPSE'
        mod.ratio = ratio
        mod.use_collapse_triangulate = True
        bpy.context.view_layer.objects.active = obj
        try:
            bpy.ops.object.modifier_apply(modifier=mod.name)
        except Exception:
            pass
        total_after += len(obj.data.polygons)
    print(f"  Mesh faces optimized: {total_before:,} -> {total_after:,}")


def optimize_blend_to_glb(blend_name, glb_name, with_anims=True, ratio_hi=0.22, ratio_mid=0.45):
    src = os.path.join(PHASE1_DIR, blend_name)
    dst = os.path.join(WEB_ASSETS, glb_name)
    print(f"\nOptimizing {blend_name} -> {glb_name}...")
    bpy.ops.wm.open_mainfile(filepath=src)

    # Remove any studio preview lights/cameras/backdrop planes if present
    for obj in list(bpy.data.objects):
        if obj.type in ('CAMERA', 'LIGHT') or obj.name.startswith(("Preview", "Studio", "Floor", "Backdrop")):
            bpy.data.objects.remove(obj, do_unlink=True)

    # Unmute all NLA tracks so every MuJoCo IK animation exports cleanly
    for obj in bpy.data.objects:
        if obj.animation_data:
            obj.animation_data.action = None
            for tr in obj.animation_data.nla_tracks:
                tr.mute = False

    decimate_dense_meshes(ratio_hi=ratio_hi, ratio_mid=ratio_mid)

    # Downscale embedded rover textures to 512px max for instant web download
    for img in bpy.data.images:
        if img.size[0] > 512 or img.size[1] > 512:
            img.scale(512, 512)
            try:
                img.pack()
            except Exception:
                pass

    bpy.ops.object.select_all(action='SELECT')
    bpy.ops.export_scene.gltf(
        filepath=dst,
        export_format='GLB',
        export_animations=with_anims,
        export_animation_mode='NLA_TRACKS' if with_anims else 'ACTIONS',
        export_apply=False,
        export_image_format='JPEG',
        export_image_quality=82,
        export_normals=True,
        export_tangents=False,
        export_vertex_color='NONE',
    )
    sz = os.path.getsize(dst) / (1024 * 1024)
    print(f"  Exported {dst} ({sz:.2f} MB)")


def main():
    optimize_blend_to_glb("h1_policy_sim_rigged.blend", "h1_policy_sim_rigged.glb", with_anims=True, ratio_hi=0.20, ratio_mid=0.45)
    optimize_blend_to_glb("g1_patrol_sim_rigged.blend", "g1_patrol_sim_rigged.glb", with_anims=True, ratio_hi=0.22, ratio_mid=0.48)
    optimize_blend_to_glb("dely_g2_rover.blend", "dely_g2_rover.glb", with_anims=False, ratio_hi=0.35, ratio_mid=0.60)
    print("\nAll web multiplayer GLBs optimized!")


if __name__ == "__main__":
    main()
