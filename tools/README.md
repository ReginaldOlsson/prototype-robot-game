# Asset, MuJoCo IK & Blender Rigging Tools (`tools/`)

Offline Python & Blender scripts used to build the 3D robot models, solve physically grounded whole-body animations in **MuJoCo**, construct rigid mechanical armatures in **Blender**, and export optimized `.glb` assets for the WebGL game in [`../assets/`](../assets/).

> **Path Note:** Several scripts in this folder still define `WORKSPACE` / `ROOT` path constants pointing to the original development directory where external CAD/MJCF repositories (`mujoco_menagerie`, `DelyBot`, `jackal`, textures, and intermediate `.blend`/`.npz` work folders) were stored. Update those path constants at the top of the scripts before re-running the offline pipeline on a new machine.

---

## 1. End-to-End Robotics Pipeline

```text
Open-Source CAD & MJCF Sources
(mujoco_menagerie/unitree_h1, unitree_g1, DelyBot, Clearpath Jackal)
   │
   ├─► build_act1_phase1_assets.py     Assemble Gauss Carbine, DELY-G2 Rover & dressed H1 (.blend/.glb)
   ├─► h1_mujoco_ik_gait.py            Solve 14 Unitree H1 Whole-Body IK clips + mj_inverse audit (.npz)
   ├─► g1_mujoco_ik.py                 Solve 2 Unitree G1 Whole-Body IK clips (.npz)
   ├─► bake_sim_rig_to_blender.py      Build 20-bone rigid H1 Armature + bake 14 NLA clips (.blend/.glb)
   ├─► bake_g1_to_blender.py           Build 30-bone rigid G1 Armature + bake 2 NLA clips (.blend/.glb)
   ├─► optimize_web_glbs.py            Weld/decimate meshes & downscale textures → ../assets/*.glb
   └─► render_phase1_reel.py           (Optional) Render Cycles OptiX showcase reel (.png frames)
```

---

## 2. File-by-File Reference

| File | Runtime | Purpose |
| :--- | :--- | :--- |
| **`build_act1_phase1_assets.py`** | Blender 4.2+ | Procedural asset builder and shared material/geometry helper library (`get_materials`, `import_stl`, `make_beveled_box`, `make_cylinder`, `make_tube_curve`, `parse_vec`, `parse_quat`, `setup_studio_and_render`). Builds three core Phase 1 assets: the **8-Stage Gauss Carbine**, the **DELY-G2 6-wheel rover** (DelyBot geometry + Clearpath Jackal CAD wheels with rubber tread PBR maps + twin flank Gauss pods), and the dressed **Unitree H1** static assembly. |
| **`h1_mujoco_ik_gait.py`** | Python + MuJoCo 4.0 | Whole-body Differential IK solver and dynamics verifier for the **Unitree H1** (`unitree_h1/scene.xml`, 19 actuated DoF + floating base). Generates **14 tactical locomotion & combat clips**, audits every trajectory with `mj_inverse`, saves `h1_ik_clips.npz` + `h1_ik_clips_meta.json`, and renders EGL tracking-camera MP4 rollouts and keyframe contact sheets. |
| **`g1_mujoco_ik.py`** | Python + MuJoCo 4.0 | Whole-body Differential IK solver for the **Unitree G1** (`unitree_g1/scene.xml`, 29 actuated DoF + floating base). Generates **2 clips** (`G1_Patrol_Walk` and `G1_Combat_Aim`) and saves `g1_ik_clips.npz` + `g1_ik_clips_meta.json`. |
| **`bake_sim_rig_to_blender.py`** | Blender 4.2+ | Parses official `h1.xml` into an exact **20-bone rigid mechanical Armature**, binds all 21 Unitree H1 STLs plus field hardware (RealSense D435i, Livox Mid-360 + roll cage, HV capacitor backpack, wrist coupler, and 8-Stage Gauss Carbine), bakes all 14 MuJoCo `qpos` clips into Blender Actions & NLA tracks, and exports `h1_policy_sim_rigged.blend` / `.glb` plus 4 Cycles showcase panels. |
| **`bake_g1_to_blender.py`** | Blender 4.2+ | Parses `g1.xml` (respecting per-geom `pos`/`quat` offsets) into a **30-bone rigid mechanical Armature**, binds all Unitree G1 STLs with security trim and a compact **4-Stage Gauss PDW**, bakes the 2 G1 MuJoCo IK clips into NLA tracks, and exports `g1_patrol_sim_rigged.blend` / `.glb` plus a studio hero render. |
| **`optimize_web_glbs.py`** | Blender 4.2+ | Prepares the rigged `.blend` assets for fast browser loading: removes preview lights/cameras, unmutes all NLA tracks, welds split STL vertices (`bmesh.ops.remove_doubles`), applies collapse decimation per asset, downscales embedded rover textures to `512×512` JPEG (quality 82), and exports directly to `assets/h1_policy_sim_rigged.glb`, `assets/g1_patrol_sim_rigged.glb`, and `assets/dely_g2_rover.glb`. |
| **`render_phase1_reel.py`** | Blender 4.2+ | Renders a 90-frame (24 FPS) Cycles OptiX/CUDA showcase reel combining the baked `H1-POLICY` rig and `DELY-G2` rover with scrolling floor and spinning wheels. |

---

## 3. How Animations Are Created in MuJoCo

Instead of hand-keyframing robot limbs, all humanoid animations are solved directly against the official **Unitree H1** and **Unitree G1** MJCF physics models in **MuJoCo 4.0** using whole-body differential inverse kinematics and verified with inverse dynamics.

### Step 1 — Model Augmentation via `mujoco.MjSpec`

In `h1_mujoco_ik_gait.py` (`load_h1_model_with_sites`) and `g1_mujoco_ik.py` (`load_g1_model`), the official MJCF scene is loaded into an `MjSpec` and augmented with task sites before compilation:

- **Foot Sole Contact Sites**: Attached at the exact bottom of the foot collision primitives (`z = -0.070 m` on `left/right_ankle_link` for H1; `z = -0.035 m` on `left/right_ankle_roll_link` for G1) so stance feet lock to `z = 0` without floating or sinking through the floor.
- **Wrist End-Effector Sites**: `right_wrist_ee` and `left_wrist_ee` on the forearm/wrist links to control two-handed weapon aim or athletic arm swing.
- **Torso Aim Site**: `torso_aim` on `torso_link` to stabilize chest/optics orientation independently of pelvis yaw.
- **Weapon Mass Proxy (H1)**: A `2.6 kg` non-colliding Gauss Carbine proxy geom is attached to `right_elbow_link` so the inverse-dynamics audit includes realistic weapon inertia and torque load.

### Step 2 — Weighted Levenberg-Marquardt Whole-Body Differential IK

At each frame (`60 FPS` for H1, `30 FPS` for G1), `WholeBodyIKSolver.solve_frame()` runs up to 28 iterations of prioritized Damped Least-Squares (DLS) IK:

1. Evaluates exact analytical MuJoCo Jacobians via `mujoco.mj_jacSite()` and `mujoco.mj_jacBody()`.
2. Stacks weighted position and 3D rotation-vector errors (`Rot.from_matrix(R_target @ R_curr.T).as_rotvec()`) into a single system:
   - **Foot soles** (`w_pos = 18.0`, `w_rot = 3.5`–`5.0`): Highest priority for zero-slip ground contact during stance and smooth cycloidal swing arcs in flight.
   - **Pelvis CoM** (`w_pos = 14.0`, `w_rot = 10.0`): Tracks target stance height, 2× cadence vertical bounce, lateral Zero-Moment-Point (ZMP) weight shift, and forward lean.
   - **Wrists** (`w_pos = 10.0` primary / `8.0` support): Holds 2-handed carbine aim, absorbs recoil impulses, or swings during sprint/jump.
   - **Torso orientation** (`w_rot = 6.5`): Counter-yaws the waist joint so sensors and weapon stay pointed forward.
   - **Posture regularization** (`w = 0.42`): Soft pull toward a nominal pose `q_nom` to avoid straight-knee singularities and elbow flips.
3. Solves the damped normal equations:
   $$(J^T J + \lambda^2 I)\,\Delta q = J^T e$$
   with step clamping (`[-0.35, 0.35]`), integrates onto the floating-base quaternion manifold using `mujoco.mj_integratePos()`, and strictly clamps every actuated joint inside its physical `range` (with a `0.02 rad` safety margin). Early-stops once max end-effector error drops below `2.5 mm`.

### Step 3 — Motion Clip Catalog & Real Hardware Constraints

#### Unitree H1 (14 Clips at 60 FPS — `h1_ik_clips.npz`)
- **Core Locomotion**: `Walk_Aim` (1.15 m/s, 2-hand carry), `Run_Tactical` (2.85 m/s, forward lean), `Crouch_Stealth` (0.65 m/s, lowered CoM `z = 0.77 m`).
- **Combat & Maneuvers**: `Aim_Sweep_Recoil` (pan/pitch scan + 3 recoil kicks), `Jump_Tactical` (standing jump), `Jump_Run_Fast` (running hurdle/leap), `Turn_Left_Pivot`, `Turn_Right_Pivot`.
- **Omnidirectional & Diagonal Gaits**: `Strafe_Walk_Left`, `Strafe_Walk_Right`, `Walk_Diag_FL`, `Walk_Diag_FR`, `Run_Diag_FL`, `Run_Diag_FR`.
  - *Hardware constraint handling*: The real Unitree H1 v1 has **1-DoF pitch-only ankles** (no ankle roll) and a narrow `±0.43 rad` (`±24.6°`) hip-roll limit. For `Walk_Diag_FL/FR` (`1.12 m/s`), the pelvis stays at `0°` yaw while keeping hip roll well under limit. For `Run_Diag_FL/FR` (`1.78 m/s`), the pelvis yaws ~`20°` into the travel direction (keeping hip roll `< 40%` of limit and preventing leg cross-collision), while the waist joint counter-yaws to hold the torso and Gauss Carbine forward-locked.

#### Unitree G1 (2 Clips at 30 FPS — `g1_ik_clips.npz`)
- `G1_Patrol_Walk` (0.95 m/s perimeter walk carrying the 4-Stage Gauss PDW)
- `G1_Combat_Aim` (braced combat stance with subtle scan)

### Step 4 — Inverse-Dynamics Audit & Video Verification

Every H1 trajectory passes through `audit_dynamics()`:
- Computes finite-difference tangent velocities `qvel` on the manifold via `mujoco.mj_differentiatePos()` and accelerations `qacc`.
- Runs `mujoco.mj_forward()` and `mujoco.mj_inverse()` across every frame.
- Reports and verifies:
  - `joint_limit_violations` (target: `0`)
  - `min_foot_sole_z_mm` & `max_foot_clearance_mm` (ground contact vs. swing clearance)
  - `min_foot_sep_mm` (self-collision check between left and right feet)
  - `max_hip_roll_deg` & `hip_roll_pct_of_limit`
  - `mean_pelvis_yaw_deg` vs. `mean_torso_yaw_deg`
  - `peak_torque_pct_of_limit` against `model.actuator(jn).ctrlrange`
- Renders a tracking-camera MP4 rollout (`mujoco.Renderer` over hardware EGL) and stitches horizontal keyframe strips into contact sheets (`06_mujoco_ik_gait_sheet.png`, `09_h1_diagonal_ik_sheet.png`).

---

## 4. How Models Are Rigged & Baked in Blender

Both `bake_sim_rig_to_blender.py` (H1) and `bake_g1_to_blender.py` (G1) construct **zero-deformation rigid mechanical rigs** directly from the MJCF XML hierarchy rather than using organic vertex skinning.

### Step 1 — Exact MJCF-to-Armature Alignment

1. **XML Tree Parse (`parse_h1_hierarchy` / `parse_g1_hierarchy`)**: Recursively walks `<worldbody>` in `h1.xml` (20 bodies) or `g1.xml` (30 bodies), accumulating each body's rest `pos`, `quat`, `world_mat`, associated `<joint name axis>`, and visual `<geom mesh ...>` entries (including per-geom `pos`/`quat` offsets for G1).
2. **Matching Local Bone Axes to MuJoCo**: In Blender, a bone's local `+Y` axis points from `head` to `tail`. Each edit bone is placed at `head = world_mat.to_translation()`, pointed along the MuJoCo body's local `+Y`:
   ```python
   tail = head + rot3 @ Vector((0.0, bone_len, 0.0))
   eb.align_roll(rot3 @ Vector((0.0, 0.0, 1.0)))
   ```
   Because each bone's local basis `(X, Y, Z)` matches the MuJoCo body frame 1:1, MuJoCo joint axis vectors can be applied directly to Blender pose bones without coordinate remapping.

### Step 2 — Rigid Mechanical Bone Parenting (No Skinning Artifacts)

Every official robot STL mesh and custom tactical attachment is bound via **bone parenting** (`parent_type = 'BONE'`) instead of Armature vertex weights:

```python
obj.matrix_world = bone.matrix_local @ obj.matrix_basis
obj.parent = arm_obj
obj.parent_type = 'BONE'
obj.parent_bone = bone_name
# Compensate for Blender's bone-parent origin sitting at the bone TAIL (+bone_len along local Y)
obj.matrix_parent_inverse = (
    arm_obj.matrix_world @ bone.matrix_local @ Matrix.Translation((0.0, bone_len, 0.0))
).inverted()
```

- Solid aluminum/carbon links stay 100% rigid—zero mesh pinching or stretching at joints.
- Tactical attachments (H1's RealSense D435i, Livox Mid-360 roll cage, chest IFF LED, HV capacitor backpack, wrist coupler + 8-Stage Gauss Carbine; G1's visor bar, rear pack, and 4-Stage Gauss PDW) are parented to anchor empties bound to `torso_link` or `right_elbow_link` / `right_wrist_yaw_link`.

### Step 3 — Baking MuJoCo `qpos` into In-Place NLA Tracks

For every clip in `*_ik_clips.npz`:

1. **In-Place Root Normalization (`pelvis`)**:
   - Linear horizontal travel drift (`vx * t`, `vy * t`) is stripped from `pelvis` X/Y so the Three.js physics controller (`js/squad_unit.js`) owns world displacement while preserving authentic vertical cadence bounce, lateral ZMP sway, and pelvis roll/pitch/yaw.
   - For jump clips (`Jump_Tactical`, `Jump_Run_Fast`), the free-flight ballistic parabola `v_z0 * tau - 0.5 * 9.81 * tau^2` is subtracted from root Z during flight so the game engine's vertical physics drives height while preserving takeoff crouch, mid-air tuck, and landing compression.
   - `pelvis.location` is keyed as `Vector((px, py, pz)) - pelvis_rest_pos` and `pelvis.rotation_quaternion` as `Quaternion((qw, qx, qy, qz))`.
2. **Actuated Revolute Joints**:
   - Every child joint `j` (`qpos[7 + j]`) is keyed in `QUATERNION` mode as `Quaternion(joint_axis, angle)`.
3. **Multi-Clip GLB Export via NLA Tracks**:
   - Each Action is pushed onto its own named **NLA Track** (`arm_obj.animation_data.nla_tracks.new()`), `arm_obj.animation_data.action` is cleared, and Blender exports all clips together with `export_animation_mode='NLA_TRACKS'`.

### Step 4 — WebGL Optimization (`optimize_web_glbs.py`)

Raw CAD STLs from robotics repositories are dense (~36.6 MB total across the 3 robots). `optimize_web_glbs.py` opens each `.blend`, removes any preview lights/cameras, ensures all NLA tracks are unmuted, welds split STL vertices (`bmesh.ops.remove_doubles(..., dist=0.0004)`) so meshes stay watertight, applies `DECIMATE` (`COLLAPSE`, ratios `0.20–0.60`), downscales embedded rover tire textures to `512×512` JPEG (quality 82), and exports compact `.glb` files (~9.3 MB raw / ~3 MB gzipped) into `assets/`.

---

## 5. Re-Running the Pipeline

### Prerequisites

- **MuJoCo Python environment**: Python 3.10+ with `mujoco>=4.0`, `numpy`, `scipy`, `opencv-python` (and EGL GPU support for `MUJOCO_GL=egl`, or `MUJOCO_GL=osmesa` for CPU offscreen rendering).
- **Blender**: Blender 4.2+ (run headlessly with `--background --python`).
- **External Robot Sources**: `mujoco_menagerie` (`unitree_h1`, `unitree_g1`), `DelyBot`, and Clearpath `jackal` STL meshes referenced by the path constants in each script.

### Example Command Sequence

```bash
BLENDER="/path/to/blender"
MJPY="/path/to/mujoco-venv/bin/python"

# 1. (Optional) Build standalone Gauss Carbine, DELY-G2 Rover & static H1 assets
"$BLENDER" --background --python tools/build_act1_phase1_assets.py

# 2. Solve 14 Unitree H1 Whole-Body IK clips + dynamics audit + MP4 rollouts
MUJOCO_GL=egl "$MJPY" tools/h1_mujoco_ik_gait.py

# 3. Solve 2 Unitree G1 Whole-Body IK clips
MUJOCO_GL=egl "$MJPY" tools/g1_mujoco_ik.py

# 4. Build rigid mechanical armatures & bake MuJoCo NLA clips in Blender
"$BLENDER" --background --python tools/bake_sim_rig_to_blender.py
"$BLENDER" --background --python tools/bake_g1_to_blender.py

# 5. Weld, decimate, compress textures & export web-ready GLBs into assets/
"$BLENDER" --background --python tools/optimize_web_glbs.py

# 6. (Optional) Render dressed Cycles showcase reel frames
"$BLENDER" --background --python tools/render_phase1_reel.py
```
