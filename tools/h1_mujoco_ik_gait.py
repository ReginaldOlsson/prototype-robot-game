#!/usr/bin/env python3
"""
Real-Simulation Whole-Body Differential Inverse Kinematics & Dynamics Pipeline
for Unitree H1 (H1-POLICY) using MuJoCo 4.0.1.

Replaces hand-rigging / hand-keyframing with physically grounded, constraint-respecting
19-DoF + floating-base Jacobian IK solved directly on Unitree's official h1.xml model,
verified with MuJoCo inverse dynamics (mj_inverse) and rendered via hardware EGL.

Generates 4 real-IK motion clips:
  1. Walk_Aim         (1.15 m/s tactical walk + stabilized 2-hand Gauss Carbine aim)
  2. Run_Tactical     (2.85 m/s athletic tactical run + forward lean & high-ready carry)
  3. Crouch_Stealth   (0.65 m/s low-CoM stealth crouch-walk + tight weapon tuck)
  4. Aim_Sweep_Recoil (standing target pan/pitch sweep + 3 Gauss recoil kicks & recovery)

Outputs:
  - remaster_work/robotics_act1/sim_clips/h1_ik_clips.npz
  - remaster_work/robotics_act1/sim_clips/h1_ik_clips_meta.json
  - remaster_work/robotics_act1/sim_clips/*.mp4 (MuJoCo EGL rollout videos)
  - remaster_work/robotics_act1/previews/06_mujoco_ik_gait_sheet.png
"""

from __future__ import annotations

import json
import math
import os
import time
from typing import Dict, List, Tuple

os.environ.setdefault("MUJOCO_GL", "egl")

import cv2
import mujoco
import numpy as np
from scipy.spatial.transform import Rotation as Rot

WORKSPACE = "/home/mosal/_dev/Project IGI"
H1_SCENE_XML = os.path.join(
    WORKSPACE, "remaster_work/robotics_act1/sources/mujoco_menagerie/unitree_h1/scene.xml"
)
SIM_OUT_DIR = os.path.join(WORKSPACE, "remaster_work/robotics_act1/sim_clips")
PREVIEW_DIR = os.path.join(WORKSPACE, "remaster_work/robotics_act1/previews")
os.makedirs(SIM_OUT_DIR, exist_ok=True)
os.makedirs(PREVIEW_DIR, exist_ok=True)

JOINT_NAMES = [
    "left_hip_yaw",
    "left_hip_roll",
    "left_hip_pitch",
    "left_knee",
    "left_ankle",
    "right_hip_yaw",
    "right_hip_roll",
    "right_hip_pitch",
    "right_knee",
    "right_ankle",
    "torso",
    "left_shoulder_pitch",
    "left_shoulder_roll",
    "left_shoulder_yaw",
    "left_elbow",
    "right_shoulder_pitch",
    "right_shoulder_roll",
    "right_shoulder_yaw",
    "right_elbow",
]


# ---------------------------------------------------------------------------
# Build augmented H1 MjSpec with end-effector sites (foot soles, wrists, aim)
# ---------------------------------------------------------------------------

def load_h1_model_with_sites() -> Tuple[mujoco.MjModel, mujoco.MjData]:
    spec = mujoco.MjSpec.from_file(H1_SCENE_XML)
    spec.visual.global_.offwidth = 960
    spec.visual.global_.offheight = 720

    # Exact sole contact sites matching h1.xml foot capsules (z = -0.056, radius = 0.014 -> sole at -0.070)
    spec.body("left_ankle_link").add_site(
        name="left_foot_sole", pos=[0.045, 0.0, -0.070], size=[0.012, 0.012, 0.012], rgba=[0.1, 0.9, 0.2, 0.8]
    )
    spec.body("right_ankle_link").add_site(
        name="right_foot_sole", pos=[0.045, 0.0, -0.070], size=[0.012, 0.012, 0.012], rgba=[0.1, 0.9, 0.2, 0.8]
    )
    # Exact wrist coupler / end-effector sites matching right/left_elbow_link spheres at (0.28, 0, -0.015)
    spec.body("right_elbow_link").add_site(
        name="right_wrist_ee", pos=[0.28, 0.0, -0.015], size=[0.014, 0.014, 0.014], rgba=[1.0, 0.45, 0.1, 0.9]
    )
    spec.body("left_elbow_link").add_site(
        name="left_wrist_ee", pos=[0.28, 0.0, -0.015], size=[0.014, 0.014, 0.014], rgba=[0.2, 0.6, 1.0, 0.9]
    )
    # Chest / head stabilization site
    spec.body("torso_link").add_site(
        name="torso_aim", pos=[0.0, 0.0, 0.35], size=[0.015, 0.015, 0.015], rgba=[0.9, 0.9, 0.1, 0.6]
    )
    # Visual proxy of the 8-stage Gauss Carbine attached to right_elbow_link so MuJoCo rollouts show weapon aim!
    spec.body("right_elbow_link").add_geom(
        name="gauss_proxy_body",
        type=mujoco.mjtGeom.mjGEOM_BOX,
        pos=[0.39, 0.0, 0.085],
        size=[0.25, 0.025, 0.042],
        rgba=[0.16, 0.17, 0.19, 1.0],
        contype=0,
        conaffinity=0,
        mass=2.6,  # realistic 2.6 kg 8-stage coilgun mass for inverse dynamics!
    )
    spec.body("right_elbow_link").add_geom(
        name="gauss_proxy_coils",
        type=mujoco.mjtGeom.mjGEOM_BOX,
        pos=[0.42, 0.0, 0.088],
        size=[0.14, 0.028, 0.018],
        rgba=[0.78, 0.36, 0.14, 1.0],
        contype=0,
        conaffinity=0,
        mass=0.0,
    )

    model = spec.compile()
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    return model, data


# ---------------------------------------------------------------------------
# Orientation error & Whole-Body Weighted DLS Differential IK Solver
# ---------------------------------------------------------------------------

def rot_error_world(R_target: np.ndarray, R_curr: np.ndarray) -> np.ndarray:
    """Returns 3D world-frame rotation vector err such that exp([err]x) @ R_curr == R_target."""
    R_err = R_target @ R_curr.T
    return Rot.from_matrix(R_err).as_rotvec()


def euler_xyz(roll: float, pitch: float, yaw: float) -> np.ndarray:
    return Rot.from_euler("xyz", [roll, pitch, yaw]).as_matrix()


class WholeBodyIKSolver:
    def __init__(self, model: mujoco.MjModel, data: mujoco.MjData):
        self.model = model
        self.data = data
        self.nv = model.nv
        self.nq = model.nq

        # Cache named joint addresses & limits (no mj_name2id!)
        self.j_qadr = []
        self.j_dadr = []
        self.j_low = []
        self.j_high = []
        for jn in JOINT_NAMES:
            j = model.joint(jn)
            self.j_qadr.append(int(j.qposadr[0]))
            self.j_dadr.append(int(j.dofadr[0]))
            self.j_low.append(float(j.range[0]) + 0.02)
            self.j_high.append(float(j.range[1]) - 0.02)
        self.j_qadr = np.array(self.j_qadr, dtype=int)
        self.j_dadr = np.array(self.j_dadr, dtype=int)
        self.j_low = np.array(self.j_low, dtype=float)
        self.j_high = np.array(self.j_high, dtype=float)

        # Cache named site IDs
        self.sites = {
            s: model.site(s).id
            for s in ["left_foot_sole", "right_foot_sole", "right_wrist_ee", "left_wrist_ee", "torso_aim"]
        }
        self.pelvis_id = model.body("pelvis").id

    def solve_frame(
        self,
        pelvis_pos: np.ndarray,
        pelvis_rot: np.ndarray,
        l_foot_pos: np.ndarray,
        l_foot_rot: np.ndarray,
        r_foot_pos: np.ndarray,
        r_foot_rot: np.ndarray,
        torso_rot: np.ndarray,
        r_wrist_pos: np.ndarray,
        r_wrist_rot: np.ndarray | None,
        l_wrist_pos: np.ndarray,
        q_nom: Dict[str, float],
        n_iters: int = 28,
        damping: float = 0.045,
        step_size: float = 0.72,
    ) -> Tuple[np.ndarray, float]:
        """
        Iterative Weighted Levenberg-Marquardt / DLS whole-body differential IK.
        Uses exact MuJoCo analytical Jacobians (mj_jacSite / mj_jacBody) and mj_integratePos.
        """
        m, d = self.model, self.data
        q_nom_vec = np.array([q_nom.get(jn, 0.0) for jn in JOINT_NAMES], dtype=float)

        # Set pelvis freejoint tightly as initial seed & keep pelvis strongly tracked
        # (freejoint is first 7 qpos: [x,y,z, qw,qx,qy,qz])
        q_pelvis_xyzw = Rot.from_matrix(pelvis_rot).as_quat()
        d.qpos[0:3] = pelvis_pos
        d.qpos[3:7] = [q_pelvis_xyzw[3], q_pelvis_xyzw[0], q_pelvis_xyzw[1], q_pelvis_xyzw[2]]

        jacp = np.zeros((3, self.nv))
        jacr = np.zeros((3, self.nv))
        max_pos_err = 0.0

        for _ in range(n_iters):
            mujoco.mj_kinematics(m, d)
            mujoco.mj_comPos(m, d)

            J_rows = []
            e_rows = []

            def add_site_task(sname: str, pos_t: np.ndarray, rot_t: np.ndarray | None,
                              w_pos: float, w_rot: float, rot_axes=(1.0, 1.0, 1.0)):
                sid = self.sites[sname]
                jacp[:] = 0.0
                jacr[:] = 0.0
                mujoco.mj_jacSite(m, d, jacp, jacr, sid)
                p_cur = d.site(sname).xpos.copy()
                R_cur = d.site(sname).xmat.reshape(3, 3).copy()
                ep = pos_t - p_cur
                J_rows.append(w_pos * jacp)
                e_rows.append(w_pos * ep)
                if rot_t is not None and w_rot > 0:
                    er = rot_error_world(rot_t, R_cur) * np.array(rot_axes)
                    J_rows.append((w_rot * np.array(rot_axes)[:, None]) * jacr)
                    e_rows.append(w_rot * er)
                return float(np.linalg.norm(ep))

            # 1) Lock pelvis freejoint smoothly to commanded CoM trajectory
            jacp[:] = 0.0
            jacr[:] = 0.0
            mujoco.mj_jacBody(m, d, jacp, jacr, self.pelvis_id)
            p_pel = d.body("pelvis").xpos.copy()
            R_pel = d.body("pelvis").xmat.reshape(3, 3).copy()
            J_rows.append(14.0 * jacp)
            e_rows.append(14.0 * (pelvis_pos - p_pel))
            J_rows.append(10.0 * jacr)
            e_rows.append(10.0 * rot_error_world(pelvis_rot, R_pel))

            # 2) Left & Right Foot Soles (highest priority — exact zero-slip ground contact!)
            # Note: H1 ankle is a 1-DoF pitch hinge (no ankle roll), so we weight pitch & yaw high, roll moderate
            el = add_site_task("left_foot_sole", l_foot_pos, l_foot_rot, w_pos=18.0, w_rot=3.5, rot_axes=(0.5, 1.0, 0.9))
            er_f = add_site_task("right_foot_sole", r_foot_pos, r_foot_rot, w_pos=18.0, w_rot=3.5, rot_axes=(0.5, 1.0, 0.9))

            # 3) Torso aim stabilization (yaw + pitch)
            jacp[:] = 0.0
            jacr[:] = 0.0
            mujoco.mj_jacSite(m, d, jacp, jacr, self.sites["torso_aim"])
            R_tor = d.site("torso_aim").xmat.reshape(3, 3).copy()
            J_rows.append(6.5 * jacr)
            e_rows.append(6.5 * rot_error_world(torso_rot, R_tor))

            # 4) Right Wrist (Gauss Carbine primary aim hand — position + orientation!)
            er_w = add_site_task(
                "right_wrist_ee",
                r_wrist_pos,
                r_wrist_rot,
                w_pos=10.0,
                w_rot=3.2 if r_wrist_rot is not None else 0.0,
                rot_axes=(0.4, 1.0, 1.0),
            )

            # 5) Left Wrist (forend support hand or tactical run swing)
            el_w = add_site_task("left_wrist_ee", l_wrist_pos, None, w_pos=8.0, w_rot=0.0)

            # 6) Soft posture regularization (prevents straight-leg knee singularity & wild elbow flip)
            J_post = np.zeros((len(JOINT_NAMES), self.nv))
            e_post = np.zeros(len(JOINT_NAMES))
            for k in range(len(JOINT_NAMES)):
                J_post[k, self.j_dadr[k]] = 0.42
                e_post[k] = 0.42 * (q_nom_vec[k] - d.qpos[self.j_qadr[k]])
            J_rows.append(J_post)
            e_rows.append(e_post)

            J = np.vstack(J_rows)
            e = np.concatenate(e_rows)

            # Solve damped normal equations (J^T J + lambda^2 I) dq = J^T e
            A = J.T @ J + (damping ** 2) * np.eye(self.nv)
            b = J.T @ e
            dq = np.linalg.solve(A, b)
            dq = np.clip(dq, -0.35, 0.35)

            mujoco.mj_integratePos(m, d.qpos, dq * step_size, 1.0)
            # Clamp all 19 actuated joints strictly inside Unitree H1's physical joint limits
            d.qpos[self.j_qadr] = np.clip(d.qpos[self.j_qadr], self.j_low, self.j_high)
            max_pos_err = max(el, er_f, er_w, el_w)
            if max_pos_err < 0.0025:
                break

        mujoco.mj_kinematics(m, d)
        return d.qpos.copy(), max_pos_err


# ---------------------------------------------------------------------------
# Grounded Bipedal Gait & Arm Motion Generators (Walk, Run, Crouch, Aim+Recoil)
# ---------------------------------------------------------------------------

def smoothstep(t: float) -> float:
    t = max(0.0, min(1.0, t))
    return t * t * (3.0 - 2.0 * t)


def swing_foot_trajectory(
    u_swing: float,
    x_start: float,
    x_end: float,
    y_nom: float,
    step_h: float,
    toe_off_pitch: float,
    heel_strike_pitch: float,
) -> Tuple[np.ndarray, float]:
    """Cycloidal smooth swing arc with realistic toe-off -> clearance -> heel-strike pitch."""
    s = u_swing - math.sin(2.0 * math.pi * u_swing) / (2.0 * math.pi)
    x = x_start + (x_end - x_start) * s
    z = step_h * (math.sin(math.pi * u_swing) ** 1.35)
    # Toe-off pitch (+) early swing -> level mid-swing -> heel-strike pitch (-) late swing
    if u_swing < 0.35:
        pitch = toe_off_pitch * math.sin(math.pi * (u_swing / 0.35))
    elif u_swing > 0.65:
        pitch = heel_strike_pitch * math.sin(math.pi * ((u_swing - 0.65) / 0.35))
    else:
        pitch = 0.0
    return np.array([x, y_nom, z]), pitch


def generate_locomotion_clip(
    solver: WholeBodyIKSolver,
    name: str,
    speed: float,
    period: float,
    fps: int,
    pelvis_z: float,
    pelvis_bounce: float,
    pelvis_sway: float,
    torso_lean: float,
    step_height: float,
    duty_factor: float,
    stance_half_width: float,
    two_hand_weapon: bool = True,
    crouch_arms: bool = False,
) -> Tuple[np.ndarray, Dict]:
    """
    Generates a seamless looping locomotion cycle on flat ground (Z=0.0) in world coordinates
    (with root advancing along +X at constant `speed` so zero foot slip is physically verified!).
    """
    n_frames = max(24, int(round(period * fps)))
    dt = period / n_frames
    stride_len = speed * period  # distance moved by each foot per full cycle

    q_nom = {
        "left_hip_pitch": -0.28 if pelvis_z > 0.85 else -0.68,
        "right_hip_pitch": -0.28 if pelvis_z > 0.85 else -0.68,
        "left_knee": 0.56 if pelvis_z > 0.85 else 1.28,
        "right_knee": 0.56 if pelvis_z > 0.85 else 1.28,
        "left_ankle": -0.28 if pelvis_z > 0.85 else -0.60,
        "right_ankle": -0.28 if pelvis_z > 0.85 else -0.60,
        "right_shoulder_pitch": -0.40,
        "right_shoulder_roll": -0.10,
        "right_shoulder_yaw": 0.12,
        "right_elbow": 0.45,
        "left_shoulder_pitch": -0.40,
        "left_shoulder_roll": 0.15,
        "left_shoulder_yaw": -0.45,
        "left_elbow": 0.40,
    }

    # Initialize solver cleanly
    solver.data.qpos[:] = 0.0
    solver.data.qpos[2] = pelvis_z
    solver.data.qpos[3] = 1.0
    for jn, val in q_nom.items():
        solver.data.qpos[int(solver.model.joint(jn).qposadr[0])] = val

    qpos_traj = np.zeros((n_frames, solver.nq), dtype=np.float64)
    errs = []

    # Warm-start loop for 1/4 cycle so frame 0 == frame N seamlessly
    for pass_idx in range(2):
        for f in range(n_frames):
            phase = f / n_frames  # [0, 1)
            t = phase * period
            x_com = speed * t

            # Left foot phase = phase; Right foot phase = (phase + 0.5) % 1.0
            def foot_state(phi: float, y_side: float):
                # Stance occupies [0, duty_factor), Swing occupies [duty_factor, 1.0)
                if phi < duty_factor:
                    # Stance: foot planted motionless on ground relative to world!
                    # At mid-stance (phi = duty_factor/2), foot is directly under x_com (+0.03m offset)
                    u_st = phi / duty_factor  # 0 (heel strike ahead) -> 1 (toe off behind)
                    x_foot = x_com + (0.5 - u_st) * (speed * period * duty_factor) + 0.03
                    # Slight heel-strike & toe-off roll on ground
                    if u_st < 0.12:
                        pitch = -0.10 * (1.0 - u_st / 0.12)
                    elif u_st > 0.86:
                        pitch = 0.18 * ((u_st - 0.86) / 0.14)
                    else:
                        pitch = 0.0
                    return np.array([x_foot, y_side, 0.0]), pitch, True
                else:
                    # Swing phase
                    u_sw = (phi - duty_factor) / (1.0 - duty_factor)
                    x_back = x_com - 0.5 * (speed * period * duty_factor) + 0.03
                    x_front = x_com + 0.5 * (speed * period * duty_factor) + 0.03
                    pos, pitch = swing_foot_trajectory(
                        u_sw,
                        x_start=x_back,
                        x_end=x_front,
                        y_nom=y_side,
                        step_h=step_height,
                        toe_off_pitch=0.22 if speed < 2.0 else 0.34,
                        heel_strike_pitch=-0.16 if speed < 2.0 else -0.22,
                    )
                    return pos, pitch, False

            l_pos, l_pitch, _ = foot_state(phase, +stance_half_width)
            r_pos, r_pitch, _ = foot_state((phase + 0.5) % 1.0, -stance_half_width)

            # Pelvis trajectory: lateral ZMP weight shift toward stance foot + 2x cadence vertical bounce
            y_com = pelvis_sway * math.sin(2.0 * math.pi * phase)
            z_com = pelvis_z + pelvis_bounce * math.sin(4.0 * math.pi * phase - math.pi / 4.0)
            pelvis_yaw = 0.09 * math.cos(2.0 * math.pi * phase) if speed > 1.8 else 0.05 * math.cos(2.0 * math.pi * phase)
            pelvis_roll = -0.045 * math.sin(2.0 * math.pi * phase)
            pelvis_pitch = torso_lean * 0.65

            pelvis_pos = np.array([x_com, y_com, z_com])
            pelvis_rot = euler_xyz(pelvis_roll, pelvis_pitch, pelvis_yaw)

            # Stabilized upper torso (counter-rotates pelvis yaw so LiDAR & Gauss Carbine stay rock steady!)
            torso_rot = euler_xyz(0.0, torso_lean, 0.06 if two_hand_weapon else -0.06 * math.cos(2.0 * math.pi * phase))

            # Arm end-effector targets in world frame (relative to advancing pelvis)
            bob_z = 0.008 * math.sin(4.0 * math.pi * phase)
            if two_hand_weapon:
                # Tactical aimed 2-hand Gauss Carbine carry (within H1's exact 4-DoF arm workspace!)
                z_aim = z_com + (0.20 if not crouch_arms else 0.18) + bob_z
                r_wrist_pos = np.array([x_com + 0.29, y_com - 0.14, z_aim])
                r_wrist_rot = euler_xyz(0.0, 0.02, 0.06)  # aims straight forward along +X
                # Left support wrist reaches comfortably to the Gauss forend near centerline
                l_wrist_pos = np.array([x_com + 0.36, y_com + 0.03, z_aim + 0.02])
            else:
                # High-speed tactical run: right hand keeps carbine tucked high-ready, left arm pumps dynamically!
                z_aim = z_com + 0.19 + 0.02 * math.sin(4.0 * math.pi * phase)
                r_wrist_pos = np.array([x_com + 0.26 + 0.03 * math.cos(2.0 * math.pi * phase), y_com - 0.17, z_aim])
                r_wrist_rot = euler_xyz(0.0, 0.10, 0.18)
                arm_swing = math.cos(2.0 * math.pi * phase)
                l_wrist_pos = np.array([
                    x_com + 0.18 - 0.18 * arm_swing,
                    y_com + 0.22,
                    z_com + 0.12 - 0.06 * arm_swing,
                ])

            q_sol, err = solver.solve_frame(
                pelvis_pos=pelvis_pos,
                pelvis_rot=pelvis_rot,
                l_foot_pos=l_pos,
                l_foot_rot=euler_xyz(0.0, l_pitch, 0.0),
                r_foot_pos=r_pos,
                r_foot_rot=euler_xyz(0.0, r_pitch, 0.0),
                torso_rot=torso_rot,
                r_wrist_pos=r_wrist_pos,
                r_wrist_rot=r_wrist_rot,
                l_wrist_pos=l_wrist_pos,
                q_nom=q_nom,
                n_iters=28 if pass_idx == 1 else 16,
            )
            if pass_idx == 1:
                qpos_traj[f] = q_sol
                errs.append(err)

    meta = {
        "name": name,
        "fps": fps,
        "n_frames": n_frames,
        "duration_s": round(period, 4),
        "speed_mps": speed,
        "stride_length_m": round(stride_len, 4),
        "loop": True,
        "mean_ik_err_mm": round(float(np.mean(errs) * 1000.0), 2),
        "max_ik_err_mm": round(float(np.max(errs) * 1000.0), 2),
    }
    return qpos_traj, meta


def generate_aim_recoil_clip(solver: WholeBodyIKSolver, fps: int = 60) -> Tuple[np.ndarray, Dict]:
    """
    Braced combat stance sweeping the 8-stage Gauss Carbine across targets (left -> center -> high-right)
    with 3 real damped electromagnetic recoil impulses & actuator recovery!
    """
    duration = 2.4
    n_frames = int(round(duration * fps))
    pelvis_z = 0.94

    q_nom = {
        "left_hip_pitch": -0.32,
        "right_hip_pitch": -0.26,
        "left_knee": 0.62,
        "right_knee": 0.52,
        "left_ankle": -0.30,
        "right_ankle": -0.26,
        "right_shoulder_pitch": -0.45,
        "right_shoulder_roll": -0.08,
        "right_shoulder_yaw": 0.12,
        "right_elbow": 0.40,
        "left_shoulder_pitch": -0.45,
        "left_shoulder_roll": 0.16,
        "left_shoulder_yaw": -0.45,
        "left_elbow": 0.42,
    }

    solver.data.qpos[:] = 0.0
    solver.data.qpos[2] = pelvis_z
    solver.data.qpos[3] = 1.0
    for jn, val in q_nom.items():
        solver.data.qpos[int(solver.model.joint(jn).qposadr[0])] = val

    # Staggered athletic combat foot stance (left foot forward, right foot braced back)
    l_foot_pos = np.array([0.13, 0.19, 0.0])
    r_foot_pos = np.array([-0.08, -0.20, 0.0])
    l_foot_rot = euler_xyz(0.0, 0.0, 0.08)
    r_foot_rot = euler_xyz(0.0, 0.0, -0.18)

    # Shot timestamps (3 Gauss shots: fast tap, full-charge shot, elevated shot)
    shots = [(0.55, 1.0), (1.25, 1.45), (1.90, 1.2)]

    qpos_traj = np.zeros((n_frames, solver.nq), dtype=np.float64)
    errs = []

    for f in range(n_frames):
        t = f / fps
        # Smooth aim sweep across yaw & pitch
        aim_yaw = 0.34 * math.sin(2.0 * math.pi * (t / duration))
        aim_pitch = -0.14 * smoothstep((t - 1.35) / 0.45) + 0.08 * smoothstep((t - 0.1) / 0.35)

        # Compute damped second-order recoil impulse from recent Gauss discharges
        recoil_back = 0.0
        recoil_pitch = 0.0
        for t_shot, mag in shots:
            dt_s = t - t_shot
            if 0.0 <= dt_s < 0.45:
                # Sharp exponential impulse + critically damped recovery
                env = (dt_s / 0.035) * math.exp(1.0 - dt_s / 0.035)
                recoil_back += 0.042 * mag * env
                recoil_pitch += -0.14 * mag * env  # muzzle climbs upward slightly (-pitch in MuJoCo +Y right-hand)

        # Pelvis braces subtly into recoil
        pelvis_pos = np.array([0.02 - recoil_back * 0.45, -0.01, pelvis_z - recoil_back * 0.18])
        pelvis_rot = euler_xyz(0.0, 0.06 + recoil_pitch * 0.25, aim_yaw * 0.35)
        torso_rot = euler_xyz(0.0, 0.05 + aim_pitch * 0.35 + recoil_pitch * 0.45, aim_yaw * 0.85)

        # Rotate wrist target around chest pivot along aim_yaw & aim_pitch
        R_aim = euler_xyz(0.0, aim_pitch + recoil_pitch, aim_yaw)
        chest_origin = np.array([pelvis_pos[0], pelvis_pos[1], pelvis_pos[2] + 0.24])
        r_wrist_local = np.array([0.29 - recoil_back, -0.14, -0.02])
        l_wrist_local = np.array([0.36 - recoil_back, 0.03, 0.005])

        r_wrist_pos = chest_origin + R_aim @ r_wrist_local
        l_wrist_pos = chest_origin + R_aim @ l_wrist_local

        q_sol, err = solver.solve_frame(
            pelvis_pos=pelvis_pos,
            pelvis_rot=pelvis_rot,
            l_foot_pos=l_foot_pos,
            l_foot_rot=l_foot_rot,
            r_foot_pos=r_foot_pos,
            r_foot_rot=r_foot_rot,
            torso_rot=torso_rot,
            r_wrist_pos=r_wrist_pos,
            r_wrist_rot=R_aim,
            l_wrist_pos=l_wrist_pos,
            q_nom=q_nom,
            n_iters=30,
        )
        qpos_traj[f] = q_sol
        errs.append(err)

    meta = {
        "name": "Aim_Sweep_Recoil",
        "fps": fps,
        "n_frames": n_frames,
        "duration_s": round(duration, 4),
        "speed_mps": 0.0,
        "stride_length_m": 0.0,
        "loop": False,
        "shots_sec": [s[0] for s in shots],
        "mean_ik_err_mm": round(float(np.mean(errs) * 1000.0), 2),
        "max_ik_err_mm": round(float(np.max(errs) * 1000.0), 2),
    }
    return qpos_traj, meta


def generate_jump_clip(solver: WholeBodyIKSolver, fps: int = 60) -> Tuple[np.ndarray, Dict]:
    """
    Physically grounded vertical/tactical jump driven by real rigid-body ballistic kinematics:
      - Phase 1 (0.00 - 0.18s): Countermovement crouch (feet planted on Z=0, CoM drops 0.96 -> 0.72m)
      - Phase 2 (0.18 - 0.30s): Explosive triple extension & ankle plantarflexion push-off
      - Phase 3 (0.30 - 0.86s): Exact ballistic flight z(t) = z0 + v0*tau - 0.5*g*tau^2 (g=9.81 m/s^2)
                                with active mid-air knee tuck (0.52m foot clearance) & stabilized Gauss aim
      - Phase 4 (0.86 - 1.20s): Touchdown impact absorption (CoM compresses to 0.75m) -> recovery to 0.96m
    """
    t_crouch = 0.18
    t_takeoff = 0.30
    g = 9.81
    v_z0 = 2.75  # m/s takeoff velocity -> flight duration = 2*v_z0/g = 0.5607s, apex delta_z = 0.385m
    t_flight = 2.0 * v_z0 / g
    t_land = t_takeoff + t_flight  # ~0.86s
    duration = 1.20
    n_frames = int(round(duration * fps))

    z_stand = 0.96
    z_crouch = 0.72
    z_takeoff = 1.03  # extended push-off pelvis height at liftoff

    q_nom_stand = {
        "left_hip_pitch": -0.28, "right_hip_pitch": -0.28,
        "left_knee": 0.56, "right_knee": 0.56,
        "left_ankle": -0.28, "right_ankle": -0.28,
        "right_shoulder_pitch": -0.40, "right_shoulder_roll": -0.10, "right_shoulder_yaw": 0.12, "right_elbow": 0.45,
        "left_shoulder_pitch": -0.40, "left_shoulder_roll": 0.15, "left_shoulder_yaw": -0.45, "left_elbow": 0.40,
    }

    solver.data.qpos[:] = 0.0
    solver.data.qpos[2] = z_stand
    solver.data.qpos[3] = 1.0
    for jn, val in q_nom_stand.items():
        solver.data.qpos[int(solver.model.joint(jn).qposadr[0])] = val

    qpos_traj = np.zeros((n_frames, solver.nq), dtype=np.float64)
    errs = []

    for f in range(n_frames):
        t = f / fps

        if t < t_crouch:
            # Phase 1: Countermovement dip (feet flat on ground)
            u = smoothstep(t / t_crouch)
            z_com = z_stand + (z_crouch - z_stand) * u
            lean = 0.05 + 0.18 * u
            l_foot = np.array([0.04, 0.19, 0.0])
            r_foot = np.array([0.00, -0.19, 0.0])
            l_pitch = 0.0
            r_pitch = 0.0
            knee_hint = 0.56 + 0.85 * u
        elif t < t_takeoff:
            # Phase 2: Explosive triple extension + plantarflexion push-off
            u = smoothstep((t - t_crouch) / (t_takeoff - t_crouch))
            z_com = z_crouch + (z_takeoff - z_crouch) * u
            lean = 0.23 - 0.16 * u
            # Heel lifts into toe-off right before liftoff
            heel_lift = 0.035 * max(0.0, (u - 0.55) / 0.45)
            l_foot = np.array([0.04, 0.19, heel_lift])
            r_foot = np.array([0.00, -0.19, heel_lift])
            l_pitch = 0.34 * max(0.0, (u - 0.35) / 0.65)
            r_pitch = 0.34 * max(0.0, (u - 0.35) / 0.65)
            knee_hint = 1.41 - 1.15 * u
        elif t < t_land:
            # Phase 3: Exact rigid-body ballistic trajectory under gravity g = 9.81 m/s^2
            tau = t - t_takeoff
            u_fl = tau / t_flight  # 0 (liftoff) -> 0.5 (apex) -> 1.0 (touchdown)
            z_com = z_takeoff + v_z0 * tau - 0.5 * g * (tau ** 2)
            # Active mid-air knee tuck for athletic obstacle clearance (peaks at apex u_fl = 0.5)
            tuck = math.sin(math.pi * u_fl) ** 1.15
            # Left leg tucks slightly forward/higher than right leg (natural asymmetric hurdle pose!)
            l_foot_z = max(0.02, (z_com - z_takeoff) + 0.28 * tuck)
            r_foot_z = max(0.02, (z_com - z_takeoff) + 0.20 * tuck)
            l_foot = np.array([0.04 + 0.13 * tuck, 0.19, l_foot_z])
            r_foot = np.array([0.00 - 0.10 * tuck, -0.19, r_foot_z])
            # Ankle transitions from toe-off (+) -> tucked neutral -> landing preparation (+)
            l_pitch = 0.26 * (1.0 - u_fl) - 0.14 * tuck + 0.18 * max(0.0, (u_fl - 0.7) / 0.3)
            r_pitch = 0.26 * (1.0 - u_fl) - 0.10 * tuck + 0.18 * max(0.0, (u_fl - 0.7) / 0.3)
            lean = 0.07 + 0.10 * tuck
            knee_hint = 0.30 + 1.05 * tuck
        else:
            # Phase 4: Impact absorption compression -> smooth recovery to standing
            u = (t - t_land) / (duration - t_land)  # 0 -> 1
            if u < 0.38:
                u_abs = smoothstep(u / 0.38)
                z_com = z_takeoff * (1.0 - u_abs) + 0.75 * u_abs
                lean = 0.08 + 0.17 * u_abs
                knee_hint = 0.45 + 0.90 * u_abs
            else:
                u_rec = smoothstep((u - 0.38) / 0.62)
                z_com = 0.75 + (z_stand - 0.75) * u_rec
                lean = 0.25 - 0.20 * u_rec
                knee_hint = 1.35 - 0.79 * u_rec
            l_foot = np.array([0.05, 0.19, 0.0])
            r_foot = np.array([-0.02, -0.19, 0.0])
            l_pitch = 0.12 * max(0.0, 1.0 - u / 0.20)
            r_pitch = 0.12 * max(0.0, 1.0 - u / 0.20)

        pelvis_pos = np.array([0.0, 0.0, z_com])
        pelvis_rot = euler_xyz(0.0, lean * 0.65, 0.0)
        torso_rot = euler_xyz(0.0, lean, 0.05)

        # Arms keep Gauss Carbine tucked & gyro-stabilized throughout jump (slight upward counter-lift during launch)
        arm_lift = 0.05 * math.sin(math.pi * min(1.0, max(0.0, (t - t_crouch) / 0.45)))
        z_aim = z_com + 0.20 + arm_lift
        r_wrist_pos = np.array([0.28, -0.14, z_aim])
        r_wrist_rot = euler_xyz(0.0, 0.02 - 0.06 * arm_lift, 0.06)
        l_wrist_pos = np.array([0.35, 0.03, z_aim + 0.02])

        q_nom = dict(q_nom_stand)
        q_nom["left_knee"] = knee_hint
        q_nom["right_knee"] = knee_hint * 0.92
        q_nom["left_hip_pitch"] = -0.52 * knee_hint
        q_nom["right_hip_pitch"] = -0.48 * knee_hint
        q_nom["left_ankle"] = -0.45 * knee_hint
        q_nom["right_ankle"] = -0.45 * knee_hint

        q_sol, err = solver.solve_frame(
            pelvis_pos=pelvis_pos,
            pelvis_rot=pelvis_rot,
            l_foot_pos=l_foot,
            l_foot_rot=euler_xyz(0.0, l_pitch, 0.0),
            r_foot_pos=r_foot,
            r_foot_rot=euler_xyz(0.0, r_pitch, 0.0),
            torso_rot=torso_rot,
            r_wrist_pos=r_wrist_pos,
            r_wrist_rot=r_wrist_rot,
            l_wrist_pos=l_wrist_pos,
            q_nom=q_nom,
            n_iters=32,
        )
        qpos_traj[f] = q_sol
        errs.append(err)

    meta = {
        "name": "Jump_Tactical",
        "fps": fps,
        "n_frames": n_frames,
        "duration_s": round(duration, 4),
        "speed_mps": 0.0,
        "stride_length_m": 0.0,
        "loop": False,
        "takeoff_s": t_takeoff,
        "land_s": round(t_land, 4),
        "takeoff_vz_mps": v_z0,
        "apex_height_m": round((v_z0 ** 2) / (2.0 * g), 3),
        "mean_ik_err_mm": round(float(np.mean(errs) * 1000.0), 2),
        "max_ik_err_mm": round(float(np.max(errs) * 1000.0), 2),
    }
    return qpos_traj, meta


def generate_turn_pivot_clip(solver: WholeBodyIKSolver, name: str, direction: float, fps: int = 60) -> Tuple[np.ndarray, Dict]:
    """
    Cyclic in-place 2-step tactical pivot turn driven by MuJoCo Whole-Body IK:
      - direction = +1.0 -> Turn_Left_Pivot (CCW: left foot leads outward, right foot follows)
      - direction = -1.0 -> Turn_Right_Pivot (CW: right foot leads outward, left foot follows)
    Features real lateral ZMP weight transfer onto the planted foot, 9 cm swing foot lift,
    hip-yaw stepping rotation, and torso-leading Gauss Carbine tracking!
    """
    period = 0.68
    n_frames = int(round(period * fps))
    pelvis_z = 0.95
    y_stance = 0.195

    q_nom = {
        "left_hip_pitch": -0.30, "right_hip_pitch": -0.30,
        "left_knee": 0.60, "right_knee": 0.60,
        "left_ankle": -0.30, "right_ankle": -0.30,
        "right_shoulder_pitch": -0.40, "right_shoulder_roll": -0.10, "right_shoulder_yaw": 0.12, "right_elbow": 0.45,
        "left_shoulder_pitch": -0.40, "left_shoulder_roll": 0.15, "left_shoulder_yaw": -0.45, "left_elbow": 0.40,
    }

    solver.data.qpos[:] = 0.0
    solver.data.qpos[2] = pelvis_z
    solver.data.qpos[3] = 1.0
    for jn, val in q_nom.items():
        solver.data.qpos[int(solver.model.joint(jn).qposadr[0])] = val

    qpos_traj = np.zeros((n_frames, solver.nq), dtype=np.float64)
    errs = []

    for pass_idx in range(2):
        for f in range(n_frames):
            phase = f / n_frames  # [0, 1)
            # First half [0..0.5): lead foot lifts & pivots; Second half [0.5..1.0): trail foot lifts & squares up
            lead_is_left = direction > 0

            def eval_step(u_half: float, is_lead: bool, y_side: float):
                # Swing occupies [0.12 .. 0.88] of half-cycle for clean double-support weight transfer
                if 0.12 <= u_half <= 0.88:
                    u = (u_half - 0.12) / 0.76
                    lift = 0.092 * (math.sin(math.pi * u) ** 1.2)
                    # Arc slightly around body center in yaw during step
                    ang_step = direction * (0.28 if is_lead else 0.24) * math.sin(math.pi * u)
                    x_arc = -y_side * math.sin(ang_step)
                    y_arc = y_side * math.cos(ang_step)
                    pitch = 0.14 * math.sin(2.0 * math.pi * u)
                    return np.array([x_arc + 0.02, y_arc, lift]), ang_step, pitch
                return np.array([0.02, y_side, 0.0]), 0.0, 0.0

            if phase < 0.5:
                u_h = phase * 2.0
                if lead_is_left:
                    l_pos, l_yaw, l_pitch = eval_step(u_h, True, +y_stance)
                    r_pos, r_yaw, r_pitch = np.array([0.02, -y_stance, 0.0]), -direction * 0.10 * math.sin(math.pi * u_h), 0.0
                    zmp_y = -0.058 * math.sin(math.pi * u_h)  # shift weight onto planted right foot!
                else:
                    r_pos, r_yaw, r_pitch = eval_step(u_h, True, -y_stance)
                    l_pos, l_yaw, l_pitch = np.array([0.02, +y_stance, 0.0]), -direction * 0.10 * math.sin(math.pi * u_h), 0.0
                    zmp_y = +0.058 * math.sin(math.pi * u_h)  # shift weight onto planted left foot!
            else:
                u_h = (phase - 0.5) * 2.0
                if lead_is_left:
                    r_pos, r_yaw, r_pitch = eval_step(u_h, False, -y_stance)
                    l_pos, l_yaw, l_pitch = np.array([0.02, +y_stance, 0.0]), direction * 0.10 * math.sin(math.pi * u_h), 0.0
                    zmp_y = +0.058 * math.sin(math.pi * u_h)  # shift weight onto planted left foot!
                else:
                    l_pos, l_yaw, l_pitch = eval_step(u_h, False, +y_stance)
                    r_pos, r_yaw, r_pitch = np.array([0.02, -y_stance, 0.0]), direction * 0.10 * math.sin(math.pi * u_h), 0.0
                    zmp_y = -0.058 * math.sin(math.pi * u_h)  # shift weight onto planted right foot!

            z_com = pelvis_z + 0.016 * math.sin(4.0 * math.pi * phase)
            pelvis_yaw = direction * 0.08 * math.sin(2.0 * math.pi * phase)
            pelvis_roll = -0.055 * (zmp_y / 0.058)
            pelvis_pos = np.array([0.0, zmp_y, z_com])
            pelvis_rot = euler_xyz(pelvis_roll, 0.05, pelvis_yaw)

            # Upper torso & Gauss Carbine actively lead into the turn direction!
            torso_lead_yaw = direction * (0.24 + 0.06 * math.sin(2.0 * math.pi * phase))
            torso_rot = euler_xyz(0.0, 0.06, torso_lead_yaw)

            R_lead = euler_xyz(0.0, 0.02, torso_lead_yaw)
            chest = np.array([0.0, zmp_y, z_com + 0.22])
            r_wrist_pos = chest + R_lead @ np.array([0.28, -0.14, -0.02])
            l_wrist_pos = chest + R_lead @ np.array([0.35, 0.03, 0.0])

            q_sol, err = solver.solve_frame(
                pelvis_pos=pelvis_pos,
                pelvis_rot=pelvis_rot,
                l_foot_pos=l_pos,
                l_foot_rot=euler_xyz(0.0, l_pitch, l_yaw),
                r_foot_pos=r_pos,
                r_foot_rot=euler_xyz(0.0, r_pitch, r_yaw),
                torso_rot=torso_rot,
                r_wrist_pos=r_wrist_pos,
                r_wrist_rot=R_lead,
                l_wrist_pos=l_wrist_pos,
                q_nom=q_nom,
                n_iters=28 if pass_idx == 1 else 14,
            )
            if pass_idx == 1:
                qpos_traj[f] = q_sol
                errs.append(err)

    meta = {
        "name": name,
        "fps": fps,
        "n_frames": n_frames,
        "duration_s": round(period, 4),
        "speed_mps": 0.0,
        "stride_length_m": 0.0,
        "loop": True,
        "mean_ik_err_mm": round(float(np.mean(errs) * 1000.0), 2),
        "max_ik_err_mm": round(float(np.max(errs) * 1000.0), 2),
    }
    return qpos_traj, meta


def generate_strafe_walk_clip(solver: WholeBodyIKSolver, name: str, direction: float, fps: int = 60) -> Tuple[np.ndarray, Dict]:
    """
    Biomechanically accurate lateral strafe walk solved via MuJoCo Whole-Body IK:
      - direction = +1.0 -> Strafe_Walk_Left  (moving +Y in MuJoCo world)
      - direction = -1.0 -> Strafe_Walk_Right (moving -Y in MuJoCo world)
    Uses staggered CQB tactical footwork (lead foot slightly forward, trail foot slightly back)
    so legs NEVER collide or interpenetrate, with constant zero-slip ground stance velocity,
    cycloidal swing clearance, lateral CoM weight shift, and forward-locked Gauss Carbine aim.
    """
    speed_y = 1.05 * direction  # m/s sideways
    period = 0.80
    n_frames = int(round(period * fps))
    pelvis_z = 0.94
    duty = 0.58
    step_h = 0.095
    half_stance_y = 0.205
    # Staggered X offsets so feet stay cleanly separated along X while stepping laterally
    x_lead = 0.075
    x_trail = -0.055
    l_x_nom = x_lead if direction > 0 else x_trail
    r_x_nom = x_trail if direction > 0 else x_lead

    q_nom = {
        "left_hip_pitch": -0.32, "right_hip_pitch": -0.32,
        "left_knee": 0.64, "right_knee": 0.64,
        "left_ankle": -0.32, "right_ankle": -0.32,
        "right_shoulder_pitch": -0.40, "right_shoulder_roll": -0.10, "right_shoulder_yaw": 0.12, "right_elbow": 0.45,
        "left_shoulder_pitch": -0.40, "left_shoulder_roll": 0.15, "left_shoulder_yaw": -0.45, "left_elbow": 0.40,
    }

    solver.data.qpos[:] = 0.0
    solver.data.qpos[2] = pelvis_z
    solver.data.qpos[3] = 1.0
    for jn, val in q_nom.items():
        solver.data.qpos[int(solver.model.joint(jn).qposadr[0])] = val

    qpos_traj = np.zeros((n_frames, solver.nq), dtype=np.float64)
    errs = []

    for pass_idx in range(2):
        for f in range(n_frames):
            phase = f / n_frames
            t = phase * period
            y_com = speed_y * t

            def strafe_foot(phi: float, x_nom: float, y_offset: float):
                # Stance [0, duty): foot stays motionless on ground in world Y!
                if phi < duty:
                    u_st = phi / duty
                    y_f = y_com + y_offset + (0.5 - u_st) * (speed_y * period * duty)
                    return np.array([x_nom, y_f, 0.0]), 0.0
                # Swing [duty, 1.0): cycloidal lateral step in direction of travel
                u_sw = (phi - duty) / (1.0 - duty)
                s = u_sw - math.sin(2.0 * math.pi * u_sw) / (2.0 * math.pi)
                y_start = y_com + y_offset - 0.5 * (speed_y * period * duty)
                y_end = y_com + y_offset + 0.5 * (speed_y * period * duty)
                y_f = y_start + (y_end - y_start) * s
                z_f = step_h * (math.sin(math.pi * u_sw) ** 1.3)
                pitch = 0.10 * math.sin(2.0 * math.pi * u_sw)
                return np.array([x_nom, y_f, z_f]), pitch

            l_pos, l_pitch = strafe_foot(phase, l_x_nom, +half_stance_y)
            r_pos, r_pitch = strafe_foot((phase + 0.5) % 1.0, r_x_nom, -half_stance_y)

            # Subtle vertical bounce + athletic lean slightly into strafe direction
            z_com = pelvis_z + 0.020 * math.sin(4.0 * math.pi * phase - math.pi / 4.0)
            pelvis_roll = -0.055 * direction - 0.035 * math.sin(2.0 * math.pi * phase)
            pelvis_yaw = -0.10 * direction + 0.04 * math.cos(2.0 * math.pi * phase)
            pelvis_pos = np.array([0.0, y_com, z_com])
            pelvis_rot = euler_xyz(pelvis_roll, 0.06, pelvis_yaw)

            # Upper torso counter-rotates cleanly so LiDAR & Gauss Carbine stay locked dead ahead (+X)!
            torso_rot = euler_xyz(-0.02 * direction, 0.06, 0.05)

            z_aim = z_com + 0.20 + 0.006 * math.sin(4.0 * math.pi * phase)
            r_wrist_pos = np.array([0.29, y_com - 0.14, z_aim])
            r_wrist_rot = euler_xyz(0.0, 0.02, 0.06)
            l_wrist_pos = np.array([0.36, y_com + 0.03, z_aim + 0.02])

            q_sol, err = solver.solve_frame(
                pelvis_pos=pelvis_pos,
                pelvis_rot=pelvis_rot,
                l_foot_pos=l_pos,
                l_foot_rot=euler_xyz(0.0, l_pitch, -0.08 * direction),
                r_foot_pos=r_pos,
                r_foot_rot=euler_xyz(0.0, r_pitch, -0.08 * direction),
                torso_rot=torso_rot,
                r_wrist_pos=r_wrist_pos,
                r_wrist_rot=r_wrist_rot,
                l_wrist_pos=l_wrist_pos,
                q_nom=q_nom,
                n_iters=28 if pass_idx == 1 else 14,
            )
            if pass_idx == 1:
                qpos_traj[f] = q_sol
                errs.append(err)

    meta = {
        "name": name,
        "fps": fps,
        "n_frames": n_frames,
        "duration_s": round(period, 4),
        "speed_mps": round(abs(speed_y), 3),
        "lateral_dir": direction,
        "stride_length_m": round(abs(speed_y * period), 4),
        "loop": True,
        "mean_ik_err_mm": round(float(np.mean(errs) * 1000.0), 2),
        "max_ik_err_mm": round(float(np.max(errs) * 1000.0), 2),
    }
    return qpos_traj, meta


def generate_fast_run_jump_clip(solver: WholeBodyIKSolver, fps: int = 60) -> Tuple[np.ndarray, Dict]:
    """
    High-speed athletic running leap (Jump_Run_Fast) driven by rigid-body projectile kinematics:
      - Phase 1 (0.00 - 0.14s): Single-leg explosive takeoff drive (right leg plants & extends
                                backward/downward while left lead knee drives HIGH & forward!)
      - Phase 2 (0.14 - 0.78s): Exact forward-momentum ballistic parabola (v_x=3.1 m/s, v_z0=3.14 m/s, g=9.81)
                                with dramatic split-hurdle mid-air stride & aggressive +20° forward torso lean,
                                cycling smoothly into forward landing reach!
      - Phase 3 (0.78 - 1.12s): Staggered forward-momentum landing lunge absorption -> recovery into sprint!
    """
    t_takeoff = 0.14
    g = 9.81
    v_z0 = 3.14  # flight duration = 2*3.14/9.81 = 0.640s, apex delta_z = 0.502m
    v_x = 3.10   # forward sprint speed during leap
    t_flight = 2.0 * v_z0 / g
    t_land = t_takeoff + t_flight  # ~0.78s
    duration = 1.12
    n_frames = int(round(duration * fps))

    z_run = 0.92
    z_takeoff = 1.02
    y_st = 0.18

    q_nom_base = {
        "left_hip_pitch": -0.35, "right_hip_pitch": -0.25,
        "left_knee": 0.65, "right_knee": 0.55,
        "left_ankle": -0.28, "right_ankle": -0.28,
        "right_shoulder_pitch": -0.38, "right_shoulder_roll": -0.12, "right_shoulder_yaw": 0.15, "right_elbow": 0.48,
        "left_shoulder_pitch": -0.55, "left_shoulder_roll": 0.18, "left_shoulder_yaw": -0.15, "left_elbow": 0.65,
    }

    solver.data.qpos[:] = 0.0
    solver.data.qpos[2] = z_run
    solver.data.qpos[3] = 1.0
    for jn, val in q_nom_base.items():
        solver.data.qpos[int(solver.model.joint(jn).qposadr[0])] = val

    qpos_traj = np.zeros((n_frames, solver.nq), dtype=np.float64)
    errs = []

    for f in range(n_frames):
        t = f / fps
        x_com = v_x * t

        if t < t_takeoff:
            # Phase 1: Single-leg explosive takeoff off planted right foot; left knee drives up & forward!
            u = smoothstep(t / t_takeoff)
            z_com = z_run - 0.12 * math.sin(math.pi * u * 0.65) + (z_takeoff - z_run) * (u ** 1.4)
            lean = 0.24 + 0.08 * u
            # Right foot drives back & pushes into toe-off
            r_foot = np.array([x_com + 0.04 - 0.22 * u, -y_st, 0.04 * max(0.0, (u - 0.55) / 0.45)])
            r_pitch = 0.40 * u
            # Left lead knee drives explosively forward and up!
            l_foot = np.array([x_com + 0.24 * u, +y_st, 0.04 + 0.28 * u])
            l_pitch = -0.18 * u
            lk_hint, rk_hint = 0.65 + 0.85 * u, 0.85 - 0.60 * u
            arm_pump = u
        elif t < t_land:
            # Phase 2: Exact ballistic flight with athletic mid-air scissor / hurdle split stride!
            tau = t - t_takeoff
            u_fl = tau / t_flight  # 0 (liftoff) -> 0.5 (apex) -> 1.0 (landing contact)
            z_com = z_takeoff + v_z0 * tau - 0.5 * g * (tau ** 2)
            apex_env = math.sin(math.pi * u_fl)
            lean = 0.32 - 0.10 * u_fl

            # Mid-air split stride:
            # - Early/Apex: Left leg driven HIGH forward, Right leg swept BACK & bent!
            # - Late flight (u_fl > 0.55): Left leg extends slightly forward to strike ground first;
            #   Right leg cycles forward underneath to catch the running stride!
            l_fwd = 0.28 * math.sin(math.pi * min(1.0, u_fl * 1.15)) + 0.18 * u_fl
            r_fwd = -0.34 * math.sin(math.pi * max(0.0, 1.0 - u_fl * 1.25)) - 0.10 * (1.0 - u_fl)
            l_z = max(0.02, (z_com - z_takeoff) + 0.30 * (apex_env ** 0.9))
            r_z = max(0.02, (z_com - z_takeoff) + 0.26 * (apex_env ** 1.1))
            l_foot = np.array([x_com + l_fwd, +y_st, l_z])
            r_foot = np.array([x_com + r_fwd, -y_st, r_z])
            l_pitch = -0.22 * (1.0 - u_fl) - 0.12 * u_fl  # heel ready for touchdown
            r_pitch = 0.38 * (1.0 - u_fl) - 0.08 * u_fl
            lk_hint = 1.45 * apex_env + 0.45 * (1.0 - apex_env)
            rk_hint = 1.25 * apex_env + 0.45 * (1.0 - apex_env)
            arm_pump = 1.0 - 1.3 * u_fl
        else:
            # Phase 3: Staggered forward-momentum landing absorption -> smooth recovery into sprint!
            u = (t - t_land) / (duration - t_land)
            if u < 0.40:
                ua = smoothstep(u / 0.40)
                z_com = z_takeoff * (1.0 - ua) + 0.74 * ua
                lean = 0.22 + 0.14 * ua
                lk_hint, rk_hint = 0.55 + 0.85 * ua, 0.55 + 0.75 * ua
            else:
                ur = smoothstep((u - 0.40) / 0.60)
                z_com = 0.74 + (z_run - 0.74) * ur
                lean = 0.36 - 0.17 * ur
                lk_hint, rk_hint = 1.40 - 0.75 * ur, 1.30 - 0.70 * ur
            l_foot = np.array([x_com + 0.16 * (1.0 - 0.5 * u), +y_st, 0.0])
            r_foot = np.array([x_com - 0.14 * (1.0 - 0.5 * u), -y_st, 0.0])
            l_pitch = -0.10 * max(0.0, 1.0 - u / 0.25)
            r_pitch = 0.14 * max(0.0, 1.0 - u / 0.25)
            arm_pump = -0.3 * (1.0 - u)

        pelvis_pos = np.array([x_com, 0.0, z_com])
        pelvis_rot = euler_xyz(0.0, lean * 0.68, 0.08 * arm_pump)
        torso_rot = euler_xyz(0.0, lean, -0.06 * arm_pump)

        # Right hand keeps Gauss Carbine braced high-ready; left arm pumps athletically for mid-air balance!
        z_aim = z_com + 0.19
        r_wrist_pos = np.array([x_com + 0.27, -0.17, z_aim + 0.03 * arm_pump])
        r_wrist_rot = euler_xyz(0.0, 0.10, 0.16)
        l_wrist_pos = np.array([
            x_com + 0.22 + 0.18 * arm_pump,
            +0.22,
            z_com + 0.18 + 0.10 * arm_pump,
        ])

        q_nom = dict(q_nom_base)
        q_nom["left_knee"] = lk_hint
        q_nom["right_knee"] = rk_hint
        q_nom["left_hip_pitch"] = -0.58 * lk_hint
        q_nom["right_hip_pitch"] = -0.45 * rk_hint

        q_sol, err = solver.solve_frame(
            pelvis_pos=pelvis_pos,
            pelvis_rot=pelvis_rot,
            l_foot_pos=l_foot,
            l_foot_rot=euler_xyz(0.0, l_pitch, 0.0),
            r_foot_pos=r_foot,
            r_foot_rot=euler_xyz(0.0, r_pitch, 0.0),
            torso_rot=torso_rot,
            r_wrist_pos=r_wrist_pos,
            r_wrist_rot=r_wrist_rot,
            l_wrist_pos=l_wrist_pos,
            q_nom=q_nom,
            n_iters=32,
        )
        qpos_traj[f] = q_sol
        errs.append(err)

    meta = {
        "name": "Jump_Run_Fast",
        "fps": fps,
        "n_frames": n_frames,
        "duration_s": round(duration, 4),
        "speed_mps": v_x,
        "stride_length_m": round(v_x * duration, 3),
        "loop": False,
        "takeoff_s": t_takeoff,
        "land_s": round(t_land, 4),
        "takeoff_vz_mps": v_z0,
        "apex_height_m": round((v_z0 ** 2) / (2.0 * g), 3),
        "mean_ik_err_mm": round(float(np.mean(errs) * 1000.0), 2),
        "max_ik_err_mm": round(float(np.max(errs) * 1000.0), 2),
    }
    return qpos_traj, meta


def generate_diagonal_walk_clip(
    solver: WholeBodyIKSolver,
    name: str,
    lateral_dir: float,
    fps: int = 60,
) -> Tuple[np.ndarray, Dict]:
    """
    Omnidirectional Diagonal Walk solved via MuJoCo Whole-Body IK on Unitree H1:
      - lateral_dir = +1.0 -> Walk_Diag_FL (Forward +X, Left  +Y)
      - lateral_dir = -1.0 -> Walk_Diag_FR (Forward +X, Right -Y)
    Because each H1 hip has both hip_roll (abduction/adduction) and hip_pitch (flexion/extension),
    the H1 natively tracks simultaneous [vx, vy, 0] commands at walking speeds WITHOUT rotating
    its torso heading (torso yaw ~ 0 deg). Zero-slip stance in both X and Y, plus slight outward
    swing clearance to guarantee zero leg-to-leg self-collision.
    """
    vx = 0.92                      # m/s forward (+X)
    vy = 0.64 * lateral_dir        # m/s lateral (+Y left / -Y right)
    speed = math.hypot(vx, vy)     # ~1.12 m/s at +-34.8 deg
    period = 0.94
    n_frames = int(round(period * fps))
    pelvis_z = 0.95
    duty = 0.60
    step_h = 0.095
    half_stance_y = 0.205          # conservative lateral stance clearance for omnidirectional stepping

    q_nom = {
        "left_hip_pitch": -0.30, "right_hip_pitch": -0.30,
        "left_knee": 0.60, "right_knee": 0.60,
        "left_ankle": -0.30, "right_ankle": -0.30,
        "right_shoulder_pitch": -0.40, "right_shoulder_roll": -0.10, "right_shoulder_yaw": 0.12, "right_elbow": 0.45,
        "left_shoulder_pitch": -0.40, "left_shoulder_roll": 0.15, "left_shoulder_yaw": -0.45, "left_elbow": 0.40,
    }

    solver.data.qpos[:] = 0.0
    solver.data.qpos[2] = pelvis_z
    solver.data.qpos[3] = 1.0
    for jn, val in q_nom.items():
        solver.data.qpos[int(solver.model.joint(jn).qposadr[0])] = val

    qpos_traj = np.zeros((n_frames, solver.nq), dtype=np.float64)
    errs = []

    for pass_idx in range(2):
        for f in range(n_frames):
            phase = f / n_frames
            t = phase * period
            x_com = vx * t
            y_com = vy * t

            def diag_walk_foot(phi: float, y_side: float):
                # World-grounded 2D foot trajectory: zero slip in both X & Y during stance!
                dx_half = 0.5 * vx * period * duty
                dy_half = 0.5 * vy * period * duty
                if phi < duty:
                    u_st = phi / duty
                    fx = x_com + (0.5 - u_st) * (2.0 * dx_half) + 0.025
                    fy = y_com + y_side + (0.5 - u_st) * (2.0 * dy_half)
                    if u_st < 0.12:
                        pitch = -0.10 * (1.0 - u_st / 0.12)
                    elif u_st > 0.86:
                        pitch = 0.16 * ((u_st - 0.86) / 0.14)
                    else:
                        pitch = 0.0
                    return np.array([fx, fy, 0.0]), pitch
                else:
                    u_sw = (phi - duty) / (1.0 - duty)
                    s = u_sw - math.sin(2.0 * math.pi * u_sw) / (2.0 * math.pi)
                    fx = (x_com - dx_half + 0.025) + (2.0 * dx_half) * s
                    # Outward lateral arc during mid-swing guarantees clean shin/ankle separation
                    outward_clear = math.copysign(0.032, y_side) * math.sin(math.pi * u_sw)
                    fy = (y_com + y_side - dy_half) + (2.0 * dy_half) * s + outward_clear
                    fz = step_h * (math.sin(math.pi * u_sw) ** 1.32)
                    if u_sw < 0.35:
                        pitch = 0.20 * math.sin(math.pi * (u_sw / 0.35))
                    elif u_sw > 0.65:
                        pitch = -0.14 * math.sin(math.pi * ((u_sw - 0.65) / 0.35))
                    else:
                        pitch = 0.0
                    return np.array([fx, fy, fz]), pitch

            l_pos, l_pitch = diag_walk_foot(phase, +half_stance_y)
            r_pos, r_pitch = diag_walk_foot((phase + 0.5) % 1.0, -half_stance_y)

            # Natural ZMP lateral weight shift + 2x cadence vertical bounce; heading stays strictly forward!
            y_sway = 0.038 * math.sin(2.0 * math.pi * phase)
            z_com = pelvis_z + 0.020 * math.sin(4.0 * math.pi * phase - math.pi / 4.0)
            pelvis_pos = np.array([x_com, y_com + y_sway, z_com])
            # Pelvis heading stays forward (0 deg mean yaw, tiny +-2 deg stride compliance)
            pelvis_roll = -0.035 * lateral_dir - 0.028 * math.sin(2.0 * math.pi * phase)
            pelvis_yaw = 0.035 * math.cos(2.0 * math.pi * phase)
            pelvis_rot = euler_xyz(pelvis_roll, 0.055, pelvis_yaw)

            # Torso & Gauss Carbine remain locked dead-ahead (+X) — true omnidirectional walk!
            torso_rot = euler_xyz(-0.012 * lateral_dir, 0.055, 0.0)
            z_aim = z_com + 0.20 + 0.005 * math.sin(4.0 * math.pi * phase)
            r_wrist_pos = np.array([x_com + 0.29, y_com + y_sway - 0.14, z_aim])
            r_wrist_rot = euler_xyz(0.0, 0.02, 0.06)
            l_wrist_pos = np.array([x_com + 0.36, y_com + y_sway + 0.03, z_aim + 0.02])

            q_sol, err = solver.solve_frame(
                pelvis_pos=pelvis_pos,
                pelvis_rot=pelvis_rot,
                l_foot_pos=l_pos,
                l_foot_rot=euler_xyz(0.0, l_pitch, 0.0),
                r_foot_pos=r_pos,
                r_foot_rot=euler_xyz(0.0, r_pitch, 0.0),
                torso_rot=torso_rot,
                r_wrist_pos=r_wrist_pos,
                r_wrist_rot=r_wrist_rot,
                l_wrist_pos=l_wrist_pos,
                q_nom=q_nom,
                n_iters=28 if pass_idx == 1 else 14,
            )
            if pass_idx == 1:
                qpos_traj[f] = q_sol
                errs.append(err)

    meta = {
        "name": name,
        "fps": fps,
        "n_frames": n_frames,
        "duration_s": round(period, 4),
        "speed_mps": round(speed, 3),
        "vx_mps": round(vx, 3),
        "vy_mps": round(vy, 3),
        "heading_deg": round(math.degrees(math.atan2(vy, vx)), 1),
        "lateral_dir": lateral_dir,
        "stride_length_m": round(speed * period, 4),
        "loop": True,
        "mean_ik_err_mm": round(float(np.mean(errs) * 1000.0), 2),
        "max_ik_err_mm": round(float(np.max(errs) * 1000.0), 2),
    }
    return qpos_traj, meta


def generate_diagonal_run_clip(
    solver: WholeBodyIKSolver,
    name: str,
    lateral_dir: float,
    fps: int = 60,
) -> Tuple[np.ndarray, Dict]:
    """
    Physically Constrained Moderate-Speed Diagonal Jog (1.78 m/s) solved via MuJoCo Whole-Body IK
    respecting Unitree H1 v1's real hardware constraints:
      1. Moderate speed ceiling (~1.78 m/s, well below the ~3.3 m/s sagittal sprint limit).
      2. Missing Ankle Roll (v1 H1 has 1-DoF pitch-only ankles): during running single-leg stance
         and high-impact landing, lateral ground reaction forces create roll moments the pitch-only
         ankle cannot counter directly. Therefore the pelvis partially yaws (~20 deg) into the
         diagonal travel vector so the legs run closer to their sagittal plane while the H1's
         wide-range torso yaw actuator (+-135 deg) counter-rotates to keep head sensors & Gauss
         Carbine aimed straight ahead (+X).
      3. Narrow Hip Roll Range (+-0.43 rad) & Self-Collision Avoidance: pelvis semi-alignment keeps
         hip_roll comfortably below mechanical saturation, and outward swing clearance guarantees
         strict leg separation throughout the flight phase.
    """
    vx = 1.50                      # m/s forward (+X)
    vy = 0.96 * lateral_dir        # m/s lateral (+Y left / -Y right)
    speed = math.hypot(vx, vy)     # 1.78 m/s moderate diagonal jog (~32.6 deg)
    travel_yaw = math.atan2(vy, vx)
    period = 0.68
    n_frames = int(round(period * fps))
    pelvis_z = 0.91
    duty = 0.44                    # true brief double-flight running phase
    step_h = 0.155
    half_stance_y = 0.195

    # Pelvis yaws ~62% of the way into the travel vector (~20 deg) to unload pitch-only ankles
    # and preserve hip-roll margin, while torso counter-yaws back to ~0 deg aim heading!
    pelvis_yaw_base = 0.62 * travel_yaw
    cos_py = math.cos(pelvis_yaw_base)
    sin_py = math.sin(pelvis_yaw_base)
    # Lateral stance axis perpendicular to pelvis heading (so hips remain symmetric & non-crossing)
    lat_vec = np.array([-sin_py, cos_py])

    q_nom = {
        "left_hip_pitch": -0.34, "right_hip_pitch": -0.34,
        "left_knee": 0.68, "right_knee": 0.68,
        "left_ankle": -0.32, "right_ankle": -0.32,
        "torso": -pelvis_yaw_base,
        "right_shoulder_pitch": -0.40, "right_shoulder_roll": -0.10, "right_shoulder_yaw": 0.14, "right_elbow": 0.46,
        "left_shoulder_pitch": -0.45, "left_shoulder_roll": 0.16, "left_shoulder_yaw": -0.18, "left_elbow": 0.62,
    }

    solver.data.qpos[:] = 0.0
    solver.data.qpos[2] = pelvis_z
    solver.data.qpos[3] = 1.0
    for jn, val in q_nom.items():
        solver.data.qpos[int(solver.model.joint(jn).qposadr[0])] = val

    qpos_traj = np.zeros((n_frames, solver.nq), dtype=np.float64)
    errs = []

    for pass_idx in range(2):
        for f in range(n_frames):
            phase = f / n_frames
            t = phase * period
            x_com = vx * t
            y_com = vy * t

            def diag_run_foot(phi: float, side_sign: float):
                # Stance offset perpendicular to semi-aligned pelvis avoids cross-leg self-collision
                off_xy = lat_vec * (side_sign * half_stance_y)
                dx_half = 0.5 * vx * period * duty
                dy_half = 0.5 * vy * period * duty
                if phi < duty:
                    u_st = phi / duty
                    fx = x_com + off_xy[0] + (0.5 - u_st) * (2.0 * dx_half) + 0.025 * cos_py
                    fy = y_com + off_xy[1] + (0.5 - u_st) * (2.0 * dy_half) + 0.025 * sin_py
                    if u_st < 0.14:
                        pitch = -0.12 * (1.0 - u_st / 0.14)
                    elif u_st > 0.84:
                        pitch = 0.24 * ((u_st - 0.84) / 0.16)
                    else:
                        pitch = 0.0
                    return np.array([fx, fy, 0.0]), pitch
                else:
                    u_sw = (phi - duty) / (1.0 - duty)
                    s = u_sw - math.sin(2.0 * math.pi * u_sw) / (2.0 * math.pi)
                    clear_xy = lat_vec * (side_sign * 0.042 * math.sin(math.pi * u_sw))
                    fx = (x_com + off_xy[0] - dx_half + 0.025 * cos_py) + (2.0 * dx_half) * s + clear_xy[0]
                    fy = (y_com + off_xy[1] - dy_half + 0.025 * sin_py) + (2.0 * dy_half) * s + clear_xy[1]
                    fz = step_h * (math.sin(math.pi * u_sw) ** 1.35)
                    if u_sw < 0.35:
                        pitch = 0.30 * math.sin(math.pi * (u_sw / 0.35))
                    elif u_sw > 0.65:
                        pitch = -0.18 * math.sin(math.pi * ((u_sw - 0.65) / 0.35))
                    else:
                        pitch = 0.0
                    return np.array([fx, fy, fz]), pitch

            l_pos, l_pitch = diag_run_foot(phase, +1.0)
            r_pos, r_pitch = diag_run_foot((phase + 0.5) % 1.0, -1.0)

            # Running bounce + subtle lateral ZMP sway along pelvis lateral axis
            sway_mag = 0.024 * math.sin(2.0 * math.pi * phase)
            px = x_com + lat_vec[0] * sway_mag
            py = y_com + lat_vec[1] * sway_mag
            pz = pelvis_z + 0.036 * math.sin(4.0 * math.pi * phase - math.pi / 4.0)
            pelvis_pos = np.array([px, py, pz])

            # Forward-diagonal lean decomposed into roll/pitch + pelvis yaw into travel direction
            lean_fwd = 0.145
            pelvis_roll = -0.065 * lateral_dir - 0.032 * math.sin(2.0 * math.pi * phase)
            pelvis_yaw = pelvis_yaw_base + 0.05 * math.cos(2.0 * math.pi * phase)
            pelvis_rot = euler_xyz(pelvis_roll, lean_fwd * 0.72, pelvis_yaw)

            # Upper torso counter-yaws back to forward tactical heading (+X), leaving only tiny +-3 deg dynamic motion
            torso_yaw = 0.06 * lateral_dir - 0.04 * math.cos(2.0 * math.pi * phase)
            torso_rot = euler_xyz(-0.045 * lateral_dir, lean_fwd, torso_yaw)

            # Right hand keeps Gauss Carbine braced high-ready forward; left arm pumps athletically for balance
            z_aim = pz + 0.19 + 0.012 * math.sin(4.0 * math.pi * phase)
            r_wrist_pos = np.array([px + 0.28, py - 0.16, z_aim])
            r_wrist_rot = euler_xyz(0.0, 0.08, 0.12)
            l_swing = math.sin(2.0 * math.pi * phase)
            l_wrist_pos = np.array([px + 0.24 + 0.13 * l_swing, py + 0.21, pz + 0.17 + 0.05 * l_swing])

            # Feet align close to semi-aligned pelvis yaw so 1-DoF pitch ankles roll cleanly along travel!
            foot_yaw = pelvis_yaw_base * 0.92
            q_sol, err = solver.solve_frame(
                pelvis_pos=pelvis_pos,
                pelvis_rot=pelvis_rot,
                l_foot_pos=l_pos,
                l_foot_rot=euler_xyz(0.0, l_pitch, foot_yaw),
                r_foot_pos=r_pos,
                r_foot_rot=euler_xyz(0.0, r_pitch, foot_yaw),
                torso_rot=torso_rot,
                r_wrist_pos=r_wrist_pos,
                r_wrist_rot=r_wrist_rot,
                l_wrist_pos=l_wrist_pos,
                q_nom=q_nom,
                n_iters=30 if pass_idx == 1 else 15,
            )
            if pass_idx == 1:
                qpos_traj[f] = q_sol
                errs.append(err)

    meta = {
        "name": name,
        "fps": fps,
        "n_frames": n_frames,
        "duration_s": round(period, 4),
        "speed_mps": round(speed, 3),
        "vx_mps": round(vx, 3),
        "vy_mps": round(vy, 3),
        "heading_deg": round(math.degrees(travel_yaw), 1),
        "pelvis_yaw_cmd_deg": round(math.degrees(pelvis_yaw_base), 1),
        "lateral_dir": lateral_dir,
        "stride_length_m": round(speed * period, 4),
        "loop": True,
        "mean_ik_err_mm": round(float(np.mean(errs) * 1000.0), 2),
        "max_ik_err_mm": round(float(np.max(errs) * 1000.0), 2),
    }
    return qpos_traj, meta


# ---------------------------------------------------------------------------
# MuJoCo Inverse Dynamics Audit (mj_inverse) & Hardware EGL Rollout Renderer
# ---------------------------------------------------------------------------

def audit_dynamics(model: mujoco.MjModel, qpos_traj: np.ndarray, fps: int, loop: bool) -> Dict:
    """Runs MuJoCo mj_inverse across the trajectory to audit foot contact & actuator torque loads."""
    d = mujoco.MjData(model)
    dt = 1.0 / fps
    n = len(qpos_traj)
    j_qadr = np.array([int(model.joint(jn).qposadr[0]) for jn in JOINT_NAMES])
    j_dadr = np.array([int(model.joint(jn).dofadr[0]) for jn in JOINT_NAMES])
    j_low = np.array([float(model.joint(jn).range[0]) for jn in JOINT_NAMES])
    j_high = np.array([float(model.joint(jn).range[1]) for jn in JOINT_NAMES])
    ctrl_max = np.array([abs(float(model.actuator(jn).ctrlrange[1])) for jn in JOINT_NAMES])

    min_foot_z = 1e9
    max_foot_z = -1e9
    min_foot_sep = 1e9
    max_hip_roll = 0.0
    pelvis_yaws = []
    torso_yaws = []
    peak_torque_ratio = 0.0
    limit_violations = 0
    l_hr_adr = int(model.joint("left_hip_roll").qposadr[0])
    r_hr_adr = int(model.joint("right_hip_roll").qposadr[0])
    hr_lim = float(abs(model.joint("left_hip_roll").range[1]))

    qvel_buf = np.zeros((n, model.nv))
    for i in range(n):
        i_next = (i + 1) % n if loop else min(n - 1, i + 1)
        i_prev = (i - 1) % n if loop else max(0, i - 1)
        # Finite-difference tangent velocity via mj_differentiatePos
        v_tmp = np.zeros(model.nv)
        if i_next != i_prev:
            mujoco.mj_differentiatePos(model, v_tmp, 2.0 * dt if (i_next != i and i_prev != i) else dt, qpos_traj[i_prev], qpos_traj[i_next])
        qvel_buf[i] = v_tmp

    for i in range(n):
        d.qpos[:] = qpos_traj[i]
        d.qvel[:] = qvel_buf[i]
        i_next = (i + 1) % n if loop else min(n - 1, i + 1)
        i_prev = (i - 1) % n if loop else max(0, i - 1)
        span = 2.0 * dt if (i_next != i and i_prev != i) else dt
        d.qacc[:] = (qvel_buf[i_next] - qvel_buf[i_prev]) / max(span, 1e-6)

        mujoco.mj_forward(model, d)
        mujoco.mj_inverse(model, d)

        q_act = d.qpos[j_qadr]
        if np.any(q_act < j_low - 1e-4) or np.any(q_act > j_high + 1e-4):
            limit_violations += 1

        max_hip_roll = max(max_hip_roll, abs(float(d.qpos[l_hr_adr])), abs(float(d.qpos[r_hr_adr])))

        # Exclude floating-base residual wrench (external ground reaction forces handle base); check actuated joints
        tau_act = np.abs(d.qfrc_inverse[j_dadr])
        peak_torque_ratio = max(peak_torque_ratio, float(np.max(tau_act / np.maximum(ctrl_max, 1.0))))

        lp = d.site("left_foot_sole").xpos
        rp = d.site("right_foot_sole").xpos
        min_foot_z = min(min_foot_z, float(lp[2]), float(rp[2]))
        max_foot_z = max(max_foot_z, float(lp[2]), float(rp[2]))
        min_foot_sep = min(min_foot_sep, float(np.linalg.norm(lp - rp)))

        R_pel = d.body("pelvis").xmat.reshape(3, 3)
        R_tor = d.site("torso_aim").xmat.reshape(3, 3)
        pelvis_yaws.append(math.degrees(math.atan2(float(R_pel[1, 0]), float(R_pel[0, 0]))))
        torso_yaws.append(math.degrees(math.atan2(float(R_tor[1, 0]), float(R_tor[0, 0]))))

    return {
        "joint_limit_violations": limit_violations,
        "min_foot_sole_z_mm": round(min_foot_z * 1000.0, 2),
        "max_foot_clearance_mm": round(max_foot_z * 1000.0, 2),
        "min_foot_sep_mm": round(min_foot_sep * 1000.0, 1),
        "max_hip_roll_deg": round(math.degrees(max_hip_roll), 2),
        "hip_roll_pct_of_limit": round(100.0 * max_hip_roll / max(hr_lim, 1e-6), 1),
        "mean_pelvis_yaw_deg": round(float(np.mean(pelvis_yaws)), 1),
        "mean_torso_yaw_deg": round(float(np.mean(torso_yaws)), 1),
        "peak_torque_pct_of_limit": round(peak_torque_ratio * 100.0, 1),
    }


def render_clip_video_and_strip(
    model: mujoco.MjModel,
    qpos_traj: np.ndarray,
    clip_name: str,
    fps: int,
    n_repeats: int = 3,
    n_strip_frames: int = 5,
    azimuth: float | None = None,
) -> np.ndarray:
    """Renders a tracking-camera MP4 rollout in MuJoCo EGL and returns a horizontal keyframe strip."""
    d = mujoco.MjData(model)
    w, h = 720, 540
    renderer = mujoco.Renderer(model, height=h, width=w)
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
    cam.trackbodyid = model.body("pelvis").id
    cam.distance = 2.65
    cam.elevation = -14.0 if "Diag" in clip_name else -12.0
    cam.azimuth = azimuth if azimuth is not None else (135.0 if clip_name != "Aim_Sweep_Recoil" else 148.0)

    mp4_path = os.path.join(SIM_OUT_DIR, f"h1_{clip_name.lower()}.mp4")
    writer = cv2.VideoWriter(mp4_path, cv2.VideoWriter_fourcc(*"mp4v"), fps, (w, h))

    n = len(qpos_traj)
    stride_dx = float(qpos_traj[-1, 0] - qpos_traj[0, 0]) if n > 1 else 0.0
    stride_dy = float(qpos_traj[-1, 1] - qpos_traj[0, 1]) if n > 1 else 0.0
    strip_indices = set(np.linspace(0, n - 1, n_strip_frames, dtype=int).tolist())
    strip_imgs = []

    for rep in range(n_repeats):
        for i in range(n):
            q = qpos_traj[i].copy()
            q[0] += rep * stride_dx
            q[1] += rep * stride_dy
            d.qpos[:] = q
            mujoco.mj_forward(model, d)
            renderer.update_scene(d, camera=cam)
            rgb = renderer.render()
            bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
            cv2.putText(
                bgr,
                f"Unitree H1 MuJoCo IK | {clip_name} | frame {i+1:03d}/{n:03d}",
                (16, 30),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.62,
                (235, 240, 245),
                2,
                cv2.LINE_AA,
            )
            writer.write(bgr)
            if rep == 0 and i in strip_indices:
                thumb = cv2.resize(bgr, (360, 270), interpolation=cv2.INTER_AREA)
                cv2.putText(
                    thumb,
                    f"{clip_name} ({int(100 * i / max(1, n - 1))}%)",
                    (10, 24),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.52,
                    (120, 245, 255),
                    1,
                    cv2.LINE_AA,
                )
                strip_imgs.append(thumb)

    writer.release()
    renderer.close()
    return np.hstack(strip_imgs)


# ---------------------------------------------------------------------------
# Main entry point
# ---------------------------------------------------------------------------

def main():
    t0 = time.time()
    print("Loading Unitree H1 MuJoCo model with end-effector sites...")
    model, data = load_h1_model_with_sites()
    solver = WholeBodyIKSolver(model, data)

    clips_spec = [
        # (name, fn)
        ("Walk_Aim", lambda: generate_locomotion_clip(
            solver, "Walk_Aim", speed=1.15, period=1.00, fps=60,
            pelvis_z=0.96, pelvis_bounce=0.022, pelvis_sway=0.042,
            torso_lean=0.05, step_height=0.095, duty_factor=0.60,
            stance_half_width=0.19, two_hand_weapon=True,
        )),
        ("Run_Tactical", lambda: generate_locomotion_clip(
            solver, "Run_Tactical", speed=2.85, period=0.64, fps=60,
            pelvis_z=0.92, pelvis_bounce=0.045, pelvis_sway=0.028,
            torso_lean=0.19, step_height=0.175, duty_factor=0.42,
            stance_half_width=0.175, two_hand_weapon=False,
        )),
        ("Crouch_Stealth", lambda: generate_locomotion_clip(
            solver, "Crouch_Stealth", speed=0.65, period=1.20, fps=60,
            pelvis_z=0.77, pelvis_bounce=0.014, pelvis_sway=0.050,
            torso_lean=0.14, step_height=0.075, duty_factor=0.66,
            stance_half_width=0.205, two_hand_weapon=True, crouch_arms=True,
        )),
        ("Aim_Sweep_Recoil", lambda: generate_aim_recoil_clip(solver, fps=60)),
        ("Jump_Tactical", lambda: generate_jump_clip(solver, fps=60)),
        ("Turn_Left_Pivot", lambda: generate_turn_pivot_clip(solver, "Turn_Left_Pivot", +1.0, fps=60)),
        ("Turn_Right_Pivot", lambda: generate_turn_pivot_clip(solver, "Turn_Right_Pivot", -1.0, fps=60)),
        ("Strafe_Walk_Left", lambda: generate_strafe_walk_clip(solver, "Strafe_Walk_Left", +1.0, fps=60)),
        ("Strafe_Walk_Right", lambda: generate_strafe_walk_clip(solver, "Strafe_Walk_Right", -1.0, fps=60)),
        ("Jump_Run_Fast", lambda: generate_fast_run_jump_clip(solver, fps=60)),
        ("Walk_Diag_FL", lambda: generate_diagonal_walk_clip(solver, "Walk_Diag_FL", +1.0, fps=60)),
        ("Walk_Diag_FR", lambda: generate_diagonal_walk_clip(solver, "Walk_Diag_FR", -1.0, fps=60)),
        ("Run_Diag_FL", lambda: generate_diagonal_run_clip(solver, "Run_Diag_FL", +1.0, fps=60)),
        ("Run_Diag_FR", lambda: generate_diagonal_run_clip(solver, "Run_Diag_FR", -1.0, fps=60)),
    ]

    npz_payload = {"joint_names": np.array(JOINT_NAMES)}
    all_meta = {}
    strip_rows = []
    diag_rows = []

    for name, fn in clips_spec:
        print(f"Solving Whole-Body MuJoCo IK for {name}...")
        qpos_traj, meta = fn()
        dyn = audit_dynamics(model, qpos_traj, fps=meta["fps"], loop=meta["loop"])
        meta["dynamics_audit"] = dyn
        all_meta[name] = meta
        npz_payload[f"{name}_qpos"] = qpos_traj
        print(
            f"  -> {meta['n_frames']} frames | IK={meta['mean_ik_err_mm']}mm (max {meta['max_ik_err_mm']}mm) "
            f"| foot_z=[{dyn['min_foot_sole_z_mm']}, {dyn['max_foot_clearance_mm']}]mm "
            f"| sep={dyn['min_foot_sep_mm']}mm | hip_roll={dyn['max_hip_roll_deg']}deg ({dyn['hip_roll_pct_of_limit']}%) "
            f"| pel_yaw={dyn['mean_pelvis_yaw_deg']}deg tor_yaw={dyn['mean_torso_yaw_deg']}deg "
            f"| viol={dyn['joint_limit_violations']}"
        )
        az = 152.0 if name.endswith("_FL") else (120.0 if name.endswith("_FR") else None)
        strip = render_clip_video_and_strip(
            model, qpos_traj, name, fps=meta["fps"], n_repeats=3 if meta["loop"] else 1, azimuth=az
        )
        strip_rows.append(strip)
        if "Diag" in name:
            diag_rows.append(strip)

    # Save trajectory bundle + metadata JSON
    npz_path = os.path.join(SIM_OUT_DIR, "h1_ik_clips.npz")
    np.savez_compressed(npz_path, **npz_payload)
    meta_path = os.path.join(SIM_OUT_DIR, "h1_ik_clips_meta.json")
    with open(meta_path, "w") as f:
        json.dump({"joint_names": JOINT_NAMES, "clips": all_meta}, f, indent=2)

    # Save full contact sheet & dedicated 4-row Diagonal IK Contact Sheet
    sheet = np.vstack(strip_rows)
    sheet_path = os.path.join(PREVIEW_DIR, "06_mujoco_ik_gait_sheet.png")
    cv2.imwrite(sheet_path, sheet)
    if diag_rows:
        diag_sheet_path = os.path.join(PREVIEW_DIR, "09_h1_diagonal_ik_sheet.png")
        cv2.imwrite(diag_sheet_path, np.vstack(diag_rows))
        print(f"Saved Diagonal IK Sheet: {diag_sheet_path}")
    print(f"All {len(clips_spec)} MuJoCo IK clips generated & verified in {time.time() - t0:.1f}s!")
    print(f"Saved: {npz_path}\nSaved: {sheet_path}")


if __name__ == "__main__":
    main()
