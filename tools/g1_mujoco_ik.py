#!/usr/bin/env python3
"""
MuJoCo 4.0 Whole-Body Differential IK Solver for Unitree G1 (G1-PATROL enemy humanoid):
  - Loads official mujoco_menagerie/unitree_g1/scene.xml (29-DoF real humanoid!)
  - Solves two grounded military-base animations:
      1. G1_Patrol_Walk (0.95 m/s perimeter patrol carrying compact 4-Stage Gauss PDW)
      2. G1_Combat_Aim  (braced combat aim stance with subtle scan & recoil ready)
  - Saves remaster_work/robotics_act1/sim_clips/g1_ik_clips.npz & g1_ik_clips_meta.json
"""

from __future__ import annotations

import json
import math
import os
import time
from typing import Dict, Tuple

os.environ.setdefault("MUJOCO_GL", "egl")

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation as Rot

WORKSPACE = "/home/mosal/_dev/Project IGI"
G1_SCENE_XML = os.path.join(
    WORKSPACE, "remaster_work/robotics_act1/sources/mujoco_menagerie/unitree_g1/scene.xml"
)
SIM_OUT_DIR = os.path.join(WORKSPACE, "remaster_work/robotics_act1/sim_clips")
os.makedirs(SIM_OUT_DIR, exist_ok=True)


def euler_xyz(roll: float, pitch: float, yaw: float) -> np.ndarray:
    return Rot.from_euler("xyz", [roll, pitch, yaw]).as_matrix()


def rot_error_world(R_t: np.ndarray, R_c: np.ndarray) -> np.ndarray:
    return Rot.from_matrix(R_t @ R_c.T).as_rotvec()


def load_g1_model():
    spec = mujoco.MjSpec.from_file(G1_SCENE_XML)
    # Foot sole contact sites (foot spheres at z = -0.03, r = 0.005 -> sole at -0.035)
    spec.body("left_ankle_roll_link").add_site(name="l_sole", pos=[0.035, 0.0, -0.035], size=[0.01, 0.01, 0.01])
    spec.body("right_ankle_roll_link").add_site(name="r_sole", pos=[0.035, 0.0, -0.035], size=[0.01, 0.01, 0.01])
    spec.body("right_wrist_yaw_link").add_site(name="r_hand", pos=[0.06, 0.0, 0.0], size=[0.01, 0.01, 0.01])
    spec.body("left_wrist_yaw_link").add_site(name="l_hand", pos=[0.06, 0.0, 0.0], size=[0.01, 0.01, 0.01])
    spec.body("torso_link").add_site(name="torso_aim", pos=[0.0, 0.0, 0.22], size=[0.01, 0.01, 0.01])
    model = spec.compile()
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    return model, data


def solve_g1_ik():
    t0 = time.time()
    m, d = load_g1_model()

    # Collect all non-free joint names & limits cleanly via named access
    joint_names = []
    for i in range(m.njnt):
        j = m.joint(i)
        if j.type != mujoco.mjtJoint.mjJNT_FREE:
            joint_names.append(j.name)

    j_qadr = np.array([int(m.joint(jn).qposadr[0]) for jn in joint_names], dtype=int)
    j_dadr = np.array([int(m.joint(jn).dofadr[0]) for jn in joint_names], dtype=int)
    j_low = np.array([float(m.joint(jn).range[0]) + 0.02 for jn in joint_names], dtype=float)
    j_high = np.array([float(m.joint(jn).range[1]) - 0.02 for jn in joint_names], dtype=float)

    sites = {s: m.site(s).id for s in ["l_sole", "r_sole", "r_hand", "l_hand", "torso_aim"]}
    pelvis_id = m.body("pelvis").id

    def solve_frame(pelvis_pos, pelvis_rot, l_foot, l_rot, r_foot, r_rot, torso_rot, r_hand, r_hand_rot, l_hand, q_nom, n_iters=24):
        q_nom_vec = np.array([q_nom.get(jn, 0.0) for jn in joint_names], dtype=float)
        qp = Rot.from_matrix(pelvis_rot).as_quat()
        d.qpos[0:3] = pelvis_pos
        d.qpos[3:7] = [qp[3], qp[0], qp[1], qp[2]]
        jacp = np.zeros((3, m.nv))
        jacr = np.zeros((3, m.nv))
        max_err = 0.0

        for _ in range(n_iters):
            mujoco.mj_kinematics(m, d)
            mujoco.mj_comPos(m, d)
            J_rows, e_rows = [], []

            def add_site(sname, pt, rt, wp, wr):
                jacp[:] = 0.0
                jacr[:] = 0.0
                mujoco.mj_jacSite(m, d, jacp, jacr, sites[sname])
                ep = pt - d.site(sname).xpos
                J_rows.append(wp * jacp)
                e_rows.append(wp * ep)
                if rt is not None and wr > 0:
                    er = rot_error_world(rt, d.site(sname).xmat.reshape(3, 3))
                    J_rows.append(wr * jacr)
                    e_rows.append(wr * er)
                return float(np.linalg.norm(ep))

            jacp[:] = 0.0
            jacr[:] = 0.0
            mujoco.mj_jacBody(m, d, jacp, jacr, pelvis_id)
            J_rows.append(14.0 * jacp)
            e_rows.append(14.0 * (pelvis_pos - d.body("pelvis").xpos))
            J_rows.append(10.0 * jacr)
            e_rows.append(10.0 * rot_error_world(pelvis_rot, d.body("pelvis").xmat.reshape(3, 3)))

            el = add_site("l_sole", l_foot, l_rot, 18.0, 5.0)
            er = add_site("r_sole", r_foot, r_rot, 18.0, 5.0)

            jacp[:] = 0.0
            jacr[:] = 0.0
            mujoco.mj_jacSite(m, d, jacp, jacr, sites["torso_aim"])
            J_rows.append(6.5 * jacr)
            e_rows.append(6.5 * rot_error_world(torso_rot, d.site("torso_aim").xmat.reshape(3, 3)))

            erh = add_site("r_hand", r_hand, r_hand_rot, 10.0, 3.0)
            elh = add_site("l_hand", l_hand, None, 8.0, 0.0)

            J_post = np.zeros((len(joint_names), m.nv))
            e_post = np.zeros(len(joint_names))
            for k in range(len(joint_names)):
                J_post[k, j_dadr[k]] = 0.45
                e_post[k] = 0.45 * (q_nom_vec[k] - d.qpos[j_qadr[k]])
            J_rows.append(J_post)
            e_rows.append(e_post)

            J = np.vstack(J_rows)
            e = np.concatenate(e_rows)
            dq = np.linalg.solve(J.T @ J + (0.045 ** 2) * np.eye(m.nv), J.T @ e)
            dq = np.clip(dq, -0.35, 0.35)
            mujoco.mj_integratePos(m, d.qpos, dq * 0.72, 1.0)
            d.qpos[j_qadr] = np.clip(d.qpos[j_qadr], j_low, j_high)
            max_err = max(el, er, erh, elh)
            if max_err < 0.0025:
                break

        mujoco.mj_kinematics(m, d)
        return d.qpos.copy(), max_err

    q_nom = {
        "left_hip_pitch_joint": -0.26, "right_hip_pitch_joint": -0.26,
        "left_knee_joint": 0.52, "right_knee_joint": 0.52,
        "left_ankle_pitch_joint": -0.26, "right_ankle_pitch_joint": -0.26,
        "right_shoulder_pitch_joint": -0.35, "right_shoulder_roll_joint": -0.15, "right_elbow_joint": 0.65,
        "left_shoulder_pitch_joint": -0.35, "left_shoulder_roll_joint": 0.18, "left_elbow_joint": 0.65,
    }

    # --- Clip 1: G1_Patrol_Walk (0.90 m/s, 0.90s loop @ 30 FPS -> compact light GLB!) ---
    fps = 30
    period = 0.90
    n_walk = int(round(period * fps))
    speed = 0.90
    pelvis_z = 0.735
    y_st = 0.12
    duty = 0.60

    d.qpos[:] = 0.0
    d.qpos[2] = pelvis_z
    d.qpos[3] = 1.0
    for jn, v in q_nom.items():
        d.qpos[int(m.joint(jn).qposadr[0])] = v

    walk_traj = np.zeros((n_walk, m.nq), dtype=np.float64)
    walk_errs = []
    for pass_i in range(2):
        for f in range(n_walk):
            phi = f / n_walk
            x_c = speed * phi * period

            def foot_g1(p_f, ys):
                if p_f < duty:
                    u = p_f / duty
                    xf = x_c + (0.5 - u) * (speed * period * duty) + 0.02
                    pitch = -0.08 * (1 - u / 0.12) if u < 0.12 else (0.14 * ((u - 0.86) / 0.14) if u > 0.86 else 0.0)
                    return np.array([xf, ys, 0.0]), pitch
                u = (p_f - duty) / (1.0 - duty)
                s = u - math.sin(2.0 * math.pi * u) / (2.0 * math.pi)
                xb = x_c - 0.5 * (speed * period * duty) + 0.02
                xf = x_c + 0.5 * (speed * period * duty) + 0.02
                z = 0.075 * (math.sin(math.pi * u) ** 1.3)
                pitch = 0.18 * math.sin(math.pi * (u / 0.35)) if u < 0.35 else (-0.14 * math.sin(math.pi * ((u - 0.65) / 0.35)) if u > 0.65 else 0.0)
                return np.array([xb + (xf - xb) * s, ys, z]), pitch

            lp, lpt = foot_g1(phi, +y_st)
            rp, rpt = foot_g1((phi + 0.5) % 1.0, -y_st)
            yc = 0.028 * math.sin(2.0 * math.pi * phi)
            zc = pelvis_z + 0.015 * math.sin(4.0 * math.pi * phi - math.pi / 4.0)
            p_pos = np.array([x_c, yc, zc])
            p_rot = euler_xyz(-0.03 * math.sin(2.0 * math.pi * phi), 0.04, 0.05 * math.cos(2.0 * math.pi * phi))
            t_rot = euler_xyz(0.0, 0.06, 0.05)
            z_aim = zc + 0.18 + 0.006 * math.sin(4.0 * math.pi * phi)
            rh = np.array([x_c + 0.23, yc - 0.11, z_aim])
            lh = np.array([x_c + 0.31, yc + 0.01, z_aim + 0.01])

            q_s, err = solve_frame(p_pos, p_rot, lp, euler_xyz(0, lpt, 0), rp, euler_xyz(0, rpt, 0), t_rot, rh, euler_xyz(0, 0.02, 0.05), lh, q_nom, 22 if pass_i == 1 else 12)
            if pass_i == 1:
                walk_traj[f] = q_s
                walk_errs.append(err)

    # --- Clip 2: G1_Combat_Aim (1.0s braced combat aim & scan @ 30 FPS) ---
    n_aim = 30
    aim_traj = np.zeros((n_aim, m.nq), dtype=np.float64)
    aim_errs = []
    for f in range(n_aim):
        u = f / n_aim
        yaw_scan = 0.16 * math.sin(2.0 * math.pi * u)
        zc = 0.715 + 0.005 * math.sin(2.0 * math.pi * u)
        p_pos = np.array([0.0, 0.0, zc])
        p_rot = euler_xyz(0.0, 0.06, yaw_scan * 0.35)
        t_rot = euler_xyz(0.0, 0.08, yaw_scan)
        R_a = euler_xyz(0.0, 0.0, yaw_scan)
        ch = np.array([0.0, 0.0, zc + 0.21])
        rh = ch + R_a @ np.array([0.25, -0.10, -0.01])
        lh = ch + R_a @ np.array([0.33, 0.02, 0.0])
        q_s, err = solve_frame(
            p_pos, p_rot,
            np.array([0.09, +0.125, 0.0]), euler_xyz(0, 0, 0.08),
            np.array([-0.07, -0.125, 0.0]), euler_xyz(0, 0, -0.15),
            t_rot, rh, R_a, lh, q_nom, 22
        )
        aim_traj[f] = q_s
        aim_errs.append(err)

    npz_path = os.path.join(SIM_OUT_DIR, "g1_ik_clips.npz")
    np.savez_compressed(npz_path, joint_names=np.array(joint_names), G1_Patrol_Walk_qpos=walk_traj, G1_Combat_Aim_qpos=aim_traj)
    meta = {
        "joint_names": joint_names,
        "clips": {
            "G1_Patrol_Walk": {"fps": fps, "n_frames": n_walk, "loop": True, "mean_err_mm": round(float(np.mean(walk_errs) * 1000), 2)},
            "G1_Combat_Aim": {"fps": fps, "n_frames": n_aim, "loop": True, "mean_err_mm": round(float(np.mean(aim_errs) * 1000), 2)},
        },
    }
    with open(os.path.join(SIM_OUT_DIR, "g1_ik_clips_meta.json"), "w") as f:
        json.dump(meta, f, indent=2)
    print(f"G1 MuJoCo IK solved in {time.time() - t0:.1f}s: Walk err={meta['clips']['G1_Patrol_Walk']['mean_err_mm']}mm, Aim err={meta['clips']['G1_Combat_Aim']['mean_err_mm']}mm")


if __name__ == "__main__":
    solve_g1_ik()
