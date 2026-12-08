"""rarm-osc: operational-space controller for both arms, streaming joint position targets.

A port of rarm_osc (the ROS 2 node). The control law is the same:
task-space PD on the TCP pose, through the dynamically consistent inverse
J_bar = M^-1 J^T Lambda, plus a null-space joint-posture PD:

    a_task = -Kp e - Kd (J qd)
    qdd    = J_bar a_task + (I - J_bar J) (-kp_j (q - q_rest) - kd_j qd)

What changed: OpenArm motors (and dora-openarm) take position targets, not
torques. So instead of tau = J^T Lambda a_task + g + c, the commanded joint
acceleration is double-integrated into a reference trajectory (q_ref, qd_ref),
which is streamed as the position command. The dynamics are evaluated along
the reference: the controller behaves like an ideal impedance-controlled
arm that the motors' PD servo tracks. Gravity and contact are left to the
servo, so expect some sag/tracking error on hardware (the motor kp is low).
If the measured arm drifts more than RESYNC rad from the reference, the
reference resets to the measured state. Rigid-body quantities come from
MuJoCo on the same scene as the simulator (frax/JAX before).

Inputs:
  state_right / state_left              dora-openarm state struct (drives the loop)
  target_pose_right / target_pose_left  float32[7] [x y z qw qx qy qz] in world frame
                                        (optional; default: hold start pose)
Outputs:
  position_right / position_left        [{"qpos": float32[8]}]

Env:
  OSC_DEMO   circle (default) | hold. circle: the target traces a 5 cm circle
             in the y-z plane around the start pose, until a target_pose_* arrives.
  KP_POS KP_ROT KD_POS KD_ROT KP_JOINT KD_JOINT   gains (defaults as rarm_osc)
"""

from __future__ import annotations

import os
import time
from dataclasses import dataclass

import dora
import mujoco
import numpy as np

from rarm import arrow, robot

RESYNC = 0.3  # rad
MAX_ACC = 20.0  # rad/s^2
MAX_VEL = 1.5  # rad/s, below the driver's velocity limits
DT_RANGE = (1e-4, 0.02)  # s; dt from state arrival, clamped


@dataclass
class Gains:
    kp_pos: float = 50.0
    kp_rot: float = 20.0
    kd_pos: float = 20.0
    kd_rot: float = 10.0
    kp_joint: float = 10.0
    kd_joint: float = 5.0

    @classmethod
    def from_env(cls) -> Gains:
        return cls(**{k: float(os.environ.get(k.upper(), str(v))) for k, v in vars(cls()).items()})


def orientation_error(quat: np.ndarray, quat_des: np.ndarray) -> np.ndarray:
    """World-frame rotation vector taking quat_des to quat."""
    err = np.zeros(3)
    mujoco.mju_subQuat(err, quat, quat_des)  # in quat_des's frame
    rot_des = np.zeros(9)
    mujoco.mju_quat2Mat(rot_des, quat_des)
    return rot_des.reshape(3, 3) @ err


class ArmOSC:
    """OSC for one arm, integrating its own reference trajectory."""

    def __init__(self, model: mujoco.MjModel, side: str, gains: Gains):
        self.model, self.data = model, mujoco.MjData(model)
        jids = [model.joint(n).id for n in robot.joint_names(side)]
        self.qadr = model.jnt_qposadr[jids]
        self.dadr = model.jnt_dofadr[jids]
        self.range = model.jnt_range[jids]
        self.body = model.body(robot.tcp_body(side)).id
        self.kp = np.r_[np.full(3, gains.kp_pos), np.full(3, gains.kp_rot)]
        self.kd = np.r_[np.full(3, gains.kd_pos), np.full(3, gains.kd_rot)]
        self.kp_j, self.kd_j = gains.kp_joint, gains.kd_joint
        self.q_ref = self.qd_ref = self.q_rest = None
        self.gripper = 0.0
        self.home_pose = None  # (pos, quat) at start
        self.target = None  # (pos, quat)

    def _kinematics(self, q: np.ndarray):
        d = self.data
        d.qpos[self.qadr] = q
        mujoco.mj_kinematics(self.model, d)
        mujoco.mj_comPos(self.model, d)
        mujoco.mj_crb(self.model, d)
        jacp, jacr = np.zeros((3, self.model.nv)), np.zeros((3, self.model.nv))
        mujoco.mj_jacBody(self.model, d, jacp, jacr, self.body)
        jac = np.vstack([jacp, jacr])[:, self.dadr]
        full_m = np.zeros((self.model.nv, self.model.nv))
        mujoco.mj_fullM(self.model, d, full_m)
        mass = full_m[np.ix_(self.dadr, self.dadr)]
        return d.xpos[self.body].copy(), d.xquat[self.body].copy(), jac, mass

    def reset(self, q_meas: np.ndarray) -> None:
        self.q_ref, self.qd_ref = q_meas[:7].copy(), np.zeros(7)
        if self.q_rest is None:
            self.q_rest = q_meas[:7].copy()
            self.gripper = float(q_meas[7])
            pos, quat, _, _ = self._kinematics(self.q_ref)
            self.home_pose = (pos, quat)

    def step(self, q_meas: np.ndarray, dt: float, target) -> np.ndarray:
        if self.q_ref is None or np.max(np.abs(q_meas[:7] - self.q_ref)) > RESYNC:
            if self.q_ref is not None:
                print(
                    f"[osc] reference drifted > {RESYNC} rad from measured: resync", flush=True)
            self.reset(q_meas)
        pos_des, quat_des = target if target is not None else self.home_pose

        q, qd = self.q_ref, self.qd_ref
        pos, quat, jac, mass = self._kinematics(q)
        err = np.r_[pos - pos_des, orientation_error(quat, quat_des)]
        a_task = -self.kp * err - self.kd * (jac @ qd)

        m_inv = np.linalg.inv(mass)
        lam = np.linalg.inv(jac @ m_inv @ jac.T + 1e-6 *
                            np.eye(6))  # damped near singularities
        j_bar = m_inv @ jac.T @ lam
        a_null = -self.kp_j * (q - self.q_rest) - self.kd_j * qd
        qdd = j_bar @ a_task + (np.eye(7) - j_bar @ jac) @ a_null
        qdd = np.clip(qdd, -MAX_ACC, MAX_ACC)

        self.qd_ref = np.clip(qd + qdd * dt, -MAX_VEL, MAX_VEL)
        q_next = q + self.qd_ref * dt
        at_limit = (q_next < self.range[:, 0]) | (q_next > self.range[:, 1])
        self.qd_ref[at_limit] = 0.0
        self.q_ref = np.clip(q_next, self.range[:, 0], self.range[:, 1])
        return np.r_[self.q_ref, self.gripper]


def demo_target(home, t: float):
    """5 cm circle in the y-z plane around the start pose, 8 s per lap, faded in."""
    pos, quat = home
    r = 0.05 * min(t / 3.0, 1.0)
    w = 2 * np.pi * t / 8.0
    return pos + np.array([0.0, r * np.sin(w), r * (np.cos(w) - 1.0)]), quat


def main() -> None:
    model = mujoco.MjModel.from_xml_path(str(robot.SCENE))
    gains = Gains.from_env()
    demo = os.environ.get("OSC_DEMO", "circle").lower()
    arms = {side: ArmOSC(model, side, gains) for side in robot.SIDES}
    last: dict[str, float] = {}
    t0 = None

    node = dora.Node()
    for event in node:
        if event["type"] != "INPUT":
            continue
        eid = event["id"]
        if eid.startswith("target_pose_"):
            v = np.asarray(event["value"], dtype=np.float64)
            arms[eid.removeprefix("target_pose_")].target = (
                v[:3], v[3:7] / np.linalg.norm(v[3:7]))
            continue
        if not eid.startswith("state_"):
            continue

        side = eid.removeprefix("state_")
        arm = arms[side]
        now = time.monotonic()
        t0 = now if t0 is None else t0
        dt = float(np.clip(now - last.get(side, now), *DT_RANGE))
        last[side] = now

        target = arm.target
        if target is None and demo == "circle" and arm.home_pose is not None:
            target = demo_target(arm.home_pose, now - t0)
        q_cmd = arm.step(arrow.field(event["value"], "qpos"), dt, target)
        node.send_output(f"position_{side}", arrow.qpos_msg(q_cmd))


if __name__ == "__main__":
    main()
