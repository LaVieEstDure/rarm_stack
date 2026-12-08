"""rarm-viz: Rerun visualisation of the arms, commands and cameras.

Loads the robot URDF into Rerun once, then animates it from the arm states.
Joint positions and commands are also plotted, and JPEG camera frames shown.

Inputs (all optional; wire what you have):
  state_right / state_left         dora-openarm state struct -> 3D robot + plots
  position_right / position_left   [{"qpos": ...}] commands  -> plots
  camera_<name>                    JPEG bytes                 -> images

Env:
  RERUN_MODE   spawn (default: start a local viewer) | connect | save
  RERUN_ADDR   gRPC url for connect, default rerun+http://127.0.0.1:9876/proxy
  RERUN_FILE   output path for save, default rarm.rrd
"""

from __future__ import annotations

import os

import dora
import numpy as np
import rerun as rr
import rerun.urdf

from rarm import arrow, robot


def start_recording() -> None:
    rr.init("rarmstack")
    mode = os.environ.get("RERUN_MODE", "spawn").lower()
    if mode == "connect":
        rr.connect_grpc(os.environ.get("RERUN_ADDR", "rerun+http://127.0.0.1:9876/proxy"))
    elif mode == "save":
        rr.save(os.environ.get("RERUN_FILE", "rarm.rrd"))
    else:
        rr.spawn()


class RobotModel:
    """URDF loaded into Rerun, with per-joint transform logging."""

    def __init__(self, urdf_path):
        self.tree = rerun.urdf.UrdfTree.from_file_path(urdf_path)
        self.tree.log_to_recording()
        self.joints = {}
        for side in robot.SIDES:
            names = robot.joint_names(side) + list(robot.finger_joints(side))
            self.joints[side] = [self.tree.get_joint_by_name(n) for n in names]

    def update(self, side: str, qpos: np.ndarray) -> None:
        finger = float(robot.gripper_rad_to_m(qpos[robot.N_ARM]))
        values = list(qpos[: robot.N_ARM]) + [finger, finger]
        for joint, value in zip(self.joints[side], values):
            rr.log(f"tf/{joint.name}", joint.compute_transform(float(value), clamp=False))


def plot(prefix: str, q: np.ndarray) -> None:
    for i, v in enumerate(q):
        name = "gripper" if i == robot.N_ARM else f"j{i + 1}"
        rr.log(f"{prefix}/{name}", rr.Scalars(float(v)))


def main() -> None:
    start_recording()
    model = RobotModel(robot.URDF)

    node = dora.Node()
    for event in node:
        if event["type"] != "INPUT":
            continue
        eid, value = event["id"], event["value"]
        if eid.startswith("state_"):
            side = eid.removeprefix("state_")
            q = arrow.field(value, "qpos")
            model.update(side, q)
            plot(f"plots/{side}/measured", q)
        elif eid.startswith("position_"):
            plot(f"plots/{eid.removeprefix('position_')}/command", arrow.positions(value))
        elif eid.startswith("camera_"):
            jpeg = value.to_numpy(zero_copy_only=False).tobytes()
            rr.log(f"cameras/{eid.removeprefix('camera_')}",
                   rr.EncodedImage(contents=jpeg, media_type="image/jpeg"))


if __name__ == "__main__":
    main()
