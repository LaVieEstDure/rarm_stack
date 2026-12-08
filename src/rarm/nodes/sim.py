"""rarm-sim: bimanual MuJoCo simulation of the OpenArm, standing in for the real arms.

Speaks the same messages as enactic's dora-openarm (see rarm.arrow), so the
rest of the dataflow can't tell it from hardware. Physics runs in real time;
state is published whenever ``request_state`` fires.

Inputs:
  move_position_right / move_position_left   [{"qpos": float32[8]}] driver units
  request_state                              any (e.g. a timer); publishes state_*
Outputs:
  state_right / state_left                   dora-openarm state struct
  status_right / status_left                 ["aligned"] once at startup
  camera_<name>                              JPEG bytes, with --render (<=30 Hz, GPU bound)

Arguments: --scene PATH, --[no-]viewer, --[no-]render, --camera-size WxH
"""

from __future__ import annotations

import argparse
import contextlib
import io
import os
import queue
import threading
import time

import dora
import mujoco
import mujoco.viewer
import numpy as np
import pyarrow as pa
from PIL import Image

from rarm import arrow, robot

# MJCF camera name -> dora output id
CAMERAS = {
    "right_wrist_cam": "camera_wrist_right",
    "left_wrist_cam": "camera_wrist_left",
    "chest_cam": "camera_chest",
    "waist_cam": "camera_waist",
}
CAMERA_PERIOD = 1 / 30
VIEWER_PERIOD = 1 / 60


class Arm:
    """Index bookkeeping for one arm in the MuJoCo model."""

    def __init__(self, model: mujoco.MjModel, side: str):
        jids = [model.joint(n).id for n in robot.joint_names(side)]
        finger = model.joint(robot.finger_joints(side)[0]).id
        self.qpos = np.array([model.jnt_qposadr[j] for j in jids] + [model.jnt_qposadr[finger]])
        self.dof = np.array([model.jnt_dofadr[j] for j in jids] + [model.jnt_dofadr[finger]])
        self.mirror_qpos = model.jnt_qposadr[model.joint(robot.finger_joints(side)[1]).id]
        names = [f"{n}_pos" for n in robot.joint_names(side)] + [f"{side}_gripper_pos"]
        self.act = np.array([model.actuator(n).id for n in names])
        self.ctrlrange = model.actuator_ctrlrange[self.act]

    def command(self, data: mujoco.MjData, q: np.ndarray) -> None:
        """Set actuator targets from a driver-units vector."""
        ctrl = np.array(q, dtype=np.float64)
        ctrl[7] = robot.gripper_rad_to_m(ctrl[7])
        data.ctrl[self.act] = np.clip(ctrl, self.ctrlrange[:, 0], self.ctrlrange[:, 1])

    def teleport(self, data: mujoco.MjData, q: np.ndarray) -> None:
        """Set joint positions directly (used for the initial pose)."""
        data.qpos[self.qpos[:7]] = q[:7]
        data.qpos[self.qpos[7]] = data.qpos[self.mirror_qpos] = robot.gripper_rad_to_m(q[7])
        self.command(data, q)

    def state(self, data: mujoco.MjData) -> pa.Array:
        """Current state in driver units."""
        qpos = data.qpos[self.qpos].copy()
        qvel = data.qvel[self.dof].copy()
        qpos[7] = robot.gripper_m_to_rad(qpos[7])
        qvel[7] = robot.gripper_m_to_rad(qvel[7])
        return arrow.state_msg(qpos, qvel, data.actuator_force[self.act])


class Cameras(threading.Thread):
    """Renders the model's cameras to JPEG in a background thread.

    Offscreen rendering is slow (~15 ms per camera on an iGPU), so it runs off
    the physics/IO loop: each frame renders a snapshot of the sim state, and
    finished frames are picked up by the main loop with ``ready()``.
    """

    def __init__(self, model: mujoco.MjModel, data: mujoco.MjData, lock: threading.Lock,
                 width: int, height: int):
        super().__init__(daemon=True)
        self.model, self.data, self.lock = model, data, lock
        self.size = (height, width)
        self.ids = {out: model.camera(cam).id for cam, out in CAMERAS.items()}
        self.frames: queue.Queue = queue.Queue(maxsize=2 * len(self.ids))
        self.stopping = threading.Event()

    def run(self) -> None:
        renderer = mujoco.Renderer(self.model, *self.size)  # GL context lives in this thread
        snapshot = mujoco.MjData(self.model)
        while not self.stopping.is_set():
            t0 = time.monotonic()
            with self.lock:
                mujoco.mj_copyData(snapshot, self.model, self.data)
            for out, cam_id in self.ids.items():
                renderer.update_scene(snapshot, camera=cam_id)
                buf = io.BytesIO()
                Image.fromarray(renderer.render()).save(buf, format="JPEG", quality=85)
                with contextlib.suppress(queue.Full):
                    self.frames.put_nowait((out, np.frombuffer(buf.getvalue(), dtype=np.uint8)))
            self.stopping.wait(max(0.0, CAMERA_PERIOD - (time.monotonic() - t0)))
        renderer.close()

    def stop(self) -> None:
        self.stopping.set()
        self.join(timeout=2)

    def ready(self):
        while True:
            try:
                yield self.frames.get_nowait()
            except queue.Empty:
                return


def _env_flag(name: str, default: bool = True) -> bool:
    value = os.environ.get(name)
    return default if value is None else value.strip().lower() in ("1", "true", "yes", "on")


def parse_args(argv=None) -> argparse.Namespace:
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--scene", default=str(robot.SCENE))
    p.add_argument("--viewer", action=argparse.BooleanOptionalAction, default=_env_flag("SIM_VIEWER"),
                   help="open the interactive MuJoCo viewer (env SIM_VIEWER, default on)")
    p.add_argument("--render", action=argparse.BooleanOptionalAction, default=_env_flag("SIM_RENDER"),
                   help="publish camera_* JPEG frames (env SIM_RENDER, default on)")
    p.add_argument("--camera-size", default="640x360")
    return p.parse_args(argv)


def main(argv=None) -> None:
    args = parse_args(argv)
    model = mujoco.MjModel.from_xml_path(args.scene)
    data = mujoco.MjData(model)
    arms = {side: Arm(model, side) for side in robot.SIDES}
    for arm in arms.values():
        arm.teleport(data, robot.HOME)
    mujoco.mj_forward(model, data)

    lock = threading.Lock()  # guards `data` against the camera thread's snapshots
    cameras = None
    if args.render:
        w, h = (int(v) for v in args.camera_size.split("x"))
        cameras = Cameras(model, data, lock, w, h)
        cameras.start()
    viewer = None
    if args.viewer:
        viewer = mujoco.viewer.launch_passive(model, data)

    node = dora.Node()
    for side in robot.SIDES:
        node.send_output(f"status_{side}", pa.array(["aligned"]))

    start = time.monotonic()
    sim_t0 = data.time
    next_viewer = 0.0
    while True:
        event = node.next(timeout=model.opt.timestep)
        if event is not None:
            if event["type"] == "STOP":
                break
            if event["type"] == "INPUT":
                eid = event["id"]
                if eid.startswith("move_position_"):
                    arms[eid.removeprefix("move_position_")].command(
                        data, arrow.positions(event["value"])
                    )
                elif eid == "request_state":
                    for side, arm in arms.items():
                        node.send_output(f"state_{side}", arm.state(data))

        # Step physics until simulated time catches up with wall time.
        now = time.monotonic() - start
        with lock:
            while data.time - sim_t0 < now:
                mujoco.mj_step(model, data)

        if cameras is not None:
            for out, jpeg in cameras.ready():
                node.send_output(out, pa.array(jpeg), {"encoding": "jpeg"})
        if viewer is not None and now >= next_viewer:
            next_viewer = now + VIEWER_PERIOD
            if not viewer.is_running():
                break
            viewer.sync()

    if cameras is not None:
        cameras.stop()
    if viewer is not None:
        viewer.close()


if __name__ == "__main__":
    main()
