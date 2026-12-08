"""rarm-viz: Rerun visualisation of the arms, commands and cameras.

By default it only plots: each joint gets one plot with its measured and
commanded position overlaid (one tab per arm). Plots keep every sample but are
sent in batches. The 3D robot (URDF animated from the arm states) and the
camera images are opt-in: animating the URDF slows the viewer down over time,
until it lags further and further behind real time.

Inputs (all optional; wire what you have):
  state_right / state_left         dora-openarm state struct -> 3D robot + plots
  position_right / position_left   [{"qpos": ...}] commands  -> plots
  camera_<name>                    JPEG bytes                 -> images

Env:
  RERUN_MODE   spawn (default: start a local viewer) | connect | save
  RERUN_ADDR   gRPC url for connect, default rerun+http://127.0.0.1:9876/proxy
  RERUN_FILE   output path for save, default rarm.rrd
  VIZ_ROBOT    1 to also show the 3D robot (default 0; see above)
  VIZ_CAMERAS  1 to also show camera images (default 0)
"""

from __future__ import annotations

import os
import time

import dora
import numpy as np
import rerun as rr
import rerun.blueprint as rrb
import rerun.urdf

from rarm import arrow, robot

JOINTS = [f"j{i}" for i in range(1, robot.N_ARM + 1)] + ["gripper"]
SERIES = {"measured": [31, 119, 180], "command": [255, 127, 14]}  # name -> line colour
CAMERAS = ["wrist_right", "wrist_left", "chest", "waist"]
TIMELINE = "time"  # wall-clock, so plots, poses and images line up
PLOT_PERIOD = 0.05  # s between batched plot sends
POSE_PERIOD = 1 / 30  # s between 3D robot updates
PLOT_WINDOW = 10.0  # s of history shown in each plot


def blueprint(show_robot: bool, show_cameras: bool) -> rrb.Blueprint:
    """Per-arm tabs of joint plots, with the 3D robot / cameras beside them if enabled."""
    # Plots show a rolling window: redrawing the whole history every frame
    # slows the viewer down until it can't keep up with incoming data.
    window = rrb.VisibleTimeRange(
        TIMELINE,
        start=rrb.TimeRangeBoundary.cursor_relative(seconds=-PLOT_WINDOW),
        end=rrb.TimeRangeBoundary.cursor_relative(),
    )
    arm_tabs = [
        rrb.Grid(
            *[rrb.TimeSeriesView(origin=f"/plots/{side}/{j}", name=j, time_ranges=window)
              for j in JOINTS],
            name=side,
        )
        for side in robot.SIDES
    ]
    side_views = []
    if show_robot:
        side_views.append(rrb.Spatial3DView(
            origin="/", contents=["+ /**", "- /plots/**", "- /cameras/**"], name="robot"))
    if show_cameras:
        side_views.append(
            rrb.Grid(*[rrb.Spatial2DView(origin=f"/cameras/{c}", name=c) for c in CAMERAS]))
    plots = rrb.Tabs(*arm_tabs)
    layout = rrb.Horizontal(rrb.Vertical(*side_views), plots) if side_views else plots
    return rrb.Blueprint(layout, collapse_panels=True)


def start_recording(show_robot: bool, show_cameras: bool) -> None:
    rr.init("rarmstack")
    mode = os.environ.get("RERUN_MODE", "spawn").lower()
    if mode == "connect":
        rr.connect_grpc(os.environ.get("RERUN_ADDR", "rerun+http://127.0.0.1:9876/proxy"))
    elif mode == "save":
        rr.save(os.environ.get("RERUN_FILE", "rarm.rrd"))
    else:
        rr.spawn()  # reuses a viewer already listening on the port
    # Make our layout active even if the viewer has one remembered for this app
    # (a default_blueprint alone never replaces a remembered layout).
    rr.send_blueprint(blueprint(show_robot, show_cameras), make_active=True, make_default=True)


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


def style_plots() -> None:
    """Name and colour the two series once, so every joint plot has the same legend."""
    for side in robot.SIDES:
        for j in JOINTS:
            for series, colour in SERIES.items():
                rr.log(f"plots/{side}/{j}/{series}", rr.SeriesLines(names=series, colors=colour),
                       static=True)


class PlotBuffer:
    """Collects joint samples and sends them to Rerun in batches.

    Logging every 250 Hz sample as its own call floods the viewer with tiny
    chunks until it falls ever further behind. Batching with send_columns keeps
    every sample (each with its own timestamp) at a few chunks per second.
    """

    def __init__(self):
        self.samples: dict[tuple[str, str], tuple[list[float], list[np.ndarray]]] = {}

    def add(self, side: str, series: str, t: float, q: np.ndarray) -> None:
        times, values = self.samples.setdefault((side, series), ([], []))
        times.append(t)
        values.append(q[: len(JOINTS)])

    def flush(self) -> None:
        for (side, series), (times, values) in self.samples.items():
            if not times:
                continue
            index = [rr.TimeColumn(TIMELINE, timestamp=times)]
            columns = np.array(values)
            for k, j in enumerate(JOINTS):
                rr.send_columns(f"plots/{side}/{j}/{series}", indexes=index,
                                columns=rr.Scalars.columns(scalars=columns[:, k]))
            times.clear()
            values.clear()


def _env_flag(name: str) -> bool:
    return os.environ.get(name, "0").strip().lower() in ("1", "true", "yes", "on")


def main() -> None:
    show_robot, show_cameras = _env_flag("VIZ_ROBOT"), _env_flag("VIZ_CAMERAS")
    start_recording(show_robot, show_cameras)
    model = RobotModel(robot.URDF) if show_robot else None
    style_plots()
    plots = PlotBuffer()
    latest: dict[str, np.ndarray] = {}  # newest measured qpos per arm, drawn at POSE_PERIOD
    next_flush = next_pose = 0.0

    node = dora.Node()
    while True:
        event = node.next(timeout=PLOT_PERIOD)
        now = time.time()
        if event is not None:
            if event["type"] == "STOP":
                break
            if event["type"] == "INPUT":
                eid, value = event["id"], event["value"]
                if eid.startswith("state_"):
                    side = eid.removeprefix("state_")
                    q = arrow.field(value, "qpos")
                    plots.add(side, "measured", now, q)
                    if model is not None:
                        latest[side] = q
                elif eid.startswith("position_"):
                    plots.add(eid.removeprefix("position_"), "command", now,
                              arrow.positions(value))
                elif eid.startswith("camera_") and show_cameras:
                    rr.set_time(TIMELINE, timestamp=now)
                    jpeg = value.to_numpy(zero_copy_only=False).tobytes()
                    rr.log(f"cameras/{eid.removeprefix('camera_')}",
                           rr.EncodedImage(contents=jpeg, media_type="image/jpeg"))

        if now >= next_pose and latest:
            next_pose = now + POSE_PERIOD
            rr.set_time(TIMELINE, timestamp=now)
            for side, q in latest.items():
                model.update(side, q)
            latest.clear()
        if now >= next_flush:
            next_flush = now + PLOT_PERIOD
            plots.flush()


if __name__ == "__main__":
    main()
