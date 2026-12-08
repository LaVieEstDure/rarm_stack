"""rarm-scripted: smooth, small sinusoidal joint motion around the arm's start pose.

A stand-in controller for checking the pipeline end to end (sim or hardware)
without a leader device or a policy. It's closed-loop in the plumbing sense
only: each arm's first state sets its centre pose, and each new state triggers
the next command for that arm.

Inputs:   state_right / state_left           dora-openarm state struct
Outputs:  position_right / position_left     [{"qpos": float32[8]}]

Env:
  AMPLITUDE   joint amplitude in rad (default 0.25)
  PERIOD      seconds per cycle (default 6)
  RAMP        seconds to fade the motion in (default 3)
"""

from __future__ import annotations

import os
import time

import dora
import numpy as np

from rarm import arrow, robot

# Which joints move, with per-joint scale and phase. Gripper (index 7) opens/closes.
SCALE = np.array([0.6, 0.4, 0.8, 0.8, 1.0, 0.6, 1.0, 0.0])
PHASE = np.linspace(0, np.pi, 8)
GRIPPER_SWING = 0.4  # rad, about the centre


def target(center: np.ndarray, t: float, amplitude: float, period: float, ramp: float) -> np.ndarray:
    """Command at time t (s since this arm's first state)."""
    fade = np.clip(t / ramp, 0.0, 1.0) if ramp > 0 else 1.0
    s = np.sin(2 * np.pi * t / period + PHASE)
    q = center + fade * amplitude * SCALE * s
    q[7] = center[7] + fade * GRIPPER_SWING * np.sin(2 * np.pi * t / period)
    return q


def main() -> None:
    amplitude = float(os.environ.get("AMPLITUDE", "0.25"))
    period = float(os.environ.get("PERIOD", "6"))
    ramp = float(os.environ.get("RAMP", "3"))
    centers: dict[str, tuple[np.ndarray, float]] = {}

    node = dora.Node()
    for event in node:
        if event["type"] != "INPUT" or not event["id"].startswith("state_"):
            continue
        side = event["id"].removeprefix("state_")
        if side not in robot.SIDES:
            continue
        now = time.monotonic()
        if side not in centers:
            q = arrow.field(event["value"], "qpos")
            # Centre the gripper mid-travel so its swing stays in range.
            q[robot.N_ARM] = np.clip(q[robot.N_ARM], -0.8, -0.4)
            centers[side] = (q, now)
        center, t0 = centers[side]
        node.send_output(
            f"position_{side}", arrow.qpos_msg(target(center, now - t0, amplitude, period, ramp))
        )


if __name__ == "__main__":
    main()
