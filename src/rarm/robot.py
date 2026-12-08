"""Facts about the robot (Anvil OpenArm v1) that more than one node needs.

Everything model-specific lives here so that supporting another robot means
changing this file and the scene, not the nodes.
"""

from __future__ import annotations

import os
from pathlib import Path

import numpy as np

SIDES = ("right", "left")
N_ARM = 7  # joints 1-7; index 7 of a driver vector is the gripper

REPO = Path(__file__).resolve().parents[2]
SCENE = Path(os.environ.get("RARM_SCENE", REPO / "models" / "scene.xml"))
URDF = Path(
    os.environ.get("RARM_URDF", REPO / "third_party" / "anvil-hw" / "openarm-v1" / "openarm-v1.urdf")
)

# Driver "home": what openarm-driver's start trajectory moves to (configs/anvil_openarm_v1.yaml).
HOME = np.array([0.0, 0.0, 0.0, np.pi / 2, 0.0, 0.0, 0.0, -0.4])


def joint_names(side: str) -> list[str]:
    """Arm joint names (1-7) in the Anvil MJCF/URDF."""
    return [f"{side}_joint_{i}" for i in range(1, N_ARM + 1)]


def finger_joints(side: str) -> tuple[str, str]:
    """The two (mirrored) finger slide joints."""
    return f"{side}_finger_joint1", f"{side}_finger_joint2"


def tcp_body(side: str) -> str:
    """Tool centre point body (between the fingertips)."""
    return f"{side}_hand_tcp"


# --- Gripper ------------------------------------------------------------------
# The driver commands the gripper motor in rad; the models use finger travel in m.
# UNVERIFIED for Anvil hardware: we assume the OpenArm v1 linear map (as in
# enactic's openarm_ros2 v10 hardware), scaled to Anvil's 0.05 m finger travel:
#   GRIPPER_OPEN_RAD (-1.0472 rad) <-> FINGER_OPEN_M (0.05 m), 0 rad <-> closed.
GRIPPER_OPEN_RAD = -1.0472
FINGER_OPEN_M = 0.05


def gripper_rad_to_m(rad: float | np.ndarray) -> float | np.ndarray:
    """Gripper motor angle (rad) to finger travel (m), clipped to the model range."""
    return np.clip(np.asarray(rad) / GRIPPER_OPEN_RAD, 0.0, 1.0) * FINGER_OPEN_M


def gripper_m_to_rad(m: float | np.ndarray) -> float | np.ndarray:
    """Finger travel (m) to gripper motor angle (rad)."""
    return np.asarray(m) / FINGER_OPEN_M * GRIPPER_OPEN_RAD
