"""Fast checks that don't need dora running or hardware."""

from pathlib import Path

import mujoco
import numpy as np
import pytest
import yaml

from rarm import arrow, robot
from rarm.nodes import scripted, sim

REPO = Path(__file__).resolve().parents[1]
HW_CONFIG = yaml.safe_load((REPO / "configs" / "anvil_openarm_v1.yaml").read_text())


@pytest.fixture(scope="module")
def model():
    return mujoco.MjModel.from_xml_path(str(robot.SCENE))


def test_gripper_map_roundtrip():
    rad = np.linspace(robot.GRIPPER_OPEN_RAD, 0.0, 11)
    assert np.allclose(robot.gripper_m_to_rad(robot.gripper_rad_to_m(rad)), rad)
    assert robot.gripper_rad_to_m(robot.GRIPPER_OPEN_RAD) == pytest.approx(robot.FINGER_OPEN_M)
    assert robot.gripper_rad_to_m(0.0) == 0.0
    assert robot.gripper_rad_to_m(0.5) == 0.0  # clipped


def test_messages_roundtrip():
    q = np.arange(8, dtype=np.float32) / 10
    assert np.allclose(arrow.positions(arrow.qpos_msg(q)), q)
    state = arrow.state_msg(q, q * 2, q * 3)
    assert state.type == arrow.STATE_TYPE
    assert np.allclose(arrow.field(state, "qvel"), q * 2)


@pytest.mark.parametrize("side", robot.SIDES)
def test_hw_limits_match_model(model, side):
    """The driver config and the sim must agree on joint limits (joints 1-7)."""
    limits = np.array(HW_CONFIG["joint_limits"][f"{side}_arm"])
    ranges = np.array([model.joint(n).range for n in robot.joint_names(side)])
    assert np.allclose(limits[:7], ranges, atol=1e-3)
    assert limits[7].tolist() == [robot.GRIPPER_OPEN_RAD, 0.0]


@pytest.mark.parametrize("side", robot.SIDES)
def test_home_matches_hw_start(side):
    start = HW_CONFIG["start"]["moves"][-1]["position"][f"{side}_arm"]
    assert np.allclose(start, robot.HOME)


def test_sim_arm_state_roundtrip(model):
    data = mujoco.MjData(model)
    arm = sim.Arm(model, "right")
    arm.teleport(data, robot.HOME)
    mujoco.mj_forward(model, data)
    assert np.allclose(arrow.field(arm.state(data), "qpos"), robot.HOME, atol=1e-6)


def test_scripted_starts_at_center():
    center = robot.HOME.copy()
    assert np.allclose(scripted.target(center, 0.0, 0.25, 6.0, 3.0), center)
