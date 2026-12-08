"""Arrow message types shared by every node.

The arm messages match enactic's dora-openarm node byte for byte, so that the
real arm, the simulator and anything downstream (controllers, viz, enactic's
recorder) can be swapped freely:

- commands / positions: length-1 struct ``[{"qpos": float32[8]}]``
- state: length-1 struct with qpos, qvel, qtorque, tmos, trotor, motor_status, bus

Values are in driver units: joints 1-7 in rad, then the gripper motor in rad.
"""

from __future__ import annotations

import numpy as np
import pyarrow as pa

QPOS_TYPE = pa.struct([("qpos", pa.list_(pa.float32()))])

BUS_TYPE = pa.struct(
    [
        ("carrier", pa.bool_()),
        ("bus_off", pa.int64()),
        ("error_passive", pa.int64()),
        ("error_warning", pa.int64()),
        ("ack_error", pa.int64()),
        ("tx_overflow", pa.int64()),
        ("rx_overflow", pa.int64()),
        ("net_down", pa.int64()),
    ]
)

STATE_TYPE = pa.struct(
    [
        ("qpos", pa.list_(pa.float32())),
        ("qvel", pa.list_(pa.float32())),
        ("qtorque", pa.list_(pa.float32())),
        ("tmos", pa.list_(pa.int32())),
        ("trotor", pa.list_(pa.int32())),
        ("motor_status", pa.list_(pa.string())),
        ("bus", BUS_TYPE),
    ]
)

_IDLE_BUS = {
    "carrier": True,
    "bus_off": 0,
    "error_passive": 0,
    "error_warning": 0,
    "ack_error": 0,
    "tx_overflow": 0,
    "rx_overflow": 0,
    "net_down": 0,
}


def qpos_msg(qpos: np.ndarray) -> pa.Array:
    """Wrap a position vector as ``[{"qpos": [...]}]``."""
    return pa.array([{"qpos": np.asarray(qpos, dtype=np.float32)}], type=QPOS_TYPE)


def state_msg(qpos: np.ndarray, qvel: np.ndarray, qtorque: np.ndarray) -> pa.Array:
    """Build a dora-openarm compatible state message (diagnostics are placeholders)."""
    n = len(qpos)
    return pa.array(
        [
            {
                "qpos": np.asarray(qpos, dtype=np.float32),
                "qvel": np.asarray(qvel, dtype=np.float32),
                "qtorque": np.asarray(qtorque, dtype=np.float32),
                "tmos": [0] * n,
                "trotor": [0] * n,
                "motor_status": ["ENABLED"] * n,
                "bus": _IDLE_BUS,
            }
        ],
        type=STATE_TYPE,
    )


def field(value: pa.Array, name: str) -> np.ndarray:
    """Read one list field (e.g. ``qpos``) of a length-1 struct message."""
    return np.asarray(value.field(name)[0].values, dtype=np.float64)


def positions(value: pa.Array) -> np.ndarray:
    """Read a position from a qpos/state struct, or a flat array as-is."""
    if pa.types.is_struct(value.type):
        return field(value, "qpos")
    return np.asarray(value, dtype=np.float64)
