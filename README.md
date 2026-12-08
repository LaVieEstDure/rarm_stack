# Rarmstack

A [dora-rs](https://dora-rs.ai) manipulation stack for a bimanual **Anvil OpenArm v1**: the same
dataflow drives the real arms or a MuJoCo simulation, with optional Rerun visualisation.

```
             ┌──────────── robot (ROBOT=sim|real) ────────────┐
 controller ─┤ position_{right,left}  →  state_{right,left}   ├─→ controller
 (CONTROLLER │                           status_*, camera_*   ├─→ viz (Rerun)
 =scripted|  │  sim:  rarm-sim (MuJoCo, Anvil MJCF)           │
  osc)       │  real: 2× dora-openarm (enactic) over CAN FD   │
             └────────────────────────────────────────────────┘
```

Every robot module speaks the same messages as enactic's
[`dora-openarm`](https://github.com/enactic/dora-openarm): `[{"qpos": float32[8]}]` commands and its
state struct, joints 1–7 in rad then the gripper motor in rad. Nothing outside `modules/` knows
whether it's talking to hardware.

## Setup

```bash
git submodule update --init      # Anvil's robot models (third_party/anvil-hw)
uv sync                          # sim + viz
uv sync --extra hw               # + real hardware nodes (see below)
```

`--extra hw` builds `openarm-can` from source, which needs a C++ compiler and the CLI11 headers
(`sudo dnf install cli11-devel` / `sudo apt install libcli11-dev`).

## Run

```bash
uv run scripts/dora-env run dataflow.yaml                       # sim + scripted motion
CONTROLLER=osc uv run scripts/dora-env run dataflow.yaml        # sim + OSC circle demo
ROBOT=real uv run scripts/dora-env run dataflow.yaml            # hardware (read below first)
```

`scripts/dora-env` expands `$ROBOT`/`$CONTROLLER` in the dataflow's `module:` paths (dora doesn't
yet) and then runs `dora`. It works for any dora subcommand, e.g. `dora-env expand dataflow.yaml`
prints the flattened graph.

| Variable | Default | Effect |
|---|---|---|
| `ROBOT` | `sim` | `modules/robot-$ROBOT.yaml` |
| `CONTROLLER` | `scripted` | `modules/controller-$CONTROLLER.yaml` |
| `SIM_VIEWER` / `SIM_RENDER` | `1` | MuJoCo viewer window / camera rendering |
| `VIZ_ROBOT` / `VIZ_CAMERAS` | `0` | Rerun: add the 3D robot / camera images to the joint plots |
| `RERUN_MODE` | `spawn` | `spawn` a viewer, `connect` to `RERUN_ADDR`, or `save` to `RERUN_FILE` |
| `MUJOCO_GL` | | `egl` for headless rendering |

The Rerun node (`rarm-viz`) is commented out in `dataflow.yaml` for now; uncomment it to get
measured-vs-commanded joint plots. Animating the 3D robot (`VIZ_ROBOT=1`) makes the viewer fall
further and further behind real time, so it's off by default.

Each node documents its inputs, outputs and parameters in its module docstring
(`src/rarm/nodes/*.py`).

## Hardware

1. Bring CAN up: `scripts/can-up` (can0 = right, can1 = left; CAN FD 1M/5M).
2. **Check `configs/anvil_openarm_v1.yaml` against your arm.** It is unverified: joint limits come
   from Anvil's model, motor IDs, gains and the gripper rad↔m mapping from enactic's v1 ROS 2
   driver. The gripper mapping is also in `src/rarm/robot.py`.
3. `ROBOT=real uv run scripts/dora-env run dataflow.yaml`. On start each arm runs the driver's 3 s
   trajectory to home. dora-openarm then walks it to the controller's first command in 0.001 rad
   steps before following, so a controller that starts far away can't make it jump. On exit the arms
   go back to home and the motors are disabled.

There are no real cameras wired up yet: `robot-real` declares the `camera_*` outputs but never sends
them.

## Layout

```
dataflow.yaml          the one dataflow: robot + controller + viz
modules/               swappable robot-*.yaml / controller-*.yaml (shared interfaces)
src/rarm/nodes/        our dora nodes, one file each (sim, scripted, osc, viz, relay)
src/rarm/{arrow,robot}.py  message types, robot facts (joint names, gripper map, paths)
models/scene.xml       sim scene: Anvil's MJCF + floor, table, actuators
configs/               openarm-driver config for the real arms
third_party/anvil-hw/  Anvil's URDF/MJCF (submodule)
scripts/               dora-env, can-up
tests/                 uv run pytest
```

Adding a robot or controller means adding a module with the same `inputs`/`outputs` as the others.
dora needs every module output to exist on some inner node, so declare outputs you never send (see
`robot-real.yaml`).
