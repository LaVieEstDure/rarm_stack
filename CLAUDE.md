# Repository for Rarmstack, a manipulation stack for an OpenARM

Goals:
- A custom, but complete stack for running various model-based and learning-based control policies on the OpenARM
- Do so without falling for bad software practices, but still amenable to research - follow unix philosophy, modularise extensively. Don't overengineer and overabstract. 
- Have the same stack work on both simulation and on hardware, with easy to manage switching between the two (and most of the stack being none-the-wiser about simulation vs reality)

Features:
- Built on dora-rs dataflows; one `dataflow.yaml`, robot/controller swapped via `modules/` (`ROBOT=sim|real`, `CONTROLLER=...`)
- uv for all dependencies; enactic's dora nodes (dora-openarm) from PyPI, hardware ones in the `hw` extra
- Robot: Anvil OpenArm v1, bimanual (can0 right, can1 left). Models from the anvil-hw submodule
- MuJoCo simulation (`rarm-sim`), Rerun visualisation (`rarm-viz`)

Conventions:
- All arm messages match dora-openarm (`src/rarm/arrow.py`): 8 values per arm, joints 1-7 rad + gripper motor rad
- Robot-specific facts (joint names, gripper map, paths) live only in `src/rarm/robot.py`
- Run things with `uv run scripts/dora-env run dataflow.yaml`; tests with `uv run pytest`
