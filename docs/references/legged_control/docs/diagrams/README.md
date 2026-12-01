# legged_control Diagrams

Diagrams of [qiayuanl/legged_control](https://github.com/qiayuanl/legged_control) (master, `a7f381c`), drawn from its source with a copy of the EECE555x_Project_Diagrams generator. Formatting follows `traversability/docs/coding-standards/diagram-format.md`; the colours are reassigned for this repository (see the legend in each diagram).

| Diagram | File | Packages |
|---|---|---|
| High-level architecture | [high_level/lc_highlevel](high_level/lc_highlevel.svg) | all |
| 01 Hardware Interface | [components/Hardware_Interface](components/Hardware_Interface/lc_01_hardware_interface.svg) | `legged_hw`, `legged_common`, `legged_unitree_hw`, `legged_gazebo` |
| 02 Command Interface | [components/Command_Interface](components/Command_Interface/lc_02_command_interface.svg) | `legged_controllers` (`TargetTrajectoriesPublisher`), `ocs2_legged_robot_ros` |
| 03 State Estimation | [components/State_Estimation](components/State_Estimation/lc_03_state_estimation.svg) | `legged_estimation` |
| 04 Optimal Control Problem | [components/Optimal_Control_Problem](components/Optimal_Control_Problem/lc_04_optimal_control_problem.svg) | `legged_interface` |
| 05 NMPC | [components/NMPC](components/NMPC/lc_05_nmpc.svg) | OCS2 `SqpMpc`, `MPC_MRT_Interface` |
| 06 Whole-Body Control | [components/Whole_Body_Control](components/Whole_Body_Control/lc_06_whole_body_control.svg) | `legged_wbc` |
| 07 Controller Loop | [components/Controller_Loop](components/Controller_Loop/lc_07_controller_loop.svg) | `legged_controllers` (`LeggedController::update`) |

Each diagram has a native `.drawio` and an equivalent `.svg`; `exports/` holds vector PDFs and PNG previews. [components/DATA_DICTIONARY.md](components/DATA_DICTIONARY.md) lists every data object with its symbol and type.

## Regenerating

```bash
python3 tools/diagram_gen/build.py            # all diagrams (or: build.py hl wbc ...), validates each
python3 tools/diagram_gen/datadict.py         # components/DATA_DICTIONARY.md
./update_pngs.sh                              # exports/*.pdf and exports/*.png
```

Needs Python 3 with Pillow, lxml and matplotlib, the Liberation fonts, and Google Chrome (PDF/PNG export).

Changes from the original generator: `diagrams.py` and `datatypes.py` rewritten for legged_control; the colour meanings in `style.py` (legged_control code, adapted from `ocs2_legged_robot`, third-party library, ROS / Gazebo / Unitree SDK, unused); output folders `high_level/`, `components/`, `exports/`; `combine.py` (combined low-level sheet) not copied.
