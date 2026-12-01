<h1 align="center">Model-Based Locomotion and Waypoint Tracking for a Unitree Go2 on Rough and Loose Terrain using a NMPC Whole-Body Controller in ROS2</h1>

<p align="center">
  <img src="https://img.shields.io/badge/ROS%202-Jazzy-blue" alt="ROS 2 Jazzy">
  <img src="https://img.shields.io/badge/license-MIT-green" alt="MIT license">
</p>

Created for the EECE5550 Mobile Robotics course final project at Northeastern University: a nonlinear model predictive controller (NMPC) and whole-body controller (WBC) for the Unitree Go2 that tracks waypoints from the companion EECE5554 planner ([traversability](https://gitlab.com/eece5554_rsn_project/traversability)) over rough and loose terrain.

Contributors: Aidan Carrier, Andrew Schwebel, and Matt Geisel

Documentation is in [`docs/`](docs/).

## Packages

- `swing-leg-controller/`: swing-leg controller (`ament_cmake` package skeleton; no nodes yet).

## File Structure

```text
NMPC-WBC-legged-controller/
├── docs/
│   ├── changelog/            (changelog.md: one entry per change)
│   ├── claude-prompts.md
│   ├── coding-standards/     (copy of ArcKnight01/coding-standards: code, README, design-doc, diagram and devops format guides)
│   ├── diagrams/             (components/, high_level/, low_level/, exports/; archive/ holds superseded diagrams)
│   ├── notes/
│   ├── references/
│   │   ├── pdfs/
│   │   └── tex/              (eece5550/ and master/ bibliographies, each with a .tex listing every entry)
│   ├── researchpapers.md
│   └── Useful Information.md
├── swing-leg-controller/
├── LICENSE
└── README.md
```

## Key Files

- [`docs/claude-prompts.md`](docs/claude-prompts.md): Claude Code prompts for onboarding (repository context and environment audit) and for pre-merge compliance review against the latest `main` standards.
- [`docs/coding-standards/code_format.md`](docs/coding-standards/code_format.md): Code format for Python, C++ and ROS 2; [`example_format.py`](docs/coding-standards/example_format.py) is a short example. The other guides there cover READMEs, design documents, diagrams and DevOps.
- [`docs/diagrams/high_level/go2_highlevel_grouped.svg`](docs/diagrams/high_level/go2_highlevel_grouped.svg): High-level Go2 dataflow for both courses; `.drawio` source alongside.
- [`docs/diagrams/low_level/go2_lowlevel_combined.svg`](docs/diagrams/low_level/go2_lowlevel_combined.svg): All low-level component diagrams combined.
- [`docs/diagrams/components/`](docs/diagrams/components/): One low-level diagram per component; EECE5550 blocks are peach/orange (see its [`README.md`](docs/diagrams/components/README.md) and [`DATA_DICTIONARY.md`](docs/diagrams/components/DATA_DICTIONARY.md)).
- [`docs/diagrams/archive/`](docs/diagrams/archive/): Superseded diagrams, not used: the earlier dataflow diagrams and the EECE5550 and EECE5554 proposal diagrams.
- [`docs/diagrams/exports/`](docs/diagrams/exports/): PDF and PNG exports of every diagram, and `all_diagrams.pdf`.
- [`docs/diagrams/diagram_description.md`](docs/diagrams/diagram_description.md): What each diagram block does and the open design questions.
- [`docs/references/tex/eece5550/`](docs/references/tex/eece5550/): EECE5550 bibliography (`references_eece5550.bib`, `reference_eece5550.tex`); [`master/`](docs/references/tex/master/) holds the full project bibliography.
- [`docs/researchpapers.md`](docs/researchpapers.md): Index of the Research Papers Drive folder, cited in IEEE style.
- [`docs/Useful Information.md`](docs/Useful%20Information.md): Links to related controllers, mapping, SLAM and planning projects.

## References

- [legged_control](https://github.com/qiayuanl/legged_control): NMPC + WBC framework this project follows.
- [quadruped_ros2_control](https://github.com/legubiao/quadruped_ros2_control): ROS 2 legged controller used for comparison.
- [OCS2](https://github.com/leggedrobotics/ocs2) and [Pinocchio](https://github.com/stack-of-tasks/pinocchio).

The diagrams, format guides, bibliographies and shared documents are copies; their maintained versions are in [traversability](https://gitlab.com/eece5554_rsn_project/traversability) `docs/`, [EECE555x_Project_Diagrams](https://gitlab.com/eece5554_rsn_project/EECE555x_Project_Diagrams) and [coding-standards](https://github.com/ArcKnight01/coding-standards).

## License

[MIT](LICENSE)
