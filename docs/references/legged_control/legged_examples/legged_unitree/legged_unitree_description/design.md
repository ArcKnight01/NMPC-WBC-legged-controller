# Design

Contains the xacro robot descriptions, meshes and simulation launch file for Unitree A1, Aliengo and Go1 under the joint and link names that the controller requires.

## File Structure

```text
legged_unitree_description/
├── design.md
├── CMakeLists.txt
├── package.xml
├── launch/
│   └── empty_world.launch
├── meshes/
│   ├── a1/        (trunk, hip, thigh, thigh_mirror, calf .dae)
│   ├── aliengo/
│   └── go1/
└── urdf/
    ├── robot.xacro
    ├── a1/const.xacro
    ├── aliengo/const.xacro
    ├── go1/const.xacro
    └── common/
        ├── leg.xacro
        ├── transmission.xacro
        ├── imu.xacro
        ├── gazebo.xacro
        └── materials.xacro
```

No source code; this package holds data files only.

## Topics

### Robot Description

- [`urdf/robot.xacro`](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_examples/legged_unitree/legged_unitree_description/urdf/robot.xacro): Top-level model; argument `robot_type` (default `a1`) selects `urdf/<robot_type>/const.xacro` and `meshes/<robot_type>/`. Builds the `base` link, the `base_imu` IMU and four legs `LF`, `LH`, `RF`, `RH`.
- `urdf/<robot>/const.xacro`: Robot-specific dimensions, masses and inertias, leg offsets, joint limits and `foot_radius`.
- [`urdf/common/leg.xacro`](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_examples/legged_unitree/legged_unitree_description/urdf/common/leg.xacro): `leg` macro creating joints `<prefix>_HAA`, `<prefix>_HFE`, `<prefix>_KFE` (revolute), links `<prefix>_hip`, `<prefix>_thigh`, `<prefix>_calf`, and the fixed joint `<prefix>_foot_fixed` (`dont_collapse="true"`) to the sphere link `<prefix>_FOOT`.
- [`urdf/common/transmission.xacro`](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_examples/legged_unitree/legged_unitree_description/urdf/common/transmission.xacro): One transmission and actuator per leg joint for `ros_control`.
- [`urdf/common/imu.xacro`](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_examples/legged_unitree/legged_unitree_description/urdf/common/imu.xacro): `IMU` macro creating the fixed joint `<imu_name>_joint` and link `<imu_name>`.
- [`urdf/common/gazebo.xacro`](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_examples/legged_unitree/legged_unitree_description/urdf/common/gazebo.xacro): Loads `liblegged_hw_sim.so` with `robotSimType` `legged_gazebo/LeggedHWSim` and `robotParam` `legged_robot_description`, and `libgazebo_ros_p3d.so` publishing `ground_truth/state` for `base` at 1 kHz in `world`.

### Required Names

- Joints: `LF_HAA`, `LF_HFE`, `LF_KFE`, `LH_HAA`, `LH_HFE`, `LH_KFE`, `RF_HAA`, `RF_HFE`, `RF_KFE`, `RH_HAA`, `RH_HFE`, `RH_KFE` (hard-coded in `LeggedController::init`).
- Contact links: `LF_FOOT`, `LH_FOOT`, `RF_FOOT`, `RH_FOOT` (contact handles, OCS2 `contactNames3DoF`, Gazebo contacts).
- IMU link and handle: `base_imu`. Base link: `base` (frame of the estimator's `odom → base` output).

### Launch Files

- [`launch/empty_world.launch`](https://github.com/qiayuanl/legged_control/blob/a7f381c0367e98e31c01336e678eef47e304d40d/legged_examples/legged_unitree/legged_unitree_description/launch/empty_world.launch): Sets `legged_robot_description` from `robot.xacro`, runs `generate_urdf.sh` (writes `/tmp/legged_control/<robot_type>.urdf`), loads `legged_gazebo/config/default.yaml`, starts Gazebo with `legged_gazebo/worlds/empty_world.world` and spawns the model at $z = 0.5$ m.

## Notes

- To add a robot, copy this package's structure and keep the names above; the README gives the same instruction.
