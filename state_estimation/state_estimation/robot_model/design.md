# Design

The Go2 robot model: everything that describes the robot rather than the filter. Look here for leg, joint and frame names, URDF loading, forward and inverse kinematics, the leg dimensions and joint limits, the foot radius and the rolling-contact geometry.

## File Structure

```text
robot_model/
├── __init__.py
├── forward_kinematics.py
├── go2_constants.py
├── inverse_kinematics.py
├── rolling_contact.py
├── urdf_model.py
└── design.md
```

Nothing in this directory imports ROS or the filter (`ekf_core`). `go2_constants.py`, `inverse_kinematics.py` and `rolling_contact.py` need only NumPy; `urdf_model.py` and `forward_kinematics.py` import Pinocchio. The filter ([`ekf_core.py`](../ekf_core.py)), the replay ([`replay.py`](../replay.py)) and the nodes import from here. All positions and velocities are in the base frame (`base`, the URDF root link: x forward, y left, z up), in m, rad and s.

## Topics

### Structures

- [`LegKinematicsModel`](#legkinematicsmodel): Pinocchio model plus the lookups needed for foot forward kinematics.

### Functions

**[forward_kinematics.py](forward_kinematics.py)**

- [`compute_foot_positions_body(kinematics: LegKinematicsModel, joint_positions: dict)`](#forward_kinematicscompute_foot_positions_body) → `np.ndarray`: Compute foot positions in the base frame from joint angles.
- [`compute_foot_angular_velocities_body(kinematics: LegKinematicsModel, joint_positions: dict, joint_velocities: dict)`](#forward_kinematicscompute_foot_angular_velocities_body) → `np.ndarray`: Compute each foot frame's angular velocity relative to the base, in base axes.

**[inverse_kinematics.py](inverse_kinematics.py)**

- [`compute_hip_position_body(leg_index: int)`](#inverse_kinematicscompute_hip_position_body) → `np.ndarray`: Compute the hip joint position of one leg in the base frame.
- [`compute_leg_joint_angles(foot_position_body: np.ndarray, leg_index: int)`](#inverse_kinematicscompute_leg_joint_angles) → `tuple[np.ndarray, bool]`: Compute the hip, thigh and calf angles that put one foot at a base-frame position.
- [`compute_foot_joint_angles(foot_positions_body: np.ndarray)`](#inverse_kinematicscompute_foot_joint_angles) → `tuple[np.ndarray, np.ndarray]`: Compute the joint angles of all four legs from the four foot positions.

**[rolling_contact.py](rolling_contact.py)**

- [`compute_rolling_foot_center_velocities_body(omega_base_body: np.ndarray, omega_foot_relative_body: np.ndarray, rotation: np.ndarray, radius: float)`](#rolling_contactcompute_rolling_foot_center_velocities_body) → `np.ndarray`: Compute the velocity of each foot-sphere centre for pure rolling on flat ground.

**[urdf_model.py](urdf_model.py)**

- [`load_leg_kinematics_model(urdf_path: str, foot_frame_names: tuple[str, ...] = DEFAULT_FOOT_FRAMES)`](#urdf_modelload_leg_kinematics_model) → `LegKinematicsModel`: Load the robot URDF into a fixed-base Pinocchio model.

### Constants

**[go2_constants.py](go2_constants.py)**: `FOOT_NAMES`, `NUM_FEET`, `BASE_LINK`, `FOOT_FRAME_NAMES`, `LEG_JOINT_TYPES`, `JOINT_NAMES`, `FOOT_RADIUS`, `DESCRIPTION_PACKAGE`, `URDF_RELATIVE_PATH`, `HIP_OFFSET_X`, `HIP_OFFSET_Y`, `HIP_TO_THIGH_Y`, `THIGH_LENGTH`, `CALF_LENGTH`, `LEG_SIDE_SIGNS`, `LEG_FRONT_SIGNS`, `JOINT_LOWER_LIMITS`, `JOINT_UPPER_LIMITS`

**[urdf_model.py](urdf_model.py)**: `DEFAULT_FOOT_FRAMES`

## Structures

### LegKinematicsModel

Pinocchio model plus the lookups needed for foot forward kinematics.

**File:** [urdf_model.py](urdf_model.py)

**Decorators:** `@dataclass(frozen=True)`

#### Properties

- `model` (`object`): Fixed-base model: the URDF root link ("base") is the reference frame.
- `data` (`object`): Workspace for the model.
- `joint_q_index` (`dict`): Joint name -> index in the configuration vector q.
- `foot_frame_ids` (`tuple`): Frame ids for FL, FR, RL, RR feet.

## Functions

### forward_kinematics.compute_foot_positions_body

Compute foot positions in the base frame from joint angles.

**File:** [forward_kinematics.py](forward_kinematics.py)

**Declaration:**

```python
def compute_foot_positions_body( kinematics : LegKinematicsModel, joint_positions : dict ) -> np.ndarray:
```

#### Parameters

- `kinematics` (`LegKinematicsModel`): Loaded model.
- `joint_positions` (`dict`): Joint name -> angle (rad). Must cover every joint in the model.

#### Returns

- `ndarray, shape (4, 3)`: s_i = base-frame position of each foot, order FL, FR, RL, RR.

#### Exceptions

- `KeyError`: If a model joint is missing from joint_positions.

#### Mathematical Formulation

$$
s_i = {}^{\text{base}}p_{\text{foot}_i}(q)
$$

#### Mathematical Pseudocode

```text
q[idx(name)] = angle(name) ; FK ; s_i = translation of foot frame i
```

### forward_kinematics.compute_foot_angular_velocities_body

Compute each foot frame's angular velocity relative to the base, in base axes.

**File:** [forward_kinematics.py](forward_kinematics.py)

**Declaration:**

```python
def compute_foot_angular_velocities_body( kinematics : LegKinematicsModel, joint_positions : dict, joint_velocities : dict ) -> np.ndarray:
```

#### Parameters

- `kinematics` (`LegKinematicsModel`): Loaded model.
- `joint_positions` (`dict`): Joint name -> angle (rad). Must cover every joint in the model.
- `joint_velocities` (`dict`): Joint name -> angular rate (rad/s); a missing joint counts as 0 rad/s.

#### Returns

- `ndarray, shape (4, 3)`: w_rel_i = angular velocity of foot frame i relative to the base, base axes, rad/s, order FL, FR, RL, RR.

#### Exceptions

- `KeyError`: If joint_positions is missing a joint of the model.

#### Mathematical Formulation

$$
\omega_{\text{rel},i} = J_{\omega,i}(q) \, \dot q
$$

where $J_{\omega,i}$ is the angular part of foot $i$'s frame Jacobian in the `LOCAL_WORLD_ALIGNED` convention (for the fixed-base model, "world" is the base).

#### Mathematical Pseudocode

```text
q[idx(name)] = angle(name) ; v[idx_v(name)] = rate(name) ; FK with velocities
w_rel_i = angular part of the foot frame velocity, LOCAL_WORLD_ALIGNED (the fixed-base "world" is the base)
```

### inverse_kinematics.compute_hip_position_body

Compute the hip joint position of one leg in the base frame.

**File:** [inverse_kinematics.py](inverse_kinematics.py)

**Declaration:**

```python
def compute_hip_position_body( leg_index : int ) -> np.ndarray:
```

#### Parameters

- `leg_index` (`int`): Leg, order FOOT_NAMES (0 FL, 1 FR, 2 RL, 3 RR).

#### Returns

- `ndarray, shape (3,)`: h_i = ( +-HIP_OFFSET_X, +-HIP_OFFSET_Y, 0 ), m.

#### Mathematical Pseudocode

```text
h_i = ( s_front,i * HIP_OFFSET_X, s_side,i * HIP_OFFSET_Y, 0 )
```

### inverse_kinematics.compute_leg_joint_angles

Compute the hip, thigh and calf angles that put one foot at a base-frame position.

**File:** [inverse_kinematics.py](inverse_kinematics.py)

**Declaration:**

```python
def compute_leg_joint_angles( foot_position_body : np.ndarray, leg_index : int ) -> tuple[ np.ndarray, bool ]:
```

#### Parameters

- `foot_position_body` (`np.ndarray`): Foot-sphere centre in the base frame, m; shape (3,).
- `leg_index` (`int`): Leg, order FOOT_NAMES (0 FL, 1 FR, 2 RL, 3 RR).

#### Returns

- `tuple[ ndarray, bool ]`: ( q, is_exact ): q = ( q_hip, q_thigh, q_calf ), rad, always within JOINT_LOWER_LIMITS..JOINT_UPPER_LIMITS; is_exact is False if the target was out of reach or a joint had to be clipped to its limit, in which case q is the nearest configuration found, not an exact solution.

#### Mathematical Formulation

With the hip joint at $h_i$, side sign $s_i$ (+1 left), thigh offset $l_y$ and link lengths $L_1 = L_2 = 0.213$ m, the forward kinematics are

$$
p = h_i + R_x(q_\text{hip}) \left[ \begin{pmatrix} 0 \\ s_i l_y \\ 0 \end{pmatrix} + \begin{pmatrix} -L_1 \sin q_\text{thigh} - L_2 \sin(q_\text{thigh} + q_\text{calf}) \\ 0 \\ -L_1 \cos q_\text{thigh} - L_2 \cos(q_\text{thigh} + q_\text{calf}) \end{pmatrix} \right]
$$

With $(x, y, z) = p - h_i$ and $u_z$ the leg-plane height of the foot below the thigh joint:

$$
u_z = -\sqrt{y^2 + z^2 - l_y^2}
$$

$$
q_\text{hip} = \operatorname{atan2}(z, y) - \operatorname{atan2}(u_z, s_i l_y)
$$

$$
q_\text{calf} = -\arccos\left( \frac{x^2 + u_z^2 - L_1^2 - L_2^2}{2 L_1 L_2} \right)
$$

$$
q_\text{thigh} = \operatorname{atan2}(-x, -u_z) - \operatorname{atan2}(L_2 \sin q_\text{calf}, L_1 + L_2 \cos q_\text{calf})
$$

#### Mathematical Pseudocode

```text
x, y, z = p - h_i                              (relative to the hip joint)
u_z = -sqrt( y^2 + z^2 - l_y^2 )               (leg length in the hip's y-z plane, foot below the hip)
q_hip = atan2( z, y ) - atan2( u_z, s_i l_y )
cos q_calf = ( x^2 + u_z^2 - L_1^2 - L_2^2 ) / ( 2 L_1 L_2 ),  q_calf = -acos( . )   (knee bent backwards)
q_thigh = atan2( -x, -u_z ) - atan2( L_2 sin q_calf, L_1 + L_2 cos q_calf )
clip squared and cosine terms that leave their range, wrap and clip to the joint limits;  is_exact = nothing clipped
```

#### Assumptions and Limitations

- Returns the branch with the foot below the hip ($u_z < 0$) and the knee bent backwards ($q_\text{calf} < 0$, the only one the calf limits allow). The other hip branch, with the leg folded over the body, is not returned.
- The calf limit ($q_\text{calf} \le -0.838$ rad) caps the reach at $2 L \cos(0.419) = 0.389$ m from the thigh joint; the straight leg (0.426 m) is not reachable.
- Tested by round trips through the Pinocchio forward kinematics (`test/test_robot_model.py`): 2000 random legs across the joint ranges (every leg on the returned branch gets its angles back to 1e-7 rad), and a grid around a standing foot for every leg, to 1e-9 m.

### inverse_kinematics.compute_foot_joint_angles

Compute the joint angles of all four legs from the four foot positions.

**File:** [inverse_kinematics.py](inverse_kinematics.py)

**Declaration:**

```python
def compute_foot_joint_angles( foot_positions_body : np.ndarray ) -> tuple[ np.ndarray, np.ndarray ]:
```

#### Parameters

- `foot_positions_body` (`np.ndarray`): Foot-sphere centres in the base frame, m, order FL, FR, RL, RR; shape (4, 3).

#### Returns

- `tuple[ ndarray, ndarray ]`: ( q, is_exact ): q shape (4, 3), rad, rows per leg and columns hip, thigh, calf (q.ravel() is in JOINT_NAMES order); is_exact shape (4,), bool, as in compute_leg_joint_angles.

#### Mathematical Pseudocode

```text
for each leg i:  q_i, exact_i = compute_leg_joint_angles( p_i, i )
```

### rolling_contact.compute_rolling_foot_center_velocities_body

Compute the velocity of each foot-sphere centre for pure rolling on flat ground.

**File:** [rolling_contact.py](rolling_contact.py)

**Declaration:**

```python
def compute_rolling_foot_center_velocities_body( omega_base_body          : np.ndarray,
                                                 omega_foot_relative_body : np.ndarray,
                                                 rotation                 : np.ndarray,
                                                 radius                   : float ) -> np.ndarray:
```

#### Parameters

- `omega_base_body` (`np.ndarray`): Base angular velocity, base axes, rad/s (bias-corrected gyro); shape (3,).
- `omega_foot_relative_body` (`np.ndarray`): Foot angular velocity relative to the base, base axes, rad/s; shape (4, 3).
- `rotation` (`np.ndarray`): R = base orientation in the world frame; shape (3, 3).
- `radius` (`float`): Foot sphere radius, m.

#### Returns

- `ndarray, shape (4, 3)`: v_c,i = foot-sphere centre velocity, base axes, m/s, order FL, FR, RL, RR.

#### Mathematical Formulation

The contact point of a sphere rolling without slipping is at rest, so its centre, $r$ above the ground along the ground normal $\hat z$, moves at

$$
v_{c,i} = \left( \omega_{\text{base}} + \omega_{\text{rel},i} \right) \times \left( r \, R^{\top} \hat z \right)
$$

#### Mathematical Pseudocode

```text
z_body = R^T e_z ; w_foot,i = w_base + w_rel,i ; v_c,i = w_foot,i x ( r z_body )
```

#### Assumptions and Limitations

- Flat ground ($\hat z$ is the world vertical) and no slip; measured slip in simulation is about 1 % of travel on the default ground and 7–8 % at friction 0.2–0.4 (REPORT.md, Tasks B and C).

### urdf_model.load_leg_kinematics_model

Load the robot URDF into a fixed-base Pinocchio model.

**File:** [urdf_model.py](urdf_model.py)

**Declaration:**

```python
def load_leg_kinematics_model( urdf_path : str, foot_frame_names : tuple[ str, ... ] = DEFAULT_FOOT_FRAMES ) -> LegKinematicsModel:
```

#### Parameters

- `urdf_path` (`str`): Path to the robot URDF (e.g. go2_description/urdf/robot.urdf).
- `foot_frame_names` (`tuple[str, ...]`): Foot frame names in the order FL, FR, RL, RR.

#### Returns

- `LegKinematicsModel`: Model and lookups.

#### Exceptions

- `ValueError`: If a foot frame is missing from the URDF.

#### Mathematical Pseudocode

```text
model = buildModelFromUrdf( urdf )   (no root joint: base = reference frame)
q_index[ joint ] = model.joints[ joint ].idx_q ; foot ids = frame ids of the foot names
```
