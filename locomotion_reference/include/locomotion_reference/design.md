# Design

Declares the locomotion reference's shared core types, the contact schedule queries and the frame changes, and groups the gait scheduler, foothold planner, swing leg controller and node headers in subdirectories.

The derivations and the system-level explanation are in the package's [companion documents](../../docs/README.md). Definitions are in [`src/`](../../src/design.md), which mirrors this tree.

## File Structure

```text
locomotion_reference/
├── design.md
├── Constants.hpp
├── Types.hpp
├── GaitScheduleLookup.hpp     (src/GaitScheduleLookup.cpp)
├── FrameTransforms.hpp        (src/FrameTransforms.cpp)
├── gait_scheduler/
│   ├── design.md
│   └── TrotGait.hpp
├── foothold_planner/
│   ├── design.md
│   ├── FootholdSelector.hpp
│   ├── RaibertHeuristics.hpp
│   └── TerrainMap.hpp
├── swing_leg_controller/
│   ├── design.md
│   ├── LegKinematics.hpp
│   ├── RobotKinematics.hpp
│   ├── SwingLegController.hpp
│   └── SwingTrajectory.hpp
└── nodes/
    ├── design.md
    ├── FootholdPlanner.hpp
    ├── GaitScheduler.hpp
    ├── MessageConversions.hpp
    └── SwingLegControllerNode.hpp
```

Everything outside `nodes/` is plain C++ (Eigen, Pinocchio) with no ROS includes; `nodes/` holds the ROS layer.

## Topics

### Structures

- [`BaseState`](#basestate): Stores the base position, orientation, velocity and angular velocity in the world frame.
- [`Twist`](#twist): Stores a linear and angular velocity in the body frame.
- [`ContactSchedule`](#contactschedule): Stores the contact masks of a gait schedule and the times at which they start.

### Enumerations

- [`Leg`](#leg): Identifies the four legs in their index order.

### Functions

- [`isLegInStance()`](#locomotion_referenceisleginstance): Determines whether a leg is in stance in a contact mask.
- [`computeContactsAt()`](#locomotion_referencecomputecontactsat): Computes the contact mask that holds at a time.
- [`computeNextTouchdownTime()`](#locomotion_referencecomputenexttouchdowntime): Computes a leg's next touchdown time.
- [`computeStanceDuration()`](#locomotion_referencecomputestanceduration): Computes the stance duration of a trot schedule.
- [`computeHeadingOrientation()`](#locomotion_referencecomputeheadingorientation): Computes the yaw-only orientation of the base.
- [`computeWorldPosition()`](#locomotion_referencecomputeworldposition): Computes the world position of a point given in a moving frame.
- [`computeFramePosition()`](#locomotion_referencecomputeframeposition): Computes the position of a world point in a moving frame.

### Constants

- `NUM_LEGS` (`constexpr int`): 4.
- `GRAVITY` (`constexpr double`): Gravitational acceleration, 9.81 m/s².
- `TROT_FL_RR_CONTACTS` (`constexpr uint8_t`): $1001_2$, FL and RR in stance; equal to `GaitSchedule::TROT_FL_RR`.
- `TROT_FR_RL_CONTACTS` (`constexpr uint8_t`): $0110_2$, FR and RL in stance; equal to `GaitSchedule::TROT_FR_RL`.

### Namespaces

- `locomotion_reference`: Every symbol of the package.

### Subdirectories

- [`gait_scheduler/`](gait_scheduler/design.md): Builds the trot's contact schedule.
- [`foothold_planner/`](foothold_planner/design.md): Computes nominal footholds and moves them onto the terrain map.
- [`swing_leg_controller/`](swing_leg_controller/design.md): Computes swing foot trajectories, leg kinematics and swing control laws.
- [`nodes/`](nodes/design.md): Wraps the cores in the three composable ROS 2 nodes and converts their messages.

## Structures

### BaseState

Stores the base position, orientation, velocity and angular velocity, all in the world (odom) frame.

**Declaration:** `struct BaseState`

**File:** [Types.hpp](Types.hpp)

#### Properties

- `p` (`Eigen::Vector3d`): Base position, m.
- `q` (`Eigen::Quaterniond`): Base orientation.
- `v` (`Eigen::Vector3d`): Base linear velocity, m/s, world frame.
- `w` (`Eigen::Vector3d`): Base angular velocity, rad/s, world frame.

### Twist

Stores a linear and angular velocity in the body frame.

**Declaration:** `struct Twist`

**File:** [Types.hpp](Types.hpp)

#### Properties

- `v` (`Eigen::Vector3d`): Linear velocity, m/s.
- `w` (`Eigen::Vector3d`): Angular velocity, rad/s.

### ContactSchedule

Stores the contact schedule of a `GaitSchedule` message without the message type. `contacts[ k ]` holds from `eventTimes[ k ]` until `eventTimes[ k + 1 ]`, and the last until the end of the horizon.

**Declaration:** `struct ContactSchedule`

**File:** [Types.hpp](Types.hpp)

#### Properties

- `horizon` (`double`): Length of the window from `eventTimes[ 0 ]`, s.
- `eventTimes` (`std::vector<double>`): Start time of each contact mask, s of ROS time; `eventTimes[ 0 ]` is the stamp.
- `contacts` (`std::vector<uint8_t>`): Contact mask of each interval (bit 3 FL, bit 2 FR, bit 1 RL, bit 0 RR, 1 = stance), the same length as `eventTimes`.

## Enumerations

### Leg

Identifies the four legs in the index order used by every array of four.

**Declaration:** `enum class Leg`

**File:** [Types.hpp](Types.hpp)

#### Cases

- `FrontLeft`: Index 0.
- `FrontRight`: Index 1.
- `RearLeft`: Index 2.
- `RearRight`: Index 3.

## Functions

### locomotion_reference::isLegInStance

Determines whether a leg is in stance in a contact mask.

**Files:** [GaitScheduleLookup.hpp](GaitScheduleLookup.hpp), [GaitScheduleLookup.cpp](../../src/GaitScheduleLookup.cpp)

**Declaration:**

```cpp
bool isLegInStance( uint8_t contacts, int leg );
```

#### Parameters

- `contacts` (`uint8_t`): Contact mask, bit 3 FL, bit 2 FR, bit 1 RL, bit 0 RR.
- `leg` (`int`): Leg index $i$, 0 FL, 1 FR, 2 RL, 3 RR.

#### Returns

- `bool`: True when bit $3 - i$ is set.

#### Mathematical Formulation

**Stance bit**

$$
s_i(c) = \left\lfloor \frac{c}{2^{3-i}} \right\rfloor \bmod 2
$$

#### Mathematical Pseudocode

```text
return ( contacts >> ( 3 - leg ) ) & 1
```

### locomotion_reference::computeContactsAt

Computes the contact mask that holds at a time.

**Files:** [GaitScheduleLookup.hpp](GaitScheduleLookup.hpp), [GaitScheduleLookup.cpp](../../src/GaitScheduleLookup.cpp)

**Declaration:**

```cpp
uint8_t computeContactsAt( const ContactSchedule & schedule, double t );
```

#### Parameters

- `schedule` (`const ContactSchedule &`): Contact schedule with at least one contact mask.
- `t` (`double`): Query time $\tau$, s of ROS time.

#### Returns

- `uint8_t`: The mask of the last interval that starts at or before $\tau$; `contacts[ 0 ]` when $\tau$ is before `eventTimes[ 1 ]`.

#### Mathematical Formulation

**Active interval**

$$
j^*(\tau) = \max\big(\{\, j : t_j \le \tau \,\} \cup \{0\}\big)
$$

**Contact mask**

$$
c(\tau) = c_{j^*(\tau)}
$$

#### Algorithmic Pseudocode

```text
k = 0
while k + 1 is a valid index of both eventTimes and contacts and eventTimes[ k + 1 ] <= t
    k = k + 1
return contacts[ k ]
```

#### Preconditions

- `schedule.contacts` is not empty; both nodes check this before querying.

### locomotion_reference::computeNextTouchdownTime

Computes the next time after $\tau$ at which a leg is in stance.

**Files:** [GaitScheduleLookup.hpp](GaitScheduleLookup.hpp), [GaitScheduleLookup.cpp](../../src/GaitScheduleLookup.cpp)

**Declaration:**

```cpp
std::optional<double> computeNextTouchdownTime( const ContactSchedule & schedule, int leg, double t );
```

#### Parameters

- `schedule` (`const ContactSchedule &`): Contact schedule.
- `leg` (`int`): Leg index $i$, 0 FL, 1 FR, 2 RL, 3 RR.
- `t` (`double`): Query time $\tau$, s of ROS time.

#### Returns

- `std::optional<double>`: The first `eventTimes[ j ] > t` whose mask has the leg in stance, s; `std::nullopt` when there is none within the horizon.

#### Mathematical Formulation

**Next touchdown**

$$
t_{\mathrm{td},i}(\tau) = \min\{\, t_j : t_j > \tau,\ s_i(c_j) = 1 \,\}
$$

#### Algorithmic Pseudocode

```text
foreach index k of both eventTimes and contacts, in order
    if eventTimes[ k ] > t and isLegInStance( contacts[ k ], leg )
        return eventTimes[ k ]
return none
```

#### Assumptions and Limitations

- An event in which the leg is already in stance counts, so for a stance leg this returns the start of its next stance, after its next swing.

### locomotion_reference::computeStanceDuration

Computes the stance duration of a trot schedule.

**Files:** [GaitScheduleLookup.hpp](GaitScheduleLookup.hpp), [GaitScheduleLookup.cpp](../../src/GaitScheduleLookup.cpp)

**Declaration:**

```cpp
double computeStanceDuration( const ContactSchedule & schedule );
```

#### Parameters

- `schedule` (`const ContactSchedule &`): Contact schedule of a trot.

#### Returns

- `double`: Stance duration $T_{\mathrm{st}}$, s.

#### Mathematical Formulation

**Stance duration**

$$
T_{\mathrm{st}} =
\begin{cases}
t_2 - t_1 & \text{at least three events} \\
T / 2 & \text{otherwise}
\end{cases}
$$

$t_0$ is the stamp, inside a phase, so it is skipped; $T$ is the horizon.

#### Algorithmic Pseudocode

```text
if eventTimes has at least three entries
    return eventTimes[ 2 ] - eventTimes[ 1 ]
return horizon / 2
```

#### Assumptions and Limitations

- Valid only for a duty factor of 0.5, where every phase is one stance.

### locomotion_reference::computeHeadingOrientation

Computes the heading orientation: the base's yaw with its roll and pitch removed.

**Files:** [FrameTransforms.hpp](FrameTransforms.hpp), [FrameTransforms.cpp](../../src/FrameTransforms.cpp)

**Declaration:**

```cpp
Eigen::Quaterniond computeHeadingOrientation( const Eigen::Quaterniond & orientation );
```

#### Parameters

- `orientation` (`const Eigen::Quaterniond &`): Base orientation, world frame.

#### Returns

- `Eigen::Quaterniond`: Rotation about the world $z$ axis by the base yaw.

#### Mathematical Formulation

**Yaw**

$$
\psi = \operatorname{atan2}(R_{10}, R_{00})
$$

**Heading orientation**

$$
\mathbf R_\psi = \mathbf R_z(\psi)
$$

#### Mathematical Pseudocode

```text
R   = rotation matrix of orientation
yaw = atan2( R( 1, 0 ), R( 0, 0 ) )
return AngleAxis( yaw, z )
```

#### Assumptions and Limitations

- Undefined at a pitch of ±90°, where $R_{00} = R_{10} = 0$; a walking robot does not reach it.

### locomotion_reference::computeWorldPosition

Computes the world position of a point given in a moving frame.

**Files:** [FrameTransforms.hpp](FrameTransforms.hpp), [FrameTransforms.cpp](../../src/FrameTransforms.cpp)

**Declaration:**

```cpp
Eigen::Vector3d computeWorldPosition( const Eigen::Vector3d &    framePosition,
                                      const Eigen::Quaterniond & frameOrientation,
                                      const Eigen::Vector3d &    positionInFrame );
```

#### Parameters

- `framePosition` (`const Eigen::Vector3d &`): Frame origin $\mathbf p_F$, world frame, m.
- `frameOrientation` (`const Eigen::Quaterniond &`): Frame orientation $\mathbf R_F$, world frame.
- `positionInFrame` (`const Eigen::Vector3d &`): The point $\mathbf p^F$ in the frame, m.

#### Returns

- `Eigen::Vector3d`: The point in the world frame, m.

#### Mathematical Formulation

**World position**

$$
\mathbf p^W = \mathbf p_F + \mathbf R_F\,\mathbf p^F
$$

#### Mathematical Pseudocode

```text
p_world = p_frame + R_frame p_in_frame
```

### locomotion_reference::computeFramePosition

Computes the position of a world point relative to a moving frame, in that frame's axes.

**Files:** [FrameTransforms.hpp](FrameTransforms.hpp), [FrameTransforms.cpp](../../src/FrameTransforms.cpp)

**Declaration:**

```cpp
Eigen::Vector3d computeFramePosition( const Eigen::Vector3d &    framePosition,
                                      const Eigen::Quaterniond & frameOrientation,
                                      const Eigen::Vector3d &    worldPosition );
```

#### Parameters

- `framePosition` (`const Eigen::Vector3d &`): Frame origin $\mathbf p_F$, world frame, m.
- `frameOrientation` (`const Eigen::Quaterniond &`): Frame orientation $\mathbf R_F$, world frame.
- `worldPosition` (`const Eigen::Vector3d &`): The point $\mathbf p^W$ in the world frame, m.

#### Returns

- `Eigen::Vector3d`: The point in the frame, m.

#### Mathematical Formulation

**Frame position**

$$
\mathbf p^F = \mathbf R_F^{-1}\left(\mathbf p^W - \mathbf p_F\right)
$$

#### Mathematical Pseudocode

```text
return inverse( frameOrientation ) * ( worldPosition - framePosition )
```

## Notes

- The free functions of this directory are compiled into the `locomotion_reference_core` static library.
- See [gait_scheduler.md](../../docs/gait_scheduler.md) for how the schedule queries are used, and [foothold_planner.md](../../docs/foothold_planner.md) for the heading frame.
