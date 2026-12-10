# SwingTrajectory

[`SwingTrajectory.hpp`](../include/locomotion_reference/swing_leg_controller/SwingTrajectory.hpp)

![Locomotion Reference: Swing Trajectory Planner](../../docs/diagrams/components/Locomotion_Reference/subcomponents/Swing_Trajectory_Planner/locomotion_reference_swing_trajectory_planner.svg)

## 1. Store the swing height

$$
h \leftarrow \text{swingHeight}
$$

- Inputs: $h$ (m), how far the foot rises above the straight line from lift-off to touchdown, at mid-swing.
- Outputs: the stored height.

<!-- CODE src/swing_leg_controller/SwingTrajectory.cpp SwingTrajectory::SwingTrajectory -->

```cpp
SwingTrajectory::SwingTrajectory( double swingHeight )
{


    // pseudo-code:
    // h = swingHeight


    this->swingHeight = swingHeight;
}
```

The node passes `swing.height`, 0.08 m, the Go2's `swingHeight` in OCS2.

## 2. Evaluate the swing with the stored height

<a id="locomotion-swing-stored-height-pseudocode"></a>

[contract:locomotion-swing-stored-height](../../../EECE555x_Project_Diagrams/equations_reference/08_locomotion_reference/03_swing_trajectory.md#contract:locomotion-swing-stored-height) · [`swing_sample` / `trajectory`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-locomotion-swing-stored-height) · [`locomotion_reference::SwingTrajectory::computeFootReference()`](../src/swing_leg_controller/SwingTrajectory.cpp#L27) · Exact · first-party selected implementation substep.

$$
\mathbf p(t) = \mathbf p_0 + (\mathbf p_1 - \mathbf p_0)\,b(s) + h\,\beta(s)\,\hat{\mathbf z}
$$

- Inputs: $\mathbf p_0$, $\mathbf p_1$ (m), lift-off and touchdown positions in one frame; $t$ (s), time since lift-off; $T_{sw}$ (s), swing duration.
- Outputs: the foot reference of block 3 evaluated with the stored $h$.

<!-- CODE src/swing_leg_controller/SwingTrajectory.cpp SwingTrajectory::computeFootReference -->

```cpp
FootReference SwingTrajectory::computeFootReference( const Eigen::Vector3d & startPosition,
                                                     const Eigen::Vector3d & endPosition,
                                                     double                  swingTime,
                                                     double                  swingDuration ) const
{


    // pseudo-code:
    // reference = computeFootReference( p0, p1, t, T, stored swing height )


    return computeFootReference( startPosition, endPosition, swingTime, swingDuration, swingHeight );
}
```

A forwarding overload; block 3 holds the curve.

## 3. Evaluate the swing with a given height

<a id="locomotion-swing-explicit-height-pseudocode"></a>

[contract:locomotion-swing-explicit-height](../../../EECE555x_Project_Diagrams/equations_reference/08_locomotion_reference/03_swing_trajectory.md#contract:locomotion-swing-explicit-height) · [`swing_clearance` / `s`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-locomotion-swing-explicit-height) · [`locomotion_reference::SwingTrajectory::computeFootReference()`](../src/swing_leg_controller/SwingTrajectory.cpp#L44) · Exact · first-party selected implementation substep.

$$
\mathbf p(s) = \mathbf p_0 + (\mathbf p_1 - \mathbf p_0)\,b(s) + h\,\beta(s)\,\hat{\mathbf z}
$$

$$
\dot{\mathbf p} = \frac{(\mathbf p_1 - \mathbf p_0)\,b'(s) + h\,\beta'(s)\,\hat{\mathbf z}}{T_{sw}}
$$

$$
\ddot{\mathbf p} = \frac{(\mathbf p_1 - \mathbf p_0)\,b''(s) + h\,\beta''(s)\,\hat{\mathbf z}}{T_{sw}^2}
$$

- Inputs: $\mathbf p_0$, $\mathbf p_1$ (m); $t$ (s); $T_{sw}$ (s); $h$ (m); $s = t / T_{sw}$; $b(s) = 3s^2 - 2s^3$, the blend; $\beta(s) = 16s^2(1 - s)^2$, the bump.
- Outputs: $\mathbf p$ (m), $\dot{\mathbf p}$ (m/s), $\ddot{\mathbf p}$ (m/s²), in the frame of the inputs.

<!-- CODE src/swing_leg_controller/SwingTrajectory.cpp SwingTrajectory::computeFootReference#2 -->

```cpp
FootReference SwingTrajectory::computeFootReference( const Eigen::Vector3d & startPosition,
                                                     const Eigen::Vector3d & endPosition,
                                                     double                  swingTime,
                                                     double                  swingDuration,
                                                     double                  swingHeight ) const
{


    // pseudo-code:
    // s        = swingTime / swingDuration                      progress through the swing, 0 to 1
    //
    // b        = 3 s^2 - 2 s^3                                  smooth blend from start to end, zero slope at both ends
    // b'       = 6 s ( 1 - s )
    // b''      = 6 - 12 s
    //
    // bump     = 16 s^2 ( 1 - s )^2                             0 at both ends, 1 at mid-swing
    // bump'    = 32 s ( 1 - s )( 1 - 2 s )
    // bump''   = 32 ( ( 1 - 2 s )^2 - 2 s ( 1 - s ) )
    //
    // position     = p0 + ( p1 - p0 ) b  + h bump  z
    // velocity     = ( ( p1 - p0 ) b' + h bump' z ) / swingDuration      chain rule: d/dt = d/ds * ds/dt, ds/dt = 1 / swingDuration
    // acceleration = ( ( p1 - p0 ) b'' + h bump'' z ) / swingDuration^2


    const double s = swingTime / swingDuration;


    const double blend                 = 3.0 * s * s - 2.0 * s * s * s;
    const double blendDerivative       = 6.0 * s * ( 1.0 - s );
    const double blendSecondDerivative = 6.0 - 12.0 * s;


    const double bump                 = 16.0 * s * s * ( 1.0 - s ) * ( 1.0 - s );
    const double bumpDerivative       = 32.0 * s * ( 1.0 - s ) * ( 1.0 - 2.0 * s );
    const double bumpSecondDerivative = 32.0 * ( ( 1.0 - 2.0 * s ) * ( 1.0 - 2.0 * s ) - 2.0 * s * ( 1.0 - s ) );


    FootReference footReference;
    footReference.position = startPosition + ( endPosition - startPosition ) * blend
                           + swingHeight * bump * Eigen::Vector3d::UnitZ();
    footReference.velocity = ( ( endPosition - startPosition ) * blendDerivative
                           + swingHeight * bumpDerivative * Eigen::Vector3d::UnitZ() ) / swingDuration;
    footReference.acceleration = ( ( endPosition - startPosition ) * blendSecondDerivative
                               + swingHeight * bumpSecondDerivative * Eigen::Vector3d::UnitZ() ) / ( swingDuration * swingDuration );


    return footReference;
}
```

$b' = \beta = 0$ at both ends, so the foot leaves and lands with zero velocity, and the apex is $h$ above the line at $s = 1/2$.

## 4. Compute the swing duration

<a id="computeswingduration-pseudocode"></a>

[alg:locomotion-compute-swing-duration](../../../EECE555x_Project_Diagrams/equations_reference/08_locomotion_reference/03_swing_trajectory.md#alg:locomotion-compute-swing-duration) · [`swing_sample` / `duration`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-computeswingduration) · [`locomotion_reference::computeSwingDuration()`](../src/swing_leg_controller/SwingTrajectory.cpp#L96) · Exact · live swing phase timing.


$$
T_{sw} = \max\big((t_{td} - t_{lo})\,\phi,\ T_{min}\big)
$$

- Inputs: $t_{lo}$, $t_{td}$ (s, ROS time), lift-off and next touchdown; $\phi \in (0, 1]$, the swing time fraction; $T_{min}$ (s), the control period.
- Outputs: $T_{sw}$ (s).

<!-- CODE src/swing_leg_controller/SwingTrajectory.cpp computeSwingDuration -->

```cpp
double computeSwingDuration( double liftOffTime,
                             double touchdownTime,
                             double swingTimeFraction,
                             double minimumDuration )
{


    // pseudo-code:
    // T_swing = max( ( t_touchdown - t_liftoff ) * swingTimeFraction, minimumDuration )


    return std::max( ( touchdownTime - liftOffTime ) * swingTimeFraction, minimumDuration );
}
```

With $\phi = 0.85$ the foot reaches the foothold early and holds it, and $T_{min}$ keeps $s$ finite.

## 5. Compute the swing time

<a id="computeswingtime-pseudocode"></a>

[alg:locomotion-compute-swing-time](../../../EECE555x_Project_Diagrams/equations_reference/08_locomotion_reference/03_swing_trajectory.md#alg:locomotion-compute-swing-time) · [`swing_sample` / `elapsed`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-computeswingtime) · [`locomotion_reference::computeSwingTime()`](../src/swing_leg_controller/SwingTrajectory.cpp#L113) · Exact · live swing phase timing.


$$
t_{sw} = \min(t - t_{lo},\ T_{sw})
$$

- Inputs: $t$ (s, ROS time); $t_{lo}$ (s); $T_{sw}$ (s).
- Outputs: $t_{sw}$ (s), held at $T_{sw}$ once the trajectory has ended.

<!-- CODE src/swing_leg_controller/SwingTrajectory.cpp computeSwingTime -->

```cpp
double computeSwingTime( double t,
                         double liftOffTime,
                         double swingDuration )
{


    // pseudo-code:
    // t_swing = min( t - t_liftoff, T_swing )


    return std::min( t - liftOffTime, swingDuration );
}
```

Holding at $T_{sw}$ keeps the foot at the foothold until the scheduled touchdown.

## Sources

- C. Gehring et al., "Practice Makes Perfect: An Optimization-Based Approach to Controlling Agile Motions for a Quadruped Robot," IEEE Robotics & Automation Magazine, 23(1), 2016. doi:10.1109/MRA.2015.2505910
- F. Farshidian et al., OCS2: An Open Source Library for Optimal Control of Switched Systems, https://github.com/leggedrobotics/ocs2
- [swing_leg_controller.md](../docs/swing_leg_controller.md), the component document with the derivations and hand-checked examples.

## Notes

- The vertical bump is added in the frame of the inputs, so the inputs must share a frame whose $z$ is vertical (odom).
