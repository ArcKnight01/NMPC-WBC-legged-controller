# RaibertHeuristics

[`RaibertHeuristics.hpp`](../include/locomotion_reference/foothold_planner/RaibertHeuristics.hpp)

![Locomotion Reference: Foothold Planner](../../docs/diagrams/components/Locomotion_Reference/subcomponents/Foothold_Planner/locomotion_reference_foothold_planner.svg)

## 1. Store the hip offsets and the nominal height

$$
(\mathbf h_i, h) \leftarrow \text{parameters}
$$

- Inputs: $\mathbf h_i$ (m), hip position of each leg relative to the body centre, body frame; $h$ (m), nominal body height.
- Outputs: the stored parameters.

<!-- CODE src/foothold_planner/RaibertHeuristics.cpp RaibertHeuristics::RaibertHeuristics -->

```cpp
RaibertHeuristics::RaibertHeuristics( const RaibertParameters & parameters )
{


    // pseudo-code:
    // parameters = hip offsets and nominal height


    this->parameters = parameters;
}
```

The node fills $\mathbf h_i$ from `geometry.nominal_foot_offsets` and $h$ from `raibert.nominal_height`.

## 2. Compute the nominal foothold of every leg

<a id="computenominalfootholds-pseudocode"></a>

[alg:locomotion-compute-nominal-footholds](../../../EECE555x_Project_Diagrams/equations_reference/08_locomotion_reference/02_foothold_planner.md#alg:locomotion-compute-nominal-footholds) · [`foothold_nominal` / `rai`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-computenominalfootholds) · [`locomotion_reference::RaibertHeuristics::computeNominalFootholds()`](../src/foothold_planner/RaibertHeuristics.cpp#L28) · Exact · live level-heading foothold reference.


$$
\mathbf p_{i,xy} = \mathbf h_i + \frac{T_{st}}{2}\,\mathbf v_{cmd,xy} + \sqrt{\frac{h}{g}}\,\big(q^{-1}\mathbf v_w - \mathbf v_{cmd}\big)_{xy}
$$

$$
p_{i,z} = -h
$$

- Inputs: $\mathbf v_{cmd}$ (m/s), commanded velocity, body frame; $q$, base orientation; $\mathbf v_w$ (m/s), base velocity, world frame; $T_{st}$ (s), stance duration.
- Outputs: $\mathbf p_i$ (m), body-frame nominal foothold of each leg, FL FR RL RR.

<!-- CODE src/foothold_planner/RaibertHeuristics.cpp RaibertHeuristics::computeNominalFootholds -->

```cpp
std::array<Eigen::Vector3d, NUM_LEGS> RaibertHeuristics::computeNominalFootholds( const Twist &     targetTwist,
                                                                                  const BaseState & state,
                                                                                  double            stanceDuration ) const
{


    // pseudo-code:
    // k    = sqrt( h / g )                                  pendulum gain, s
    // v    = inverse( q ) v_world                           base velocity in the body frame
    // xy_i = hip_i + ( T / 2 ) v_cmd.xy + k ( v - v_cmd ).xy
    // p_i  = ( xy_i, -h )


    // Generate an empty array to store all of the vectors
    std::array<Eigen::Vector3d, NUM_LEGS> footholds;

    // Calculate the gain (k) of how tall the pendulum is (s)
    // Uses the nominal height instead of the measured height so the gain stays steady
    const double gain = std::sqrt( parameters.nominalHeight / GRAVITY );

    // Convert robot velocity into body frame (state.v is in world frame)
    const Eigen::Vector3d v = state.q.inverse() * state.v;

    // Get the command velocity (already in body frame)
    const Eigen::Vector3d v_cmd = targetTwist.v;

    // Get the stance duration
    const double T = stanceDuration;


    // Go through each foothold and figure out where it should be
    for ( int i = 0; i < NUM_LEGS; ++i )
    {
        // Only x and y come from the Raibert formula
        // The (T / 2) term uses the commanded velocity, not the measured one: in a static walk the body sways sideways
        // at up to about 0.25 m/s to stay over the feet on the ground, and with a long stance (0.9 s) the measured
        // velocity moved the footholds 6 to 16 cm towards the centre line, so the support shrank and the robot fell.
        // The measured velocity stays in the feedback term, gain * ( v - v_cmd ), which corrects velocity errors.
        const Eigen::Vector2d xy = parameters.hipOffsets[ i ] + ( T / 2 ) * v_cmd.head<2>() + gain * ( v - v_cmd ).head<2>();    // was (T / 2) * v.head<2>()

        // In body frame, flat ground is nominalHeight below the body center
        footholds[ i ] = Eigen::Vector3d( xy.x(), xy.y(), -parameters.nominalHeight );
    }


    return footholds;
}
```

The node passes the heading orientation and the filtered velocity of block 3, so "body frame" is the level heading frame here.

## 3. Low-pass filter the horizontal base velocity

<a id="computefilteredbasevelocity-pseudocode"></a>

[alg:locomotion-compute-filtered-base-velocity](../../../EECE555x_Project_Diagrams/equations_reference/08_locomotion_reference/02_foothold_planner.md#alg:locomotion-compute-filtered-base-velocity) · [`foothold_nominal` / `filter`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-computefilteredbasevelocity) · [`locomotion_reference::computeFilteredBaseVelocity()`](../src/foothold_planner/RaibertHeuristics.cpp#L79) · Exact · live foothold reference.


**Analytical (continuous).**

$$
\tau\,\dot{\mathbf v}_f = \mathbf v_h - \mathbf v_f
$$

**Discrete (as computed, forward Euler with the gain capped at 1).**

$$
\mathbf v_f^+ = \mathbf v_f + \min\!\left(\frac{\Delta t}{\tau}, 1\right)(\mathbf v_h - \mathbf v_f)
$$

- Inputs: $\mathbf v_f$ (m/s), the filtered velocity, world frame; $\mathbf v$ (m/s), the measured base velocity, with $\mathbf v_h = (v_x, v_y, 0)$; $\Delta t$ (s), time since the last step; $\tau$ (s), the time constant.
- Outputs: $\mathbf v_f^+$ (m/s), world frame, with zero $z$.

<!-- CODE src/foothold_planner/RaibertHeuristics.cpp computeFilteredBaseVelocity -->

```cpp
Eigen::Vector3d computeFilteredBaseVelocity( const Eigen::Vector3d & filteredVelocity,
                                             const Eigen::Vector3d & baseVelocity,
                                             double                  period,
                                             double                  timeConstant )
{


    // pseudo-code:
    // v_h  = ( v_x, v_y, 0 )                                horizontal base velocity
    // v_f+ = v_f + min( dt / tau, 1 ) ( v_h - v_f )         first-order low-pass; the gain never overshoots past 1


    const Eigen::Vector3d horizontalVelocity( baseVelocity.x(), baseVelocity.y(), 0.0 );


    return filteredVelocity + std::min( period / timeConstant, 1.0 ) * ( horizontalVelocity - filteredVelocity );
}
```

Capping the gain at 1 keeps a long gap between steps from overshooting the measured velocity.

## Sources

- M. H. Raibert, *Legged Robots That Balance*, MIT Press, 1986.
- F. Farshidian et al., OCS2: An Open Source Library for Optimal Control of Switched Systems, https://github.com/leggedrobotics/ocs2
- [foothold_planner.md](../docs/foothold_planner.md), the component document with the derivations and hand-checked examples.

## Notes

- The gain uses the nominal height $h$, not the measured one, so it stays steady over rough ground.
