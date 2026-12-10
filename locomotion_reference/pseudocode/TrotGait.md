# TrotGait

[`TrotGait.hpp`](../include/locomotion_reference/gait_scheduler/TrotGait.hpp)

![Locomotion Reference: Gait Scheduler](../../docs/diagrams/components/Locomotion_Reference/subcomponents/Gait_Scheduler/locomotion_reference_gait_scheduler.svg)

## 1. Test whether the gait is the trot

<a id="istrotgait-pseudocode"></a>

[alg:locomotion-is-trot-gait](../../../EECE555x_Project_Diagrams/equations_reference/08_locomotion_reference/01_gait_scheduler.md#alg:locomotion-is-trot-gait) · [`gait_trot` / `gate`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-istrotgait) · [`locomotion_reference::isTrotGait()`](../src/gait_scheduler/TrotGait.cpp#L18) · Exact · live trot selection.


$$
\text{trot} \iff |\beta - 0.5| < \epsilon_p \;\wedge\; |\delta_i - \delta_i^{\mathrm{trot}}| < \epsilon_p \;\forall i
$$

with $\boldsymbol\delta^{\mathrm{trot}} = (0, 0.5, 0.5, 0)$.

- Inputs: $\beta$, duty factor; $\delta_i$, phase offset of each leg, FL FR RL RR, as a fraction of the period.
- Outputs: true when the gait is the trot; $\epsilon_p = 10^{-9}$ (`TROT_PARAMETER_TOLERANCE`).

<!-- CODE src/gait_scheduler/TrotGait.cpp isTrotGait -->

```cpp
bool isTrotGait( double dutyFactor, const std::vector<double> & phaseOffsets )
{


    // pseudo-code:
    // trot = | dutyFactor - 0.5 | < tolerance  and  | phi_i - phi_trot_i | < tolerance for every leg i,
    //        with phi_trot = [ 0, 0.5, 0.5, 0 ] (FL FR RL RR)


    const std::vector<double> trotOffsets = { 0.0, 0.5, 0.5, 0.0 };
    bool                      isTrot      = std::abs( dutyFactor - 0.5 ) < TROT_PARAMETER_TOLERANCE && phaseOffsets.size() == trotOffsets.size();

    for ( std::size_t leg = 0; isTrot && leg < phaseOffsets.size(); ++leg )
    {
        isTrot = std::abs( phaseOffsets[ leg ] - trotOffsets[ leg ] ) < TROT_PARAMETER_TOLERANCE;
    }


    return isTrot;
}
```

The node refuses any other gait at start-up instead of silently scheduling a trot.

## 2. Find the trot phase that contains a time

<a id="computetrotphaseindex-pseudocode"></a>

[contract:locomotion-trot-schedule](../../../EECE555x_Project_Diagrams/equations_reference/08_locomotion_reference/01_gait_scheduler.md#contract:locomotion-trot-schedule) · [`gait_trot` / `phase`; `gait` / `clk`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-computetrotphaseindex) · [`locomotion_reference::computeTrotPhaseIndex()`](../src/gait_scheduler/TrotGait.cpp#L42) · Exact · live selected trot substep.


$$
k(t) = \left\lfloor \frac{t}{T_h} + \epsilon \right\rfloor
$$

- Inputs: $t$ (s, ROS time); $T_h = T / 2$ (s), the half period.
- Outputs: $k$, the phase index: even is FL + RR, odd is FR + RL; $\epsilon = 10^{-9}$ (`PHASE_BOUNDARY_EPSILON`).

<!-- CODE src/gait_scheduler/TrotGait.cpp computeTrotPhaseIndex -->

```cpp
long long computeTrotPhaseIndex( double t, double halfPeriod )
{


    // pseudo-code:
    // k = floor( t / ( T / 2 ) + epsilon )


    return static_cast<long long>( std::floor( t / halfPeriod + PHASE_BOUNDARY_EPSILON ) );
}
```

$\epsilon$ makes a time on a boundary count as the new phase; it is absolute, so at wall-clock ROS times the division's rounding can exceed it.

## 3. Build the trot schedule over one period

<a id="buildtrotschedule-pseudocode"></a>

[contract:locomotion-trot-schedule](../../../EECE555x_Project_Diagrams/equations_reference/08_locomotion_reference/01_gait_scheduler.md#contract:locomotion-trot-schedule) · [`gait_trot` / `schedule`; `gait` / `asm`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-buildtrotschedule) · [`locomotion_reference::buildTrotSchedule()`](../src/gait_scheduler/TrotGait.cpp#L56) · Exact · live selected trot substep.


$$
(t_0, c_0) = \big(t,\ c(k)\big)
$$

$$
(t_n, c_n) = \big(n\,T_h,\ c(n)\big)
$$

for $n = k + 1, k + 2, \dots$ while $n\,T_h < t + T$.

- Inputs: $t$ (s, ROS time), the start of the window; $T$ (s), the gait period and horizon.
- Outputs: the schedule: horizon $T$, event times and masks, with $c(n) = 1001_2$ for even $n$ and $0110_2$ for odd $n$.

<!-- CODE src/gait_scheduler/TrotGait.cpp buildTrotSchedule -->

```cpp
ContactSchedule buildTrotSchedule( double t, double period )
{


    // pseudo-code:
    // k         = computeTrotPhaseIndex( t, T / 2 )
    // t_0       = t,                c_0 = FL + RR if k is even, else FR + RL
    // t_end     = t + T
    // for n = k + 1, k + 2, ... while n T / 2 < t_end:
    //     add event time n T / 2 with mask FL + RR if n is even, else FR + RL


    const double    halfPeriod = period / 2.0;
    const long long k          = computeTrotPhaseIndex( t, halfPeriod );


    ContactSchedule schedule;
    schedule.horizon = period;
    schedule.eventTimes.push_back( t );
    schedule.contacts.push_back( ( k % 2 == 0 ) ? TROT_FL_RR_CONTACTS : TROT_FR_RL_CONTACTS );


    const double tEnd = t + schedule.horizon;

    for ( long long index = k + 1; index * halfPeriod < tEnd; ++index )
    {
        schedule.eventTimes.push_back( index * halfPeriod );
        schedule.contacts.push_back( ( index % 2 == 0 ) ? TROT_FL_RR_CONTACTS : TROT_FR_RL_CONTACTS );
    }


    return schedule;
}
```

With $t = 1.0$ s and $T = 0.6$ s: $k = 3$, events $[1.0, 1.2, 1.5]$, masks $[6, 9, 6]$.

## Sources

- M. H. Raibert, *Legged Robots That Balance*, MIT Press, 1986.
- F. Farshidian et al., OCS2: An Open Source Library for Optimal Control of Switched Systems, https://github.com/leggedrobotics/ocs2

## Notes

- Every quantity is a function of $t$ alone, so the schedule is open loop: early or late touchdowns are not detected.
