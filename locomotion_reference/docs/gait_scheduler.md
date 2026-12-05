# Gait Scheduler

Companion document for the `gait_scheduler` node and the contact schedule queries that every locomotion reference node shares. It follows the [companion documentation format](../../docs/coding-standards/companion-doc-format.md): purpose, diagram and contracts, equations, pseudocode, implementation, verification, rationale.

## 1. Purpose and Scope

The gait scheduler decides, for every instant, which feet are on the ground. It publishes that decision as a contact schedule over one gait period, so that the foothold planner knows how long a stance lasts and the swing leg controller knows which legs swing and when they land.

**Implemented:** the trot only (duty factor 0.5, diagonal pairs FL + RR and FR + RL alternating every half period, FL + RR first), a schedule computed from the current time alone, and the four queries the consumers use (`isLegInStance`, `computeContactsAt`, `computeNextTouchdownTime`, `computeStanceDuration`).

**Not implemented (proposed in the diagram):** per-leg phase offsets and duty factors other than the trot, the use of measured contacts, and separate stance and swing durations per leg. A configuration that asks for any of these is refused at start-up rather than silently ignored.

## 2. Diagram and Contracts

![Locomotion Reference: Gait Scheduler](../../docs/diagrams/components/Locomotion_Reference/subcomponents/Gait_Scheduler/locomotion_reference_gait_scheduler.svg)

The diagram's blocks, with their identifiers in the [data dictionary](../../docs/diagrams/components/DATA_DICTIONARY.md), map onto the implementation as follows:

- **Phase Clock** (`clk`), **Per-Leg Phase** (`leg`), **Contact State** (`cs`): collapsed into one quantity, the trot phase index $k$ ([`computeTrotPhaseIndex`](#41-locomotion_referencecomputetrotphaseindex)). With the trot's fixed offsets the per-leg phase is redundant: the parity of $k$ gives the contact mask.
- **Contact Transition Generation** (`ev`) and **Horizon Schedule Assembly** (`asm`): [`buildTrotSchedule`](#42-locomotion_referencebuildtrotschedule).
- **Stance & Swing Durations** (`dur`): computed by the consumer from the schedule ([`computeStanceDuration`](#46-locomotion_referencecomputestanceduration)); a trot's stance and swing are both $T/2$.
- **Measured Contacts** (`cm`): not used. The schedule is open loop.

Discrepancy: the diagram shows the per-leg phases $\phi_i$ and durations $T_{\mathrm{st},i}$, $T_{\mathrm{sw},i}$ as explicit outputs; the message carries only event times and contact masks.

**Inputs**

- Desired gait (`gait` in the [data dictionary](../../docs/diagrams/components/DATA_DICTIONARY.md#locomotion-reference-gait-scheduler)): parameters `gait.period` $T$ (s), `gait.duty_factor` $\beta$, `gait.phi` $\delta_i$ (FL FR RL RR, fraction of the period).
- Current time (`th`): $t$, the node clock (`now()`), in seconds of ROS time; simulation time when `use_sim_time` is set.

**Output**

- Planned contact schedule (`sch`): `traversability_aware_legged_interfaces/msg/GaitSchedule` on `~/gait_schedule` (`/gait_scheduler/gait_schedule`), reliable, depth 1, at `publish_period` (100 Hz).
  - `header.stamp`: $t$; `header.frame_id` is empty (a timing, not a geometry).
  - `horizon`: $T$, s.
  - `event_times[ j ]`: $t_j$, s of ROS time; $t_0 = t$.
  - `contacts[ j ]`: $c_j$, a 4-bit mask holding from $t_j$ until $t_{j+1}$ (the last until $t + T$); bit 3 FL, bit 2 FR, bit 1 RL, bit 0 RR, 1 = stance. The trot uses `TROT_FL_RR` $= 1001_2 = 9$ and `TROT_FR_RL` $= 0110_2 = 6$.

Inside the nodes the message is converted to the ROS-free [`ContactSchedule`](../include/locomotion_reference/Types.hpp) (`horizon`, `eventTimes`, `contacts`) by [`convertGaitScheduleMessageToContactSchedule`](../include/locomotion_reference/nodes/MessageConversions.hpp), and back by `convertContactScheduleToGaitScheduleMessage`.

## 3. Equations

The equations are listed in evaluation order. Time is in seconds of ROS time throughout.

**Half period**

$$
T_h = \frac{T}{2}
$$

**Trot phase index**

$$
k(t) = \left\lfloor \frac{t}{T_h} + \epsilon \right\rfloor
$$

$\epsilon = 10^{-9}$ (`PHASE_BOUNDARY_EPSILON`). Simulation time lands exactly on a boundary every $T_h$, and $t / T_h$ can then round to just below an integer; $\epsilon$ makes the boundary count as the start of the new phase.

**Contact mask of a phase**

$$
c(k) =
\begin{cases}
1001_2 & k \text{ even (FL + RR in stance)} \\
0110_2 & k \text{ odd (FR + RL in stance)}
\end{cases}
$$

**First event time**

$$
t_0 = t
$$

**First contact mask**

$$
c_0 = c\big(k(t)\big)
$$

The first event carries the phase that contains $t$, so $t_0$ generally lies inside a phase.

**Later event times**

$$
t_n = n\,T_h
$$

for $n = k + 1, k + 2, \dots$ while $n\,T_h < t + T$. Each boundary time comes from its index, not from adding $T_h$ repeatedly, so the boundaries do not drift.

**Later contact masks**

$$
c_n = c(n)
$$

**Stance bit of leg $i$**

$$
s_i(c) = \left\lfloor \frac{c}{2^{3-i}} \right\rfloor \bmod 2
$$

with $i = 0, 1, 2, 3$ for FL, FR, RL, RR.

**Active interval at a query time**

$$
j^*(\tau) = \max\big(\{\, j : t_j \le \tau \,\} \cup \{0\}\big)
$$

**Contact mask at a query time**

$$
c(\tau) = c_{j^*(\tau)}
$$

A query before $t_0$ returns $c_0$.

**Next touchdown of leg $i$**

$$
t_{\mathrm{td},i}(\tau) = \min\{\, t_j : t_j > \tau,\ s_i(c_j) = 1 \,\}
$$

It is undefined (`std::nullopt`) when no such event lies inside the horizon.

**Stance duration**

$$
T_{\mathrm{st}} =
\begin{cases}
t_2 - t_1 & \text{at least three events} \\
T / 2 & \text{otherwise}
\end{cases}
$$

In a trot every phase is one stance, so the time between two consecutive boundaries is a stance; $t_0$ is skipped because it lies inside a phase.

**Symbol-to-source correspondence**

- $T$: `period` (`gait.period`); $T_h$: `halfPeriod`; $\beta$: `dutyFactor`; $\delta_i$: `phi` / `phaseOffsets`.
- $t$: `tNow` in the node, `t` in the core; $k$: `k`; $n$: `index`.
- $t_j$, $c_j$: `schedule.eventTimes[ j ]`, `schedule.contacts[ j ]`; $t + T$: `tEnd`.
- $1001_2$, $0110_2$: `TROT_FL_RR_CONTACTS`, `TROT_FR_RL_CONTACTS` ([Constants.hpp](../include/locomotion_reference/Constants.hpp)), equal to `GaitSchedule::TROT_FL_RR` and `TROT_FR_RL`.
- $s_i$: `isLegInStance( contacts, leg )`; $\tau$: `t` in the queries; $T_{\mathrm{st}}$: the return value of `computeStanceDuration`.

## 4. Pseudocode and Implementation

Each function below shows its exact declaration, its mathematical pseudocode, and its implementation, which carries the same pseudocode in its body. Every body has the same layout: two blank lines, the `// pseudo-code:` block, two blank lines, the code.

### Mathematical Pseudocode

```text
T_h = T / 2
k   = floor( t / T_h + epsilon )

eventTimes = [ t ]
contacts   = [ FL_RR if k is even else FR_RL ]

t_end = t + T
for n = k + 1, k + 2, ... while n * T_h < t_end
    append n * T_h to eventTimes
    append FL_RR if n is even else FR_RL to contacts

s_i( c )  = ( c >> ( 3 - i ) ) & 1
c( tau )  = contacts[ largest j with eventTimes[ j ] <= tau, or 0 ]
t_td,i    = first eventTimes[ j ] > tau with s_i( contacts[ j ] ) = 1
T_st      = eventTimes[ 2 ] - eventTimes[ 1 ]   if there are at least three events
          = horizon / 2                         otherwise
```

### Algorithmic Pseudocode

The node, at start-up and then on every tick of `scheduleTimer`:

```text
// start-up (GaitScheduler::GaitScheduler)
read gait.period, gait.duty_factor, gait.phi, publish_period, gait_schedule_topic
if gait.period <= 0
    throw invalid_argument
if not isTrotGait( duty_factor, phi )      // only the trot is implemented
    throw invalid_argument
create gaitSchedulePublisher               // reliable, depth 1
create scheduleTimer on the node clock     // period publish_period

// every tick (GaitScheduler::scheduleTimerCallback)
t = now
if t == 0                                  // the simulation clock has not started
    return
schedule = buildTrotSchedule( t, T )
publish convertContactScheduleToGaitScheduleMessage( schedule, t )
```

### 4.1 locomotion_reference::computeTrotPhaseIndex

**Files:** [TrotGait.hpp](../include/locomotion_reference/gait_scheduler/TrotGait.hpp), [TrotGait.cpp](../src/gait_scheduler/TrotGait.cpp)

<!-- CODE src/gait_scheduler/TrotGait.cpp computeTrotPhaseIndex -->

```cpp
long long computeTrotPhaseIndex( double t, double halfPeriod )
{


    // pseudo-code:
    // k = floor( t / ( T / 2 ) + epsilon )


    return static_cast<long long>( std::floor( t / halfPeriod + PHASE_BOUNDARY_EPSILON ) );
}
```

### 4.2 locomotion_reference::buildTrotSchedule

Higher-level: calls `computeTrotPhaseIndex`, then fills the boundaries.

**Files:** [TrotGait.hpp](../include/locomotion_reference/gait_scheduler/TrotGait.hpp), [TrotGait.cpp](../src/gait_scheduler/TrotGait.cpp)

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

### 4.3 locomotion_reference::isTrotGait

The start-up check that refuses any gait but the trot.

**Files:** [TrotGait.hpp](../include/locomotion_reference/gait_scheduler/TrotGait.hpp), [TrotGait.cpp](../src/gait_scheduler/TrotGait.cpp)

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

### 4.4 locomotion_reference::isLegInStance

**Files:** [GaitScheduleLookup.hpp](../include/locomotion_reference/GaitScheduleLookup.hpp), [GaitScheduleLookup.cpp](../src/GaitScheduleLookup.cpp)

<!-- CODE src/GaitScheduleLookup.cpp isLegInStance -->

```cpp
bool isLegInStance( uint8_t contacts, int leg )
{


    // pseudo-code:
    // c_i = ( contacts >> ( 3 - i ) ) & 1                bit 3 is FL, so leg i sits at bit 3 - i


    return ( contacts >> ( 3 - leg ) ) & 1u;
}
```

### 4.5 locomotion_reference::computeContactsAt

**Files:** [GaitScheduleLookup.hpp](../include/locomotion_reference/GaitScheduleLookup.hpp), [GaitScheduleLookup.cpp](../src/GaitScheduleLookup.cpp)

<!-- CODE src/GaitScheduleLookup.cpp computeContactsAt -->

```cpp
uint8_t computeContactsAt( const ContactSchedule & schedule, double t )
{


    // pseudo-code:
    // k = largest index with eventTimes[ k ] <= t, or 0 when t is before eventTimes[ 1 ]
    // return contacts[ k ]


    std::size_t k = 0;
    while ( k + 1 < schedule.eventTimes.size() && k + 1 < schedule.contacts.size() && schedule.eventTimes[ k + 1 ] <= t )
    {
        ++k;
    }


    return schedule.contacts[ k ];
}
```

The caller guarantees at least one contact mask: both consumers check `contacts.empty()` before querying.

### 4.6 locomotion_reference::computeStanceDuration

**Files:** [GaitScheduleLookup.hpp](../include/locomotion_reference/GaitScheduleLookup.hpp), [GaitScheduleLookup.cpp](../src/GaitScheduleLookup.cpp)

<!-- CODE src/GaitScheduleLookup.cpp computeStanceDuration -->

```cpp
double computeStanceDuration( const ContactSchedule & schedule )
{


    // pseudo-code:
    // T_stance = eventTimes[ 2 ] - eventTimes[ 1 ]      when there are at least three events
    //          = horizon / 2                            otherwise


    if ( schedule.eventTimes.size() >= 3 )
    {
        return schedule.eventTimes[ 2 ] - schedule.eventTimes[ 1 ];
    }


    return schedule.horizon / 2.0;
}
```

### 4.7 locomotion_reference::computeNextTouchdownTime

**Files:** [GaitScheduleLookup.hpp](../include/locomotion_reference/GaitScheduleLookup.hpp), [GaitScheduleLookup.cpp](../src/GaitScheduleLookup.cpp)

<!-- CODE src/GaitScheduleLookup.cpp computeNextTouchdownTime -->

```cpp
std::optional<double> computeNextTouchdownTime( const ContactSchedule & schedule, int leg, double t )
{


    // pseudo-code:
    // return the first eventTimes[ k ] > t with leg i in stance in contacts[ k ], or nothing


    for ( std::size_t k = 0; k < schedule.eventTimes.size() && k < schedule.contacts.size(); ++k )
    {
        if ( schedule.eventTimes[ k ] > t && isLegInStance( schedule.contacts[ k ], leg ) )
        {
            return schedule.eventTimes[ k ];
        }
    }


    return std::nullopt;
}
```

### 4.8 locomotion_reference::GaitScheduler::scheduleTimerCallback

The ROS layer: read the clock, call the core, convert and publish.

**Files:** [GaitScheduler.hpp](../include/locomotion_reference/nodes/GaitScheduler.hpp), [GaitScheduler.cpp](../src/nodes/GaitScheduler.cpp)

<!-- CODE src/nodes/GaitScheduler.cpp GaitScheduler::scheduleTimerCallback -->

```cpp
void GaitScheduler::scheduleTimerCallback()
{


    // pseudo-code:
    // t        = now
    // schedule = buildTrotSchedule( t, T )             the current phase, then every phase boundary in ( t, t + T )
    // publish the schedule stamped t


    // Get the current time
    const rclcpp::Time stamp = now();
    const double       tNow  = stamp.seconds();

    // Wait for the clock to start
    if ( tNow == 0 )
    {
        return;
    }


    // Figure out which half-period (trot phase) we are in and every later phase boundary inside the window
    const ContactSchedule schedule = buildTrotSchedule( tNow, period );


    // Send it
    gaitSchedulePublisher->publish( convertContactScheduleToGaitScheduleMessage( schedule, stamp ) );
}
```

## 5. Verification

[TestGaitSchedule.cpp](../test/TestGaitSchedule.cpp) checks the implementation against a schedule worked out by hand: $t = 1.0$ s, $T = 0.6$ s.

- $T_h = 0.3$ s and $k = \lfloor 1.0 / 0.3 \rfloor = 3$, odd, so $c_0 = 0110_2$ (FR + RL).
- The window ends at $1.6$ s. The boundaries inside it are $n = 4$ at $1.2$ s with $c = 1001_2$ and $n = 5$ at $1.5$ s with $c = 0110_2$; $n = 6$ at $1.8$ s lies outside.
- Expected: `eventTimes = [ 1.0, 1.2, 1.5 ]`, `contacts = [ 6, 9, 6 ]`, `horizon = 0.6`; tolerance $10^{-12}$ s.
- Queries: $c(0.5) = c(1.1) = 6$, $c(1.2) = 9$ (a boundary takes the new mask), $c(1.55) = 6$; FL lands at $1.2$ s and FR at $1.5$ s when asked at $1.1$ s; after $1.3$ s FL's next touchdown lies beyond the horizon; $T_{\mathrm{st}} = 0.3$ s.
- The boundary case: $0.6 / 0.3$ evaluates to $1.9999999999999998$ in floating point, and $k$ must still be $2$.

The node was smoke-tested on an isolated ROS domain: the published message had `horizon: 0.6`, three event times $T_h$ apart after the stamp, and alternating masks 9, 6, 9. Neither of these checks is a closed-loop walking test.

## 6. Rationale and Limitations

- **A schedule from the time alone.** Every quantity is a function of $t$, so restarting the node, missing a tick or replaying a bag gives the same schedule. Both consumers derive their contacts from the same message through the same `computeContactsAt`, so they always agree on which legs swing.
- **Refusing other gaits.** `gait.duty_factor` and `gait.phi` are read so that a misconfigured gait is reported; the implementation would otherwise produce a trot regardless of their values.
- **Open loop.** Early or late touchdowns are not detected; a leg that lands early keeps its swing reference until the schedule switches. This is the main limitation on rough terrain, and the reason the diagram shows measured contacts as an input.
- **Horizon of one period.** The MPC in this repository uses its own OCS2 mode schedule; the horizon here only has to cover the next touchdown of every leg, which one period does.

## References

- M. H. Raibert, *Legged Robots That Balance*, MIT Press, 1986: the trot as alternating diagonal pairs.
- OCS2 legged robot example, `gait.info` and `reference.info` ([leggedrobotics/ocs2](https://github.com/leggedrobotics/ocs2)): the default period 0.6 s and the mode masks.
- [`GaitSchedule.msg`](../../interfaces/traversability_aware_legged_interfaces/msg/GaitSchedule.msg): the message contract.
- [Data dictionary: Locomotion Reference: Gait Scheduler](../../docs/diagrams/components/DATA_DICTIONARY.md#locomotion-reference-gait-scheduler).
