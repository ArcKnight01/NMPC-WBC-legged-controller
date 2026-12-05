# Design

Checks that the configured gait is the trot and builds the trot's contact schedule over one period.

See [gait_scheduler.md](../../../docs/gait_scheduler.md) for the diagram, the contracts and the hand-worked verification.

## File Structure

```text
gait_scheduler/
├── design.md
└── TrotGait.hpp     (src/gait_scheduler/TrotGait.cpp)
```

## Topics

### Functions

- [`isTrotGait()`](#locomotion_referenceistrotgait): Determines whether a duty factor and phase offsets describe the trot.
- [`computeTrotPhaseIndex()`](#locomotion_referencecomputetrotphaseindex): Computes the index of the trot phase that contains a time.
- [`buildTrotSchedule()`](#locomotion_referencebuildtrotschedule): Builds the trot's contact schedule over one period from a time.

### Constants

- `TROT_PARAMETER_TOLERANCE` (`constexpr double`): $10^{-9}$, the tolerance on the duty factor and the phase offsets.
- `PHASE_BOUNDARY_EPSILON` (`constexpr double`): $10^{-9}$, added before rounding down so that a time on a boundary counts as the new phase.

## Functions

### locomotion_reference::isTrotGait

Determines whether a gait is the trot: duty factor 0.5 and phase offsets $[0, 0.5, 0.5, 0]$ (FL FR RL RR).

**Files:** [TrotGait.hpp](TrotGait.hpp), [TrotGait.cpp](../../../src/gait_scheduler/TrotGait.cpp)

**Declaration:**

```cpp
bool isTrotGait( double dutyFactor, const std::vector<double> & phaseOffsets );
```

#### Parameters

- `dutyFactor` (`double`): $\beta$, the fraction of the period each foot is on the ground.
- `phaseOffsets` (`const std::vector<double> &`): $\delta_i$, the phase offset of each leg, FL FR RL RR, as a fraction of the period.

#### Returns

- `bool`: True when $|\beta - 0.5| < 10^{-9}$, there are four offsets, and each is within $10^{-9}$ of the trot's.

#### Algorithmic Pseudocode

```text
trotOffsets = [ 0, 0.5, 0.5, 0 ]
isTrot = | dutyFactor - 0.5 | < tolerance and phaseOffsets has four entries
foreach leg while isTrot
    isTrot = | phaseOffsets[ leg ] - trotOffsets[ leg ] | < tolerance
return isTrot
```

### locomotion_reference::computeTrotPhaseIndex

Computes the index of the half period that contains a time: an even index is FL + RR, an odd one FR + RL.

**Files:** [TrotGait.hpp](TrotGait.hpp), [TrotGait.cpp](../../../src/gait_scheduler/TrotGait.cpp)

**Declaration:**

```cpp
long long computeTrotPhaseIndex( double t, double halfPeriod );
```

#### Parameters

- `t` (`double`): Time, s of ROS time.
- `halfPeriod` (`double`): $T_h = T / 2$, s.

#### Returns

- `long long`: $k$.

#### Mathematical Formulation

**Trot phase index**

$$
k(t) = \left\lfloor \frac{t}{T_h} + \epsilon \right\rfloor
$$

#### Mathematical Pseudocode

```text
return floor( t / halfPeriod + PHASE_BOUNDARY_EPSILON )
```

#### Assumptions and Limitations

- $\epsilon = 10^{-9}$ is absolute, so for $t / T_h$ of order $10^{7}$ or more the rounding error of the division can exceed it. At $T_h = 0.3$ s that is about a month of ROS time; wall-clock ROS time (about $1.8 \times 10^{9}$ s) gives $t / T_h \approx 6 \times 10^{9}$, where a boundary can still be classified as the end of the old phase. Simulation time starts at zero and is unaffected.

### locomotion_reference::buildTrotSchedule

Builds the trot's contact schedule over one period from $t$: the current phase, then every later phase boundary inside the window.

**Files:** [TrotGait.hpp](TrotGait.hpp), [TrotGait.cpp](../../../src/gait_scheduler/TrotGait.cpp)

**Declaration:**

```cpp
ContactSchedule buildTrotSchedule( double t, double period );
```

#### Parameters

- `t` (`double`): Start of the window, s of ROS time; the first event time.
- `period` (`double`): Gait period $T$, s; also the horizon.

#### Returns

- `ContactSchedule`: `horizon` $= T$; `eventTimes` $= [t, (k + 1) T_h, (k + 2) T_h, \dots]$ while below $t + T$; `contacts` alternating `TROT_FL_RR_CONTACTS` and `TROT_FR_RL_CONTACTS` by the parity of the index.

#### Mathematical Formulation

**Half period**

$$
T_h = \frac{T}{2}
$$

**Contact mask of a phase**

$$
c(n) =
\begin{cases}
1001_2 & n \text{ even} \\
0110_2 & n \text{ odd}
\end{cases}
$$

**First event**

$$
(t_0, c_0) = \big(t,\ c(k)\big)
$$

**Later events**

$$
(t_n, c_n) = \big(n\,T_h,\ c(n)\big)
$$

The later events run over $n = k + 1, k + 2, \dots$ while $n\,T_h < t + T$.

#### Mathematical Pseudocode

```text
T_h = T / 2
k   = computeTrotPhaseIndex( t, T_h )
eventTimes = [ t ],  contacts = [ c( k ) ]
t_end = t + T
for n = k + 1, k + 2, ... while n * T_h < t_end
    append n * T_h to eventTimes, c( n ) to contacts
return ( T, eventTimes, contacts )
```

#### Diagram

```mermaid
flowchart LR
    t[t] --> k[computeTrotPhaseIndex]
    T[T] --> k
    k --> first[first event: t, c of k]
    k --> loop[boundaries n T_h below t + T]
    first --> sch[ContactSchedule]
    loop --> sch
```

#### Postconditions

- `eventTimes` and `contacts` have the same length, at least 1. For $T > 0$ there are two or three events.

## Notes

- Compiled into the `gait_scheduler_core` static library; used by [`GaitScheduler`](../nodes/design.md#gaitscheduler).
