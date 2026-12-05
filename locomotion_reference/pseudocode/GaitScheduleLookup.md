# GaitScheduleLookup

[`GaitScheduleLookup.hpp`](../include/locomotion_reference/GaitScheduleLookup.hpp)

![Locomotion Reference: Gait Scheduler](../../docs/diagrams/components/Locomotion_Reference/subcomponents/Gait_Scheduler/locomotion_reference_gait_scheduler.svg)

## 1. Test whether a leg is in stance

$$
s_i(c) = \left\lfloor \frac{c}{2^{3-i}} \right\rfloor \bmod 2
$$

- Inputs: $c$, contact mask (bit 3 FL, bit 2 FR, bit 1 RL, bit 0 RR, 1 = stance); $i$, leg index, 0 FL to 3 RR.
- Outputs: $s_i$, 1 when leg $i$ is in stance.

<!-- CODE src/GaitScheduleLookup.cpp isLegInStance -->

```cpp
bool isLegInStance( uint8_t contacts, int leg )
{


    // pseudo-code:
    // c_i = ( contacts >> ( 3 - i ) ) & 1                bit 3 is FL, so leg i sits at bit 3 - i


    return ( contacts >> ( 3 - leg ) ) & 1u;
}
```

The bit order matches `GaitSchedule.msg`, so FL + RR is $1001_2 = 9$ and FR + RL is $0110_2 = 6$.

## 2. Look up the contact mask at a time

$$
j^* = \max\big(\{\, j : t_j \le \tau \,\} \cup \{0\}\big)
$$

$$
c(\tau) = c_{j^*}
$$

- Inputs: $(t_j, c_j)$, the schedule's event times (s, ROS time) and masks; $\tau$ (s), the query time.
- Outputs: $c(\tau)$, the mask of the last interval that starts at or before $\tau$.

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

A time before `eventTimes[ 1 ]`, including one before the stamp, returns the first mask, so both consumers read the same contacts from the same message.

## 3. Find a leg's next touchdown

$$
t_{td,i}(\tau) = \min\{\, t_j : t_j > \tau,\ s_i(c_j) = 1 \,\}
$$

- Inputs: the schedule; $i$, leg index; $\tau$ (s).
- Outputs: $t_{td,i}$ (s, ROS time), or nothing when no later event puts leg $i$ in stance within the horizon.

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

The swing leg controller falls back to the current time when there is none, which makes the swing last one control period.

## 4. Compute the stance duration

$$
T_{st} = t_2 - t_1
$$

- Inputs: the schedule's event times $t_1, t_2$ (s) and its horizon $H$ (s).
- Outputs: $T_{st}$ (s), the length of one full phase; $H / 2$ when there are fewer than three events.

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

The first interval is cut by the stamp, so the first complete phase, from $t_1$ to $t_2$, is the one measured.

## Sources

- M. H. Raibert, *Legged Robots That Balance*, MIT Press, 1986.
- F. Farshidian et al., OCS2: An Open Source Library for Optimal Control of Switched Systems, https://github.com/leggedrobotics/ocs2
- [`GaitSchedule.msg`](../../interfaces/traversability_aware_legged_interfaces/msg/GaitSchedule.msg), the schedule contract.
- [gait_scheduler.md](../docs/gait_scheduler.md), the component document with the derivations and hand-checked examples.

## Notes

- `computeStanceDuration` assumes the trot, whose phases all last $T / 2$.
