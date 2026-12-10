# GaitSchedule

[`GaitSchedule.hpp`](../include/locomotion_reference/gait_scheduler/GaitSchedule.hpp)

![Locomotion Reference: Gait Scheduler](../../docs/diagrams/components/Locomotion_Reference/subcomponents/Gait_Scheduler/locomotion_reference_gait_scheduler.svg)

The general gait schedule of 08.01: any gait with one duty factor $\beta$ and per-leg phase offsets $\delta_i$ (FL, FR, RL, RR). It replaces the trot-only schedule in the live node and reproduces it exactly for the trot preset (unit test `GaitSchedule.TrotEqualsTheTrotSchedule`). The time origin is $t_{\mathrm{start}} = 0$ (ROS time), as for the trot. $\epsilon = 10^{-9}$ (`GAIT_PHASE_EPSILON`) makes a time on a boundary belong to the new phase, as in the trot.

## 1. Test whether a gait can be built

<a id="isgaitvalid-pseudocode"></a>

[08.01 algorithmic pseudocode](../../../EECE555x_Project_Diagrams/equations_reference/08_locomotion_reference/01_gait_scheduler.md#algorithmic-pseudocode) · [`locomotion_reference::isGaitValid()`](../src/gait_scheduler/GaitSchedule.cpp#L21) · Exact.

$$
\text{valid} \iff T > 0 \;\wedge\; 0 < \beta \le 1 \;\wedge\; 0 \le \delta_i < 1 \;\forall i \in \{FL, FR, RL, RR\}
$$

- Inputs: $T$ (s); $\beta$; $\delta_i$, four offsets as fractions of the period.
- Outputs: true when the gait is valid. $\beta = 0$ (permanent swing) is refused, a conservative narrowing of the reference's $[0, 1]$: no foot could carry the body.

<!-- CODE src/gait_scheduler/GaitSchedule.cpp isGaitValid -->

```cpp
bool isGaitValid( double period, const GaitParameters & parameters )
{


    // pseudo-code:
    // valid = T > 0  and  0 < beta <= 1  and  four offsets, each 0 <= delta_i < 1


    bool isValid = period > 0.0 && parameters.dutyFactor > 0.0 && parameters.dutyFactor <= 1.0 &&
                   parameters.phaseOffsets.size() == static_cast<std::size_t>( NUM_LEGS );

    for ( std::size_t leg = 0; isValid && leg < parameters.phaseOffsets.size(); ++leg )
    {
        isValid = parameters.phaseOffsets[ leg ] >= 0.0 && parameters.phaseOffsets[ leg ] < 1.0;
    }


    return isValid;
}
```

## 2. Look up a named gait

<a id="getgaitpreset-pseudocode"></a>

[alg:locomotion-build-gait-schedule](../../../EECE555x_Project_Diagrams/equations_reference/08_locomotion_reference/01_gait_scheduler.md#alg:locomotion-build-gait-schedule) · [`locomotion_reference::getGaitPreset()`](../src/gait_scheduler/GaitSchedule.cpp#L44) · Exact.

| Gait | $\beta$ | $\boldsymbol\delta$ (FL FR RL RR) |
|---|---|---|
| stand | 1 | $(0, 0, 0, 0)$ |
| walk | 0.75 | $(\tfrac14, \tfrac34, 0, \tfrac12)$ |
| trot | 0.5 | $(0, \tfrac12, \tfrac12, 0)$ |
| pace | 0.5 | $(0, \tfrac12, 0, \tfrac12)$ |
| bound | 0.5 | $(0, 0, \tfrac12, \tfrac12)$ |

<!-- CODE src/gait_scheduler/GaitSchedule.cpp getGaitPreset -->

```cpp
GaitParameters getGaitPreset( const std::string & name )
{


    // pseudo-code:
    // stand: beta = 1,    delta = [ 0, 0, 0, 0 ]
    // walk:  beta = 0.75, delta = [ 0.25, 0.75, 0, 0.5 ]     lateral sequence RL, FL, RR, FR
    // trot:  beta = 0.5,  delta = [ 0, 0.5, 0.5, 0 ]
    // pace:  beta = 0.5,  delta = [ 0, 0.5, 0, 0.5 ]        left pair, then right pair
    // bound: beta = 0.5,  delta = [ 0, 0, 0.5, 0.5 ]        front pair, then rear pair


    if ( name == "stand" )
    {
        return GaitParameters{ 1.0, { 0.0, 0.0, 0.0, 0.0 } };
    }
    if ( name == "walk" )
    {
        return GaitParameters{ 0.75, { 0.25, 0.75, 0.0, 0.5 } };
    }
    if ( name == "trot" )
    {
        return GaitParameters{ 0.5, { 0.0, 0.5, 0.5, 0.0 } };
    }
    if ( name == "pace" )
    {
        return GaitParameters{ 0.5, { 0.0, 0.5, 0.0, 0.5 } };
    }
    if ( name == "bound" )
    {
        return GaitParameters{ 0.5, { 0.0, 0.0, 0.5, 0.5 } };
    }


    throw std::invalid_argument( "Unknown gait preset '" + name + "': use stand, walk, trot, pace or bound" );
}
```

## 3. Planned contact of one leg

<a id="computelegcontact-pseudocode"></a>

[08.01 leg phase, planned contact](../../../EECE555x_Project_Diagrams/equations_reference/08_locomotion_reference/01_gait_scheduler.md#equations) · [`locomotion_reference::computeLegContact()`](../src/gait_scheduler/GaitSchedule.cpp#L84) · Exact.

$$
\phi_i(t) = \operatorname{frac}\!\left(\frac{t}{T} - \delta_i\right), \qquad c_i(t) = \mathbb 1\big[\phi_i(t) < \beta\big], \qquad \operatorname{frac}(x) = x - \lfloor x + \epsilon \rfloor
$$

- Inputs: $t$ (s), $T$ (s), $\beta$, $\delta_i$.
- Outputs: $c_i$, true in stance.

<!-- CODE src/gait_scheduler/GaitSchedule.cpp computeLegContact -->

```cpp
bool computeLegContact( double t, double period, double dutyFactor, double phaseOffset )
{


    // pseudo-code:
    // x     = t / T - delta_i
    // phi_i = x - floor( x + epsilon )          frac, a boundary counting as the new phase
    // c_i   = phi_i < beta


    const double x        = t / period - phaseOffset;
    const double legPhase = x - std::floor( x + GAIT_PHASE_EPSILON );


    return legPhase < dutyFactor;
}
```

## 4. Contact mask

<a id="computecontactmask-pseudocode"></a>

[eq:locomotion-contact-mode](../../../EECE555x_Project_Diagrams/equations_reference/08_locomotion_reference/01_gait_scheduler.md#eq:locomotion-contact-mode) · [`locomotion_reference::computeContactMask()`](../src/gait_scheduler/GaitSchedule.cpp#L104) · Exact.

$$
\mathrm{mode}(t) = 8c_{FL} + 4c_{FR} + 2c_{RL} + c_{RR} = \sum_{i=0}^{3} c_i(t)\,2^{3-i}
$$

<!-- CODE src/gait_scheduler/GaitSchedule.cpp computeContactMask -->

```cpp
uint8_t computeContactMask( double t, double period, const GaitParameters & parameters )
{


    // pseudo-code:
    // mode = sum over legs i = 0 .. 3 ( FL FR RL RR ) of c_i( t ) 2^( 3 - i )


    uint8_t mask = 0;

    for ( int leg = 0; leg < NUM_LEGS; ++leg )
    {
        if ( computeLegContact( t, period, parameters.dutyFactor, parameters.phaseOffsets[ leg ] ) )
        {
            mask |= static_cast<uint8_t>( 1u << ( NUM_LEGS - 1 - leg ) );
        }
    }


    return mask;
}
```

## 5. Event phases of one period

<a id="computeeventphases-pseudocode"></a>

[08.01 touchdown and lift-off times](../../../EECE555x_Project_Diagrams/equations_reference/08_locomotion_reference/01_gait_scheduler.md#equations) · [`locomotion_reference::computeEventPhases()`](../src/gait_scheduler/GaitSchedule.cpp#L129) · Exact.

The touchdown $t_{\mathrm{td},i}^{(k)} = (k + \delta_i)T$ and lift-off $t_{\mathrm{lo},i}^{(k)} = t_{\mathrm{td},i}^{(k)} + \beta T$ fall, within every period, at the phases

$$
\mathcal P = \operatorname{sort}\Big(\bigcup_i \big\{\operatorname{frac}(\delta_i),\; \operatorname{frac}(\delta_i + \beta)\big\}\Big) \text{ merged within } \epsilon, \qquad \mathcal P = \varnothing \text{ when } \beta = 1
$$

Trot: $\mathcal P = \{0, \tfrac12\}$. Walk: $\{0, \tfrac14, \tfrac12, \tfrac34\}$. Stand: $\varnothing$. Here $\operatorname{frac}$ is clamped at 0 so a phase just below 1 becomes 0.

<!-- CODE src/gait_scheduler/GaitSchedule.cpp computeEventPhases -->

```cpp
std::vector<double> computeEventPhases( const GaitParameters & parameters )
{


    // pseudo-code:
    // if beta = 1: no event
    // phases = { frac( delta_i ), frac( delta_i + beta ) for every leg i }      touchdown, lift-off
    //          frac( x ) = max( 0, x - floor( x + epsilon ) )
    // sort phases; merge phases closer than epsilon


    std::vector<double> phases;

    if ( parameters.dutyFactor >= 1.0 )
    {
        return phases;
    }


    for ( const double phaseOffset : parameters.phaseOffsets )
    {
        for ( const double x : { phaseOffset, phaseOffset + parameters.dutyFactor } )
        {
            phases.push_back( std::max( 0.0, x - std::floor( x + GAIT_PHASE_EPSILON ) ) );
        }
    }


    std::sort( phases.begin(), phases.end() );
    phases.erase( std::unique( phases.begin(), phases.end(), []( double a, double b ) { return b - a < GAIT_PHASE_EPSILON; } ),
                  phases.end() );


    return phases;
}
```

## 6. Absolute index of the gait interval

<a id="computegaitphaseindex-pseudocode"></a>

[alg:locomotion-build-gait-schedule](../../../EECE555x_Project_Diagrams/equations_reference/08_locomotion_reference/01_gait_scheduler.md#alg:locomotion-build-gait-schedule) · [`locomotion_reference::computeGaitPhaseIndex()`](../src/gait_scheduler/GaitSchedule.cpp#L168) · Exact.

$$
n = \Big\lfloor \frac{t}{T} + \epsilon \Big\rfloor, \quad \phi = \frac{t}{T} - n, \quad j(t) = M n + \big|\{p \in \mathcal P : p \le \phi + \epsilon\}\big| - 1, \quad M = |\mathcal P|
$$

and $j(t) = n$ when $\mathcal P = \varnothing$. For the trot ($M = 2$) $j(t) = \lfloor t / (T/2) + \epsilon \rfloor$, the trot phase index; it is the `phase_ids` of the message.

<!-- CODE src/gait_scheduler/GaitSchedule.cpp computeGaitPhaseIndex -->

```cpp
long long computeGaitPhaseIndex( double t, double period, const std::vector<double> & eventPhases )
{


    // pseudo-code:
    // n     = floor( t / T + epsilon )                 the cycle
    // phi   = t / T - n                                the gait phase
    // if no event: return n
    // m     = number of event phases p with p <= phi + epsilon
    // index = M n + m - 1,                             M the number of event phases


    const long long cycle     = static_cast<long long>( std::floor( t / period + GAIT_PHASE_EPSILON ) );
    const double    gaitPhase = t / period - static_cast<double>( cycle );

    if ( eventPhases.empty() )
    {
        return cycle;
    }


    const long long eventsReached = std::count_if( eventPhases.begin(), eventPhases.end(),
                                                   [ gaitPhase ]( double phase ) { return phase <= gaitPhase + GAIT_PHASE_EPSILON; } );


    return static_cast<long long>( eventPhases.size() ) * cycle + eventsReached - 1;
}
```

## 7. Build the schedule

<a id="buildgaitschedule-pseudocode"></a>

[alg:locomotion-build-gait-schedule](../../../EECE555x_Project_Diagrams/equations_reference/08_locomotion_reference/01_gait_scheduler.md#alg:locomotion-build-gait-schedule) · [`locomotion_reference::buildGaitSchedule()`](../src/gait_scheduler/GaitSchedule.cpp#L199) · Exact.

$$
t_j = \Big(\Big\lfloor \frac{j}{M} \Big\rfloor + p_{\,j \bmod M}\Big) T, \qquad
\mathcal S(t) = \big(T,\; [\,t, t_{j(t)+1}, \dots\,],\; [\,\mathrm{mode}(t), \mathrm{mode}(t_{j(t)+1}), \dots\,]\big), \quad t_j < t + T
$$

- Inputs: $t$ (s), $T$ (s), $\beta$, $\boldsymbol\delta$.
- Outputs: horizon $T$, event times, contact masks; the stand gives one interval with mask 15.

<!-- CODE src/gait_scheduler/GaitSchedule.cpp buildGaitSchedule -->

```cpp
ContactSchedule buildGaitSchedule( double t, double period, const GaitParameters & parameters )
{


    // pseudo-code:
    // p       = computeEventPhases( beta, delta ),  M = | p |
    // k       = computeGaitPhaseIndex( t, T, p )
    // t_0     = t,  c_0 = computeContactMask( t )
    // t_end   = t + T
    // for j = k + 1, k + 2, ... while t_j < t_end:          ( none when M = 0, the stand )
    //     t_j = ( floor( j / M ) + p[ j mod M ] ) T
    //     add event time t_j with mask computeContactMask( t_j )


    const std::vector<double> eventPhases = computeEventPhases( parameters );
    const long long           k           = computeGaitPhaseIndex( t, period, eventPhases );


    ContactSchedule schedule;
    schedule.horizon = period;
    schedule.eventTimes.push_back( t );
    schedule.contacts.push_back( computeContactMask( t, period, parameters ) );

    if ( eventPhases.empty() )
    {
        return schedule;
    }


    const long long M    = static_cast<long long>( eventPhases.size() );
    const double    tEnd = t + schedule.horizon;

    for ( long long j = k + 1;; ++j )
    {
        const long long cycle      = static_cast<long long>( std::floor( static_cast<double>( j ) / static_cast<double>( M ) ) );
        const double    eventTime  = ( static_cast<double>( cycle ) + eventPhases[ j - M * cycle ] ) * period;

        if ( eventTime >= tEnd )
        {
            break;
        }

        schedule.eventTimes.push_back( eventTime );
        schedule.contacts.push_back( computeContactMask( eventTime, period, parameters ) );
    }


    return schedule;
}
```

Hand-worked walk example ($T = 1$ s, $t = 0.1$ s): leg phases FL 0.85, FR 0.35, RL 0.1, RR 0.6, so FL swings and the mask is 7; the events at 0.25, 0.5, 0.75 and 1.0 s in the window $[0.1, 1.1)$ give masks 14 (RR swing), 11 (FR swing), 13 (RL swing) and 7 (FL swing again). The swing order RL → FL → RR → FR is the lateral-sequence walk.

## Sources

- [08.01 gait scheduler](../../../EECE555x_Project_Diagrams/equations_reference/08_locomotion_reference/01_gait_scheduler.md), sections "Equations", "Algorithmic Pseudocode" and "Stand, walk and trot".
- [`GaitSchedule.msg`](../../interfaces/traversability_aware_legged_interfaces/msg/GaitSchedule.msg), the schedule contract.
- M. Hildebrand, "Symmetrical gaits of horses", *Science* 150, 1965 (the lateral-sequence walk).
