# ReferenceManager

[`ReferenceManager.hpp`](../include/terrain_aware_legged_mpc/ReferenceManager.hpp)

![MPC: References & Observation](../../docs/diagrams/components/MPC/subcomponents/References_and_Observation/mpc_references_and_observation.svg)

## 1. Encode the contact mode of one phase

$$
\mathrm{mode} = 8c_{FL} + 4c_{FR} + 2c_{RL} + c_{RR}
$$

- Inputs: $c_{FL}, c_{FR}, c_{RL}, c_{RR} \in \{0, 1\}$, planned contact flags (1 = stance), `contactFlags`.
- Outputs: $\mathrm{mode} \in [0, 15]$, the OCS2 contact mode.

```cpp
std::size_t computeContactModeFromFlags( const ContactFlags & contactFlags )
{


    // pseudo-code:
    // mode = 8*c_FL + 4*c_FR + 2*c_RL + c_RR
}
```

The leg order FL, FR, RL, RR is the bit order OCS2 uses for the legged-robot mode numbers.

## 2. Decode the contact flags of one mode

$$
c_{FL} = \lfloor \mathrm{mode}/8 \rfloor \bmod 2, \quad c_{FR} = \lfloor \mathrm{mode}/4 \rfloor \bmod 2, \quad c_{RL} = \lfloor \mathrm{mode}/2 \rfloor \bmod 2, \quad c_{RR} = \mathrm{mode} \bmod 2
$$

- Inputs: $\mathrm{mode} \in [0, 15]$, the OCS2 contact mode.
- Outputs: $c_{FL}, c_{FR}, c_{RL}, c_{RR} \in \{0, 1\}$, the contact flags.

```cpp
ContactFlags computeContactFlagsFromMode( std::size_t mode )
{


    // pseudo-code:
    // c_FL = ( mode >> 3 ) & 1
    // c_FR = ( mode >> 2 ) & 1
    // c_RL = ( mode >> 1 ) & 1
    // c_RR =   mode        & 1
}
```

The inverse of block 1; used to read the planned flags back out of the mode schedule at each horizon sample.

## 2a. Keep the recent contact history

$$
\mathcal S = \big(\{s \in \mathcal S_{prev} : t_w - T_{hist} < s < t_w - \varepsilon_s\} \cup \{t_w\}^{*} \cup \mathcal S_{latest}\big)
$$

- Inputs: $\mathcal S_{prev}$, the stored planned schedule; $\mathcal S_{latest}$, the schedule just received, window start $t_w$; $T_{hist}$ (s), history kept (the MPC horizon).
- $\varepsilon_s$ (s), `SWITCH_TIME_TOLERANCE` = 1e-6: a previous switch within $\varepsilon_s$ of $t_w$ is the boundary the latest window re-plans from, so the latest first phase replaces its phase (REVIEW 2026-12-15, CTL-BUG-MPC-0099: keeping it gave a phase of 2.8e-14 s, 136.79999999999998 to 136.8, and the OCS2 solve corrupted the heap).
- Outputs: $\mathcal S$, the merged schedule, `PlannedContactSchedule`. $\{t_w\}^{*}$ is included only when the latest first phase differs from the last kept phase.

```cpp
PlannedContactSchedule updatePlannedContactSchedule( const PlannedContactSchedule & previous,
                                                     const PlannedContactSchedule & latest,
                                                     double                         historyDuration )
{


    // pseudo-code:
    // t_w      = latest.windowStartTime
    // history  = previous switch times s with t_w - T_hist < s < t_w - eps_s, with the phase that follows each
    // phase_0  = previous phase in force before the first kept switch (or latest phase 0 if none is kept)
    //
    // merged.switchTimes       = [ history, t_w if latest phase 0 differs from the last history phase, latest.switchTimes ]
    // merged.phaseContactFlags = [ phase_0, phases after history, ( latest phase 0 ), latest phases 1.. ]
    // merged.windowStartTime   = max( previous.windowStartTime, t_w - T_hist )   when history is kept, or when none is
    //                            kept but the previous first phase continues into the latest one; otherwise t_w
}
```

Each gait schedule message starts at its stamp, in the middle of a phase. OCS2's swing planner needs the lift-off time of every swing in the schedule, and the swing in progress lifted off before the stamp; the history keeps that lift-off from an earlier message (`ocs2::legged_robot::GaitSchedule` likewise keeps one horizon of history). Called by `MpcNode::gaitScheduleCallback`; the planned schedule's `windowStartTime` is `event_times[ 0 ]` of the message (MessageConversions block 7).

## 3. Build the planned mode schedule

<a id="buildocs2modeschedule-pseudocode"></a>

[contract:mpc-mode-schedule](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/01_references_and_observation.md#contract:mpc-mode-schedule) · [`mpc_ref` / `csa`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-buildocs2modeschedule) · [`terrain_aware_legged_mpc::buildOcs2ModeSchedule()`](../src/ReferenceManager.cpp#L202) · Exact · custom reference.


$$
\mathcal M = \big(\{t_1, \dots, t_n\},\ \{\mathrm{mode}_0, \dots, \mathrm{mode}_n\}\big), \qquad \mathrm{mode}_i = 8c_{FL,i} + 4c_{FR,i} + 2c_{RL,i} + c_{RR,i}
$$

- Inputs: $t_w$ (s), window start (`windowStartTime`); $t_w < t_1 < \dots < t_n$ (s), planned switch times; $\mathbf c_0, \dots, \mathbf c_n$, contact flags of each phase, from the gait scheduler (merged by block 2a).
- Outputs: $\mathcal M$, `ocs2::ModeSchedule`, switch times $\{t_w, t_1, \dots, t_n\}$ and modes $\{15, \mathrm{mode}_0, \dots, \mathrm{mode}_n\}$.

```cpp
ocs2::ModeSchedule buildOcs2ModeSchedule( const PlannedContactSchedule & plannedContactSchedule )
{


    // pseudo-code:
    // for each phase i:
    //     modes[ i ] = computeContactModeFromFlags( phaseContactFlags[ i ] )
    //
    // before windowStartTime: one stance phase ( mode 15 ), so every swing in the schedule has a lift-off time
    // modes       = [ 15, modes ]
    // switchTimes = [ windowStartTime, switchTimes ]
    //
    // past the last switch, ocs2::legged_robot::SwitchedModelReferenceManager tiles its default gait template
    // (reference.info) when it reads the schedule, so the schedule need not cover the whole horizon
    //
    // modeSchedule = ocs2::ModeSchedule( switchTimes, modes )
}
```

Contact schedule option A. Phase $i$ lies between $t_i$ and $t_{i+1}$; this is the planned schedule, never the measured contact mode. The stance phase lies before the window, so it does not change the mode at or after the start of the horizon; only the first swing after start-up gets $t_w$ as its lift-off time (OCS2's `GaitSchedule` likewise makes the phase before its history stance).

## 4. Build the mode schedule from an OCS2 gait template

$$
\mathcal M = \big\{(mT + \tau_j,\ \mathrm{mode}_j)\ :\ mT + \tau_j \in (t_0, t_f)\big\}
$$

$$
m \ge \lfloor t_0 / T \rfloor
$$

- Inputs: $\mathcal G$, the gait template from MessageConversions block 10, switching times $\tau_0 = 0, \dots, \tau_m = T$ (s) and modes; $t_0$, start of the horizon (s); $t_f$, end of the horizon (s).
- Outputs: $\mathcal M$, `ocs2::ModeSchedule` covering $[t_0, t_f]$, starting with the mode in force at $t_0$.

```cpp
ocs2::ModeSchedule buildModeScheduleFromOcs2GaitTemplate( const ocs2::legged_robot::ModeSequenceTemplate & modeSequenceTemplate,
                                                  double                                         initTime,
                                                  double                                         finalTime )
{


    // pseudo-code:
    // T = template.switchingTimes.back()                          (gait period; switchingTimes[ 0 ] = 0)
    // n = floor( t_0 / T )                                         (the cycle that contains t_0)
    //
    // for each cycle m = n, n + 1, ... while m*T < t_f:
    //     for each template phase j:
    //         phase starts at m*T + template.switchingTimes[ j ] with mode template.modeSequence[ j ]
    //
    // keep the mode in force at t_0 first, then every phase start in ( t_0, t_f ) as a switch time
    // modeSchedule = ocs2::ModeSchedule( switchTimes, modes )
}
```

Contact schedule option B. Tiling from $t = 0$, not from the time the template arrives as `ocs2::legged_robot::GaitSchedule::insertModeSequenceTemplate` does, keeps the phase identical to the gait scheduler's $\lfloor t / (T/2) \rfloor$, so the foothold planner and swing controller agree with the MPC.

## 4a. Keep where each foot last stood

<a id="updatefootsupportpositions-pseudocode"></a>

[contract:mpc-support-memory](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/01_references_and_observation.md#contract:mpc-support-memory) · [`mpc_terr` / `sup`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-updatefootsupportpositions) · [`terrain_aware_legged_mpc::updateFootSupportPositions()`](../src/ReferenceManager.cpp#L288) · Exact · terrain reference.


$$
\mathbf p^{\mathrm{sup}}_i = \begin{cases} FK_i(\mathbf q), & c_i = 1 \\ \mathbf p^{\mathrm{sup}}_{i,\mathrm{prev}}, & c_i = 0 \end{cases}
$$

- Inputs: $\mathbf p^{\mathrm{sup}}_{i,\mathrm{prev}}$ (m, W), the support positions of the previous tick; $FK_i(\mathbf q)$ (m, W), the foot positions of the measured configuration (`PredictionModel.md` block 2); $c_i$, the planned contact flags now.
- Outputs: $\mathbf p^{\mathrm{sup}}_i$ (m, W), foot-frame heights, order FL, FR, RL, RR.

```cpp
std::array<Eigen::Vector3d, 4> updateFootSupportPositions( const std::array<Eigen::Vector3d, 4> & previousSupportPositions,
                                                           const std::array<Eigen::Vector3d, 4> & footPositions,
                                                           const ContactFlags &                   contactFlags )
{


    // pseudo-code:
    // for each foot i:
    //     p_sup,i = FK_i( q ),          c_i = 1 (planned stance now)
    //     p_sup,i = previous p_sup,i,   c_i = 0 (swing: keep where the foot last stood)
}
```

The flags are planned (no measured contacts yet), so a late touchdown stores an airborne position for one tick; `MpcNode` sets all four from FK on its first tick.

## 4b. Build the terrain support points (terrain sources T1 and T2)

<a id="buildterrainsupportpoints-pseudocode"></a>

[contract:mpc-support-selection](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/01_references_and_observation.md#contract:mpc-support-selection) · [`mpc_terr` / `spt`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-buildterrainsupportpoints) · [`terrain_aware_legged_mpc::buildTerrainSupportPoints()`](../src/ReferenceManager.cpp#L316) · Exact · terrain reference.


$$
\mathbf s_i = \begin{cases} \mathbf p^{\mathrm{fh}}_i, & c_i = 0 \text{ and foothold } i \text{ valid (T2)} \\ \mathbf p^{\mathrm{sup}}_i, & \text{otherwise} \end{cases}
$$

- Inputs: $\mathbf p^{\mathrm{sup}}_i$ (block 4a); the planned footholds $\mathbf p^{\mathrm{fh}}_i$ (m, W, `FootholdPlan`), empty for none; $c_i$.
- Outputs: $\mathbf s_i$ (m, W), foot-frame heights.

**T2, `TerrainSource::FootholdPlan`** (default, REVIEW):

```cpp
std::array<Eigen::Vector3d, 4> buildTerrainSupportPoints( const std::array<Eigen::Vector3d, 4> & supportPositions,
                                                          const std::vector<Foothold> &          footholds,
                                                          const ContactFlags &                   contactFlags )
{


    // pseudo-code:
    // for each foot i:
    //     s_i = foothold_i.position,   c_i = 0 and foothold_i is valid        (a swing foot: where it will land)
    //     s_i = p_sup,i,               otherwise                              (where the foot stands or last stood)
    //
    // option T1 (measured stance feet) uses s_i = p_sup,i for every foot and does not call this function
}
```

**T1, `TerrainSource::MeasuredStanceFeet`**:

```cpp
// pseudo-code:
// s_i = p_sup,i for every foot        (buildTerrainSupportPoints is not called)
```

**Flat ground, `TerrainSource::FlatGround`**: the plane is $(0, 0, 0)$ and blocks 4b and 4c are skipped. The source is set in the implementation-choices block of `MpcNode`'s constructor; T1 lags a step on stairs (the plane sees a new step only after a foot stands on it), T2 sees it as soon as the foothold is planned but depends on the planner's map.

## 4b'. Fill an unknown foothold from the stance-feet plane

When the elevation map has no data around a swing foot's nominal touchdown point (sensors cannot see there, for example beneath or behind the robot), the planner marks the foothold `is_valid = false`, `is_unknown = true` and sends the nominal $x, y$. The MPC then uses the measured ground: the plane through where the feet stand (T1, blocks 4a and 4c), whose foot positions are FK on the estimated state, so state estimation supplies the height. A foothold the planner rejected on known terrain ($\text{is\_valid} = 0$, $\text{is\_unknown} = 0$) is not filled: the MPC update is skipped as before, so the robot never steps where the planner said not to. Grandia et al. 2023 (Sec. III-A) instead fill empty map cells before segmentation; this block is the MPC-side fallback when the map still has no data. The swing apex is not changed for a filled foothold (open question for review).

### 4b'.1 Compute the fallback foothold position

<a id="computefallbackfootholdposition-pseudocode"></a>

No contract yet · no diagram trace · [`terrain_aware_legged_mpc::computeFallbackFootholdPosition()`](../src/ReferenceManager.cpp) · Proposed · terrain reference.


$$
\tilde{\mathbf p}^{\mathrm{fh}}_i = \big(x^{\mathrm{td}}_i,\; y^{\mathrm{td}}_i,\; h^{\mathrm{T1}}(x^{\mathrm{td}}_i, y^{\mathrm{td}}_i) + r_{\mathrm{foot}}\big), \qquad h^{\mathrm{T1}}(x, y) = a_1 + b_1 x + c_1 y
$$

- Inputs: $\Pi^{\mathrm{T1}} = (a_1, b_1, c_1)$, the stance-feet terrain plane (block 4c with $\mathbf s_i = \mathbf p^{\mathrm{sup}}_i$), the terrain surface; $(x^{\mathrm{td}}_i, y^{\mathrm{td}}_i)$ (m, W), the nominal touchdown point the planner sent; $r_{\mathrm{foot}}$ (m).
- Outputs: $\tilde{\mathbf p}^{\mathrm{fh}}_i$ (m, W), a foot-frame height (the foot frame is the centre of the foot sphere, $r_{\mathrm{foot}}$ above the surface).

```cpp
Eigen::Vector3d computeFallbackFootholdPosition( const TerrainPlane &    terrainPlane,
                                                 const Eigen::Vector2d & touchdownPosition,
                                                 double                  footRadius )
{


    // pseudo-code:
    // p_fh = ( x_td, y_td, h( x_td, y_td ) + r_foot )        h from computeTerrainHeightAtPosition (block 4d) on the T1 plane
}
```

### 4b'.2 Fill the unknown footholds

<a id="fillunknownfootholds-pseudocode"></a>

No contract yet · no diagram trace · [`terrain_aware_legged_mpc::fillUnknownFootholds()`](../src/ReferenceManager.cpp) · Proposed · terrain reference.


$$
\Pi^{\mathrm{T1}} = \mathrm{fit}\big(\mathbf p^{\mathrm{sup}}_{1..4}\big), \qquad
\mathbf f_i \leftarrow \begin{cases} \big(\tilde{\mathbf p}^{\mathrm{fh}}_i(\Pi^{\mathrm{T1}}, x_i, y_i),\ \mathbf e_z,\ \text{valid},\ \text{fallback}\big), & \text{foothold } i \text{ unknown} \\ \mathbf f_i, & \text{otherwise} \end{cases}
$$

- Inputs: the footholds $\mathbf f_i$ (order FL, FR, RL, RR, W), with $x_i, y_i$ the nominal touchdown point of an unknown one; $\mathbf p^{\mathrm{sup}}_i$ (m, W, block 4a); $r_{\mathrm{foot}}$ (m).
- Outputs: the footholds with every unknown one filled: position from block 4b'.1, normal $\mathbf e_z$ (the plane's tilt is not used for the normal, as the planner's own fallback), `isValid = true`, `isFallback = true`.

```cpp
std::vector<Foothold> fillUnknownFootholds( const std::vector<Foothold> &          footholds,
                                            const std::array<Eigen::Vector3d, 4> & supportPositions,
                                            double                                 footRadius )
{


    // pseudo-code:
    // plane_T1 = computeTerrainPlaneFromFootPositions( supportPositions, footRadius )         (block 4c, T1)
    // for each foothold i:
    //     foothold_i.position   = computeFallbackFootholdPosition( plane_T1, foothold_i.position.xy, footRadius ),
    //     foothold_i.normal     = +z,
    //     foothold_i.isValid    = true,
    //     foothold_i.isFallback = true,                                                         foothold_i.isUnknown
    //     keep foothold_i,                                                                      otherwise
}
```

- Called by `MpcNode` after the foothold plan is accepted. In the acceptance loop, a touchdown with `is_valid = 0` skips the update only when `is_unknown = 0` (rejected); an unknown one goes on to the touchdown checks and is filled here. A planned-stance leg without a touchdown stays invalid and is not filled. Block 4b then uses the filled footholds as usual.
- With every swing foothold unknown this is T1, the stance-feet plane, so the robot walks as in the no-height-map tests, blind for that step.
- Open question for review: raise the swing apex for a fallback foothold, since the ground there is a guess (Grandia's minimum-height fill points the conservative way)?

## 4c. Fit the terrain plane to the support points

<a id="computeterrainplanefromfootpositions-pseudocode"></a>

[contract:mpc-support-fit](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/01_references_and_observation.md#contract:mpc-support-fit) · [`mpc_terr` / `fit`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-computeterrainplanefromfootpositions) · [`terrain_aware_legged_mpc::computeTerrainPlaneFromFootPositions()`](../src/ReferenceManager.cpp#L488) · Exact · terrain reference.


$$
z_i = s_{i,z} - r_{\mathrm{foot}}, \qquad \min_{a, b, c} \sum_{i=1}^{4} \big(a + b\,s_{i,x} + c\,s_{i,y} - z_i\big)^2
$$

- Inputs: $\mathbf s_i$ (m, W), foot-frame heights; $r_{\mathrm{foot}}$ (m), the foot-sphere radius (0.02 on the Go2, parameter `foot_radius`).
- Outputs: the terrain plane $z = a + b x + c y$ in W (the terrain surface, not the foot frames).

```cpp
TerrainPlane computeTerrainPlaneFromFootPositions( const std::array<Eigen::Vector3d, 4> & supportPoints,
                                                   double                                 footRadius )
{


    // pseudo-code:
    // z_i = s_i,z - r_foot                    (foot frame to terrain surface: the foot frame is the centre of the foot sphere)
    //
    // [ 1  s_1,x  s_1,y ]   [ a ]   [ z_1 ]
    // [ ...           ] * [ b ] = [ ... ]      solved in the least-squares sense (4 points, 3 unknowns)
    // [ 1  s_4,x  s_4,y ]   [ c ]   [ z_4 ]
}
```

Solved with a column-pivoting QR; four points and three unknowns, so a twisted support polygon (one foot on a step) is averaged, not fitted exactly.

## 4d. Evaluate the terrain height

<a id="computeterrainheightatposition-pseudocode"></a>

[contract:mpc-support-height](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/01_references_and_observation.md#contract:mpc-support-height) · [`mpc_terr` / `hgt`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-computeterrainheightatposition) · [`terrain_aware_legged_mpc::computeTerrainHeightAtPosition()`](../src/ReferenceManager.cpp#L517) · Exact · terrain reference.


$$
h(x, y) = a + b\,x + c\,y
$$

- Inputs: the terrain plane; $(x, y)$ (m, W).
- Outputs: $h$ (m, W).

```cpp
double computeTerrainHeightAtPosition( const TerrainPlane & terrainPlane, const Eigen::Vector2d & position )
{


    // pseudo-code:
    // h( x, y ) = a + b*x + c*y
}
```

The $h_{\mathrm{support}}$ of block 9, evaluated under the desired base position of each sample.

## 4e. Align the base attitude with the terrain

<a id="computeterrainalignedpitchroll-pseudocode"></a>

[contract:mpc-support-attitude](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/01_references_and_observation.md#contract:mpc-support-attitude) · [`mpc_terr` / `att`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-computeterrainalignedpitchroll) · [`terrain_aware_legged_mpc::computeTerrainAlignedPitchRoll()`](../src/ReferenceManager.cpp#L583) · Exact · terrain reference.


$$
s_x = b\cos\psi + c\sin\psi, \qquad s_y = -b\sin\psi + c\cos\psi, \qquad N = \sqrt{1 + s_x^2 + s_y^2}, \qquad \theta = \arctan(-s_x), \qquad \phi = \arcsin(s_y / N)
$$

- Inputs: the terrain plane; $\psi$ (rad), the desired yaw.
- Outputs: $(\theta, \phi)$ (rad), the pitch and roll whose base z axis is the plane normal.

```cpp
Eigen::Vector2d computeTerrainAlignedPitchRoll( const TerrainPlane & terrainPlane, double yaw )
{


    // pseudo-code:
    // s_x = b*cos( yaw ) + c*sin( yaw )            (slope along the heading)
    // s_y = -b*sin( yaw ) + c*cos( yaw )           (slope to the left)
    // N   = sqrt( 1 + s_x^2 + s_y^2 )
    //
    // pitch = atan( -s_x )                         (nose up on an uphill slope)
    // roll  = asin( s_y / N )                      (left side up when the ground rises to the left)
    //
    // then the z column of R_z( yaw ) R_y( pitch ) R_x( roll ) is the plane normal ( -b, -c, 1 ) / N
}
```

With these angles the z column of $\mathbf R_z(\psi)\mathbf R_y(\theta)\mathbf R_x(\phi)$ equals the normal of block 4f (`TestReferenceManager`).

## 4e2. Compute the weighted terrain attitude

<a id="computeweightedterrainattitude-pseudocode"></a>

[eq:mpc-terrain-attitude-weighting](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/01_references_and_observation.md#eq:mpc-terrain-attitude-weighting) · [`terrain_aware_legged_mpc::computeWeightedTerrainAttitude()`](../src/ReferenceManager.cpp#L612) · Exact · terrain reference.


$$
\theta_{\mathrm{ref}} = \alpha_\theta\,\theta, \qquad \phi_{\mathrm{ref}} = \alpha_\phi\,\phi, \qquad \alpha_\theta,\alpha_\phi \in [0, 1]
$$

- Inputs: $(\theta, \phi)$ (rad), the terrain-aligned pitch and roll; $\alpha_\theta$, $\alpha_\phi$, the alignment weights (`terrain_attitude.pitch_weight`, `terrain_attitude.roll_weight`).
- Outputs: $(\theta_{\mathrm{ref}}, \phi_{\mathrm{ref}})$ (rad), the reference pitch and roll.

```cpp
Eigen::Vector2d computeWeightedTerrainAttitude( const Eigen::Vector2d & pitchRoll, double pitchAlignmentWeight, double rollAlignmentWeight )
{


    // pseudo-code:
    // pitch_ref = alpha_theta * pitch               (1: pitch with the terrain, 0: level)
    // roll_ref  = alpha_phi * roll                  (1: roll with the terrain, 0: level)
}
```

## 4f. Compute the terrain normal

<a id="computeterrainnormal-pseudocode"></a>

[contract:mpc-support-normal](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/01_references_and_observation.md#contract:mpc-support-normal) · [`mpc_terr` / `nrm`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-computeterrainnormal) · [`terrain_aware_legged_mpc::computeTerrainNormal()`](../src/ReferenceManager.cpp#L611) · Exact · terrain reference.


$$
\mathbf n = \frac{(-b,\ -c,\ 1)}{\sqrt{1 + b^2 + c^2}}
$$

- Inputs: the terrain plane.
- Outputs: $\mathbf n$, the unit normal (W).

```cpp
Eigen::Vector3d computeTerrainNormal( const TerrainPlane & terrainPlane )
{


    // pseudo-code:
    // n = ( -b, -c, 1 ) / sqrt( 1 + b^2 + c^2 )
}
```

Read by `getContactNormal` (block 19d2) as $\mathbf n_{\mathrm{plane}}$, the contact normal of every foot on its current stance and of every foot without a usable planned foothold; OCS2's cone keeps z.

## 4f2. Compute a foot's first planned touchdown time

<a id="computefirsttouchdowntime-pseudocode"></a>

[eq:mpc-first-touchdown-time](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/02_optimal_control_problem.md#eq:mpc-first-touchdown-time) · [`terrain_aware_legged_mpc::computeFirstTouchdownTime()`](../src/ReferenceManager.cpp#L625) · Exact · friction-cone contact normal.

$$
t_{\mathrm{td},i}=\min\{\,t_k : t_k>t_0,\ c_i(m_k)=0,\ c_i(m_{k+1})=1\,\}
$$

- Inputs: the mode schedule ($t_k$, $m_k$; mode $m_k$ holds on $[t_{k-1},t_k)$), foot $i$, $t_0$ (s).
- Outputs: $t_{\mathrm{td},i}$ (s), or none.

```cpp
std::optional<double> computeFirstTouchdownTime( const ocs2::ModeSchedule & modeSchedule, size_t leg, double initTime )
{


    // pseudo-code:
    // t_td = min{ t_k : t_k > t_0,  c_i( m_k ) = 0,  c_i( m_{k+1} ) = 1 }      (mode m_k holds on [ t_{k-1}, t_k ))
    // none when no event is a touchdown of foot i after t_0
}
```

The same touchdown that block 19a gives the planned foothold height, so the normal and the height switch together.

## 4f3. Decide whether a foothold normal is usable

<a id="isfootholdnormalusable-pseudocode"></a>

[eq:mpc-foothold-normal-usable](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/02_optimal_control_problem.md#eq:mpc-foothold-normal-usable) · [`terrain_aware_legged_mpc::isFootholdNormalUsable()`](../src/ReferenceManager.cpp#L652) · Exact · friction-cone contact normal.

$$
a_i = v_i\,(1-u_i)\,(1-b_i)\,\big[\,\mathbf e_z^\top\mathbf n_i^{\mathrm{fh}}>0\,\big]
$$

- Inputs: the planned foothold (valid, unknown and fallback flags, normal $\mathbf n_i^{\mathrm{fh}}$, W).
- Outputs: $a_i$.

```cpp
bool isFootholdNormalUsable( const Foothold & foothold )
{


    // pseudo-code:
    // a_i = valid and not unknown and not fallback and e_z^T n_fh > 0
}
```

## 4f4. Select a foot's contact normal

<a id="selectcontactnormal-pseudocode"></a>

[eq:mpc-contact-normal](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/02_optimal_control_problem.md#eq:mpc-contact-normal) · [`terrain_aware_legged_mpc::selectContactNormal()`](../src/ReferenceManager.cpp#L666) · Exact · friction-cone contact normal.

$$
\mathbf n_i(t)=\begin{cases}\mathbf n_i^{\mathrm{fh}} & a_i=1,\ t_{\mathrm{td},i}\neq\varnothing,\ t\ge t_{\mathrm{td},i}\\ \mathbf n_{\mathrm{plane}} & \text{otherwise}\end{cases}
$$

- Inputs: $\mathbf n_i^{\mathrm{fh}}$, $a_i$, $t_{\mathrm{td},i}$ or none, $\mathbf n_{\mathrm{plane}}$ (W), $t$ (s).
- Outputs: $\mathbf n_i(t)$ (W).

```cpp
Eigen::Vector3d selectContactNormal( const Eigen::Vector3d & footholdNormal, bool isUsable, const std::optional<double> & touchdownTime,
                                     const Eigen::Vector3d & planeNormal, double time )
{


    // pseudo-code:
    // n_i( t ) = n_fh      if a_i and t_td,i exists and t >= t_td,i
    //          = n_plane   otherwise
}
```

## 4g. Correct the foothold heights for the estimator-map height bias (T2)

<a id="footholdheightbias-pseudocode"></a>

Reference: missing in the index (sim finding: trot-rate base bounce with `terrain_source: foothold_plan`) · [`terrain_aware_legged_mpc::updateTouchdownHeightRecord()`, `computeFootholdHeightResidual()`, `updateFootholdHeightBias()`, `applyFootholdHeightBias()`](../src/ReferenceManager.cpp#L342) · caller `MpcNode::mpcUpdate` under `foothold_height_bias_correction: true` (default).

The state estimator has no absolute height reference, so its z drifts against the elevation map (5 to 7 cm in sim, growing). Block 4b mixes estimator stance heights $\mathbf p^{\mathrm{sup}}_i$ with map foothold heights $\mathbf p^{\mathrm{fh}}_i$, so the plane and the swing touchdown heights (block 19a) flip between the two references every time the diagonal pairs swap. The bias $b$ moves every valid foothold into the estimator's reference:

$$
r = \frac{1}{|S|} \sum_{i \in S} \left( p^{\mathrm{sup}}_{i,z} - z^{\mathrm{td}}_i \right), \qquad
b \leftarrow \operatorname{clamp}\!\left( b + \left( 1 - e^{-\Delta t / \tau} \right) ( r - b ),\ -b_{\max},\ b_{\max} \right), \qquad
p^{\mathrm{fh}}_{i,z} \leftarrow p^{\mathrm{fh}}_{i,z} + b
$$

- $S$: the stance legs standing on a planned touchdown whose raw map height $z^{\mathrm{td}}_i$ (foot-frame: elevation + foot height offset) was recorded while the touchdown was ahead. No such leg this tick: $b$ is kept.
- $\Delta t$: observation time since the previous tick; $\tau$ = `foothold_height_bias_time_constant` (0.5 s), $b_{\max}$ = `foothold_height_bias_limit` (0.15 m). $b$ starts at 0 and is reset, with the record, on a new gait session.
- The bias is added to a copy: the record keeps raw map heights, so $r$ is always measured against the map.

```cpp
// pseudo-code:
// record:  for each leg i:
//              c_i = 0:                                      landed_i = none
//              c_i = 1 and pending_i and pending_i.t <= t:   landed_i = pending_i, pending_i = none
//              foothold_i valid with a touchdown time t_td > t:   pending_i = ( t_td, foothold_i.position.z )   (raw map z)
//              foothold_i given, not usable, c_i = 0, pending_i.t > t:   pending_i = none
// r        = mean over legs with c_i = 1 and landed_i of ( p_sup,i,z - landed_i.height ),  none if no such leg
// b        = clamp( b + ( 1 - exp( -dt / tau ) ) * ( r - b ), -b_max, b_max ),   b unchanged without r or dt
// footholds' = footholds with position.z + b on every valid foothold     (to blocks 4b, 18 and 19b)
```

Used only with `foothold_height_source: map`.

## 4h. Take the foothold heights from the stance-feet plane (T2, `foothold_height_source: stance_feet`)

<a id="footholdheightsource-pseudocode"></a>

Reference: missing in the index (sim finding: live elevation map with holes under the hind legs, bias saturated, T2 plane jumped) · [`terrain_aware_legged_mpc::projectFootholdsOntoTerrainPlane()`](../src/ReferenceManager.cpp) · caller `MpcNode::mpcUpdate` under `foothold_height_source: stance_feet` (default `map`).

The plan gives only where to step. The plane is T1 (block 4b, $\mathbf s_i = \mathbf p^{\mathrm{sup}}_i$), and every valid foothold is put on it at its planar position, as a foot-centre height:

$$
p^{\mathrm{fh}}_{i,z} \leftarrow h\!\left( p^{\mathrm{fh}}_{i,x}, p^{\mathrm{fh}}_{i,y} \right) + r_{\mathrm{foot}} \qquad (h \text{ from block 4d})
$$

- Unchanged: foothold acceptance and the per-leg fallback, touchdown times, xy (XY touchdown target, `touchdown_xy_tracking`) and the plan's normals.
- No height bias (block 4g) in this mode.

```cpp
std::vector<Foothold> projectFootholdsOntoTerrainPlane( const std::vector<Foothold> & footholds, const TerrainPlane & terrainPlane, double footRadius )
{


    // pseudo-code:
    // foothold'_i = foothold_i,  foothold'_i.position.z = h( foothold_i.position.xy ) + r_foot   if foothold_i is valid
    // ( normal and touchdown time unchanged )
}
```

## 5. Sample the horizon

$$
t_k = t_0 + k\,\Delta t, \qquad k = 0, \dots, N
$$

- Inputs: $t_0$ (s), stamp of the base estimate; $\Delta t$ (s), time step; $k$, sample index.
- Outputs: $t_k$ (s), the time of sample $k$.

```cpp
double sampleReferenceHorizonTime( double initialTime, double timeStep, int k )
{


    // pseudo-code:
    // t[ k ] = t_0 + k*dt
}
```

$N + 1$ samples cover the horizon $T_h = N\,\Delta t$.

## 6. Rotate the commanded velocity into the world frame W

$$
\mathbf v_{\mathrm{ref}} = \mathbf R_z(\psi^{\mathrm{ref}})\,\mathbf v_{\mathrm{cmd}}, \qquad \mathbf R_z(\psi) = \begin{bmatrix}\cos\psi & -\sin\psi\\ \sin\psi & \cos\psi\end{bmatrix}
$$

- Inputs: $\psi^{\mathrm{ref}}$ (rad), desired yaw at this sample; $\mathbf v_{\mathrm{cmd}} \in \mathbb R^2$ (m/s), commanded planar velocity in the heading frame.
- Outputs: $\mathbf v_{\mathrm{ref}} \in \mathbb R^2$ (m/s), the planar reference velocity in W.

```cpp
Eigen::Vector2d computeReferenceVelocityFromHeading( double yaw, const Eigen::Vector2d & planarVelocity )
{


    // pseudo-code:
    // R_z( yaw_ref ) = [ cos( yaw_ref )  -sin( yaw_ref ) ]
    //                  [ sin( yaw_ref )   cos( yaw_ref ) ]
    //
    // v_ref = R_z( yaw_ref ) * v_cmd
}
```

The command is fixed in the heading frame, so it turns with the desired yaw over the horizon.

## 7. Advance the desired planar position

**Analytical (continuous).** The commanded velocity is constant in the heading frame and turns with the yaw $\psi(t) = \psi_0 + \omega(t - t_0)$; integrating over $s = t - t_0$ gives a closed form, the chord of the arc along the mid-arc heading, with $\operatorname{sinc}(a) = \sin a / a$ and $\operatorname{sinc}(0) = 1$.

$$
\dot{\mathbf p}_{xy}^{\mathrm{ref}}(t) = \mathbf R_z\big(\psi(t)\big)\,\mathbf v_{\mathrm{cmd}}
\quad\Longrightarrow\quad
\mathbf p_{xy}^{\mathrm{ref}}(s) = \mathbf p_{0,xy} + \int_0^s \mathbf R_z(\psi_0 + \omega\tau)\,\mathbf v_{\mathrm{cmd}}\,d\tau = \mathbf p_{0,xy} + s\,\operatorname{sinc}\!\big(\tfrac{\omega s}{2}\big)\,\mathbf R_z\big(\psi_0 + \tfrac{\omega s}{2}\big)\,\mathbf v_{\mathrm{cmd}}
$$

**Discrete (as computed, forward Euler).**

$$
\mathbf p_{xy}^{\mathrm{ref}}[k+1] = \mathbf p_{xy}^{\mathrm{ref}}[k] + \Delta t\,\mathbf v_{\mathrm{ref}}[k]
$$

- Inputs: $\mathbf p_{xy}^{\mathrm{ref}}[k] \in \mathbb R^2$ (m), desired position in W; $\mathbf v_{\mathrm{ref}}[k] \in \mathbb R^2$ (m/s); $\Delta t$ (s); analytical only: $\mathbf p_{0,xy}$ (m), $\psi_0$ (rad), $\omega = \omega_{\mathrm{cmd},z}$ (rad/s), $\mathbf v_{\mathrm{cmd}}$ (m/s, heading frame), $s$ (s).
- Outputs: $\mathbf p_{xy}^{\mathrm{ref}}[k+1] \in \mathbb R^2$ (m), the next desired position; analytical: $\mathbf p_{xy}^{\mathrm{ref}}(s)$.

```cpp
Eigen::Vector2d advancePlanarReferencePosition( const Eigen::Vector2d & position,
                                           const Eigen::Vector2d & referenceVelocity,
                                           double                  timeStep )
{


    // pseudo-code:
    // p_ref_xy[ k + 1 ] = p_ref_xy[ k ] + dt * v_ref[ k ]
    //
    // exact alternative for a constant command (the chord of the arc):
    // p_xy( s ) = p_0,xy + s * sinc( w*s/2 ) * R( yaw_0 + w*s/2 ) * v_H
}
```

The discrete step equals the analytical arc only for $\omega = 0$; otherwise it cuts outside the arc, with an error that shrinks linearly with $\Delta t$.

## 8. Advance the desired yaw

**Analytical (continuous).**

$$
\dot\psi^{\mathrm{ref}}(t) = \omega_{\mathrm{cmd},z}
\quad\Longrightarrow\quad
\psi^{\mathrm{ref}}(s) = \psi_0 + \omega_{\mathrm{cmd},z}\,s
$$

**Discrete (as computed, forward Euler).**

$$
\psi^{\mathrm{ref}}[k+1] = \psi^{\mathrm{ref}}[k] + \Delta t\,\omega_{\mathrm{cmd},z}
$$

- Inputs: $\psi^{\mathrm{ref}}[k]$ (rad), desired yaw; $\omega_{\mathrm{cmd},z}$ (rad/s), commanded yaw rate; $\Delta t$ (s).
- Outputs: $\psi^{\mathrm{ref}}[k+1]$ (rad), the next desired yaw.

```cpp
double advanceReferenceYaw( double yaw, double yawRate, double timeStep )
{


    // pseudo-code:
    // yaw_ref[ k + 1 ] = yaw_ref[ k ] + dt * yaw_rate_cmd
}
```

For a constant yaw rate the discrete step is exact; unwrap the estimated yaw against the previous estimate first, so the reference never jumps by $2\pi$.

## 8a. Advance the desired planar pose

**Discrete (as computed, forward Euler).** Blocks 6, 7 and 8 in one step, the velocity evaluated at the start-of-step yaw.

$$
\mathbf p_{xy}^{\mathrm{ref}}[k+1] = \mathbf p_{xy}^{\mathrm{ref}}[k] + \Delta t\,\mathbf R_z\big(\psi^{\mathrm{ref}}[k]\big)\,\mathbf v_{\mathrm{cmd}}, \qquad \psi^{\mathrm{ref}}[k+1] = \psi^{\mathrm{ref}}[k] + \Delta t\,\omega_{\mathrm{cmd},z}
$$

- Inputs: $(\mathbf p_{xy}^{\mathrm{ref}}[k], \psi^{\mathrm{ref}}[k])$, the desired planar pose in W; $\mathbf v_{\mathrm{cmd}}$ (m/s, heading frame), $\omega_{\mathrm{cmd},z}$ (rad/s); $\Delta t$ (s).
- Outputs: $(\mathbf p_{xy}^{\mathrm{ref}}[k+1], \psi^{\mathrm{ref}}[k+1])$, one pose $(x, y, \psi)$, not a trajectory.

```cpp
PlanarReferencePose advancePlanarReferencePose( const PlanarReferencePose & pose,
                                                const VelocityCommand &     velocityCommand,
                                                double                      timeStep )
{


    // pseudo-code:
    // v_ref[ k ]        = computeReferenceVelocityFromHeading( yaw_ref[ k ], v_cmd )        (velocity at the start-of-step yaw)
    // p_ref_xy[ k + 1 ] = advancePlanarReferencePosition( p_ref_xy[ k ], v_ref[ k ], dt )
    // yaw_ref[ k + 1 ]  = advanceReferenceYaw( yaw_ref[ k ], yaw_rate_cmd, dt )
}
```

Both primitives stay; block 10 keeps its own loop because it also stores $\mathbf v_{\mathrm{ref}}[k]$ in every sample.

## 8b. Project the spatial command to planar

<a id="getplanarvelocitycommand-pseudocode"></a>

$$
\mathbf v_{\mathrm{cmd}} = (v_x, v_y), \qquad \omega_{\mathrm{cmd},z} = \omega_z
$$

- Inputs: $(\mathbf v, \boldsymbol\omega)$, the six components as received. Linear x and y use the level heading frame, and angular z supplies the yaw rate.
- Outputs: $(\mathbf v_{\mathrm{cmd}}, \omega_{\mathrm{cmd},z})$, the planar command.

```cpp
VelocityCommand getPlanarVelocityCommand( const SpatialVelocityCommand & spatialVelocityCommand )
{


    // pseudo-code:
    // v_cmd        = ( v_x, v_y )
    // yaw_rate_cmd = omega_z
    //
    // v_z, omega_x and omega_y are dropped here but kept in the spatial command
}
```

The live node validates the projected components and passes the complete command to reference assembly. The reference assembly uses the projection before building the existing base trajectory.

## 8c. Advance the desired full base pose (proposed, not defined)

$$
\mathbf T_{WB}[k+1] = \mathbf T_{WB}[k]\,\exp\!\big(\Delta t\,[\mathbf v_B;\ \boldsymbol\omega_B]^\wedge\big) \quad\text{or}\quad \mathbf T_{WB}[k+1] = \exp\!\big(\Delta t\,[\mathbf v_W;\ \boldsymbol\omega_W]^\wedge\big)\,\mathbf T_{WB}[k]
$$

- Inputs: $\mathbf T_{WB}[k] = (\mathbf R_{WB}, \mathbf p)$, the desired base pose in W; $(\mathbf v, \boldsymbol\omega)$, the commanded twist; $\Delta t$ (s).
- Outputs: $\mathbf T_{WB}[k+1]$.

```cpp
SpatialReferencePose advanceSpatialReferencePose( const SpatialReferencePose &   pose,
                                                  const SpatialVelocityCommand & spatialVelocityCommand,
                                                  double                         timeStep )
{


    // pseudo-code (one candidate convention, not decided):
    // twist in B:   T_WB[ k + 1 ] = T_WB[ k ] * exp( dt * [ v_B; omega_B ]^ )        (right, body-frame increment)
    // twist in W:   T_WB[ k + 1 ] = exp( dt * [ v_W; omega_W ]^ ) * T_WB[ k ]        (left, world-frame increment)
    // decoupled:    p[ k + 1 ] = p[ k ] + dt * R_WH( yaw ) * v_H,  R[ k + 1 ] = R[ k ] * exp( dt * omega^ )
    //
    // open: whether z and roll/pitch follow the command or the terrain ( z_ref = h + z_nom, tilt from the
    // planned footholds ), and which frame cmd_vel is expressed in
}
```

Declared only: the command frame, the SE(3) integration convention and the terrain-versus-command treatment of vertical motion and tilt are decided before it is defined or wired.

## 9. Set the terrain-relative base height

$$
z_b^{\mathrm{ref}} = h_{\mathrm{support}} + z_{\mathrm{nom}}
$$

- Inputs: $h_{\mathrm{support}}$ (m), terrain height under the support feet; $z_{\mathrm{nom}}$ (m), nominal standing height.
- Outputs: $z_b^{\mathrm{ref}}$ (m), the desired base height in W.

```cpp
double computeBaseReferenceHeight( double terrainHeight, double nominalBaseClearance )
{


    // pseudo-code:
    // z_ref = h_support + z_nom
}
```

$h_{\mathrm{support}}$ is the terrain plane under the desired base position (block 4d); 0 for the flat-ground source.

## 10. Build the desired base trajectory

<a id="buildbasereferencetrajectory-pseudocode"></a>

[contract:mpc-base-trajectory](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/01_references_and_observation.md#contract:mpc-base-trajectory) · [`mpc_ref` / `nbm`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-buildbasereferencetrajectory) · [`terrain_aware_legged_mpc::buildBaseReferenceTrajectory()`](../src/ReferenceManager.cpp#L800) · Exact · live reference.


$$
\mathbf p_b^{\mathrm{ref}}[k] = \big(\mathbf p_{xy}^{\mathrm{ref}}[k],\ h(\mathbf p_{xy}^{\mathrm{ref}}[k]) + z_{\mathrm{nom}}\big), \qquad (\theta, \phi)[k]\ \text{from block 4e}, \qquad v^{\mathrm{ref}}_z[k] = b\,v^{\mathrm{ref}}_x[k] + c\,v^{\mathrm{ref}}_y[k], \qquad k = 0, \dots, N
$$

- Inputs: $t_0$, $\mathbf p_{0,xy}$, $\psi_0$, the base estimate; $\mathbf v_{\mathrm{cmd}}$, $\omega_{\mathrm{cmd},z}$, the command; the terrain plane (block 4c); $\Delta t$, $N$, $z_{\mathrm{nom}}$.
- Outputs: $N + 1$ samples of time, desired base position, yaw, pitch, roll, planar and vertical velocity.

```cpp
std::vector<BaseReferenceSample> buildBaseReferenceTrajectory( const BaseEstimate &        baseEstimate,
                                                               const VelocityCommand &     velocityCommand,
                                                               const TerrainPlane &        terrainPlane,
                                                               const ReferenceParameters & parameters,
                                                               const TerrainPreview &      terrainPreview )
{


    // pseudo-code:
    // p_ref_xy[ 0 ] = estimated base XY
    // yaw_ref[ 0 ]  = estimated base yaw
    //
    // for k = 0, ..., N:
    //     t[ k ]               = sampleReferenceHorizonTime( t_0, dt, k )
    //     v_ref[ k ]           = computeReferenceVelocityFromHeading( yaw_ref[ k ], v_cmd )
    //     h[ k ]               = computeTerrainHeightAtPosition( plane, p_ref_xy[ k ] )
    //     z_ref[ k ]           = computeBaseReferenceHeight( h[ k ], z_nom )
    //     ( pitch, roll )[ k ] = computeTerrainAlignedPitchRoll( plane, yaw_ref[ k ] )
    //     vz_ref[ k ]          = b * v_ref,x[ k ] + c * v_ref,y[ k ]        (moving along the plane)
    //     keep zero preview correction at the first knot
    //     at later knots with a moving or turning command and an admitted map:
    //         sample the four nominal footprint corners at referencePosition and referenceYaw
    //         if all four samples are known:
    //             mean and signed differences give preview height and grades
    //             desired correction = horizon weight × bounded difference from the support reference
    //         else: desired correction = zero
    //         limit the correction change from the previous knot and add it to z, pitch and roll
    //         add the backward difference of the height correction to vz_ref
    //     ( pitch, roll )[ k ] = computeWeightedTerrainAttitude( ( pitch, roll )[ k ] + tilt correction, alpha_theta, alpha_phi )
    //     sample[ k ] = ( t[ k ], ( p_ref_xy[ k ], z_ref[ k ] ), yaw_ref[ k ], pitch, roll, v_ref[ k ], vz_ref[ k ] )
    //
    //     p_ref_xy[ k + 1 ] = advancePlanarReferencePosition( p_ref_xy[ k ], v_ref[ k ], dt )
    //     yaw_ref[ k + 1 ]  = advanceReferenceYaw( yaw_ref[ k ], yaw_rate_cmd, dt )
    //
    // the flat-ground baseline is the plane ( 0, 0, 0 ): z_ref = z_nom, pitch = roll = vz_ref = 0
}
```

The first knot stays anchored to the support-plane reference. Later knots use the bounded elevation-map correction when supplied. See `eq:mpc-terrain-preview-footprint` and `eq:mpc-terrain-preview-correction`.

## 10a. Compute the terrain vertical reference velocity

Operation implemented inline by `buildBaseReferenceTrajectory`. Proposed extraction:

```cpp
double computeTerrainVerticalVelocity( const TerrainPlane & terrainPlane,
                                       const Eigen::Vector2d & referenceVelocity );
```

For dimensionless odom plane slopes `slopeX`, `slopeY` and planar odom velocity `referenceVelocity` in m/s, return $v_z=s_x v_x+s_y v_y$ in m/s. `buildBaseReferenceTrajectory` stores the scalar with its pose and planar velocity. `computeReferenceNormalizedMomentum` then consumes it with the planar rate to form the linear part of the mass-normalized momentum reference.

## 10b. MPC stand-up: overview

The stand-up (09.01 "MPC stand-up") replaces the constant clearance $z_{\mathrm{nom}}$ and posture $\mathbf q_{\mathrm{stand}}$ of blocks 9 and 11c by a smoothstep ramp from the pose at the trigger, $(z_a, \mathbf q_a)$, over $T_{\mathrm{up}}$, with mode 15 at every knot before $t_a + T_{\mathrm{up}}$. `MpcNode` keeps $(t_a, T_{\mathrm{up}}, z_a, \mathbf q_a)$ (`StandUpReference`): before the trigger $t_a = t + 2T$ and the anchor follows the estimate, so $\sigma = 0$ and the reference holds the current pose.

## 10c. Stand-up progress

<a id="computestandupprogress-pseudocode"></a>

[eq:mpc-stand-up-progress](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/01_references_and_observation.md#eq:mpc-stand-up-progress) · [`terrain_aware_legged_mpc::computeStandUpProgress()`](../src/ReferenceManager.cpp#L854) · Exact · live with `stand_up.enabled`.

$$
u(t) = \min\!\Big(1,\ \max\!\Big(0,\ \frac{t - t_a}{T_{\mathrm{up}}}\Big)\Big)
$$

<!-- CODE src/ReferenceManager.cpp computeStandUpProgress -->

```cpp
double computeStandUpProgress( double time, double activationTime, double duration )
{


    // pseudo-code:
    // u = clamp( ( t - t_a ) / T_up, 0, 1 )


    return std::min( 1.0, std::max( 0.0, ( time - activationTime ) / duration ) );
}
```

## 10d. Stand-up blend

<a id="computestandupblend-pseudocode"></a>

[eq:mpc-stand-up-blend](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/01_references_and_observation.md#eq:mpc-stand-up-blend) · [`terrain_aware_legged_mpc::computeStandUpBlend()`](../src/ReferenceManager.cpp#L868) · Exact · live with `stand_up.enabled`.

$$
\sigma(u) = 3u^2 - 2u^3
$$

<!-- CODE src/ReferenceManager.cpp computeStandUpBlend -->

```cpp
double computeStandUpBlend( double progress )
{


    // pseudo-code:
    // sigma = 3 u^2 - 2 u^3


    return 3.0 * progress * progress - 2.0 * progress * progress * progress;
}
```

## 10e. Stand-up blend rate

<a id="computestandupblendrate-pseudocode"></a>

[eq:mpc-stand-up-blend](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/01_references_and_observation.md#eq:mpc-stand-up-blend) · [`terrain_aware_legged_mpc::computeStandUpBlendRate()`](../src/ReferenceManager.cpp#L882) · Exact · live with `stand_up.enabled`.

$$
\sigma'(u) = 6u(1 - u)
$$

<!-- CODE src/ReferenceManager.cpp computeStandUpBlendRate -->

```cpp
double computeStandUpBlendRate( double progress )
{


    // pseudo-code:
    // dsigma = 6 u ( 1 - u )


    return 6.0 * progress * ( 1.0 - progress );
}
```

## 10f. Stand-up clearance

<a id="computestandupclearance-pseudocode"></a>

[eq:mpc-stand-up-clearance](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/01_references_and_observation.md#eq:mpc-stand-up-clearance) · [`terrain_aware_legged_mpc::computeStandUpClearance()`](../src/ReferenceManager.cpp#L896) · Exact · live with `stand_up.enabled`.

$$
z^{\mathrm{up}}(t) = z_a + (z_{\mathrm{nom}} - z_a)\,\sigma\big(u(t)\big)
$$

<!-- CODE src/ReferenceManager.cpp computeStandUpClearance -->

```cpp
double computeStandUpClearance( double anchorClearance, double nominalBaseClearance, double blend )
{


    // pseudo-code:
    // z_up = z_a + ( z_nom - z_a ) sigma


    return anchorClearance + ( nominalBaseClearance - anchorClearance ) * blend;
}
```

## 10g. Stand-up vertical velocity

<a id="computestandupverticalvelocity-pseudocode"></a>

[eq:mpc-stand-up-vertical-velocity](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/01_references_and_observation.md#eq:mpc-stand-up-vertical-velocity) · [`terrain_aware_legged_mpc::computeStandUpVerticalVelocity()`](../src/ReferenceManager.cpp#L910) · Exact · live with `stand_up.enabled`.

$$
\dot z^{\mathrm{up}}(t) = \frac{z_{\mathrm{nom}} - z_a}{T_{\mathrm{up}}}\,\sigma'\big(u(t)\big)
$$

<!-- CODE src/ReferenceManager.cpp computeStandUpVerticalVelocity -->

```cpp
double computeStandUpVerticalVelocity( double anchorClearance, double nominalBaseClearance, double duration, double blendRate )
{


    // pseudo-code:
    // dz_up = ( z_nom - z_a ) dsigma / T_up


    return ( nominalBaseClearance - anchorClearance ) * blendRate / duration;
}
```

## 10h. Stand-up joint reference

<a id="computestandupjointreference-pseudocode"></a>

[eq:mpc-stand-up-joints](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/01_references_and_observation.md#eq:mpc-stand-up-joints) · [`terrain_aware_legged_mpc::computeStandUpJointReference()`](../src/ReferenceManager.cpp#L924) · Exact · live with `stand_up.enabled`.

$$
\mathbf q_j^{\mathrm{ref}}(t) = \mathbf q_a + (\mathbf q_{\mathrm{stand}} - \mathbf q_a)\,\sigma\big(u(t)\big)
$$

<!-- CODE src/ReferenceManager.cpp computeStandUpJointReference -->

```cpp
Eigen::Matrix<double, 12, 1> computeStandUpJointReference( const Eigen::Matrix<double, 12, 1> & anchorJointPositions,
                                                           const Eigen::Matrix<double, 12, 1> & standingJointPositions,
                                                           double                               blend )
{


    // pseudo-code:
    // q_ref = q_a + ( q_stand - q_a ) sigma


    return anchorJointPositions + ( standingJointPositions - anchorJointPositions ) * blend;
}
```

## 10i. Hold all feet in stance during the stand-up

<a id="holdstancemodeuntil-pseudocode"></a>

09.01 "MPC stand-up", contact during the stand-up ([eq:locomotion-contact-mode](../../../EECE555x_Project_Diagrams/equations_reference/08_locomotion_reference/01_gait_scheduler.md#eq:locomotion-contact-mode)) · [`terrain_aware_legged_mpc::holdStanceModeUntil()`](../src/ReferenceManager.cpp#L940) · Exact · live with `stand_up.enabled`.

$$
\mathrm{mode}(t) = 15 \quad (t < t_a + T_{\mathrm{up}}), \qquad \mathrm{mode}(t) = \mathrm{mode}_{\mathrm{planned}}(t) \quad (t \ge t_a + T_{\mathrm{up}})
$$

As an OCS2 schedule: events $[\,t_{\mathrm{end}},\ \text{planned events} > t_{\mathrm{end}}\,]$, modes $[\,15,\ \mathrm{mode}_{\mathrm{planned}}(t_{\mathrm{end}}), \dots\,]$. The input references of block 16 follow, since they read the contact flags from this schedule.

<!-- CODE src/ReferenceManager.cpp holdStanceModeUntil -->

```cpp
ocs2::ModeSchedule holdStanceModeUntil( const ocs2::ModeSchedule & modeSchedule, double endTime )
{


    // pseudo-code:
    // t_end = t_a + T_up
    // mode( t ) = 15 for t < t_end;  the planned mode schedule from t_end on
    //     events = [ t_end, planned events after t_end ]
    //     modes  = [ 15, planned mode at t_end, planned modes after each later event ]


    const auto firstLater = std::upper_bound( modeSchedule.eventTimes.begin(), modeSchedule.eventTimes.end(), endTime );
    const auto firstIndex = static_cast<size_t>( firstLater - modeSchedule.eventTimes.begin() );

    std::vector<ocs2::scalar_t> eventTimes   = { endTime };
    std::vector<size_t>         modeSequence = { computeContactModeFromFlags( ContactFlags{ true, true, true, true } ) };

    eventTimes.insert( eventTimes.end(), firstLater, modeSchedule.eventTimes.end() );
    modeSequence.insert( modeSequence.end(), modeSchedule.modeSequence.begin() + firstIndex, modeSchedule.modeSequence.end() );


    return ocs2::ModeSchedule( eventTimes, modeSequence );
}
```

## 10j. Apply the stand-up to the target trajectories

<a id="applystanduptotargettrajectories-pseudocode"></a>

[eq:mpc-stand-up-clearance](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/01_references_and_observation.md#eq:mpc-stand-up-clearance), [eq:mpc-stand-up-vertical-velocity](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/01_references_and_observation.md#eq:mpc-stand-up-vertical-velocity), [eq:mpc-stand-up-joints](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/01_references_and_observation.md#eq:mpc-stand-up-joints) · [`terrain_aware_legged_mpc::applyStandUpToTargetTrajectories()`](../src/ReferenceManager.cpp#L967) · Exact · live with `stand_up.enabled`.

For every knot $k$ with $t_k < t_a + T_{\mathrm{up}}$, with $h_k = z^{\mathrm{ref}}_k - z_{\mathrm{nom}}$ the terrain height block 10 used:

$$
z^{\mathrm{ref}}_k \leftarrow h_k + z^{\mathrm{up}}(t_k), \qquad v^{\mathrm{ref}}_{z,k} \leftarrow v^{\mathrm{ref}}_{z,k} + \dot z^{\mathrm{up}}(t_k), \qquad \mathbf q^{\mathrm{ref}}_{j,k} \leftarrow \mathbf q_j^{\mathrm{ref}}(t_k)
$$

State layout of block 11: $v_z$ is entry 2, $z$ entry 8, the joints entries 12 to 23. The input references are unchanged: $\dot{\mathbf q}_j^{\mathrm{ref}} = \mathbf 0$, the conservative choice of 09.01.

<!-- CODE src/ReferenceManager.cpp applyStandUpToTargetTrajectories -->

```cpp
ocs2::TargetTrajectories applyStandUpToTargetTrajectories( const ocs2::TargetTrajectories & targetTrajectories,
                                                           const StandUpReference &         standUp,
                                                           const ReferenceParameters &      parameters )
{


    // pseudo-code:
    // for each knot k with t_k < t_a + T_up:
    //     u      = computeStandUpProgress( t_k, t_a, T_up )
    //     sigma  = computeStandUpBlend( u ),  dsigma = computeStandUpBlendRate( u )
    //     h_k    = z_ref[ k ] - z_nom
    //     z_ref[ k ]   = h_k + computeStandUpClearance( z_a, z_nom, sigma )
    //     vz_ref[ k ] += computeStandUpVerticalVelocity( z_a, z_nom, T_up, dsigma )
    //     q_ref[ k ]   = computeStandUpJointReference( q_a, q_stand, sigma )
    // input references unchanged


    ocs2::TargetTrajectories standUpTrajectories = targetTrajectories;

    for ( size_t k = 0; k < standUpTrajectories.timeTrajectory.size(); ++k )
    {
        const double knotTime = standUpTrajectories.timeTrajectory[ k ];
        if ( knotTime >= standUp.activationTime + standUp.duration )
        {
            continue;
        }

        const double progress  = computeStandUpProgress( knotTime, standUp.activationTime, standUp.duration );
        const double blend     = computeStandUpBlend( progress );
        const double blendRate = computeStandUpBlendRate( progress );

        Eigen::VectorXd & stateReference = standUpTrajectories.stateTrajectory[ k ];
        const double      terrainHeight  = stateReference( 8 ) - parameters.nominalBaseClearance;

        stateReference( 8 )             = terrainHeight + computeStandUpClearance( standUp.anchorClearance, parameters.nominalBaseClearance, blend );
        stateReference( 2 )            += computeStandUpVerticalVelocity( standUp.anchorClearance, parameters.nominalBaseClearance, standUp.duration, blendRate );
        stateReference.segment<12>( 12 ) = computeStandUpJointReference( standUp.anchorJointPositions, parameters.standingJointPositions, blend );
    }


    return standUpTrajectories;
}
```

## 11. Stack the state reference

$$
\mathbf x_{\mathrm{ref}} = \begin{bmatrix}\mathbf h_G^{\mathrm{ref}}/m\\ \mathbf p_b^{\mathrm{ref}}\\ \boldsymbol\theta_b^{\mathrm{ref}}\\ \mathbf q_j^{\mathrm{ref}}\end{bmatrix} \in \mathbb R^{24}
$$

- Inputs: $\mathbf h_G^{\mathrm{ref}}/m \in \mathbb R^6$ (linear then angular); $\mathbf p_b^{\mathrm{ref}} \in \mathbb R^3$ (m); $\boldsymbol\theta_b^{\mathrm{ref}} = (\psi, \theta, \phi) \in \mathbb R^3$ (rad, ZYX); $\mathbf q_j^{\mathrm{ref}} \in \mathbb R^{12}$ (rad).
- Outputs: $\mathbf x_{\mathrm{ref}} \in \mathbb R^{24}$, in the OCS2 centroidal state order.

```cpp
Eigen::VectorXd packStateReference( const Eigen::Matrix<double, 6, 1> &  normalizedMomentum,
                                   const Eigen::Vector3d &              basePosition,
                                   const Eigen::Vector3d &              baseOrientation,
                                   const Eigen::Matrix<double, 12, 1> & jointPositions )
{


    // pseudo-code:
    // x_ref = [ h_ref/m (6), base position (3), yaw/pitch/roll (3), joint angles (12) ]
}
```

The order is normalized centroidal momentum, base position, base orientation, joint angles.

## 11a. Compute the reference momentum

$$
\mathbf h_G^{\mathrm{ref}}/m = (v^{\mathrm{ref}}_x,\ v^{\mathrm{ref}}_y,\ v^{\mathrm{ref}}_z,\ 0,\ 0,\ 0)
$$

- Inputs: $\mathbf v_{\mathrm{ref}}$ (m/s, W); $v^{\mathrm{ref}}_z$ (m/s, W), 0 on flat ground.
- Outputs: $\mathbf h_G^{\mathrm{ref}}/m \in \mathbb R^6$, linear then angular.

```cpp
Eigen::Matrix<double, 6, 1> computeReferenceNormalizedMomentum( const Eigen::Vector2d & planarVelocity,
                                                                double                  verticalVelocity )
{


    // pseudo-code:
    // h_ref/m = [ v_ref_x, v_ref_y, vz_ref, 0, 0, 0 ]        (linear: the base velocity; angular: zero)
}
```

Approximates the linear momentum by the base velocity and sets the angular momentum to zero.

## 11b. Compute the reference orientation

$$
\boldsymbol\theta_b^{\mathrm{ref}} = (\psi^{\mathrm{ref}},\ \theta^{\mathrm{ref}},\ \phi^{\mathrm{ref}})
$$

- Inputs: $\psi^{\mathrm{ref}}$, $\theta^{\mathrm{ref}}$, $\phi^{\mathrm{ref}}$ (rad).
- Outputs: $\boldsymbol\theta_b^{\mathrm{ref}}$ (rad, ZYX).

```cpp
Eigen::Vector3d computeReferenceBaseOrientation( double yaw, double pitch, double roll )
{


    // pseudo-code:
    // orientation = [ yaw_ref, pitch_ref, roll_ref ]        (ZYX; pitch and roll from the terrain plane, 0 on flat ground)
}
```

Pitch and roll come from block 4e.

## 11c. Get the reference posture

$$
\mathbf q_j^{\mathrm{ref}} = \mathbf q_j^{\mathrm{stand}}
$$

- Inputs: the reference parameters.
- Outputs: $\mathbf q_j^{\mathrm{ref}} \in \mathbb R^{12}$ (rad), order FL, FR, RL, RR.

```cpp
Eigen::Matrix<double, 12, 1> getReferenceJointPositions( const ReferenceParameters & parameters )
{


    // pseudo-code:
    // q_j_ref = nominal standing joint angles (12 values, reference.info defaultJointState)
}
```

From `reference.info` (`defaultJointState`).

## 12. Build the state reference of one sample

$$
\mathbf x_{\mathrm{ref}} = \big(\text{block 11a},\ \mathbf p_b^{\mathrm{ref}},\ \text{block 11b},\ \text{block 11c}\big)
$$

- Inputs: one base trajectory sample ($\mathbf p_b^{\mathrm{ref}}$, $\psi^{\mathrm{ref}}$, $\theta^{\mathrm{ref}}$, $\phi^{\mathrm{ref}}$, $\mathbf v_{\mathrm{ref}}$, $v^{\mathrm{ref}}_z$); $\mathbf q_j^{\mathrm{ref}}$, standing joint angles (rad).
- Outputs: $\mathbf x_{\mathrm{ref}} \in \mathbb R^{24}$.

```cpp
Eigen::VectorXd buildStateReferenceForSample( const BaseReferenceSample & baseReferenceSample,
                                     const ReferenceParameters & parameters )
{


    // pseudo-code:
    // h_ref/m     = computeReferenceNormalizedMomentum( v_ref, vz_ref )
    // orientation = computeReferenceBaseOrientation( yaw_ref, pitch_ref, roll_ref )
    // q_j_ref     = getReferenceJointPositions( parameters )
    //
    // x_ref = packStateReference( h_ref/m, base position, orientation, q_j_ref )
}
```

On flat ground pitch, roll and $v^{\mathrm{ref}}_z$ are zero, which is the earlier baseline.

## 13. Count the stance feet

<a id="computestancefootcount-pseudocode"></a>

[eq:mpc-stance-count](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/01_references_and_observation.md#eq:mpc-stance-count) · [`mpc_ref` / `nst`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-computestancefootcount) · [`terrain_aware_legged_mpc::computeStanceFootCount()`](../src/ReferenceManager.cpp#L1104) · Exact · custom implementation substep.


$$
N_{\mathrm{st}} = \sum_{i=1}^{4} c_i
$$

- Inputs: $c_i \in \{0, 1\}$, planned contact flags.
- Outputs: $N_{\mathrm{st}} \in [0, 4]$, the number of planned stance feet.

```cpp
int computeStanceFootCount( const ContactFlags & contactFlags )
{


    // pseudo-code:
    // N_st = sum_i( c_i ) = c_FL + c_FR + c_RL + c_RR
}
```

Counts planned stance, not measured contact.

## 14. Share the weight across the stance feet

<a id="computefootforcereference-pseudocode"></a>

[eq:mpc-stance-force-reference](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/01_references_and_observation.md#eq:mpc-stance-force-reference) · [`mpc_alt_cost_bb` / `ur`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-computefootforcereference) · [`terrain_aware_legged_mpc::computeFootForceReference()`](../src/ReferenceManager.cpp#L1125) · Exact · custom implementation substep.


$$
\mathbf f_{\mathrm{ref},i} = \begin{cases} -m\mathbf g/N_{\mathrm{st}}, & c_i = 1,\ N_{\mathrm{st}} > 0 \\ \mathbf 0, & c_i = 0 \ \text{or}\ N_{\mathrm{st}} = 0 \end{cases}
$$

- Inputs: $c_i$, whether foot $i$ is in stance; $N_{\mathrm{st}}$; $m$ (kg), robot mass; $\mathbf g = (0, 0, -9.81)$ (m/s²), gravity in W.
- Outputs: $\mathbf f_{\mathrm{ref},i} \in \mathbb R^3$ (N), the force reference of foot $i$ in W.

```cpp
Eigen::Vector3d computeFootForceReference( bool                    isStance,
                                           int                     stanceFootCount,
                                           double                  robotMass,
                                           const Eigen::Vector3d & gravity )
{


    // pseudo-code:
    // f_ref,i = -m*g_W/N_st,   c_i = 1 and N_st > 0
    // f_ref,i = 0,                c_i = 0 (swing) or N_st = 0
}
```

A cost reference, not a force that is feasible on every slope; the friction cone uses the planned normals instead.

## 15. Stack the input reference

$$
\mathbf u_{\mathrm{ref}} = \begin{bmatrix}\mathbf f_{\mathrm{ref},1}\\ \mathbf f_{\mathrm{ref},2}\\ \mathbf f_{\mathrm{ref},3}\\ \mathbf f_{\mathrm{ref},4}\\ \dot{\mathbf q}_j^{\mathrm{ref}}\end{bmatrix} \in \mathbb R^{24}
$$

- Inputs: $\mathbf f_{\mathrm{ref},i} \in \mathbb R^3$ (N), order FL, FR, RL, RR; $\dot{\mathbf q}_j^{\mathrm{ref}} \in \mathbb R^{12}$ (rad/s).
- Outputs: $\mathbf u_{\mathrm{ref}} \in \mathbb R^{24}$, in the OCS2 input order.

```cpp
Eigen::VectorXd getInputReference( const std::array<Eigen::Vector3d, 4> & footForces,
                                   const Eigen::Matrix<double, 12, 1> &   jointVelocities )
{


    // pseudo-code:
    // u_ref = [ f_FL (3), f_FR (3), f_RL (3), f_RR (3), joint velocities (12) ]
}
```

Joint velocities are inputs, not states: the MPC plans the legs kinematically and leaves torques to the WBC.

## 16. Build the input reference of one sample

<a id="buildinputreference-pseudocode"></a>

[contract:mpc-input-reference](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/01_references_and_observation.md#contract:mpc-input-reference) · [`mpc_ref` / `gci`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-buildinputreference) · [`terrain_aware_legged_mpc::buildInputReference()`](../src/ReferenceManager.cpp#L1164) · Exact · custom reference.


$$
\mathbf u_{\mathrm{ref}} = \big(\mathbf f_{\mathrm{ref},1}, \dots, \mathbf f_{\mathrm{ref},4},\ \mathbf 0_{12}\big), \qquad \mathbf f_{\mathrm{ref},i}\ \text{from block 14 with}\ N_{\mathrm{st}}\ \text{from block 13}
$$

- Inputs: $\mathbf c$, planned contact flags at this sample; $m$, $\mathbf g$.
- Outputs: $\mathbf u_{\mathrm{ref}} \in \mathbb R^{24}$.

```cpp
Eigen::VectorXd buildInputReference( const ContactFlags &        contactFlags,
                                     const ReferenceParameters & parameters )
{


    // pseudo-code:
    // N_st = computeStanceFootCount( c )
    //
    // for each foot i:
    //     f_ref,i = computeFootForceReference( c_i, N_st, m, g_W )
    //
    // qdot_j_ref = 0 (12 values)
    //
    // u_ref = getInputReference( f_ref, qdot_j_ref )
}
```

The joint-velocity reference is zero.

## 17. Build the target trajectories

<a id="buildocs2targettrajectories-pseudocode"></a>

[contract:mpc-target-trajectories](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/01_references_and_observation.md#contract:mpc-target-trajectories) · [`mpc_ref` / `ttc`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-buildocs2targettrajectories) · [`terrain_aware_legged_mpc::buildOcs2TargetTrajectories()`](../src/ReferenceManager.cpp#L1199) · Exact · custom reference.


$$
\mathbf c[k] = \mathrm{flags}\big(\mathcal M(t_k)\big), \qquad \mathcal T = \big(\{t_k\},\ \{\mathbf x_{\mathrm{ref}}[k]\},\ \{\mathbf u_{\mathrm{ref}}[k]\}\big), \qquad k = 0, \dots, N
$$

- Inputs: the base trajectory (block 10); $\mathcal M$, the planned mode schedule (block 3 or 4); the reference parameters.
- Outputs: $\mathcal T$, `ocs2::TargetTrajectories`, linearly interpolated by OCS2 between samples.

```cpp
ocs2::TargetTrajectories buildOcs2TargetTrajectories( const std::vector<BaseReferenceSample> & baseTrajectory,
                                                  const ocs2::ModeSchedule &               modeSchedule,
                                                  const ReferenceParameters &              parameters )
{


    // pseudo-code:
    // for each sample k:
    //     c[ k ]          = computeContactFlagsFromMode( modeSchedule.modeAtTime( t[ k ] ) )
    //     times[ k ]      = t[ k ]
    //     state_refs[ k ] = buildStateReferenceForSample( sample[ k ], parameters )
    //     input_refs[ k ] = buildInputReference( c[ k ], parameters )
    //
    // targetTrajectories = ocs2::TargetTrajectories( times, state_refs, input_refs )
}
```

Holds only state and input references; the mode schedule and footholds travel separately.

## 18. Build every reference for one solve

<a id="buildmpcreferences-pseudocode"></a>

[contract:mpc-reference-assembly](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/01_references_and_observation.md#contract:mpc-reference-assembly) · [`mpc_system` / `references`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-buildmpcreferences) · [`terrain_aware_legged_mpc::buildMpcReferences()`](../src/ReferenceManager.cpp#L1234) · Exact · custom reference.


$$
\mathcal R = \big(\mathcal T,\ \mathcal M,\ \{(\mathbf p_i^{\mathrm{foot}}, \mathbf n_i)\}\big)
$$

- Inputs: the base estimate; the full linear and angular command vectors (m/s and rad/s), projected by `getPlanarVelocityCommand` for the current trajectory (`eq:mpc-twist-planar-projection`); $\mathcal M$, the planned mode schedule from block 3 (option A) or block 4 (option B); the planned footholds $\mathbf p_i^{\mathrm{foot}}$ (m) and unit normals $\mathbf n_i$, in W; the terrain plane (block 4c); the reference parameters.
- Outputs: $\mathcal R$, the cost references ($\mathcal T$) and constraint references ($\mathcal M$, footholds) of the optimal control problem.

```cpp
MpcReferences buildMpcReferences( const BaseEstimate &           baseEstimate,
                                  const SpatialVelocityCommand & velocityCommand,
                                  const ocs2::ModeSchedule &     modeSchedule,
                                  const std::vector<Foothold> &  footholds,
                                  const TerrainPlane &           terrainPlane,
                                  const ReferenceParameters &    parameters,
                                  const TerrainPreview &         terrainPreview )
{


    // pseudo-code:
    // MPC reference generation only: the measured contact mode belongs in the observation.
    //
    // modeSchedule comes from buildOcs2ModeSchedule (option A) or buildModeScheduleFromOcs2GaitTemplate (option B)
    // plane comes from computeTerrainPlaneFromFootPositions (terrain source T1 or T2), or ( 0, 0, 0 ) for flat ground
    // planarCommand     = getPlanarVelocityCommand( velocityCommand )
    // baseTrajectory     = buildBaseReferenceTrajectory( baseEstimate, planarCommand, plane, parameters, terrainPreview )
    // targetTrajectories = buildOcs2TargetTrajectories( baseTrajectory, modeSchedule, parameters )
    //
    // references = ( targetTrajectories, modeSchedule, footholds )
}
```

MPC reference generation only: the measured contact mode belongs in the observation.

## 19. Hand the references to OCS2

<a id="setocs2references-pseudocode"></a>

[contract:mpc-reference-handoff](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/01_references_and_observation.md#contract:mpc-reference-handoff) · [`mpc_ref` / `srm`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-setocs2references) · [`terrain_aware_legged_mpc::setOcs2References()`](../src/ReferenceManager.cpp#L1264) · Exact · live handoff.


$$
\texttt{referenceManager} \leftarrow (\mathcal T,\ \mathcal M)
$$

- Inputs: the OCS2 reference manager; $\mathcal R$ from block 18.
- Outputs: none; the reference manager buffers $\mathcal T$ and $\mathcal M$ and swaps them in before the next solve.

```cpp
void setOcs2References( ocs2::ReferenceManagerInterface & referenceManager,
                                    const MpcReferences &             mpcReferences )
{


    // pseudo-code:
    // referenceManager.setTargetTrajectories( targetTrajectories )   (cost references)
    // referenceManager.setModeSchedule( modeSchedule )               (planned modes, passed separately)
    //
    // swing trajectories and planned footholds are provided separately, to the constraints
    // the planned normals are used for the friction constraints, not for nominal weight sharing
}
```

Swing trajectories and footholds reach the constraints separately; the planned normals feed the friction constraints.

## 19a. Build the swing heights from the support positions and footholds

<a id="buildswingheightsequences-pseudocode"></a>

[contract:mpc-swing-heights](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/01_references_and_observation.md#contract:mpc-swing-heights) · [`mpc_swing` / `zh`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-buildswingheightsequences) · [`terrain_aware_legged_mpc::buildSwingHeightSequences()`](../src/ReferenceManager.cpp#L1284) · Exact · selectable terrain swing reference.


$$
z^{\mathrm{lo}}_{i,k} = h_i, \qquad z^{\mathrm{td}}_{i,k} = \begin{cases} p^{\mathrm{fh}}_{i,z} - r_{\mathrm{foot}}, & \text{first swing of foot } i \text{ ending after } t_0, \text{ foothold valid} \\ h_i, & \text{otherwise} \end{cases}, \qquad h_i \leftarrow z^{\mathrm{td}}_{i,k} \text{ after each swing}
$$

- Inputs: the planned mode schedule (with its history before $t_0$); $\mathbf p^{\mathrm{sup}}_i$ (block 4a); the planned footholds, empty for T1; $t_0$ (s); $r_{\mathrm{foot}}$ (m).
- Outputs: lift-off and touch-down heights, indexed by foot and phase (m, W, terrain surface).

**Terrain aware, `SwingHeightSource::TerrainAware`** (default):

```cpp
SwingHeightSequences buildSwingHeightSequences( const ocs2::ModeSchedule &             modeSchedule,
                                                const std::array<Eigen::Vector3d, 4> & supportPositions,
                                                const std::vector<Foothold> &          footholds,
                                                double                                 initTime,
                                                double                                 footRadius )
{


    // pseudo-code:
    // for each foot i ( FL, FR, RL, RR ):
    //     h = p_sup,i,z - r_foot                                (terrain surface under the foot's last stance position)
    //     first = true unless footholds are given and foothold_i is valid
    //
    //     for each phase k of modeSchedule:
    //         stance:  liftOff[ i ][ k ] = touchDown[ i ][ k ] = h
    //         swing:   the swing runs over phases k .. m - 1, ending at the touchdown time t_td = eventTimes[ m - 1 ]
    //                  h_td = foothold_i.position.z - r_foot    for the first swing with t_td > t_0, if first is false
    //                  h_td = h                                 otherwise (later swings hold the height: one foothold per foot)
    //                  liftOff[ i ][ k..m-1 ] = h,  touchDown[ i ][ k..m-1 ] = h_td,  then h = h_td
    //
    // consumer: swingTrajectoryPlanner.update( modeSchedule, liftOff, touchDown ) in TerrainAwareReferenceManager,
    // in place of OCS2's update( modeSchedule, 0 )
}
```

**OCS2, `SwingHeightSource::Ocs2FlatGround`**:

```cpp
// pseudo-code:
// swingTrajectoryPlanner.update( modeSchedule, 0 )        (every lift-off and touch-down at terrain height 0)
```

The swing apex is OCS2's $\min(z^{\mathrm{lo}}, z^{\mathrm{td}}) + \text{swingHeight}$, so a step up higher than the swing height still clips the edge (REVIEW); swing ownership is unchanged.

## 19b. Hand the terrain references to the reference manager

$$
\texttt{referenceManager} \leftarrow \big(\{\mathbf p^{\mathrm{sup}}_i\},\ \{\mathbf p^{\mathrm{fh}}_i\},\ (a, b, c),\ r_{\mathrm{foot}}\big)
$$

- Inputs: the support positions; the footholds; the terrain plane; $r_{\mathrm{foot}}$.
- Outputs: none; stored under a lock and read at the next solve.

```cpp
void setTerrainReferences( const std::array<Eigen::Vector3d, 4> & supportPositions,
                           const std::vector<Foothold> &          footholds,
                           const TerrainPlane &                   terrainPlane,
                           double                                 footRadius )
{


    // pseudo-code:
    // store ( p_sup, footholds, plane, r_foot ) under the lock; until the first call the swing planner stays
    // flat and the terrain normal is z
}
```

`TerrainAwareReferenceManager` derives from OCS2's `SwitchedModelReferenceManager` and keeps its gait and mode schedule handling.

## 19c. Choose the swing height source

$$
\texttt{swingHeightSource} \in \{\texttt{Ocs2FlatGround},\ \texttt{TerrainAware}\}
$$

- Inputs: the source.
- Outputs: none.

```cpp
void setSwingHeightSource( SwingHeightSource source )
{


    // pseudo-code:
    // swingHeightSource = source
}
```

Set once in the implementation-choices block of `MpcNode`'s constructor, before the first solve.

## 19d. Get the terrain normal for the solve

<a id="getterrainnormal-pseudocode"></a>

[contract:mpc-terrain-normal-read](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/01_references_and_observation.md#contract:mpc-terrain-normal-read) · [`mpc_con` / `nrm`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-getterrainnormal) · [`terrain_aware_legged_mpc::TerrainAwareReferenceManager::getTerrainNormal()`](../src/ReferenceManager.cpp#L1603) · Exact · live terrain friction input.


$$
\mathbf n = \text{block 4f}, \qquad \mathbf n = (0, 0, 1) \text{ before the first terrain references}
$$

- Inputs: none (the stored plane).
- Outputs: $\mathbf n$ (W).

```cpp
Eigen::Vector3d getTerrainNormal() const
{


    // pseudo-code:
    // n = computeTerrainNormal( plane ),   ( 0, 0, 1 ) before the first setTerrainReferences
}
```

Thread-safe; block 19d2 reads it as the support-plane normal.

## 19d2. Get a foot's contact normal for the solve

<a id="getcontactnormal-pseudocode"></a>

[eq:mpc-contact-normal](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/02_optimal_control_problem.md#eq:mpc-contact-normal) · [`terrain_aware_legged_mpc::TerrainAwareReferenceManager::getContactNormal()`](../src/ReferenceManager.cpp#L1620) · Exact · live terrain friction input.

$$
\mathbf n_i(t) = \text{block 4f4}\big(\mathbf n_i^{\mathrm{fh}},\ a_i = \text{block 4f3},\ t_{\mathrm{td},i} = \text{block 4f2 (stored by 19e)},\ \mathbf n_{\mathrm{plane}} = \text{block 19d},\ t\big)
$$

- Inputs: foot $i$, $t$ (s); the stored footholds and touchdown times.
- Outputs: $\mathbf n_i(t)$ (W).

```cpp
Eigen::Vector3d getContactNormal( size_t leg, double time ) const
{


    // pseudo-code:
    // n_plane = getTerrainNormal()                                      ( 0, 0, 1 ) before the first setTerrainReferences
    // n_plane                                                           if footholds[ leg ] does not exist
    // a_i     = isFootholdNormalUsable( footholds[ leg ] )
    // return selectContactNormal( footholds[ leg ].normal, a_i, touchdownTimes[ leg ], n_plane, t )
}
```

Thread-safe; the building-block friction cone (`MpcProblemTerms.md` block 4) reads it during the solve, for its own foot and the time of the node.

## 19e. Update the swing planner before each solve

<a id="modifyreferences-pseudocode"></a>

[contract:mpc-swing-reference-selection](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/01_references_and_observation.md#contract:mpc-swing-reference-selection) · [`mpc_swing` / `zsel`](../../../EECE555x_Project_Diagrams/Diagram%20Description.md#trace-modifyreferences) · [`terrain_aware_legged_mpc::TerrainAwareReferenceManager::modifyReferences()`](../src/ReferenceManager.cpp#L1783) · Exact · live selectable reference adapter.


$$
\mathcal M = \mathrm{gaitSchedule}(t_0 - T,\ t_f + T), \qquad \mathrm{swingPlanner} \leftarrow \big(\mathcal M,\ z^{\mathrm{lo}},\ z^{\mathrm{td}}\big)
$$

- Inputs: $t_0$, $t_f$ (s), the horizon; the stored terrain references.
- Outputs: the mode schedule of this solve; the swing planner updated.

```cpp
void modifyReferences( ocs2::scalar_t initTime, ocs2::scalar_t finalTime, const ocs2::vector_t & initState,
                       ocs2::TargetTrajectories & targetTrajectories, ocs2::ModeSchedule & modeSchedule )
{


    // pseudo-code:
    // modeSchedule = gaitSchedule.getModeSchedule( t_0 - T, t_f + T )        (as OCS2's SwitchedModelReferenceManager)
    //
    // TerrainAware:    swingPlanner.update( modeSchedule, buildSwingHeightSequences( modeSchedule, p_sup, footholds, t_0, r_foot ) )
    // Ocs2FlatGround:  swingPlanner.update( modeSchedule, 0 )        (also before the first setTerrainReferences)
}
```

Overrides OCS2's private virtual; the only difference from the base class is the height arguments of the swing planner update.

The reference join has three parts. `buildBaseReferenceTrajectory` advances the planar command and yaw, adds the terrain height plus nominal clearance, and calls `computeTerrainAlignedPitchRoll` for the terrain-aligned orientation. A separate terrain-input branch selects flat, measured support, or foothold-plan geometry. The source default is foothold-plan terrain, and the swing-height default is terrain-aware. `buildTerrainSupportPoints` substitutes an in-range, `isValid` foothold position only for a planned swing leg; each other slot holds the current or last support position. `buildSwingHeightSequences` owns the phase-height branch independently and uses a valid foothold for the first eligible future swing, subtracting foot radius from the foot-frame height. `buildMpcReferences` assembles the target trajectories and schedule. The node separately passes support positions, footholds, plane and radius through `setTerrainReferences` for swing-height adaptation and the terrain normal. This geometry is distinct from a WBC contact frame at touchdown.

## 19f. Get the convex region of a touchdown (foothold_mode convex_region)

<a id="gettouchdownregion-pseudocode"></a>

[eq:perceptive-region-constraint-value](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/07_perceptive_terrain_landing_clearance_and_traction.md#eq:perceptive-region-constraint-value) · no diagram box yet (Gap row in the lookup) · [`terrain_aware_legged_mpc::TerrainAwareReferenceManager::getTouchdownRegion()`](../src/ReferenceManager.cpp#L1697) · Exact · selectable MPC option.

- Inputs: leg $i$; event time $t$ (s, compared exactly).
- Outputs: the region of the accepted foothold of leg $i$ at its touchdown event, or none.

```cpp
std::optional<FootholdRegion> getTouchdownRegion( size_t leg, double time ) const
{


    // pseudo-code:
    // none unless getTouchdownTarget( leg, t ) is not none        (same event and validity checks)
    // return footholds[ leg ].region                              (none when the planner sent no region)
}
```

## 19g. Store and read the signed distance field (swing_collision_avoidance)

<a id="setsigneddistancefield-pseudocode"></a>
<a id="getsigneddistancefield-pseudocode"></a>

[eq:perceptive-sdf-trilinear](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/07_perceptive_terrain_landing_clearance_and_traction.md#eq:perceptive-sdf-trilinear) · no diagram box yet (Gap row in the lookup) · [`setSignedDistanceField()`](../src/ReferenceManager.cpp#L1725), [`getSignedDistanceField()`](../src/ReferenceManager.cpp#L1740) · Exact · no node input sets the field yet, so the collision term stays inactive.

```cpp
void setSignedDistanceField( std::shared_ptr<const SignedDistanceField> field )
{


    // pseudo-code:
    // signedDistanceField = field        (replaces the previous field; read by the next solve)
}

std::shared_ptr<const SignedDistanceField> getSignedDistanceField() const
{


    // pseudo-code:
    // return signedDistanceField,   null before the first setSignedDistanceField
}
```

## 10k. Our swing curve (swing_trajectory_source locomotion_reference)

With `swing_trajectory_source: locomotion_reference` the building-block normal-velocity constraint reads `getSwingHeightReference` / `getSwingHeightRateReference`, which evaluate our swing curve on the swing segments of the solve; otherwise (and outside every segment) they return OCS2's spline.

<a id="selectswingsegmentapexheight-pseudocode"></a>

**Apex of one swing.** [contract:mpc-swing-apex-selection](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/01_references_and_observation.md#contract:mpc-swing-apex-selection) · Exact.

$$
h_{i,k} = \begin{cases} h^{\mathrm{ap}}_i, & \text{touchdown height from foothold } i,\ h^{\mathrm{ap}}_i > 0 \\ h_{\mathrm{sw}}, & \text{otherwise}\end{cases}
$$

<!-- CODE src/ReferenceManager.cpp selectSwingSegmentApexHeight -->

```cpp
double selectSwingSegmentApexHeight( bool isFootholdSwing, double footholdApexHeight, double nominalSwingHeight )
{


    // pseudo-code:
    // h = h_ap      if the swing's touchdown height comes from its foothold and h_ap > 0
    // h = h_sw      otherwise


    if ( isFootholdSwing && footholdApexHeight > 0.0 )
    {
        return footholdApexHeight;
    }
    return nominalSwingHeight;
}
```

<a id="computeswingliftofftime-pseudocode"></a>

**Lift-off time.** [contract:mpc-swing-apex-selection](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/01_references_and_observation.md#contract:mpc-swing-apex-selection) · Exact.

$$
t_{\mathrm{lo}} = \begin{cases} t_{\text{event }k-1}, & k \ge 1 \\ t_{\mathrm{td}} - T^{\mathrm{next}}_{\mathrm{sw},i}, & k = 0 \\ t_0, & k = 0, \text{ no later swing}\end{cases}
$$

<!-- CODE src/ReferenceManager.cpp computeSwingLiftOffTime -->

```cpp
double computeSwingLiftOffTime( const ocs2::ModeSchedule & modeSchedule, size_t leg, size_t firstPhase, double touchdownTime, double initTime )
{


    // pseudo-code:
    // t_lo = eventTimes[ k - 1 ]           if k >= 1
    // t_lo = t_td - T_next                 if k = 0, T_next = the duration of the foot's next complete swing (periodic gait)
    // t_lo = t_0                           if k = 0 and there is none


    if ( firstPhase >= 1 )
    {
        return modeSchedule.eventTimes[ firstPhase - 1 ];
    }

    const size_t phaseCount = modeSchedule.modeSequence.size();
    const auto   isStance   = [ & ]( size_t k ) { return computeContactFlagsFromMode( modeSchedule.modeSequence[ k ] )[ leg ]; };

    size_t k = 0;
    while ( k < phaseCount && !isStance( k ) ) k++;          // end of the running swing
    while ( k < phaseCount && isStance( k ) ) k++;           // start of the next swing
    size_t m = k;
    while ( m < phaseCount && !isStance( m ) ) m++;          // end of the next swing

    if ( k >= 1 && k < phaseCount && m < phaseCount && m - 1 < modeSchedule.eventTimes.size() )
    {
        const double nextSwingDuration = modeSchedule.eventTimes[ m - 1 ] - modeSchedule.eventTimes[ k - 1 ];
        return touchdownTime - nextSwingDuration;
    }
    return initTime;
}
```

<a id="buildswingsegments-pseudocode"></a>

**Swing segments.** [eq:mpc-swing-height-reference-ours](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/01_references_and_observation.md#eq:mpc-swing-height-reference-ours) · Exact. The heights are `buildSwingHeightSequences` of the same schedule; the foothold swing is chosen by the same rule.

<!-- CODE src/ReferenceManager.cpp buildSwingSegments -->

```cpp
std::array<std::vector<SwingSegment>, 4> buildSwingSegments( const ocs2::ModeSchedule &    modeSchedule,
                                                             const SwingHeightSequences &  swingHeights,
                                                             const std::vector<Foothold> & footholds,
                                                             double                        initTime,
                                                             double                        nominalSwingHeight )
{


    // pseudo-code:
    // for each foot i and each swing over phases k .. m - 1 with t_td = eventTimes[ m - 1 ]:
    //     isFootholdSwing = the first swing with t_td > t_0 whose touchdown time matches foothold i, if foothold i is valid
    //                       (the same rule as buildSwingHeightSequences)
    //     segment = { computeSwingLiftOffTime( modeSchedule, i, k, t_td, t_0 ), t_td,
    //                 liftOff[ i ][ k ], touchDown[ i ][ k ],
    //                 selectSwingSegmentApexHeight( isFootholdSwing, foothold_i.swingApexHeight, h_sw ) }


    const size_t phaseCount = modeSchedule.modeSequence.size();

    std::array<std::vector<SwingSegment>, 4> segments;
    for ( size_t i = 0; i < 4; i++ )
    {
        bool isFootholdApplied = i >= footholds.size() || !footholds[ i ].isValid;

        size_t k = 0;
        while ( k < phaseCount )
        {
            if ( computeContactFlagsFromMode( modeSchedule.modeSequence[ k ] )[ i ] )
            {
                k++;
                continue;
            }

            size_t swingEnd = k;
            while ( swingEnd < phaseCount && !computeContactFlagsFromMode( modeSchedule.modeSequence[ swingEnd ] )[ i ] )
            {
                swingEnd++;
            }
            if ( swingEnd - 1 >= modeSchedule.eventTimes.size() )
            {
                break;      // a swing without a touchdown in the schedule (modifyReferences appends stance, so not expected)
            }
            const double touchdownTime = modeSchedule.eventTimes[ swingEnd - 1 ];

            bool isFootholdSwing = false;
            if ( !isFootholdApplied && touchdownTime > initTime &&
                 ( !footholds[ i ].touchdownTime || *footholds[ i ].touchdownTime == touchdownTime ) )
            {
                isFootholdSwing   = true;
                isFootholdApplied = true;
            }

            const double footholdApexHeight = i < footholds.size() ? footholds[ i ].swingApexHeight : 0.0;
            segments[ i ].push_back( SwingSegment{ computeSwingLiftOffTime( modeSchedule, i, k, touchdownTime, initTime ), touchdownTime,
                                                   swingHeights.liftOffHeights[ i ][ k ], swingHeights.touchDownHeights[ i ][ k ],
                                                   selectSwingSegmentApexHeight( isFootholdSwing, footholdApexHeight, nominalSwingHeight ) } );
            k = swingEnd;
        }
    }


    return segments;
}
```

<a id="computeswingsegmentheightreference-pseudocode"></a>

**Vertical reference on one swing.** [eq:mpc-swing-height-reference-ours](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/01_references_and_observation.md#eq:mpc-swing-height-reference-ours), [eq:mpc-swing-height-rate-reference-ours](../../../EECE555x_Project_Diagrams/equations_reference/09_mpc/01_references_and_observation.md#eq:mpc-swing-height-rate-reference-ours) · Exact (locomotion_reference `SwingTrajectory`, `contract:locomotion-swing-explicit-height`, vertical component).

$$
z^{\mathrm{ref}} = z^{\mathrm{lo}} + \alpha(s)(z^{\mathrm{td}} - z^{\mathrm{lo}}) + h\,g(s), \qquad \dot z^{\mathrm{ref}} = \frac{\alpha'(s)(z^{\mathrm{td}} - z^{\mathrm{lo}}) + h\,g'(s)}{t_{\mathrm{td}} - t_{\mathrm{lo}}}
$$

<!-- CODE src/ReferenceManager.cpp computeSwingSegmentHeightReference -->

```cpp
std::pair<double, double> computeSwingSegmentHeightReference( const SwingSegment & segment, double time )
{


    // pseudo-code:
    // T = t_td - t_lo,  t_s = clamp( t - t_lo, 0, T )
    // r = SwingTrajectory::computeFootReference( ( 0, 0, z_lo ), ( 0, 0, z_td ), t_s, T, h )
    // return ( r.position.z, r.velocity.z )


    const double swingDuration = segment.touchdownTime - segment.liftOffTime;
    const double swingTime     = std::clamp( time - segment.liftOffTime, 0.0, swingDuration );

    const locomotion_reference::SwingTrajectory    swingTrajectory( segment.apexHeight );
    const locomotion_reference::FootReference      reference = swingTrajectory.computeFootReference(
        Eigen::Vector3d( 0.0, 0.0, segment.liftOffHeight ), Eigen::Vector3d( 0.0, 0.0, segment.touchdownHeight ),
        swingTime, swingDuration, segment.apexHeight );


    return { reference.position.z(), reference.velocity.z() };
}
```

## Sources

- J.-P. Sleiman, F. Farshidian, M. V. Minniti, M. Hutter, "A Unified MPC Framework for Whole-Body Dynamic Locomotion and Manipulation," IEEE RA-L, 6(3), 2021. doi:10.1109/LRA.2021.3068908
- F. Farshidian et al., OCS2: An Open Source Library for Optimal Control of Switched Systems, https://github.com/leggedrobotics/ocs2
- R. Grandia, F. Jenelten, S. Yang, F. Farshidian, M. Hutter, "Perceptive Locomotion Through Nonlinear Model-Predictive Control," IEEE T-RO, 39(5), 2023. doi:10.1109/TRO.2023.3275384
- EECE555x_Project_Diagrams, `equations_reference/09_mpc/01_references_and_observation.md` and `proposed/01_mpc_reference_generator.md`.

## Notes

- Open: how the force reference should account for the surface normal; it is still $-m\mathbf g/N_{\mathrm{st}}$ on any slope.
- REVIEW: which terrain source to keep (block 4b); both T1 and T2 are implemented and the default is T2.
