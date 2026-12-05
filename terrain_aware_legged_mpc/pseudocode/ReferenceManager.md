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
std::size_t computeContactMode( const ContactFlags & contactFlags )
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
ContactFlags computeContactFlags( std::size_t mode )
{


    // pseudo-code:
    // c_FL = ( mode >> 3 ) & 1
    // c_FR = ( mode >> 2 ) & 1
    // c_RL = ( mode >> 1 ) & 1
    // c_RR =   mode        & 1
}
```

The inverse of block 1; used to read the planned flags back out of the mode schedule at each horizon sample.

## 3. Build the planned mode schedule

$$
\mathcal M = \big(\{t_1, \dots, t_n\},\ \{\mathrm{mode}_0, \dots, \mathrm{mode}_n\}\big), \qquad \mathrm{mode}_i = 8c_{FL,i} + 4c_{FR,i} + 2c_{RL,i} + c_{RR,i}
$$

- Inputs: $t_1 < \dots < t_n$ (s), planned switch times; $\mathbf c_0, \dots, \mathbf c_n$, contact flags of each phase, from the gait scheduler.
- Outputs: $\mathcal M$, `ocs2::ModeSchedule`, with one more mode than switch times.

```cpp
ocs2::ModeSchedule buildModeSchedule( const PlannedContactSchedule & plannedContactSchedule )
{


    // pseudo-code:
    // for each phase i:
    //     modes[ i ] = computeContactMode( phaseContactFlags[ i ] )
    //
    // the schedule covers one gait period ( 0.6 s ), less than the horizon: past its end, repeat its last
    // period ( the trot is periodic ) until t_f, or raise the gait scheduler's window to the horizon
    //
    // modeSchedule = ocs2::ModeSchedule( switchTimes, modes )
}
```

Contact schedule option A. Phase $i$ lies between $t_i$ and $t_{i+1}$; this is the planned schedule, never the measured contact mode.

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
ocs2::ModeSchedule buildModeScheduleFromTemplate( const ocs2::legged_robot::ModeSequenceTemplate & modeSequenceTemplate,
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

## 5. Sample the horizon

$$
t_k = t_0 + k\,\Delta t, \qquad k = 0, \dots, N
$$

- Inputs: $t_0$ (s), stamp of the base estimate; $\Delta t$ (s), time step; $k$, sample index.
- Outputs: $t_k$ (s), the time of sample $k$.

```cpp
double computeSampleTime( double initialTime, double timeStep, int k )
{


    // pseudo-code:
    // t[ k ] = t_0 + k*dt
}
```

$N + 1$ samples cover the horizon $T_h = N\,\Delta t$.

## 6. Rotate the commanded velocity into odom

$$
\mathbf v_{\mathrm{ref}} = \mathbf R_z(\psi^{\mathrm{ref}})\,\mathbf v_{\mathrm{cmd}}, \qquad \mathbf R_z(\psi) = \begin{bmatrix}\cos\psi & -\sin\psi\\ \sin\psi & \cos\psi\end{bmatrix}
$$

- Inputs: $\psi^{\mathrm{ref}}$ (rad), desired yaw at this sample; $\mathbf v_{\mathrm{cmd}} \in \mathbb R^2$ (m/s), commanded planar velocity in the heading frame.
- Outputs: $\mathbf v_{\mathrm{ref}} \in \mathbb R^2$ (m/s), the planar reference velocity in odom.

```cpp
Eigen::Vector2d computeReferenceVelocity( double yaw, const Eigen::Vector2d & planarVelocity )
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

- Inputs: $\mathbf p_{xy}^{\mathrm{ref}}[k] \in \mathbb R^2$ (m), desired position in odom; $\mathbf v_{\mathrm{ref}}[k] \in \mathbb R^2$ (m/s); $\Delta t$ (s); analytical only: $\mathbf p_{0,xy}$ (m), $\psi_0$ (rad), $\omega = \omega_{\mathrm{cmd},z}$ (rad/s), $\mathbf v_{\mathrm{cmd}}$ (m/s, heading frame), $s$ (s).
- Outputs: $\mathbf p_{xy}^{\mathrm{ref}}[k+1] \in \mathbb R^2$ (m), the next desired position; analytical: $\mathbf p_{xy}^{\mathrm{ref}}(s)$.

```cpp
Eigen::Vector2d computeNextPlanarPosition( const Eigen::Vector2d & position,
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
double computeNextYaw( double yaw, double yawRate, double timeStep )
{


    // pseudo-code:
    // yaw_ref[ k + 1 ] = yaw_ref[ k ] + dt * yaw_rate_cmd
}
```

For a constant yaw rate the discrete step is exact; unwrap the estimated yaw against the previous estimate first, so the reference never jumps by $2\pi$.

## 9. Set the terrain-relative base height

$$
z_b^{\mathrm{ref}} = h_{\mathrm{support}} + z_{\mathrm{nom}}
$$

- Inputs: $h_{\mathrm{support}}$ (m), terrain height under the support feet; $z_{\mathrm{nom}}$ (m), nominal standing height.
- Outputs: $z_b^{\mathrm{ref}}$ (m), the desired base height in odom.

```cpp
double computeBaseHeight( double supportHeight, double nominalBaseHeight )
{


    // pseudo-code:
    // z_ref = h_support + z_nom
}
```

$h_{\mathrm{support}} = 0$ for the flat-ground baseline.

## 10. Build the desired base trajectory

$$
\big(t_k,\ \mathbf p_b^{\mathrm{ref}}[k],\ \psi^{\mathrm{ref}}[k],\ \mathbf v_{\mathrm{ref}}[k]\big), \qquad \mathbf p_b^{\mathrm{ref}}[k] = \big(\mathbf p_{xy}^{\mathrm{ref}}[k],\ z_b^{\mathrm{ref}}\big), \qquad k = 0, \dots, N
$$

- Inputs: $t_0$, $\mathbf p_{0,xy}$, $\psi_0$, the base estimate; $\mathbf v_{\mathrm{cmd}}$, $\omega_{\mathrm{cmd},z}$, the command; $h_{\mathrm{support}}$; $\Delta t$, $N$, $z_{\mathrm{nom}}$.
- Outputs: $N + 1$ samples of time, desired base position, yaw and planar velocity.

```cpp
std::vector<BaseReferenceSample> buildBaseTrajectory( const BaseEstimate &        baseEstimate,
                                                      const VelocityCommand &     velocityCommand,
                                                      double                      supportHeight,
                                                      const ReferenceParameters & parameters )
{


    // pseudo-code:
    // p_ref_xy[ 0 ] = estimated base XY
    // yaw_ref[ 0 ]  = estimated base yaw
    // z_ref         = computeBaseHeight( h_support, z_nom )
    //
    // for k = 0, ..., N:
    //     t[ k ]     = computeSampleTime( t_0, dt, k )
    //     v_ref[ k ] = computeReferenceVelocity( yaw_ref[ k ], v_cmd )
    //     sample[ k ] = ( t[ k ], ( p_ref_xy[ k ], z_ref ), yaw_ref[ k ], v_ref[ k ] )
    //
    //     p_ref_xy[ k + 1 ] = computeNextPlanarPosition( p_ref_xy[ k ], v_ref[ k ], dt )
    //     yaw_ref[ k + 1 ]  = computeNextYaw( yaw_ref[ k ], yaw_rate_cmd, dt )
}
```

Starts from the estimated base pose, so the reference is anchored on where the robot is now.

## 11. Stack the state reference

$$
\mathbf x_{\mathrm{ref}} = \begin{bmatrix}\mathbf h_G^{\mathrm{ref}}/m\\ \mathbf p_b^{\mathrm{ref}}\\ \boldsymbol\theta_b^{\mathrm{ref}}\\ \mathbf q_j^{\mathrm{ref}}\end{bmatrix} \in \mathbb R^{24}
$$

- Inputs: $\mathbf h_G^{\mathrm{ref}}/m \in \mathbb R^6$ (linear then angular); $\mathbf p_b^{\mathrm{ref}} \in \mathbb R^3$ (m); $\boldsymbol\theta_b^{\mathrm{ref}} = (\psi, \theta, \phi) \in \mathbb R^3$ (rad, ZYX); $\mathbf q_j^{\mathrm{ref}} \in \mathbb R^{12}$ (rad).
- Outputs: $\mathbf x_{\mathrm{ref}} \in \mathbb R^{24}$, in the OCS2 centroidal state order.

```cpp
Eigen::VectorXd getStateReference( const Eigen::Matrix<double, 6, 1> &  normalizedMomentum,
                                   const Eigen::Vector3d &              basePosition,
                                   const Eigen::Vector3d &              baseOrientation,
                                   const Eigen::Matrix<double, 12, 1> & jointPositions )
{


    // pseudo-code:
    // x_ref = [ h_ref/m (6), base position (3), yaw/pitch/roll (3), joint angles (12) ]
}
```

The order is normalized centroidal momentum, base position, base orientation, joint angles.

## 12. Build the state reference of one sample

$$
\mathbf h_G^{\mathrm{ref}}/m = (v_{\mathrm{ref},x},\ v_{\mathrm{ref},y},\ 0,\ 0,\ 0,\ 0), \qquad \boldsymbol\theta_b^{\mathrm{ref}} = (\psi^{\mathrm{ref}}, 0, 0), \qquad \mathbf q_j^{\mathrm{ref}} = (0,\ 0.72,\ -1.44) \times 4
$$

- Inputs: one base trajectory sample ($\mathbf p_b^{\mathrm{ref}}$, $\psi^{\mathrm{ref}}$, $\mathbf v_{\mathrm{ref}}$); $\mathbf q_j^{\mathrm{ref}}$, standing joint angles (rad).
- Outputs: $\mathbf x_{\mathrm{ref}} \in \mathbb R^{24}$.

```cpp
Eigen::VectorXd buildStateReference( const BaseReferenceSample & baseReferenceSample,
                                     const ReferenceParameters & parameters )
{


    // pseudo-code:
    // h_ref/m     = [ v_ref_x, v_ref_y, 0, 0, 0, 0 ]
    // orientation = [ yaw_ref, 0, 0 ]               (roll and pitch zero on flat ground)
    // q_j_ref     = nominal standing joint angles (12 values)
    //
    // x_ref = getStateReference( h_ref/m, base position, orientation, q_j_ref )
}
```

Roll and pitch are zero and angular momentum is zero for the flat-ground baseline.

## 13. Count the stance feet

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

$$
\mathbf f_{\mathrm{ref},i} = \begin{cases} -m\mathbf g/N_{\mathrm{st}}, & c_i = 1,\ N_{\mathrm{st}} > 0 \\ \mathbf 0, & c_i = 0 \ \text{or}\ N_{\mathrm{st}} = 0 \end{cases}
$$

- Inputs: $c_i$, whether foot $i$ is in stance; $N_{\mathrm{st}}$; $m$ (kg), robot mass; $\mathbf g = (0, 0, -9.81)$ (m/s²), gravity in odom.
- Outputs: $\mathbf f_{\mathrm{ref},i} \in \mathbb R^3$ (N), the force reference of foot $i$ in odom.

```cpp
Eigen::Vector3d computeFootForceReference( bool                    isStance,
                                           int                     stanceFootCount,
                                           double                  robotMass,
                                           const Eigen::Vector3d & gravity )
{


    // pseudo-code:
    // f_ref,i = -m*g_odom/N_st,   c_i = 1 and N_st > 0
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
    //     f_ref,i = computeFootForceReference( c_i, N_st, m, g_odom )
    //
    // qdot_j_ref = 0 (12 values)
    //
    // u_ref = getInputReference( f_ref, qdot_j_ref )
}
```

The joint-velocity reference is zero.

## 17. Build the target trajectories

$$
\mathbf c[k] = \mathrm{flags}\big(\mathcal M(t_k)\big), \qquad \mathcal T = \big(\{t_k\},\ \{\mathbf x_{\mathrm{ref}}[k]\},\ \{\mathbf u_{\mathrm{ref}}[k]\}\big), \qquad k = 0, \dots, N
$$

- Inputs: the base trajectory (block 10); $\mathcal M$, the planned mode schedule (block 3 or 4); the reference parameters.
- Outputs: $\mathcal T$, `ocs2::TargetTrajectories`, linearly interpolated by OCS2 between samples.

```cpp
ocs2::TargetTrajectories buildTargetTrajectories( const std::vector<BaseReferenceSample> & baseTrajectory,
                                                  const ocs2::ModeSchedule &               modeSchedule,
                                                  const ReferenceParameters &              parameters )
{


    // pseudo-code:
    // for each sample k:
    //     c[ k ]          = computeContactFlags( modeSchedule.modeAtTime( t[ k ] ) )
    //     times[ k ]      = t[ k ]
    //     state_refs[ k ] = buildStateReference( sample[ k ], parameters )
    //     input_refs[ k ] = buildInputReference( c[ k ], parameters )
    //
    // targetTrajectories = ocs2::TargetTrajectories( times, state_refs, input_refs )
}
```

Holds only state and input references; the mode schedule and footholds travel separately.

## 18. Build every reference for one solve

$$
\mathcal R = \big(\mathcal T,\ \mathcal M,\ \{(\mathbf p_i^{\mathrm{foot}}, \mathbf n_i)\}\big)
$$

- Inputs: the base estimate; the command; $\mathcal M$, the planned mode schedule from block 3 (option A) or block 4 (option B); the planned footholds $\mathbf p_i^{\mathrm{foot}}$ (m) and unit normals $\mathbf n_i$, in odom; the reference parameters.
- Outputs: $\mathcal R$, the cost references ($\mathcal T$) and constraint references ($\mathcal M$, footholds) of the optimal control problem.

```cpp
MpcReferences buildMpcReferences( const BaseEstimate &           baseEstimate,
                                  const VelocityCommand &        velocityCommand,
                                  const ocs2::ModeSchedule &     modeSchedule,
                                  const std::vector<Foothold> &  footholds,
                                  const ReferenceParameters &    parameters )
{


    // pseudo-code:
    // MPC reference generation only: the measured contact mode belongs in the observation.
    //
    // modeSchedule comes from buildModeSchedule (option A) or buildModeScheduleFromTemplate (option B)
    // h_support          = 0 (flat-ground baseline; later from the planned footholds)
    // baseTrajectory     = buildBaseTrajectory( baseEstimate, velocityCommand, h_support, parameters )
    // targetTrajectories = buildTargetTrajectories( baseTrajectory, modeSchedule, parameters )
    //
    // references = ( targetTrajectories, modeSchedule, footholds )
}
```

MPC reference generation only: the measured contact mode belongs in the observation.

## 19. Hand the references to OCS2

$$
\texttt{referenceManager} \leftarrow (\mathcal T,\ \mathcal M)
$$

- Inputs: the OCS2 reference manager; $\mathcal R$ from block 18.
- Outputs: none; the reference manager buffers $\mathcal T$ and $\mathcal M$ and swaps them in before the next solve.

```cpp
void setReferenceManagerReferences( ocs2::ReferenceManagerInterface & referenceManager,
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

## Sources

- J.-P. Sleiman, F. Farshidian, M. V. Minniti, M. Hutter, "A Unified MPC Framework for Whole-Body Dynamic Locomotion and Manipulation," IEEE RA-L, 6(3), 2021. doi:10.1109/LRA.2021.3068908
- F. Farshidian et al., OCS2: An Open Source Library for Optimal Control of Switched Systems, https://github.com/leggedrobotics/ocs2
- R. Grandia, F. Jenelten, S. Yang, F. Farshidian, M. Hutter, "Perceptive Locomotion Through Nonlinear Model-Predictive Control," IEEE T-RO, 39(5), 2023. doi:10.1109/TRO.2023.3275384
- EECE555x_Project_Diagrams, `equations_reference/09_mpc/01_references_and_observation.md` and `proposed/01_mpc_reference_generator.md`.

## Notes

- Open: how the force reference should account for the surface normal and terrain, and how the terrain geometry is prepared for $h_{\mathrm{support}}$ and attitude.
