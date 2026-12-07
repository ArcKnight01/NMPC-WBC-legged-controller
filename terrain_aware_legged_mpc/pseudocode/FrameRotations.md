# FrameRotations

[`FrameRotations.hpp`](../include/terrain_aware_legged_mpc/FrameRotations.hpp)

![MPC: References and Observation](../../docs/diagrams/components/MPC/mpc.svg)

The base orientation building blocks shared by the MPC observation (`MessageConversions.md` block 5, `CentroidalObservation.md`) and the WBC sampling: ZYX Euler angles $(\psi,\theta,\phi)$, the unit quaternion and the rotation matrix $\mathbf R_{WB}$ of the base in W, and the re-expression of a vector between the base frame and W. None of them reads a ROS message.

## 1. Compute ZYX Euler angles from a quaternion

<a id="convertquaterniontozyxeulerangles-pseudocode"></a>

Reference: Gap (ZYX convention of 00.01, no labelled equation yet) · [`terrain_aware_legged_mpc::convertQuaternionToZyxEulerAngles()`](../src/FrameRotations.cpp#L15) · Exact.

$$
\psi = \operatorname{atan2}\big(2(wz + xy),\ 1 - 2(y^2 + z^2)\big), \qquad \theta = \arcsin\big(2(wy - zx)\big), \qquad \phi = \operatorname{atan2}\big(2(wx + yz),\ 1 - 2(x^2 + y^2)\big)
$$

- Inputs: the unit quaternion $(w, x, y, z)$ of the base in W.
- Outputs: $\boldsymbol\theta_b = (\psi, \theta, \phi)$ (rad).

```cpp
Eigen::Vector3d convertQuaternionToZyxEulerAngles( const Eigen::Quaterniond & orientation )
{


    // pseudo-code:
    // psi   = atan2( 2*( w*z + x*y ), 1 - 2*( y^2 + z^2 ) )
    // theta = asin( clip( 2*( w*y - z*x ), -1, 1 ) )
    // phi   = atan2( 2*( w*x + y*z ), 1 - 2*( x^2 + y^2 ) )
}
```

**OCS2 equivalent** (not used; same angles away from $\theta = \pm\pi/2$):

```cpp
// pseudo-code:
// theta_b = quaternion.toRotationMatrix().eulerAngles( 2, 1, 0 )
// ocs2::makeEulerAnglesUnique( theta_b )        (ocs2_robotic_tools/common/RotationTransforms.h: theta in [ -pi/2, pi/2 ])
```

The $\arcsin$ argument is clipped to $[-1, 1]$ against rounding; the yaw is unwrapped later, in the observation.

## 1a. Convert ZYX Euler angles to a quaternion

<a id="convertzyxeuleranglestoquaternion-pseudocode"></a>

Reference: Gap (ZYX convention of 00.01, no labelled equation yet) · [`terrain_aware_legged_mpc::convertZyxEulerAnglesToQuaternion()`](../src/FrameRotations.cpp#L42) · Exact.

$$
q = q_z(\psi)\, q_y(\theta)\, q_x(\phi), \qquad \mathbf R_{WB} = \mathbf R_z(\psi)\mathbf R_y(\theta)\mathbf R_x(\phi)
$$

- Inputs: $\boldsymbol\theta_b = (\psi, \theta, \phi)$ (rad).
- Outputs: the unit quaternion of the base in W.

```cpp
Eigen::Quaterniond convertZyxEulerAnglesToQuaternion( const Eigen::Vector3d & zyxEulerAngles )
{


    // pseudo-code:
    // q = q_z( psi ) * q_y( theta ) * q_x( phi )        (R_WB = R_z( psi ) R_y( theta ) R_x( phi ))
}
```

The inverse of block 3; OCS2's `getQuaternionFromEulerAnglesZyx` (`ocs2_robotic_tools/common/RotationTransforms.h`) computes the same quaternion.

## 1b. Compute the rotation matrix from ZYX Euler angles

<a id="computerotationmatrixfromzyxeulerangles-pseudocode"></a>

Reference: Gap (ZYX convention of 00.01, no labelled equation yet) · [`terrain_aware_legged_mpc::computeRotationMatrixFromZyxEulerAngles()`](../src/FrameRotations.cpp#L58) · Exact.

$$
\mathbf R_{WB} = \mathbf R_z(\psi)\,\mathbf R_y(\theta)\,\mathbf R_x(\phi)
$$

- Inputs: $\boldsymbol\theta_b$ (rad).
- Outputs: $\mathbf R_{WB} \in SO(3)$.

```cpp
Eigen::Matrix3d computeRotationMatrixFromZyxEulerAngles( const Eigen::Vector3d & zyxEulerAngles )
{


    // pseudo-code:
    // R_WB = R_z( psi ) * R_y( theta ) * R_x( phi )
}
```

OCS2's `getRotationMatrixFromZyxEulerAngles` (same header) is the same matrix.

## 1c. Convert a rotation matrix to ZYX Euler angles

<a id="convertrotationmatrixtozyxeulerangles-pseudocode"></a>

Reference: Gap (ZYX convention of 00.01, no labelled equation yet) · [`terrain_aware_legged_mpc::convertRotationMatrixToZyxEulerAngles()`](../src/FrameRotations.cpp#L72) · Exact.

$$
\psi = \operatorname{atan2}(R_{10}, R_{00}), \qquad \theta = \arcsin(-R_{20}), \qquad \phi = \operatorname{atan2}(R_{21}, R_{22})
$$

- Inputs: $\mathbf R_{WB}$.
- Outputs: $\boldsymbol\theta_b$ (rad), $\theta \in [-\pi/2, \pi/2]$.

```cpp
Eigen::Vector3d convertRotationMatrixToZyxEulerAngles( const Eigen::Matrix3d & rotation )
{


    // pseudo-code:
    // psi   = atan2( R( 1, 0 ), R( 0, 0 ) )
    // theta = asin( clip( -R( 2, 0 ), -1, 1 ) )
    // phi   = atan2( R( 2, 1 ), R( 2, 2 ) )
}
```

The inverse of block 3b; blocks 3, 3a, 3b and 3c round-trip to 1e-12 (`TestMessageConversions`).

## 2. Express a base-frame vector in the world frame W

<a id="rotatebasevectortoworld-pseudocode"></a>

Reference: Gap (ZYX convention of 00.01, no labelled equation yet) · [`terrain_aware_legged_mpc::rotateBaseVectorToWorld()`](../src/FrameRotations.cpp#L93) · Exact.

$$
\mathbf v_W = \mathbf R_{WB}(w, x, y, z)\,\mathbf v_B
$$

- Inputs: the base orientation quaternion; $\mathbf v_B$, a vector in the base frame.
- Outputs: $\mathbf v_W$, the same vector in W.

```cpp
Eigen::Vector3d rotateBaseVectorToWorld( const Eigen::Quaterniond & orientation,
                                         const Eigen::Vector3d &    vector )
{


    // pseudo-code:
    // v_W = R_WB( quaternion ) * v_B
}
```

`nav_msgs/Odometry` gives its twist in `child_frame_id` (the base), while the rigid-body state needs $\boldsymbol\omega_W$ and $\dot{\mathbf p}_b$ in W.

## 2a. Rotate a base-frame vector into W, rotation as a matrix

<a id="rotatebasevectortoworld-matrix-pseudocode"></a>

Reference: Gap (ZYX convention of 00.01, no labelled equation yet) · [`terrain_aware_legged_mpc::rotateBaseVectorToWorld()`](../src/FrameRotations.cpp#L108) · Exact.

$$
\mathbf v_W = \mathbf R_{WB}\,\mathbf v_B
$$

- Inputs: $\mathbf R_{WB}$; $\mathbf v_B$.
- Outputs: $\mathbf v_W$.

```cpp
Eigen::Vector3d rotateBaseVectorToWorld( const Eigen::Matrix3d & rotation,
                                         const Eigen::Vector3d & vector )
{


    // pseudo-code:
    // v_W = R_WB * v_B
}
```

An overload of block 4 for callers that already hold $\mathbf R_{WB}$ (block 3b).

## 2b. Rotate a W vector into the base frame

<a id="rotateworldvectortobase-pseudocode"></a>

Reference: Gap (ZYX convention of 00.01, no labelled equation yet) · [`terrain_aware_legged_mpc::rotateWorldVectorToBase()`](../src/FrameRotations.cpp#L123) · Exact.

$$
\mathbf v_B = \mathbf R_{WB}^\top\,\mathbf v_W
$$

- Inputs: the base orientation quaternion; $\mathbf v_W$.
- Outputs: $\mathbf v_B$.

```cpp
Eigen::Vector3d rotateWorldVectorToBase( const Eigen::Quaterniond & orientation,
                                         const Eigen::Vector3d &    vector )
{


    // pseudo-code:
    // v_B = R_WB( quaternion )^T * v_W
}
```

The reverse of block 4; no caller in the node yet (a `twist_frame: world` estimator would need it).

## Sources

- R. M. Murray, Z. Li, S. S. Sastry, A Mathematical Introduction to Robotic Manipulation, CRC Press, 1994, Ch. 2 (rotations and Euler angles).
- EECE555x_Project_Diagrams, `equations_reference/00_foundations/01_notation_and_frames.md`.

## Notes

- Moved from `MessageConversions.md` blocks 3 to 4b on Dec 7th, 2026: these blocks are mathematics on Eigen types and read no message, so they belong to the ROS-free core (`mpc_core`); the math and pseudocode are unchanged.
