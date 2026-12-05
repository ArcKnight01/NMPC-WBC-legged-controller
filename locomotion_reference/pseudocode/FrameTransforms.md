# FrameTransforms

[`FrameTransforms.hpp`](../include/locomotion_reference/FrameTransforms.hpp)

![Locomotion Reference](../../docs/diagrams/components/Locomotion_Reference/locomotion_reference.svg)

## 1. Keep only the heading of the base orientation

$$
\psi = \operatorname{atan2}(R_{10}, R_{00})
$$

$$
q_\psi = R_z(\psi)
$$

- Inputs: $q$, base orientation in the odom frame, with rotation matrix $R$.
- Outputs: $q_\psi$, the yaw-only orientation of the level heading frame.

<!-- CODE src/FrameTransforms.cpp computeHeadingOrientation -->

```cpp
Eigen::Quaterniond computeHeadingOrientation( const Eigen::Quaterniond & orientation )
{


    // pseudo-code:
    // R     = rotation matrix of the orientation
    // psi   = atan2( R_10, R_00 )                      yaw: the heading of the body x axis in the world xy plane
    // q_psi = rotation about z by psi


    const Eigen::Matrix3d R   = orientation.toRotationMatrix();
    const double          yaw = std::atan2( R( 1, 0 ), R( 0, 0 ) );


    return Eigen::Quaterniond( Eigen::AngleAxisd( yaw, Eigen::Vector3d::UnitZ() ) );
}
```

$\psi$ is the direction of the body $x$ axis projected on the world $xy$ plane, so roll and pitch do not tilt the planned footholds.

## 2. Express a frame point in the world

$$
\mathbf x_w = \mathbf p + R(q)\,\mathbf x
$$

- Inputs: $\mathbf p$ (m), frame origin in the world; $q$, frame orientation; $\mathbf x$ (m), the point in the frame.
- Outputs: $\mathbf x_w$ (m), the point in the world.

<!-- CODE src/FrameTransforms.cpp computeWorldPosition -->

```cpp
Eigen::Vector3d computeWorldPosition( const Eigen::Vector3d &    framePosition,
                                      const Eigen::Quaterniond & frameOrientation,
                                      const Eigen::Vector3d &    positionInFrame )
{


    // pseudo-code:
    // p_world = p_frame + R_frame p_in_frame


    return framePosition + frameOrientation * positionInFrame;
}
```

Used with the heading orientation for the footholds and with the base orientation for the measured foot positions.

## 3. Express a world point in a frame

$$
\mathbf x = R(q)^{-1}(\mathbf x_w - \mathbf p)
$$

- Inputs: $\mathbf p$ (m), frame origin in the world; $q$, frame orientation; $\mathbf x_w$ (m), the point in the world.
- Outputs: $\mathbf x$ (m), the point in the frame.

<!-- CODE src/FrameTransforms.cpp computeFramePosition -->

```cpp
Eigen::Vector3d computeFramePosition( const Eigen::Vector3d &    framePosition,
                                      const Eigen::Quaterniond & frameOrientation,
                                      const Eigen::Vector3d &    worldPosition )
{


    // pseudo-code:
    // p_in_frame = inverse( R_frame ) ( p_world - p_frame )


    return frameOrientation.inverse() * ( worldPosition - framePosition );
}
```

The inverse of block 2; the swing leg controller uses it to turn a world foot target into an inverse kinematics target in the base frame.

## Sources

- K. M. Lynch, F. C. Park, *Modern Robotics*, Cambridge University Press, 2017, chapter 3.

## Notes

- $q$ is unit length (it comes from odometry), so its inverse is its conjugate.
