"""
Created on Tue Dec 01 05:49:15 2026

Contact-aided error-state EKF for quadruped base state estimation.

Follows the structure of Bloesch et al., "State Estimation for Legged Robots:
Consistent Fusion of Leg Kinematics and IMU" (RSS 2012):

* Prediction: the IMU (accelerometer + gyroscope) propagates the base state.
* Correction: forward-kinematics foot positions (from joint encoders) correct it.
* Stance feet are modelled as stationary in the world frame ("zero foot
  velocity"); swing feet are free.
* Optional (OrientationSource): the IMU's own orientation output corrects
  roll and pitch (IMU_TILT, through the gravity direction in the base frame)
  or the full orientation (IMU_FULL), as a measurement update with noise
  ``orientation_noise``. FILTER (the default) uses it only at start-up.

All functions are ROS-independent and operate on NumPy arrays.

Nominal state
-------------
p    : base position in the world frame, (3,)
v    : base velocity in the world frame, (3,)
R    : base orientation, R = R_world_base, (3, 3)
d    : foot positions in the world frame, rows ordered FL, FR, RL, RR, (4, 3)
b_a  : accelerometer bias, (3,)
b_g  : gyroscope bias, (3,)

Error state (27)
----------------
[dp, dv, dtheta, dd_FL, dd_FR, dd_RL, dd_RR, db_a, db_g], with the rotation
error defined on the right: R = R_hat * Exp(dtheta).

@author: Andrew Schwebel
"""

from __future__ import annotations

from dataclasses import dataclass, replace
from enum import Enum

import numpy as np

from state_estimation.robot_model.go2_constants import NUM_FEET   # the foot count (and leg order) come from the robot model


GRAVITY       = 9.81                                 # m/s^2: standard gravity magnitude; the node's gravity parameter overrides it
GRAVITY_WORLD = np.array( [ 0.0, 0.0, -GRAVITY ] )   # g in the world frame (z up), m/s^2

IDX_P     = slice( 0, 3 )
IDX_V     = slice( 3, 6 )
IDX_TH    = slice( 6, 9 )
IDX_D     = slice( 9, 21 )
IDX_BA    = slice( 21, 24 )
IDX_BG    = slice( 24, 27 )
ERROR_DIM = 27
WORLD_UP  = np.array( [ 0.0, 0.0, 1.0 ] )


class OrientationSource( str, Enum ):
    """Where the base orientation comes from after start-up.

    FILTER   : gyro integration corrected by the leg kinematics only (the IMU orientation is used at start-up).
    IMU_TILT : also a measurement update with the IMU's roll and pitch (the gravity direction); heading stays the filter's.
    IMU_FULL : also a measurement update with the IMU's full orientation, heading included.
    """

    FILTER   = "filter"
    IMU_TILT = "imu_tilt"
    IMU_FULL = "imu_full"

    def __str__( self ) -> str:
        """
        Return the parameter string.

        Returns
        -------
        str
            The enum value, as the ROS parameter spells it.
        """


        # pseudo-code:
        # string = value


        return self.value


@dataclass( frozen = True )
class EkfNoise:
    """Noise and initial-uncertainty parameters (all standard deviations).

    Attributes
    ----------
    accel_noise : float
        Accelerometer white noise, m/s^2/sqrt(Hz).
    gyro_noise : float
        Gyroscope white noise, rad/s/sqrt(Hz).
    accel_bias_walk : float
        Accelerometer bias random walk, m/s^3/sqrt(Hz).
    gyro_bias_walk : float
        Gyroscope bias random walk, rad/s^2/sqrt(Hz).
    foot_stance_walk : float
        How far a stance foot may drift (slip), m/sqrt(s). Raise on sand.
    foot_swing_walk : float
        Swing-foot drift, m/sqrt(s). Large, so swing feet carry no information.
    position_walk : float
        Small base-position process noise for numerical conditioning, m/sqrt(s).
    kinematics_noise : float
        Forward-kinematics foot-position measurement noise, m.
    orientation_noise : float
        IMU orientation measurement noise (OrientationSource IMU_TILT and IMU_FULL), rad per axis.
    init_velocity, init_roll_pitch, init_yaw, init_foot, init_accel_bias,
    init_gyro_bias, init_position : float
        Initial standard deviations for the corresponding states.
    """

    accel_noise       : float = 0.1
    gyro_noise        : float = 0.01
    accel_bias_walk   : float = 0.001
    gyro_bias_walk    : float = 0.0001
    foot_stance_walk  : float = 0.01
    foot_swing_walk   : float = 100.0
    position_walk     : float = 1e-4
    kinematics_noise  : float = 0.01
    orientation_noise : float = 0.01
    init_position     : float = 0.01
    init_velocity     : float = 0.1
    init_roll_pitch   : float = 0.1
    init_yaw          : float = 0.01
    init_foot         : float = 0.02
    init_accel_bias   : float = 0.1
    init_gyro_bias    : float = 0.01


@dataclass( frozen = True )
class EkfState:
    """Nominal state plus error-state covariance.

    Attributes
    ----------
    position : np.ndarray
        p, base position in the world frame, (3,).
    velocity : np.ndarray
        v, base velocity in the world frame, (3,).
    rotation : np.ndarray
        R = R_world_base, (3, 3).
    foot_positions : np.ndarray
        d, foot positions in the world frame, (4, 3), rows FL, FR, RL, RR.
    accel_bias : np.ndarray
        b_a, (3,).
    gyro_bias : np.ndarray
        b_g, (3,).
    covariance : np.ndarray
        P, error-state covariance, (27, 27).
    """

    position       : np.ndarray
    velocity       : np.ndarray
    rotation       : np.ndarray
    foot_positions : np.ndarray
    accel_bias     : np.ndarray
    gyro_bias      : np.ndarray
    covariance     : np.ndarray


# ---------------------------------------------------------------------------
# Building blocks: rotation math
# ---------------------------------------------------------------------------


def compute_skew( vector : np.ndarray ) -> np.ndarray:
    """
    Compute the skew-symmetric matrix [w]x such that [w]x u = w x u.

    Parameters
    ----------
    vector : array_like, shape (3,)
        w.

    Returns
    -------
    ndarray, shape (3, 3)
        [w]x.
    """


    # pseudo-code:
    # [w]x = [ [ 0, -z, y ], [ z, 0, -x ], [ -y, x, 0 ] ]


    x, y, z = vector


    return np.array( [ [ 0.0, -z, y ], [ z, 0.0, -x ], [ -y, x, 0.0 ] ] )


def compute_so3_exp( rotation_vector : np.ndarray ) -> np.ndarray:
    """
    Map a rotation vector to a rotation matrix (Rodrigues' formula).

    Parameters
    ----------
    rotation_vector : array_like, shape (3,)
        phi.

    Returns
    -------
    ndarray, shape (3, 3)
        Exp(phi).
    """


    # pseudo-code:
    # theta = |phi|; Exp(phi) = I + sin(theta)/theta [phi]x
    #                          + (1 - cos(theta))/theta^2 [phi]x^2


    theta   = float( np.linalg.norm( rotation_vector ) )
    phi_hat = compute_skew( rotation_vector )
    if theta < 1e-8:
        return np.eye( 3 ) + phi_hat


    return ( np.eye( 3 )
             + ( np.sin( theta ) / theta ) * phi_hat
             + ( ( 1.0 - np.cos( theta ) ) / theta**2 ) * ( phi_hat @ phi_hat ) )


def compute_so3_log( rotation : np.ndarray ) -> np.ndarray:
    """
    Map a rotation matrix to its rotation vector (inverse of compute_so3_exp).

    Parameters
    ----------
    rotation : array_like, shape (3, 3)
        R.

    Returns
    -------
    ndarray, shape (3,)
        phi = Log(R), |phi| <= pi.
    """


    # pseudo-code:
    # theta = arccos( ( trace(R) - 1 ) / 2 )
    # phi = theta / ( 2 sin(theta) ) * [ R32 - R23, R13 - R31, R21 - R12 ]   (small theta: 1/2 [ ... ])
    #
    # robust alternative near theta = pi: take the axis from the eigenvector of R for eigenvalue 1


    theta = float( np.arccos( np.clip( 0.5 * ( np.trace( rotation ) - 1.0 ), -1.0, 1.0 ) ) )
    axis  = np.array( [ rotation[ 2, 1 ] - rotation[ 1, 2 ], rotation[ 0, 2 ] - rotation[ 2, 0 ], rotation[ 1, 0 ] - rotation[ 0, 1 ] ] )
    if theta < 1e-8:
        return 0.5 * axis


    return theta / ( 2.0 * np.sin( theta ) ) * axis


def compute_orthonormalized_rotation( rotation : np.ndarray ) -> np.ndarray:
    """
    Project a nearly orthonormal matrix back onto SO(3).

    Parameters
    ----------
    rotation : array_like, shape (3, 3)
        R, possibly with small numerical drift.

    Returns
    -------
    ndarray, shape (3, 3)
        Closest rotation matrix to R.
    """


    # pseudo-code:
    # R = U S V^T  ->  U V^T, with the sign fixed so det = +1


    u, _, vt   = np.linalg.svd( rotation )
    correction = np.diag( [ 1.0, 1.0, np.sign( np.linalg.det( u @ vt ) ) ] )


    return u @ correction @ vt


def compute_rotation_from_quaternion( quaternion_wxyz : np.ndarray ) -> np.ndarray:
    """
    Convert a unit quaternion (w, x, y, z) to a rotation matrix.

    Parameters
    ----------
    quaternion_wxyz : array_like, shape (4,)
        Normalized internally.

    Returns
    -------
    ndarray, shape (3, 3)
        R.
    """


    # pseudo-code:
    # q = q / |q|
    # R = standard quaternion-to-matrix formula


    w, x, y, z = np.asarray( quaternion_wxyz, dtype = float ) / np.linalg.norm( quaternion_wxyz )


    return np.array( [ [ 1 - 2 * ( y * y + z * z ), 2 * ( x * y - w * z ),     2 * ( x * z + w * y ) ],
                       [ 2 * ( x * y + w * z ),     1 - 2 * ( x * x + z * z ), 2 * ( y * z - w * x ) ],
                       [ 2 * ( x * z - w * y ),     2 * ( y * z + w * x ),     1 - 2 * ( x * x + y * y ) ] ] )


def compute_quaternion_from_rotation( rotation : np.ndarray ) -> np.ndarray:
    """
    Convert a rotation matrix to a unit quaternion (w, x, y, z), w >= 0.

    Parameters
    ----------
    rotation : array_like, shape (3, 3)
        R.

    Returns
    -------
    ndarray, shape (4,)
        q.
    """


    # pseudo-code:
    # branch on the largest of trace(R), R00, R11, R22 (Shepperd's method)
    # q = q / |q| ; q = -q if w < 0


    m     = rotation
    trace = m[ 0, 0 ] + m[ 1, 1 ] + m[ 2, 2 ]
    if trace > 0.0:
        s = 2.0 * np.sqrt( trace + 1.0 )
        q = [ 0.25 * s, ( m[ 2, 1 ] - m[ 1, 2 ] ) / s, ( m[ 0, 2 ] - m[ 2, 0 ] ) / s, ( m[ 1, 0 ] - m[ 0, 1 ] ) / s ]
    elif m[ 0, 0 ] > m[ 1, 1 ] and m[ 0, 0 ] > m[ 2, 2 ]:
        s = 2.0 * np.sqrt( 1.0 + m[ 0, 0 ] - m[ 1, 1 ] - m[ 2, 2 ] )
        q = [ ( m[ 2, 1 ] - m[ 1, 2 ] ) / s, 0.25 * s, ( m[ 0, 1 ] + m[ 1, 0 ] ) / s, ( m[ 0, 2 ] + m[ 2, 0 ] ) / s ]
    elif m[ 1, 1 ] > m[ 2, 2 ]:
        s = 2.0 * np.sqrt( 1.0 + m[ 1, 1 ] - m[ 0, 0 ] - m[ 2, 2 ] )
        q = [ ( m[ 0, 2 ] - m[ 2, 0 ] ) / s, ( m[ 0, 1 ] + m[ 1, 0 ] ) / s, 0.25 * s, ( m[ 1, 2 ] + m[ 2, 1 ] ) / s ]
    else:
        s = 2.0 * np.sqrt( 1.0 + m[ 2, 2 ] - m[ 0, 0 ] - m[ 1, 1 ] )
        q = [ ( m[ 1, 0 ] - m[ 0, 1 ] ) / s, ( m[ 0, 2 ] + m[ 2, 0 ] ) / s, ( m[ 1, 2 ] + m[ 2, 1 ] ) / s, 0.25 * s ]


    q  = np.array( q )
    q /= np.linalg.norm( q )


    return q if q[ 0 ] >= 0.0 else -q


def get_foot_slice( foot_index : int ) -> slice:
    """
    Get the error-state slice for one foot's position.

    Parameters
    ----------
    foot_index : int
        0..3 for FL, FR, RL, RR.

    Returns
    -------
    slice
        Slice into the 27-dim error state.
    """


    # pseudo-code:
    # start = 9 + 3 i ; slice = [ start, start + 3 )


    start = IDX_D.start + 3 * foot_index


    return slice( start, start + 3 )


# ---------------------------------------------------------------------------
# Initialization
# ---------------------------------------------------------------------------


def get_initial_state( rotation : np.ndarray, foot_positions_body : np.ndarray, noise : EkfNoise ) -> EkfState:
    """
    Build the initial state from the IMU orientation and leg kinematics.

    The world origin is placed directly under the base, with the feet at
    height zero.

    Parameters
    ----------
    rotation : array_like, shape (3, 3)
        Initial R_world_base from the IMU.
    foot_positions_body : array_like, shape (4, 3)
        Foot positions in the base frame from forward kinematics.
    noise : EkfNoise
        Supplies the initial standard deviations.

    Returns
    -------
    EkfState
        Initial state.
    """


    # pseudo-code:
    # offset_i = R s_i ; height = -mean(offset_i,z) ; p = [0, 0, height]


    offsets_world  = foot_positions_body @ rotation.T
    position       = np.array( [ 0.0, 0.0, -float( np.mean( offsets_world[ :, 2 ] ) ) ] )
    foot_positions = position + offsets_world


    std           = np.zeros( ERROR_DIM )
    std[ IDX_P ]  = noise.init_position
    std[ IDX_V ]  = noise.init_velocity
    std[ IDX_TH ] = [ noise.init_roll_pitch, noise.init_roll_pitch, noise.init_yaw ]
    std[ IDX_D ]  = noise.init_foot
    std[ IDX_BA ] = noise.init_accel_bias
    std[ IDX_BG ] = noise.init_gyro_bias


    return EkfState( position       = position,
                     velocity       = np.zeros( 3 ),
                     rotation       = compute_orthonormalized_rotation( rotation ),
                     foot_positions = foot_positions,
                     accel_bias     = np.zeros( 3 ),
                     gyro_bias      = np.zeros( 3 ),
                     covariance     = np.diag( std**2 ) )


def get_reinitialized_state( state : EkfState, rotation : np.ndarray, foot_positions_body : np.ndarray, noise : EkfNoise ) -> EkfState:
    """
    Rebuild the state from the IMU orientation and leg kinematics while no foot is in contact.

    With no stance foot nothing observes velocity, and pure IMU integration
    drifts quadratically with the accelerometer bias (about 0.1 m/s^2 in
    simulation: metres within seconds). That happens when the robot lies on
    the ground with limp legs before standing up, or is lifted. The caller
    applies this on every sample once no foot has been in stance for longer
    than a hold time: the state is initialized as by get_initial_state (zero
    velocity, base height from the kinematics with the feet at height zero,
    orientation from the IMU), but at the current horizontal position and with
    the bias estimates kept. The covariance is reset to the initial one, so
    the bias uncertainty grows back to its initial value as well.

    Parameters
    ----------
    state : EkfState
        Current state.
    rotation : array_like, shape (3, 3)
        R_world_base from the IMU.
    foot_positions_body : array_like, shape (4, 3)
        Foot positions in the base frame from forward kinematics.
    noise : EkfNoise
        Supplies the initial standard deviations.

    Returns
    -------
    EkfState
        Reinitialized state: position p0 + ( p_x, p_y, 0 ), velocity zero,
        rotation from the IMU, feet shifted like the position, biases of
        state, covariance of get_initial_state.
    """


    # pseudo-code:
    # x0 = get_initial_state( R, s, noise ) ; shift = [ p_x, p_y, 0 ]
    # p = p0 + shift ; d_i = d0_i + shift ; keep b_a, b_g


    initial = get_initial_state( rotation, foot_positions_body, noise )
    shift   = np.array( [ state.position[ 0 ], state.position[ 1 ], 0.0 ] )


    return replace( initial,
                    position       = initial.position + shift,
                    foot_positions = initial.foot_positions + shift,
                    accel_bias     = state.accel_bias,
                    gyro_bias      = state.gyro_bias )


# ---------------------------------------------------------------------------
# Prediction (IMU)
# ---------------------------------------------------------------------------


def compute_process_jacobian( state : EkfState, accel_corrected : np.ndarray, gyro_corrected : np.ndarray, dt : float ) -> np.ndarray:
    """
    Linearize the discrete IMU propagation with respect to the error state.

    Parameters
    ----------
    state : EkfState
        State before propagation.
    accel_corrected : array_like, shape (3,)
        a_hat = a_meas - b_a, body frame.
    gyro_corrected : array_like, shape (3,)
        w_hat = w_meas - b_g, body frame.
    dt : float
        Time step, s.

    Returns
    -------
    ndarray, shape (27, 27)
        F.
    """


    # pseudo-code:
    # dp' = dp + dv dt - 1/2 R [a_hat]x dtheta dt^2 - 1/2 R db_a dt^2
    # dv' = dv - R [a_hat]x dtheta dt - R db_a dt
    # dtheta' = Exp(w_hat dt)^T dtheta - db_g dt
    # dd', db' unchanged


    rot        = state.rotation
    rot_a_skew = rot @ compute_skew( accel_corrected )


    jac                   = np.eye( ERROR_DIM )
    jac[ IDX_P, IDX_V ]   = np.eye( 3 ) * dt
    jac[ IDX_P, IDX_TH ]  = -0.5 * rot_a_skew * dt**2
    jac[ IDX_P, IDX_BA ]  = -0.5 * rot * dt**2
    jac[ IDX_V, IDX_TH ]  = -rot_a_skew * dt
    jac[ IDX_V, IDX_BA ]  = -rot * dt
    jac[ IDX_TH, IDX_TH ] = compute_so3_exp( gyro_corrected * dt ).T
    jac[ IDX_TH, IDX_BG ] = -np.eye( 3 ) * dt


    return jac


def compute_process_noise( contact_flags : np.ndarray, dt : float, noise : EkfNoise ) -> np.ndarray:
    """
    Compute the discrete process-noise covariance Q.

    Parameters
    ----------
    contact_flags : array_like of bool, shape (4,)
        True for stance feet, order FL, FR, RL, RR.
    dt : float
        Time step, s.
    noise : EkfNoise
        Noise parameters.

    Returns
    -------
    ndarray, shape (27, 27)
        Q.
    """


    # pseudo-code:
    # Q = diag(sigma^2 dt); stance feet get a small sigma (zero foot velocity),
    # swing feet a huge one (free to move)


    variances           = np.zeros( ERROR_DIM )
    variances[ IDX_P ]  = noise.position_walk**2 * dt
    variances[ IDX_V ]  = noise.accel_noise**2 * dt
    variances[ IDX_TH ] = noise.gyro_noise**2 * dt
    for foot_index in range( NUM_FEET ):
        sigma = noise.foot_stance_walk if contact_flags[ foot_index ] else noise.foot_swing_walk
        variances[ get_foot_slice( foot_index ) ] = sigma**2 * dt
    variances[ IDX_BA ] = noise.accel_bias_walk**2 * dt
    variances[ IDX_BG ] = noise.gyro_bias_walk**2 * dt


    return np.diag( variances )


def compute_predicted_covariance( covariance : np.ndarray, jacobian : np.ndarray, process_noise : np.ndarray ) -> np.ndarray:
    """
    Compute the predicted error-state covariance.

    Parameters
    ----------
    covariance : array_like, shape (27, 27)
        P at time k.
    jacobian : array_like, shape (27, 27)
        F.
    process_noise : array_like, shape (27, 27)
        Q.

    Returns
    -------
    ndarray, shape (27, 27)
        P' = F P F^T + Q, symmetrized.
    """


    # pseudo-code:
    # P' = F P F^T + Q ; P' = ( P' + P'^T ) / 2


    predicted = jacobian @ covariance @ jacobian.T + process_noise


    return 0.5 * ( predicted + predicted.T )


def apply_imu_prediction( state          : EkfState,
                          accel_measured : np.ndarray,
                          gyro_measured  : np.ndarray,
                          contact_flags  : np.ndarray,
                          dt             : float,
                          noise          : EkfNoise,
                          gravity        : float = GRAVITY ) -> EkfState:
    """
    Apply the IMU motion model: propagate the state with one IMU sample.

    Parameters
    ----------
    state : EkfState
        State at time k.
    accel_measured : array_like, shape (3,)
        Accelerometer specific force, body frame.
    gyro_measured : array_like, shape (3,)
        Gyroscope angular rate, body frame.
    contact_flags : array_like of bool, shape (4,)
        True for stance feet.
    dt : float
        Time step, s.
    noise : EkfNoise
        Noise parameters.
    gravity : float
        Gravity magnitude |g|, m/s^2; g = ( 0, 0, -|g| ) in the world frame (z up).

    Returns
    -------
    EkfState
        Predicted state at time k+1.
    """


    # pseudo-code:
    # g = ( 0, 0, -|g| ) ; a_hat = a_m - b_a ; w_hat = w_m - b_g ; a_world = R a_hat + g
    # p' = p + v dt + 1/2 a_world dt^2 ; v' = v + a_world dt ; R' = R Exp(w_hat dt)
    # P' = F P F^T + Q


    accel_corrected = accel_measured - state.accel_bias
    gyro_corrected  = gyro_measured - state.gyro_bias
    accel_world     = state.rotation @ accel_corrected + np.array( [ 0.0, 0.0, -gravity ] )


    jac           = compute_process_jacobian( state, accel_corrected, gyro_corrected, dt )
    process_noise = compute_process_noise( contact_flags, dt, noise )
    covariance    = compute_predicted_covariance( state.covariance, jac, process_noise )


    return replace( state,
                    position   = state.position + state.velocity * dt + 0.5 * accel_world * dt**2,
                    velocity   = state.velocity + accel_world * dt,
                    rotation   = state.rotation @ compute_so3_exp( gyro_corrected * dt ),
                    covariance = covariance )


# ---------------------------------------------------------------------------
# Rolling feet (nominal-state adjustment before each step)
# ---------------------------------------------------------------------------


def compute_rolled_foot_positions( foot_positions              : np.ndarray,
                                   rotation                    : np.ndarray,
                                   foot_center_velocities_body : np.ndarray,
                                   contact_flags               : np.ndarray,
                                   dt                          : float ) -> np.ndarray:
    """
    Compute the stance-foot positions after the foot spheres roll for one step.

    Parameters
    ----------
    foot_positions : array_like, shape (4, 3)
        d, foot positions in the world frame, m.
    rotation : array_like, shape (3, 3)
        R = R_world_base.
    foot_center_velocities_body : array_like, shape (4, 3)
        v_c, rolling foot-sphere centre velocities, base axes, m/s.
    contact_flags : array_like of bool, shape (4,)
        True for stance feet; swing feet are left unchanged.
    dt : float
        Time step, s.

    Returns
    -------
    ndarray, shape (4, 3)
        d_i + R v_c,i dt for stance feet, d_i for swing feet.
    """


    # pseudo-code:
    # d_i' = d_i + R v_c,i dt   if foot i is in stance
    # d_i' = d_i                otherwise


    return foot_positions + np.where( contact_flags[ :, None ], ( foot_center_velocities_body @ rotation.T ) * dt, 0.0 )


def apply_rolling_foot_motion( state                       : EkfState,
                               foot_center_velocities_body : np.ndarray,
                               contact_flags               : np.ndarray,
                               dt                          : float ) -> EkfState:
    """
    Apply the rolling-foot motion to the nominal stance-foot positions.

    The filter models a stance foot as fixed in the world, but the point the
    kinematics measure is the centre of the foot sphere, which moves when the
    sphere rolls. Moving the nominal foot positions by the pure-rolling
    velocity before each step removes the resulting distance under-read. Only
    the nominal state changes; the covariance and Jacobians do not.

    Parameters
    ----------
    state : EkfState
        Current state.
    foot_center_velocities_body : array_like, shape (4, 3)
        v_c, rolling foot-sphere centre velocities, base axes, m/s.
    contact_flags : array_like of bool, shape (4,)
        True for stance feet.
    dt : float
        Time step, s.

    Returns
    -------
    EkfState
        State with the stance feet moved by R v_c dt.
    """


    # pseudo-code:
    # d' = compute_rolled_foot_positions( d, R, v_c, contact, dt )


    foot_positions = compute_rolled_foot_positions( state.foot_positions, state.rotation, foot_center_velocities_body, contact_flags, dt )


    return replace( state, foot_positions = foot_positions )


# ---------------------------------------------------------------------------
# Correction (leg kinematics)
# ---------------------------------------------------------------------------


def compute_predicted_foot_positions_body( state : EkfState ) -> np.ndarray:
    """
    Predict the forward-kinematics measurement from the state.

    Parameters
    ----------
    state : EkfState
        Current state.

    Returns
    -------
    ndarray, shape (4, 3)
        s_hat_i = R^T (d_i - p) for each foot.
    """


    # pseudo-code:
    # s_hat_i = R^T ( d_i - p )


    return ( state.foot_positions - state.position ) @ state.rotation


def compute_measurement_jacobian( state : EkfState ) -> np.ndarray:
    """
    Linearize the foot-position measurement with respect to the error state.

    Parameters
    ----------
    state : EkfState
        Current state.

    Returns
    -------
    ndarray, shape (12, 27)
        H.
    """


    # pseudo-code:
    # s_i = R^T (d_i - p), R = R_hat Exp(dtheta)
    # ds_i = -R^T dp + [s_hat_i]x dtheta + R^T dd_i


    rot_t     = state.rotation.T
    predicted = compute_predicted_foot_positions_body( state )


    jac = np.zeros( ( 3 * NUM_FEET, ERROR_DIM ) )
    for foot_index in range( NUM_FEET ):
        rows                                      = slice( 3 * foot_index, 3 * foot_index + 3 )
        jac[ rows, IDX_P ]                        = -rot_t
        jac[ rows, IDX_TH ]                       = compute_skew( predicted[ foot_index ] )
        jac[ rows, get_foot_slice( foot_index ) ] = rot_t


    return jac


def compute_kinematics_residual( state : EkfState, foot_positions_body_measured : np.ndarray ) -> np.ndarray:
    """
    Compute the stacked foot-position residual.

    Parameters
    ----------
    state : EkfState
        Predicted state.
    foot_positions_body_measured : array_like, shape (4, 3)
        Foot positions in the base frame from forward kinematics.

    Returns
    -------
    ndarray, shape (12,)
        r = s_meas - s_hat, stacked FL, FR, RL, RR.
    """


    # pseudo-code:
    # r = vec( s_meas - s_hat )


    return ( foot_positions_body_measured - compute_predicted_foot_positions_body( state ) ).reshape( -1 )


def compute_kalman_gain( covariance : np.ndarray, jacobian : np.ndarray, measurement_noise : np.ndarray ) -> np.ndarray:
    """
    Compute the Kalman gain.

    Parameters
    ----------
    covariance : array_like, shape (27, 27)
        Predicted covariance P.
    jacobian : array_like, shape (12, 27)
        Measurement Jacobian H.
    measurement_noise : array_like, shape (12, 12)
        N.

    Returns
    -------
    ndarray, shape (27, 12)
        K.
    """


    # pseudo-code:
    # S = H P H^T + N
    # K = P H^T inverse(S)
    #
    # robust alternative: K = solve( S, H P ).T  (S and P symmetric)


    innovation_cov = jacobian @ covariance @ jacobian.T + measurement_noise


    return covariance @ jacobian.T @ np.linalg.inv( innovation_cov )


def compute_joseph_covariance( covariance : np.ndarray, gain : np.ndarray, jacobian : np.ndarray, measurement_noise : np.ndarray ) -> np.ndarray:
    """
    Compute the updated covariance in Joseph form.

    Parameters
    ----------
    covariance : array_like, shape (27, 27)
        Predicted covariance P.
    gain : array_like, shape (27, 12)
        K.
    jacobian : array_like, shape (12, 27)
        H.
    measurement_noise : array_like, shape (12, 12)
        N.

    Returns
    -------
    ndarray, shape (27, 27)
        Updated covariance.
    """


    # pseudo-code:
    # P = (I - K H) P (I - K H)^T + K N K^T   (Joseph form)


    i_kh = np.eye( ERROR_DIM ) - gain @ jacobian


    return i_kh @ covariance @ i_kh.T + gain @ measurement_noise @ gain.T


def update_state_with_error( state : EkfState, error : np.ndarray, covariance : np.ndarray ) -> EkfState:
    """
    Inject an estimated error-state correction into the nominal state.

    Parameters
    ----------
    state : EkfState
        State before injection.
    error : array_like, shape (27,)
        dx.
    covariance : array_like, shape (27, 27)
        Updated covariance.

    Returns
    -------
    EkfState
        Corrected state.
    """


    # pseudo-code:
    # p += dp ; v += dv ; R = R Exp(dtheta) ; d += dd ; b += db


    return replace( state,
                    position       = state.position + error[ IDX_P ],
                    velocity       = state.velocity + error[ IDX_V ],
                    rotation       = compute_orthonormalized_rotation( state.rotation @ compute_so3_exp( error[ IDX_TH ] ) ),
                    foot_positions = state.foot_positions + error[ IDX_D ].reshape( NUM_FEET, 3 ),
                    accel_bias     = state.accel_bias + error[ IDX_BA ],
                    gyro_bias      = state.gyro_bias + error[ IDX_BG ],
                    covariance     = 0.5 * ( covariance + covariance.T ) )


def update_state_with_kinematics( state : EkfState, foot_positions_body_measured : np.ndarray, noise : EkfNoise ) -> EkfState:
    """
    Correct the state with forward-kinematics foot positions (measurement update).

    Parameters
    ----------
    state : EkfState
        Predicted state.
    foot_positions_body_measured : array_like, shape (4, 3)
        Foot positions in the base frame from forward kinematics.
    noise : EkfNoise
        Noise parameters.

    Returns
    -------
    EkfState
        Corrected state.
    """


    # pseudo-code:
    # r = s_meas - s_hat ; S = H P H^T + N ; K = P H^T S^-1 ; dx = K r
    # P = (I - K H) P (I - K H)^T + K N K^T   (Joseph form)


    residual   = compute_kinematics_residual( state, foot_positions_body_measured )
    jac        = compute_measurement_jacobian( state )
    meas_noise = np.eye( 3 * NUM_FEET ) * noise.kinematics_noise**2


    gain       = compute_kalman_gain( state.covariance, jac, meas_noise )
    error      = gain @ residual
    covariance = compute_joseph_covariance( state.covariance, gain, jac, meas_noise )


    return update_state_with_error( state, error, covariance )


# ---------------------------------------------------------------------------
# Correction (IMU orientation output)
# ---------------------------------------------------------------------------


def compute_tilt_residual( state : EkfState, rotation_measured : np.ndarray ) -> np.ndarray:
    """
    Compute the tilt residual: the measured minus the predicted world up direction in the base frame.

    Parameters
    ----------
    state : EkfState
        Predicted state.
    rotation_measured : array_like, shape (3, 3)
        R_m = R_world_base from the IMU's orientation output.

    Returns
    -------
    ndarray, shape (3,)
        r = R_m^T e_z - R_hat^T e_z. It does not depend on either heading.
    """


    # pseudo-code:
    # r = R_m^T e_z - R_hat^T e_z


    return rotation_measured.T @ WORLD_UP - state.rotation.T @ WORLD_UP


def compute_tilt_jacobian( state : EkfState ) -> np.ndarray:
    """
    Linearize the tilt measurement with respect to the error state.

    Parameters
    ----------
    state : EkfState
        Current state.

    Returns
    -------
    ndarray, shape (3, 27)
        H, nonzero only in the rotation-error columns: [u]x with u = R_hat^T e_z.
    """


    # pseudo-code:
    # u = R^T e_z, R = R_hat Exp(dtheta):  u ~ Exp(-dtheta) u_hat ~ u_hat + [u_hat]x dtheta
    # H_theta = [u_hat]x  (rank 2: a rotation about u, the heading, is not observed)


    jac              = np.zeros( ( 3, ERROR_DIM ) )
    jac[ :, IDX_TH ] = compute_skew( state.rotation.T @ WORLD_UP )


    return jac


def compute_orientation_residual( state : EkfState, rotation_measured : np.ndarray ) -> np.ndarray:
    """
    Compute the full orientation residual in the right (base-frame) error convention.

    Parameters
    ----------
    state : EkfState
        Predicted state.
    rotation_measured : array_like, shape (3, 3)
        R_m = R_world_base from the IMU's orientation output.

    Returns
    -------
    ndarray, shape (3,)
        r = Log( R_hat^T R_m ).
    """


    # pseudo-code:
    # R_m = R_hat Exp(dtheta)  =>  r = Log( R_hat^T R_m )


    return compute_so3_log( state.rotation.T @ rotation_measured )


def compute_orientation_jacobian() -> np.ndarray:
    """
    Get the Jacobian of the full orientation measurement with respect to the error state.

    Returns
    -------
    ndarray, shape (3, 27)
        H = [ 0  0  I  0 ... ] (identity in the rotation-error columns).
    """


    # pseudo-code:
    # r = dtheta  =>  H_theta = I


    jac              = np.zeros( ( 3, ERROR_DIM ) )
    jac[ :, IDX_TH ] = np.eye( 3 )


    return jac


def update_state_with_measurement( state : EkfState, residual : np.ndarray, jacobian : np.ndarray, measurement_noise : np.ndarray ) -> EkfState:
    """
    Correct the state with one linearized measurement (generic EKF update, Joseph form).

    Parameters
    ----------
    state : EkfState
        Predicted state.
    residual : array_like, shape (m,)
        r = z - h( x_hat ).
    jacobian : array_like, shape (m, 27)
        H.
    measurement_noise : array_like, shape (m, m)
        N.

    Returns
    -------
    EkfState
        Corrected state.
    """


    # pseudo-code:
    # K = P H^T ( H P H^T + N )^-1 ; dx = K r ; P = (I - K H) P (I - K H)^T + K N K^T ; inject dx


    gain       = compute_kalman_gain( state.covariance, jacobian, measurement_noise )
    error      = gain @ residual
    covariance = compute_joseph_covariance( state.covariance, gain, jacobian, measurement_noise )


    return update_state_with_error( state, error, covariance )


def update_state_with_imu_orientation( state             : EkfState,
                                       rotation_measured : np.ndarray,
                                       source            : OrientationSource,
                                       noise             : EkfNoise ) -> EkfState:
    """
    Correct the state with the IMU's orientation output, as chosen by `source`.

    The IMU orientation is folded in as a measurement with standard deviation
    ``noise.orientation_noise`` per axis, not copied into the state, so the
    covariance (and through it the velocity, position and gyro-bias
    estimates, which are correlated with the attitude) stays consistent.

    Parameters
    ----------
    state : EkfState
        Predicted state.
    rotation_measured : array_like, shape (3, 3)
        R_m = R_world_base from the IMU (world frame = the filter's world at start-up).
    source : OrientationSource
        FILTER: no update. IMU_TILT: roll and pitch only. IMU_FULL: the full orientation.
    noise : EkfNoise
        Supplies orientation_noise.

    Returns
    -------
    EkfState
        Corrected state (unchanged for FILTER).
    """


    # pseudo-code:
    # FILTER:   x
    # IMU_TILT: r = R_m^T e_z - R_hat^T e_z,  H_theta = [R_hat^T e_z]x
    # IMU_FULL: r = Log( R_hat^T R_m ),       H_theta = I
    # x = update_state_with_measurement( x, r, H, sigma^2 I )


    meas_noise = np.eye( 3 ) * noise.orientation_noise**2
    match source:
        case OrientationSource.FILTER:
            return state
        case OrientationSource.IMU_TILT:
            return update_state_with_measurement( state, compute_tilt_residual( state, rotation_measured ), compute_tilt_jacobian( state ), meas_noise )
        case OrientationSource.IMU_FULL:
            return update_state_with_measurement( state, compute_orientation_residual( state, rotation_measured ), compute_orientation_jacobian(), meas_noise )


# ---------------------------------------------------------------------------
# Top level
# ---------------------------------------------------------------------------


def update_state_estimate( state                        : EkfState,
                           accel_measured               : np.ndarray,
                           gyro_measured                : np.ndarray,
                           foot_positions_body_measured : np.ndarray,
                           contact_flags                : np.ndarray,
                           dt                           : float,
                           noise                        : EkfNoise,
                           rotation_measured            : np.ndarray | None = None,
                           orientation_source           : OrientationSource = OrientationSource.FILTER,
                           gravity                      : float             = GRAVITY ) -> EkfState:
    """
    Fold one IMU sample and one kinematics measurement into the state (one predict-correct cycle).

    Parameters
    ----------
    state : EkfState
        State at time k.
    accel_measured, gyro_measured : array_like, shape (3,)
        IMU sample, body frame.
    foot_positions_body_measured : array_like, shape (4, 3)
        Forward-kinematics foot positions, base frame.
    contact_flags : array_like of bool, shape (4,)
        True for stance feet.
    dt : float
        Time step, s.
    noise : EkfNoise
        Noise parameters.
    rotation_measured : array_like, shape (3, 3), optional
        R_m from the IMU's orientation output; used unless orientation_source is FILTER.
    orientation_source : OrientationSource
        FILTER (default: the IMU orientation is not used here), IMU_TILT or IMU_FULL.
    gravity : float
        Gravity magnitude |g|, m/s^2, passed to the prediction.

    Returns
    -------
    EkfState
        State at time k+1.
    """


    # pseudo-code:
    # x' = apply_imu_prediction( x, imu, |g| )
    # x  = update_state_with_kinematics( x', s_meas )
    # if orientation_source is not FILTER:  x = update_state_with_imu_orientation( x, R_m )


    predicted = apply_imu_prediction( state, accel_measured, gyro_measured, contact_flags, dt, noise, gravity )
    corrected = update_state_with_kinematics( predicted, foot_positions_body_measured, noise )
    if orientation_source == OrientationSource.FILTER or rotation_measured is None:
        return corrected


    return update_state_with_imu_orientation( corrected, rotation_measured, orientation_source, noise )


def get_body_linear_velocity( state : EkfState ) -> np.ndarray:
    """
    Get the base linear velocity in the base frame.

    Parameters
    ----------
    state : EkfState
        Current state.

    Returns
    -------
    ndarray, shape (3,)
        R^T v.
    """


    # pseudo-code:
    # v_b = R^T v


    return state.rotation.T @ state.velocity


def get_body_angular_velocity( state : EkfState, gyro_measured : np.ndarray ) -> np.ndarray:
    """
    Get the bias-corrected angular velocity in the base frame.

    Parameters
    ----------
    state : EkfState
        Current state.
    gyro_measured : array_like, shape (3,)
        Gyroscope sample, body frame.

    Returns
    -------
    ndarray, shape (3,)
        w_m - b_g.
    """


    # pseudo-code:
    # w_b = w_m - b_g


    return gyro_measured - state.gyro_bias
