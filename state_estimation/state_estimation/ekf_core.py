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

from state_estimation.contact import ( compute_predicted_foot_velocities_world, compute_slip_covariances, compute_slip_statistics,
                                       compute_valid_stance_flags, is_foot_slipping, is_foot_touching_down )
from state_estimation.robot_model.go2_constants import NUM_FEET   # the foot count (and leg order) come from the robot model


#: Standard gravity magnitude, m/s^2; the node's gravity parameter overrides it.
GRAVITY       = 9.81

#: Gravity vector in the world frame (z up), m/s^2, world frame.
GRAVITY_WORLD = np.array( [ 0.0, 0.0, -GRAVITY ] )

#: Slice of the base position error in the 27-dimensional error state.
IDX_P     = slice( 0, 3 )

#: Slice of the base velocity error in the error state.
IDX_V     = slice( 3, 6 )

#: Slice of the rotation error (roll, pitch, yaw components) in the error state.
IDX_TH    = slice( 6, 9 )

#: Slice of the four foot position errors (FL, FR, RL, RR, three each) in the error state.
IDX_D     = slice( 9, 21 )

#: Slice of the accelerometer bias error in the error state.
IDX_BA    = slice( 21, 24 )

#: Slice of the gyroscope bias error in the error state.
IDX_BG    = slice( 24, 27 )

#: Dimension of the error state and of the covariance P.
ERROR_DIM = 27

#: World vertical unit vector; its base-frame image R^T e_z forms the tilt residual, world frame.
WORLD_UP  = np.array( [ 0.0, 0.0, 1.0 ] )


class OrientationSource( str, Enum ):
    """Where the base orientation comes from after start-up.

    FILTER   : gyro integration corrected by the leg kinematics only (the IMU orientation is used at start-up).
    IMU_TILT : also a measurement update with the IMU's roll and pitch (the gravity direction); heading stays the filter's.
    IMU_FULL : also a measurement update with the IMU's full orientation, heading included.
    """

    #: Gyro integration corrected by the leg kinematics only; the IMU orientation is used at start-up.
    FILTER   = "filter"

    #: Adds a measurement update with the IMU roll and pitch; heading stays the filter's.
    IMU_TILT = "imu_tilt"

    #: Adds a measurement update with the full IMU orientation, heading included.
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
    foot_height_noise : float
        Stance-foot height pseudo-measurement noise (foot_height_measurement), m. Default 0.1: legubiao's task.info
        kalmanFilter footHeightSensorNoise 0.01, which its filter uses as a variance.
    init_velocity, init_roll_pitch, init_yaw, init_foot, init_accel_bias,
    init_gyro_bias, init_position : float
        Initial standard deviations for the corresponding states.
    """

    #: Accelerometer white noise, m/s^2/sqrt(Hz).
    accel_noise       : float = 0.1

    #: Gyroscope white noise, rad/s/sqrt(Hz).
    gyro_noise        : float = 0.01

    #: Accelerometer bias random walk, m/s^3/sqrt(Hz).
    accel_bias_walk   : float = 0.001

    #: Gyroscope bias random walk, rad/s^2/sqrt(Hz).
    gyro_bias_walk    : float = 0.0001

    #: Stance-foot drift (slip) allowance, m/sqrt(s); raise on sand.
    foot_stance_walk  : float = 0.01

    #: Swing-foot drift, m/sqrt(s); large, so swing feet carry no information.
    foot_swing_walk   : float = 100.0

    #: Small base-position process noise for numerical conditioning, m/sqrt(s).
    position_walk     : float = 1e-4

    #: Forward-kinematics foot-position measurement noise, m.
    kinematics_noise  : float = 0.01

    #: IMU orientation measurement noise (imu_tilt and imu_full), rad per axis.
    orientation_noise : float = 0.01

    #: Stance-foot height pseudo-measurement noise, m; legubiao's footHeightSensorNoise 0.01 is a variance.
    foot_height_noise : float = 0.1

    #: Initial standard deviation of the base position, m.
    init_position     : float = 0.01

    #: Initial standard deviation of the base velocity, m/s.
    init_velocity     : float = 0.1

    #: Initial standard deviation of roll and pitch, rad.
    init_roll_pitch   : float = 0.1

    #: Initial standard deviation of yaw, rad.
    init_yaw          : float = 0.01

    #: Initial standard deviation of each foot position, m.
    init_foot         : float = 0.02

    #: Initial standard deviation of the accelerometer bias, m/s^2.
    init_accel_bias   : float = 0.1

    #: Initial standard deviation of the gyroscope bias, rad/s.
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

    #: Base position p, m, world frame, shape (3,).
    position       : np.ndarray

    #: Base velocity v, m/s, world frame, shape (3,).
    velocity       : np.ndarray

    #: Base orientation R = R_world_base, shape (3, 3).
    rotation       : np.ndarray

    #: Foot positions d, m, world frame, shape (4, 3), rows FL, FR, RL, RR.
    foot_positions : np.ndarray

    #: Accelerometer bias b_a, m/s^2, base frame, shape (3,).
    accel_bias     : np.ndarray

    #: Gyroscope bias b_g, rad/s, base frame, shape (3,).
    gyro_bias      : np.ndarray

    #: Error-state covariance P, shape (27, 27), ordered by the IDX_ slices.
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


    # Reference: contract:se-rotation-exp
    # Companion: ../pseudocode/ekf_core.md#compute-so3-exp-pseudocode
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


    # Reference: contract:se-rotation-log
    # Companion: ../pseudocode/ekf_core.md#compute-so3-log-pseudocode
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


    # Reference: contract:se-quaternion-to-rotation
    # Companion: ../pseudocode/ekf_core.md#compute-rotation-from-quaternion-pseudocode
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


    # Reference: contract:se-rotation-to-quaternion
    # Companion: ../pseudocode/ekf_core.md#compute-quaternion-from-rotation-pseudocode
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


    # Reference: alg:se-get-initial-state
    # Companion: ../pseudocode/ekf_core.md#get-initial-state-pseudocode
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


    # Reference: alg:se-get-reinitialized-state
    # Companion: ../pseudocode/ekf_core.md#get-reinitialized-state-pseudocode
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


    # Reference: alg:se-compute-process-jacobian
    # Companion: ../pseudocode/ekf_core.md#compute-process-jacobian-pseudocode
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


    # Reference: alg:se-compute-process-noise
    # Companion: ../pseudocode/ekf_core.md#compute-process-noise-pseudocode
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


    # Reference: alg:se-compute-predicted-covariance
    # Companion: ../pseudocode/ekf_core.md#compute-predicted-covariance-pseudocode
    # pseudo-code:
    # P' = F P F^T + Q ; P' = ( P' + P'^T ) / 2


    predicted = jacobian @ covariance @ jacobian.T + process_noise


    return 0.5 * ( predicted + predicted.T )


# PROPOSED (implemented 2026-12-06, not wired; review): 03_state_estimation/01_inertial_prediction.md, "Covariance propagation"; inertial-prediction diagram block "Linearize Error Dynamics" (G_k w_k); 00_foundations/07_time_discretization.md, "Step 3"
def compute_noise_input_matrix( state : EkfState ) -> np.ndarray:
    """
    Proposed, not wired. Compute the noise input matrix G_c of the continuous error dynamics.

    The noise vector is w = [w_a, w_g, w_ba, w_bg, w_d_FL, w_d_FR, w_d_RL, w_d_RR]
    (24); G_c maps it into the error state in this module's order
    [dp, dv, dtheta, dd_FL..dd_RR, db_a, db_g].

    Parameters
    ----------
    state : EkfState
        Linearization point (supplies R).

    Returns
    -------
    ndarray, shape (27, 24)
        G_c.

    Notes
    -----
    d(dv)/dt = ... - R w_a ; d(dtheta)/dt = ... - w_g ; d(db_a)/dt = w_ba ;
    d(db_g)/dt = w_bg ; d(dd_i)/dt = w_d_i ; so
    G_c[dv, w_a] = -R, G_c[dtheta, w_g] = -I, G_c[db_a, w_ba] = I,
    G_c[db_g, w_bg] = I, G_c[dd_i, w_d_i] = I, zero elsewhere (no row for dp).
    Review: with isotropic noise G_c Q_c G_c^T equals the current diagonal Q
    (R sigma^2 I R^T = sigma^2 I), so this changes Q only with an exact or
    second-order discretization; the extra position_walk has no place in G_c.
    """


    # Reference: alg:se-compute-noise-input-matrix
    # Companion: ../pseudocode/ekf_core.md#compute-noise-input-matrix-pseudocode
    # pseudo-code:
    # G = zeros( 27, 24 )
    # G[ dv, w_a ] = -R ; G[ dtheta, w_g ] = -I ; G[ db_a, w_ba ] = I ; G[ db_g, w_bg ] = I
    # G[ dd_i, w_d_i ] = I   for each foot i


    noise_input_matrix                   = np.zeros( ( ERROR_DIM, 12 + 3 * NUM_FEET ) )
    noise_input_matrix[ IDX_V, 0 : 3 ]   = -state.rotation
    noise_input_matrix[ IDX_TH, 3 : 6 ]  = -np.eye( 3 )
    noise_input_matrix[ IDX_BA, 6 : 9 ]  = np.eye( 3 )
    noise_input_matrix[ IDX_BG, 9 : 12 ] = np.eye( 3 )
    for foot_index in range( NUM_FEET ):
        noise_input_matrix[ get_foot_slice( foot_index ), 12 + 3 * foot_index : 15 + 3 * foot_index ] = np.eye( 3 )


    return noise_input_matrix


# PROPOSED (implemented 2026-12-06, not wired; review): 03_state_estimation/01_inertial_prediction.md, "Covariance propagation" (anchor process noise Q_d_i depends on contact)
def compute_continuous_noise_covariance( contact_flags : np.ndarray, noise : EkfNoise ) -> np.ndarray:
    """
    Proposed, not wired. Compute the continuous noise covariance Q_c of the noise vector w.

    Parameters
    ----------
    contact_flags : array_like of bool, shape (4,)
        True for stance feet, order FL, FR, RL, RR.
    noise : EkfNoise
        Noise densities (accel_noise, gyro_noise, accel_bias_walk, gyro_bias_walk, foot_stance_walk, foot_swing_walk).

    Returns
    -------
    ndarray, shape (24, 24)
        Q_c, block diagonal in the order of compute_noise_input_matrix.

    Notes
    -----
    Q_c = blockdiag( sigma_a^2 I, sigma_g^2 I, sigma_ba^2 I, sigma_bg^2 I, sigma_d1^2 I, ..., sigma_d4^2 I ),
    sigma_di = foot_stance_walk if c_i else foot_swing_walk.
    """


    # Reference: alg:se-compute-continuous-noise-covariance
    # Companion: ../pseudocode/ekf_core.md#compute-continuous-noise-covariance-pseudocode
    # pseudo-code:
    # sigma_d_i = sigma_stance if c_i else sigma_swing
    # Q_c = blockdiag( sigma_a^2 I3, sigma_g^2 I3, sigma_ba^2 I3, sigma_bg^2 I3, sigma_d_1^2 I3, ..., sigma_d_4^2 I3 )


    foot_sigmas = [ noise.foot_stance_walk if contact_flags[ foot_index ] else noise.foot_swing_walk for foot_index in range( NUM_FEET ) ]
    sigmas      = [ noise.accel_noise, noise.gyro_noise, noise.accel_bias_walk, noise.gyro_bias_walk ] + foot_sigmas


    return np.diag( np.repeat( np.square( sigmas ), 3 ) )


# PROPOSED (implemented 2026-12-06, not wired; review): 00_foundations/07_time_discretization.md, "Step 3: discretizing the error dynamics" (first-order discrete noise)
def compute_discrete_process_noise( noise_input_matrix : np.ndarray, continuous_noise_covariance : np.ndarray, dt : float ) -> np.ndarray:
    """
    Proposed, not wired. Compute the discrete process noise Q_d from G_c and Q_c.

    Parameters
    ----------
    noise_input_matrix : array_like, shape (27, 24)
        G_c from compute_noise_input_matrix.
    continuous_noise_covariance : array_like, shape (24, 24)
        Q_c from compute_continuous_noise_covariance.
    dt : float
        Time step, s.

    Returns
    -------
    ndarray, shape (27, 27)
        Q_d.

    Notes
    -----
    Q_d ~= G_c Q_c G_c^T dt (first order); the exact form is
    Q_d = int_0^dt exp( F_c s ) G_c Q_c G_c^T exp( F_c^T s ) ds (Van Loan).
    Review: whether to replace compute_process_noise, and first order or Van Loan.
    """


    # Reference: alg:se-compute-discrete-process-noise
    # Companion: ../pseudocode/ekf_core.md#compute-discrete-process-noise-pseudocode
    # pseudo-code:
    # Q_d = G Q_c G^T dt
    #
    # exact alternative: Van Loan, from one matrix exponential of [ -F_c, G Q_c G^T ; 0, F_c^T ] dt


    return noise_input_matrix @ continuous_noise_covariance @ noise_input_matrix.T * dt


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


    # Reference: alg:se-apply-imu-prediction
    # Companion: ../pseudocode/ekf_core.md#apply-imu-prediction-pseudocode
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


    # Reference: alg:se-compute-rolled-foot-positions
    # Companion: ../pseudocode/ekf_core.md#compute-rolled-foot-positions-pseudocode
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


    # Reference: alg:se-apply-rolling-foot-motion
    # Companion: ../pseudocode/ekf_core.md#apply-rolling-foot-motion-pseudocode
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


    # Reference: eq:se-foot-measurement
    # Companion: ../pseudocode/ekf_core.md#compute-predicted-foot-positions-body-pseudocode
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


    # Reference: alg:se-compute-measurement-jacobian
    # Companion: ../pseudocode/ekf_core.md#compute-measurement-jacobian-pseudocode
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


    # Reference: alg:se-compute-kinematics-residual
    # Companion: ../pseudocode/ekf_core.md#compute-kinematics-residual-pseudocode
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


    # Reference: eq:se-kalman-gain
    # Companion: ../pseudocode/ekf_core.md#compute-kalman-gain-pseudocode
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


    # Reference: eq:se-joseph-covariance
    # Companion: ../pseudocode/ekf_core.md#compute-joseph-covariance-pseudocode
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


    # Reference: alg:se-update-state-with-error
    # Companion: ../pseudocode/ekf_core.md#update-state-with-error-pseudocode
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


    # Reference: alg:se-update-state-with-kinematics
    # Companion: ../pseudocode/ekf_core.md#update-state-with-kinematics-pseudocode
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


# 03_state_estimation/02_contact_and_kinematic_correction.md (eq:se-kinematic-measurement-noise); wired 2026-12-09 (kinematic_update stance)
def compute_kinematics_measurement_noise( leg_jacobians : np.ndarray, kinematics_noise : float, joint_position_noise : float ) -> np.ndarray:
    """
    Compute the foot-position measurement noise from the kinematic model error and the encoder noise.

    Parameters
    ----------
    leg_jacobians : array_like, shape (4, 3, 3)
        J_j,i, Jacobian of each foot position (base frame) with respect to its three joint angles, m/rad.
    kinematics_noise : float
        sigma_s, kinematic model error per axis, m (R_s = sigma_s^2 I).
    joint_position_noise : float
        sigma_q, encoder angle noise per joint, rad (Sigma_q = sigma_q^2 I).

    Returns
    -------
    ndarray, shape (12, 12)
        R_KF = blockdiag( R_KF,FL, ..., R_KF,RR ).

    Notes
    -----
    R_KF,i = R_s + J_j,i Sigma_q J_j,i^T.
    The current update uses sigma_s^2 I_12 only; in simulation the encoders
    are noise-free, so the two agree there.
    The leg Jacobians come from robot_model.forward_kinematics.compute_leg_jacobians_body.
    Review: the hardware value of sigma_q.
    """


    # Reference: alg:se-compute-kinematics-measurement-noise
    # Companion: ../pseudocode/ekf_core.md#compute-kinematics-measurement-noise-pseudocode
    # pseudo-code:
    # R_KF_i = sigma_s^2 I3 + sigma_q^2 J_i J_i^T   for each foot i
    # R_KF   = blockdiag( R_KF_1, ..., R_KF_4 )


    measurement_noise = np.zeros( ( 3 * NUM_FEET, 3 * NUM_FEET ) )
    for foot_index in range( NUM_FEET ):
        rows                            = slice( 3 * foot_index, 3 * foot_index + 3 )
        measurement_noise[ rows, rows ] = kinematics_noise**2 * np.eye( 3 ) + joint_position_noise**2 * leg_jacobians[ foot_index ] @ leg_jacobians[ foot_index ].T


    return measurement_noise


# 03_state_estimation/02_contact_and_kinematic_correction.md, "Kinematic measurement" (stance rows); wired 2026-12-09 (kinematic_update stance)
def get_stance_measurement_indices( contact_flags : np.ndarray ) -> np.ndarray:
    """
    Get the rows of the stacked foot measurement that belong to stance feet.

    Parameters
    ----------
    contact_flags : array_like of bool, shape (4,)
        Stance flags (measured or valid), order FL, FR, RL, RR.

    Returns
    -------
    ndarray of int, shape (3 n,)
        Row indices 3 i, 3 i + 1, 3 i + 2 for every stance foot i; n = number of stance feet.

    Notes
    -----
    rows = { 3 i, 3 i + 1, 3 i + 2 : c_i = 1 }.
    """


    # Reference: alg:se-get-stance-measurement-indices
    # Companion: ../pseudocode/ekf_core.md#get-stance-measurement-indices-pseudocode
    # pseudo-code:
    # rows = [ 3 i, 3 i + 1, 3 i + 2 for each foot i with c_i ]


    return np.array( [ 3 * foot_index + axis for foot_index in range( NUM_FEET ) if contact_flags[ foot_index ] for axis in range( 3 ) ], dtype = int )


# 03_state_estimation/02_contact_and_kinematic_correction.md, "Kinematic measurement" and "Kalman correction" (stance feet only); wired 2026-12-09 (kinematic_update stance)
def update_state_with_stance_kinematics( state                        : EkfState,
                                         foot_positions_body_measured : np.ndarray,
                                         contact_flags                : np.ndarray,
                                         measurement_noise            : np.ndarray ) -> EkfState:
    """
    Correct the state with the forward-kinematics positions of the stance feet only.

    The current update_state_with_kinematics measures all four feet and
    relies on the large swing-foot process noise to decouple swing feet.

    Parameters
    ----------
    state : EkfState
        Predicted state.
    foot_positions_body_measured : array_like, shape (4, 3)
        z_i, foot positions in the base frame from forward kinematics, m.
    contact_flags : array_like of bool, shape (4,)
        Stance flags (measured, or valid stance contacts), order FL, FR, RL, RR.
    measurement_noise : array_like, shape (12, 12)
        R_KF for all four feet (for example from compute_kinematics_measurement_noise).

    Returns
    -------
    EkfState
        Corrected state; the predicted state unchanged when no foot is in stance.

    Notes
    -----
    r = [ z_i - R^T ( d_i - p ) ]_{i in stance}, H = [ H_i ]_{i in stance},
    R_KF = R_KF[ stance rows, stance rows ]; then the Joseph update and the reset.
    Review: whether swing anchors then need to leave the state or be re-anchored
    at touchdown (update_state_at_touchdown).
    """


    # Reference: alg:se-update-state-with-stance-kinematics
    # Companion: ../pseudocode/ekf_core.md#update-state-with-stance-kinematics-pseudocode
    # pseudo-code:
    # rows = get_stance_measurement_indices( c )
    # if rows is empty: return x
    # r = compute_kinematics_residual( x, z )[ rows ] ; H = compute_measurement_jacobian( x )[ rows ]
    # N = R_KF[ rows, rows ]
    # K = compute_kalman_gain( P, H, N ) ; dx = K r ; P = compute_joseph_covariance( P, K, H, N )
    # x = update_state_with_error( x, dx, P ) ; x = apply_error_reset( x, dx )
    #
    # (update_state_with_measurement does the same three steps but does not return dx, which the reset needs)


    rows = get_stance_measurement_indices( contact_flags )
    if rows.size == 0:
        return state


    residual   = compute_kinematics_residual( state, foot_positions_body_measured )[ rows ]
    jac        = compute_measurement_jacobian( state )[ rows ]
    meas_noise = measurement_noise[ np.ix_( rows, rows ) ]


    gain       = compute_kalman_gain( state.covariance, jac, meas_noise )
    error      = gain @ residual
    covariance = compute_joseph_covariance( state.covariance, gain, jac, meas_noise )
    corrected  = update_state_with_error( state, error, covariance )


    return apply_error_reset( corrected, error )


# 00_foundations/04_estimation_basics.md, "Reset Jacobian"; 03_state_estimation/02, "Kalman correction" (error reset); wired 2026-12-09 (stance and odometry updates)
def compute_reset_jacobian( error : np.ndarray ) -> np.ndarray:
    """
    Compute the error-reset Jacobian G after an injection.

    Parameters
    ----------
    error : array_like, shape (27,)
        dx, the injected correction (only dtheta enters).

    Returns
    -------
    ndarray, shape (27, 27)
        G.

    Notes
    -----
    G = I_27 with the rotation block G_theta = I_3 - [ dtheta / 2 ]x (first order).
    """


    # Reference: alg:se-compute-reset-jacobian
    # Companion: ../pseudocode/ekf_core.md#compute-reset-jacobian-pseudocode
    # pseudo-code:
    # G = I ; G[ dtheta, dtheta ] = I3 - skew( dtheta / 2 )


    reset_jacobian                   = np.eye( ERROR_DIM )
    reset_jacobian[ IDX_TH, IDX_TH ] = np.eye( 3 ) - compute_skew( 0.5 * np.asarray( error, dtype = float )[ IDX_TH ] )


    return reset_jacobian


# 03_state_estimation/02_contact_and_kinematic_correction.md, "Kalman correction" (error reset); wired 2026-12-09
def compute_reset_covariance( covariance : np.ndarray, reset_jacobian : np.ndarray ) -> np.ndarray:
    """
    Compute the covariance after the error reset.

    Parameters
    ----------
    covariance : array_like, shape (27, 27)
        P after the Joseph update.
    reset_jacobian : array_like, shape (27, 27)
        G from compute_reset_jacobian.

    Returns
    -------
    ndarray, shape (27, 27)
        P+ = G P G^T.

    Notes
    -----
    P+ = G P G^T.
    """


    # Reference: alg:se-compute-reset-covariance
    # Companion: ../pseudocode/ekf_core.md#compute-reset-covariance-pseudocode
    # pseudo-code:
    # P+ = G P G^T


    return reset_jacobian @ covariance @ reset_jacobian.T


# 03_state_estimation/02_contact_and_kinematic_correction.md, "Algorithmic Pseudocode" ("update P with the Joseph form, then apply the reset G"); wired 2026-12-09
def apply_error_reset( state : EkfState, error : np.ndarray ) -> EkfState:
    """
    Apply the error reset to the covariance of an injected state.

    update_state_with_error injects dx but keeps P as is (G = I); this step
    would follow it in every measurement update.

    Parameters
    ----------
    state : EkfState
        State after update_state_with_error.
    error : array_like, shape (27,)
        dx that was injected.

    Returns
    -------
    EkfState
        Same nominal state, covariance G P G^T.

    Notes
    -----
    G = compute_reset_jacobian( dx ) ; P+ = G P G^T.
    Review: the change is of order |dtheta| per update; confirm it is worth the extra product.
    """


    # Reference: alg:se-apply-error-reset
    # Companion: ../pseudocode/ekf_core.md#apply-error-reset-pseudocode
    # pseudo-code:
    # G  = compute_reset_jacobian( dx )
    # P+ = compute_reset_covariance( P, G )


    reset_jacobian = compute_reset_jacobian( error )
    covariance     = compute_reset_covariance( state.covariance, reset_jacobian )


    return replace( state, covariance = covariance )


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


    # Reference: alg:se-compute-tilt-residual
    # Companion: ../pseudocode/ekf_core.md#compute-tilt-residual-pseudocode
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


    # Reference: alg:se-compute-tilt-jacobian
    # Companion: ../pseudocode/ekf_core.md#compute-tilt-jacobian-pseudocode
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


    # Reference: eq:se-attitude-residual
    # Companion: ../pseudocode/ekf_core.md#compute-orientation-residual-pseudocode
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


    # Reference: alg:se-compute-orientation-jacobian
    # Companion: ../pseudocode/ekf_core.md#compute-orientation-jacobian-pseudocode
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


    # Reference: alg:se-update-state-with-measurement
    # Companion: ../pseudocode/ekf_core.md#update-state-with-measurement-pseudocode
    # pseudo-code:
    # K = P H^T ( H P H^T + N )^-1 ; dx = K r ; P = (I - K H) P (I - K H)^T + K N K^T ; inject dx


    gain       = compute_kalman_gain( state.covariance, jacobian, measurement_noise )
    error      = gain @ residual
    covariance = compute_joseph_covariance( state.covariance, gain, jacobian, measurement_noise )


    return update_state_with_error( state, error, covariance )


def compute_foot_height_residual( state : EkfState, contact_flags : np.ndarray, ground_height : float ) -> np.ndarray:
    """
    Compute the stance feet's height residual against the flat start plane.

    Parameters
    ----------
    state : EkfState
        Predicted state.
    contact_flags : array_like of bool, shape (4,)
        Stance flags, order FL, FR, RL, RR.
    ground_height : float
        h_0, the plane's height in the world frame, m.

    Returns
    -------
    ndarray, shape (n,)
        r_i = h_0 - d_i,z for every stance foot i.
    """


    # Reference: eq:se-stance-height-residual
    # Companion: ../pseudocode/ekf_core.md#compute-foot-height-residual-pseudocode
    # pseudo-code:
    # r = [ h_0 - d_i,z for each foot i with c_i ]


    return ground_height - state.foot_positions[ np.asarray( contact_flags, dtype = bool ), 2 ]


def compute_foot_height_jacobian( contact_flags : np.ndarray ) -> np.ndarray:
    """
    Linearize the stance-foot height measurement with respect to the error state.

    Parameters
    ----------
    contact_flags : array_like of bool, shape (4,)
        Stance flags, order FL, FR, RL, RR.

    Returns
    -------
    ndarray, shape (n, 27)
        H, one row per stance foot with a 1 in that foot's z error column.
    """


    # Reference: eq:se-stance-height-jacobian
    # Companion: ../pseudocode/ekf_core.md#compute-foot-height-jacobian-pseudocode
    # pseudo-code:
    # z = d_i,z, d = d_hat + delta_d  =>  dz / d delta_d_i,z = 1
    # H[ k, 9 + 3 i + 2 ] = 1 for the k-th stance foot i


    stance = np.flatnonzero( np.asarray( contact_flags, dtype = bool ) )
    jac    = np.zeros( ( stance.size, ERROR_DIM ) )
    jac[ np.arange( stance.size ), [ get_foot_slice( i ).start + 2 for i in stance ] ] = 1.0


    return jac


def update_state_with_foot_heights( state : EkfState, contact_flags : np.ndarray, ground_height : float, noise : EkfNoise ) -> EkfState:
    """
    Correct the state with the stance feet's heights against the flat start plane.

    Parameters
    ----------
    state : EkfState
        Predicted state.
    contact_flags : array_like of bool, shape (4,)
        Stance flags, order FL, FR, RL, RR.
    ground_height : float
        h_0, the plane's height in the world frame, m.
    noise : EkfNoise
        Supplies foot_height_noise.

    Returns
    -------
    EkfState
        Corrected state (unchanged without a stance foot).
    """


    # Reference: contract:se-stance-height-update
    # Companion: ../pseudocode/ekf_core.md#update-state-with-foot-heights-pseudocode
    # pseudo-code:
    # if no stance foot: return x
    # x = update_state_with_measurement( x, compute_foot_height_residual( x, c, h_0 ),
    #                                    compute_foot_height_jacobian( c ), sigma_h^2 I )


    count = int( np.count_nonzero( contact_flags ) )
    if count == 0:
        return state


    return update_state_with_measurement( state, compute_foot_height_residual( state, contact_flags, ground_height ),
                                          compute_foot_height_jacobian( contact_flags ), np.eye( count ) * noise.foot_height_noise**2 )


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


    # Reference: alg:se-update-state-with-imu-orientation
    # Companion: ../pseudocode/ekf_core.md#update-state-with-imu-orientation-pseudocode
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
# Proposed (implemented 2026-12-06, not wired; review): touchdown anchor re-initialization and the flight hold.
# Nothing in the node, the replay or the tools calls these.
# ---------------------------------------------------------------------------


# 03_state_estimation/02_contact_and_kinematic_correction.md, "Touchdown and flight handling" (anchor re-initialization); wired 2026-12-09
def compute_touchdown_foot_position( state : EkfState, foot_position_body_measured : np.ndarray ) -> np.ndarray:
    """
    Compute the world anchor of a foot that has just touched down.

    Parameters
    ----------
    state : EkfState
        Current state (supplies p and R).
    foot_position_body_measured : array_like, shape (3,)
        z_i, the foot position in the base frame from forward kinematics, m.

    Returns
    -------
    ndarray, shape (3,)
        d_i, world frame, m.

    Notes
    -----
    d_i = p + R z_i.
    """


    # Reference: alg:se-compute-touchdown-foot-position
    # Companion: ../pseudocode/ekf_core.md#compute-touchdown-foot-position-pseudocode
    # pseudo-code:
    # d_i = p + R z_i


    return state.position + state.rotation @ foot_position_body_measured


# 03_state_estimation/02_contact_and_kinematic_correction.md, "Touchdown and flight handling" (covariance rows rebuilt); wired 2026-12-09
def compute_touchdown_covariance( covariance                  : np.ndarray,
                                  state                       : EkfState,
                                  foot_position_body_measured : np.ndarray,
                                  foot_index                  : int,
                                  foot_position_covariance    : np.ndarray ) -> np.ndarray:
    """
    Compute the covariance with one foot's rows and columns rebuilt at touchdown.

    Parameters
    ----------
    covariance : array_like, shape (27, 27)
        P before the re-initialization.
    state : EkfState
        Current state (supplies R).
    foot_position_body_measured : array_like, shape (3,)
        z_i, m.
    foot_index : int
        i, 0..3 in the order FL, FR, RL, RR.
    foot_position_covariance : array_like, shape (3, 3)
        R_KF,i, covariance of z_i, m^2.

    Returns
    -------
    ndarray, shape (27, 27)
        P with the dd_i rows and columns replaced.

    Notes
    -----
    Linearizing d_i = p + R z_i with R = R_hat Exp(dtheta):
    dd_i = dp - R [z_i]x dtheta + R dz_i, i.e. dd_i = A_i dx + R dz_i with
    A_i[ dp ] = I, A_i[ dtheta ] = -R [z_i]x, zero elsewhere (including dd_i). Then
    P[ dd_i, : ] = A_i P ; P[ :, dd_i ] = ( A_i P )^T ;
    P[ dd_i, dd_i ] = A_i P A_i^T + R R_KF,i R^T.
    Review: derived here from the reference's sentence, which gives no formula.
    """


    # Reference: alg:se-compute-touchdown-covariance
    # Companion: ../pseudocode/ekf_core.md#compute-touchdown-covariance-pseudocode
    # pseudo-code:
    # A = zeros( 3, 27 ) ; A[ dp ] = I3 ; A[ dtheta ] = -R skew( z_i )
    # P[ dd_i, : ] = A P ; P[ :, dd_i ] = ( A P )^T
    # P[ dd_i, dd_i ] = A P A^T + R R_KF_i R^T


    rot                          = state.rotation
    anchor_jacobian              = np.zeros( ( 3, ERROR_DIM ) )
    anchor_jacobian[ :, IDX_P ]  = np.eye( 3 )
    anchor_jacobian[ :, IDX_TH ] = -rot @ compute_skew( foot_position_body_measured )


    foot                  = get_foot_slice( foot_index )
    cross                 = anchor_jacobian @ covariance
    rebuilt               = np.array( covariance, dtype = float, copy = True )
    rebuilt[ foot, : ]    = cross
    rebuilt[ :, foot ]    = cross.T
    rebuilt[ foot, foot ] = anchor_jacobian @ covariance @ anchor_jacobian.T + rot @ foot_position_covariance @ rot.T


    return rebuilt


# 03_state_estimation/02_contact_and_kinematic_correction.md (eq:se-valid-touchdown); wired 2026-12-09 (kinematic_update stance)
def update_state_at_touchdown( state                        : EkfState,
                               foot_positions_body_measured : np.ndarray,
                               touchdown_flags              : np.ndarray,
                               foot_position_covariances    : np.ndarray ) -> EkfState:
    """
    Re-anchor every foot that has just touched down.

    Today the re-anchoring is implicit: the swing-foot process noise lets the
    four-foot kinematic update pull the anchor onto p + R z_i.

    Parameters
    ----------
    state : EkfState
        Predicted state.
    foot_positions_body_measured : array_like, shape (4, 3)
        z_i, m.
    touchdown_flags : array_like of bool, shape (4,)
        From contact.is_foot_touching_down.
    foot_position_covariances : array_like, shape (4, 3, 3)
        R_KF,i, m^2.

    Returns
    -------
    EkfState
        State with d_i and its covariance rows rebuilt for each touchdown foot.

    Notes
    -----
    For each i with touchdown_i: d_i = p + R z_i ; P rebuilt by compute_touchdown_covariance.
    Review: only useful together with update_state_with_stance_kinematics.
    """


    # Reference: alg:se-update-state-at-touchdown
    # Companion: ../pseudocode/ekf_core.md#update-state-at-touchdown-pseudocode
    # pseudo-code:
    # for each foot i with touchdown_i:
    #     d_i = compute_touchdown_foot_position( x, z_i )
    #     P   = compute_touchdown_covariance( P, x, z_i, i, R_KF_i )


    foot_positions = np.array( state.foot_positions, dtype = float, copy = True )
    covariance     = state.covariance
    for foot_index in range( NUM_FEET ):
        if touchdown_flags[ foot_index ]:
            foot_positions[ foot_index ] = compute_touchdown_foot_position( state, foot_positions_body_measured[ foot_index ] )
            covariance                   = compute_touchdown_covariance( covariance, state, foot_positions_body_measured[ foot_index ], foot_index,
                                                                         foot_position_covariances[ foot_index ] )


    return replace( state, foot_positions = foot_positions, covariance = covariance )


# PROPOSED (implemented 2026-12-06, not wired; review): 03_state_estimation/02_contact_and_kinematic_correction.md, "Touchdown and flight handling" (flight: position and anchors are held)
def apply_flight_hold( previous_state : EkfState, predicted_state : EkfState ) -> EkfState:
    """
    Proposed, not wired. Apply the design's flight hold: keep position and anchors while no foot is in contact.

    The node instead rebuilds the state every sample with
    get_reinitialized_state (zero velocity, attitude from the IMU, height
    with the feet at z = 0, covariance reset).

    Parameters
    ----------
    previous_state : EkfState
        State before this sample's prediction.
    predicted_state : EkfState
        State after apply_imu_prediction.

    Returns
    -------
    EkfState
        predicted_state with p and d_1..d_4 of previous_state.

    Notes
    -----
    p+ = p_prev ; d_i+ = d_i,prev ; R, v, b_a, b_g and P from the prediction.
    Review: the reference does not say what happens to v (it drifts with b_a),
    nor to the dp and dd covariance; and whether this should replace the rebuild.
    """


    # Reference: alg:se-apply-flight-hold
    # Companion: ../pseudocode/ekf_core.md#apply-flight-hold-pseudocode
    # pseudo-code:
    # x+ = x_pred with p = p_prev and d_i = d_i_prev


    return replace( predicted_state, position = previous_state.position, foot_positions = previous_state.foot_positions )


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
                           gravity                      : float             = GRAVITY,
                           ground_height                : float | None      = None ) -> EkfState:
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
    ground_height : float, optional
        h_0, the flat start plane's height, m; when given, the stance feet's heights are measured against it
        (foot_height_measurement). None (default): no foot-height measurement.

    Returns
    -------
    EkfState
        State at time k+1.
    """


    # Reference: alg:se-update-state-estimate
    # Companion: ../pseudocode/ekf_core.md#update-state-estimate-pseudocode
    # pseudo-code:
    # x' = apply_imu_prediction( x, imu, |g| )
    # x  = update_state_with_kinematics( x', s_meas )
    # if h_0 is given:  x = update_state_with_foot_heights( x, c, h_0 )
    # if orientation_source is not FILTER:  x = update_state_with_imu_orientation( x, R_m )


    predicted = apply_imu_prediction( state, accel_measured, gyro_measured, contact_flags, dt, noise, gravity )
    corrected = update_state_with_kinematics( predicted, foot_positions_body_measured, noise )
    if ground_height is not None:
        corrected = update_state_with_foot_heights( corrected, contact_flags, ground_height, noise )
    if orientation_source == OrientationSource.FILTER or rotation_measured is None:
        return corrected


    return update_state_with_imu_orientation( corrected, rotation_measured, orientation_source, noise )


def compute_innovation_covariance( covariance : np.ndarray, jacobian : np.ndarray, measurement_noise : np.ndarray ) -> np.ndarray:
    """
    Compute the innovation covariance S = H P H^T + N.

    Parameters
    ----------
    covariance : array_like, shape (27, 27)
        P.
    jacobian : array_like, shape (m, 27)
        H.
    measurement_noise : array_like, shape (m, m)
        N.

    Returns
    -------
    ndarray, shape (m, m)
        S.
    """


    # Reference: eq:se-kalman-gain (S)
    # Companion: ../pseudocode/ekf_core.md#compute-innovation-covariance-pseudocode
    # pseudo-code:
    # S = H P H^T + N


    return jacobian @ covariance @ jacobian.T + measurement_noise


def compute_normalized_innovation_squared( residual : np.ndarray, innovation_covariance : np.ndarray ) -> float:
    """
    Compute the normalized innovation squared eta = r^T S^-1 r.

    Parameters
    ----------
    residual : array_like, shape (m,)
        r, the innovation.
    innovation_covariance : array_like, shape (m, m)
        S.

    Returns
    -------
    float
        eta, dimensionless; chi^2_m distributed for a consistent filter.
    """


    # Reference: eq:se-normalized-innovation
    # Companion: ../pseudocode/ekf_core.md#compute-normalized-innovation-squared-pseudocode
    # pseudo-code:
    # eta = r^T inverse( S ) r
    #
    # robust alternative: eta = r^T solve( S, r ) (Cholesky; report a failed factorization)


    return float( residual @ np.linalg.inv( innovation_covariance ) @ residual )


def compute_stance_kinematics_innovation( state                        : EkfState,
                                          foot_positions_body_measured : np.ndarray,
                                          contact_flags                : np.ndarray,
                                          measurement_noise            : np.ndarray ) -> tuple[ np.ndarray, np.ndarray ]:
    """
    Compute the stance-foot kinematic innovation and its covariance (for the NIS).

    Parameters
    ----------
    state : EkfState
        Predicted state.
    foot_positions_body_measured : array_like, shape (4, 3)
        z_i, m.
    contact_flags : array_like of bool, shape (4,)
        Valid stance flags.
    measurement_noise : array_like, shape (12, 12)
        R_KF.

    Returns
    -------
    ( ndarray, ndarray )
        r, shape (3 n,), and S, shape (3 n, 3 n), over the n stance feet.
    """


    # Reference: eq:se-foot-measurement, eq:se-kalman-gain (S)
    # Companion: ../pseudocode/ekf_core.md#compute-stance-kinematics-innovation-pseudocode
    # pseudo-code:
    # rows = get_stance_measurement_indices( c )
    # r = compute_kinematics_residual( x, z )[ rows ] ; H = compute_measurement_jacobian( x )[ rows ]
    # S = compute_innovation_covariance( P, H, R_KF[ rows, rows ] )


    rows     = get_stance_measurement_indices( contact_flags )
    residual = compute_kinematics_residual( state, foot_positions_body_measured )[ rows ]
    jac      = compute_measurement_jacobian( state )[ rows ]


    return residual, compute_innovation_covariance( state.covariance, jac, measurement_noise[ np.ix_( rows, rows ) ] )


def get_valid_stance_flags( state                        : EkfState,
                            gyro_measured                : np.ndarray,
                            foot_positions_body_measured : np.ndarray,
                            foot_velocities_body         : np.ndarray,
                            leg_jacobians                : np.ndarray,
                            contact_flags                : np.ndarray,
                            joint_velocity_noise         : float,
                            slip_velocity_noise          : float,
                            slip_gate                    : float ) -> np.ndarray:
    """
    Get the valid stance flags: the measured contacts whose foot passes the slip test.

    Parameters
    ----------
    state : EkfState
        Predicted state (supplies v, R, b_g and P_vv).
    gyro_measured : array_like, shape (3,)
        w_m, base frame, rad/s.
    foot_positions_body_measured : array_like, shape (4, 3)
        r_i, m.
    foot_velocities_body : array_like, shape (4, 3)
        r_dot_i = J_j,i q_dot_i, m/s.
    leg_jacobians : array_like, shape (4, 3, 3)
        J_j,i, m/rad.
    contact_flags : array_like of bool, shape (4,)
        c_meas,i.
    joint_velocity_noise, slip_velocity_noise : float
        sigma_qdot (rad/s) and sigma_slip (m/s) of eq:se-slip-covariance.
    slip_gate : float
        chi^2_3 bound, e.g. 7.81.

    Returns
    -------
    ndarray of bool, shape (4,)
        c_valid,i.
    """


    # Reference: eq:se-slip-residual, eq:se-slip-covariance, eq:se-valid-stance
    # Companion: ../pseudocode/ekf_core.md#get-valid-stance-flags-pseudocode
    # pseudo-code:
    # r_slip = compute_predicted_foot_velocities_world( v, R, w_m - b_g, r, r_dot )
    # S      = compute_slip_covariances( P_vv, R, J, sigma_qdot, sigma_slip )
    # D2     = compute_slip_statistics( r_slip, S )
    # c_valid = compute_valid_stance_flags( c_meas, is_foot_slipping( c_meas, D2, gate ) )


    slip_residuals   = compute_predicted_foot_velocities_world( state.velocity, state.rotation, gyro_measured - state.gyro_bias,
                                                                foot_positions_body_measured, foot_velocities_body )
    slip_covariances = compute_slip_covariances( state.covariance[ IDX_V, IDX_V ], state.rotation, leg_jacobians, joint_velocity_noise, slip_velocity_noise )
    slip_statistics  = compute_slip_statistics( slip_residuals, slip_covariances )


    return compute_valid_stance_flags( contact_flags, is_foot_slipping( contact_flags, slip_statistics, slip_gate ) )


def correct_state_at_tick( state                        : EkfState,
                           foot_positions_body_measured : np.ndarray,
                           valid_flags                  : np.ndarray,
                           previous_valid_flags         : np.ndarray,
                           measurement_noise            : np.ndarray,
                           noise                        : EkfNoise,
                           rotation_measured            : np.ndarray | None = None,
                           orientation_source           : OrientationSource = OrientationSource.FILTER,
                           ground_height                : float | None      = None ) -> tuple[ EkfState, float, int ]:
    """
    Correct a propagated state at a correction tick with the stance-conditioned kinematic update.

    Parameters
    ----------
    state : EkfState
        State propagated to the tick by every IMU sample since the last tick.
    foot_positions_body_measured : array_like, shape (4, 3)
        z_i, m.
    valid_flags, previous_valid_flags : array_like of bool, shape (4,)
        c_valid at this tick and at the previous tick.
    measurement_noise : array_like, shape (12, 12)
        R_KF from compute_kinematics_measurement_noise.
    noise : EkfNoise
        Noise parameters (foot height and orientation updates).
    rotation_measured : array_like, shape (3, 3), optional
        R_m from the IMU's orientation output; used unless orientation_source is FILTER.
    orientation_source : OrientationSource
        FILTER (default), IMU_TILT or IMU_FULL.
    ground_height : float, optional
        h_0 for the stance-foot height measurement; None: no height measurement.

    Returns
    -------
    ( EkfState, float, int )
        Corrected state, the kinematic NIS eta and its dimension 3 n (nan and 0 without a stance foot).
    """


    # Reference: eq:se-valid-touchdown, eq:se-foot-measurement, eq:se-kinematic-measurement-noise, eq:se-normalized-innovation
    # Companion: ../pseudocode/ekf_core.md#correct-state-at-tick-pseudocode
    # pseudo-code:
    # tau = is_foot_touching_down( c_valid, c_valid_prev )
    # x   = update_state_at_touchdown( x, z, tau, diagonal 3 x 3 blocks of R_KF )
    # r, S = compute_stance_kinematics_innovation( x, z, c_valid, R_KF ) ; eta = r^T S^-1 r ( nan without a stance foot )
    # x   = update_state_with_stance_kinematics( x, z, c_valid, R_KF )         (Joseph update, then the error reset)
    # if h_0 is given: x = update_state_with_foot_heights( x, c_valid, h_0 )
    # if orientation_source is not FILTER: x = update_state_with_imu_orientation( x, R_m )


    touchdown_flags        = is_foot_touching_down( valid_flags, previous_valid_flags )
    foot_covariances       = np.array( [ measurement_noise[ 3 * i : 3 * i + 3, 3 * i : 3 * i + 3 ] for i in range( NUM_FEET ) ] )
    corrected              = update_state_at_touchdown( state, foot_positions_body_measured, touchdown_flags, foot_covariances )
    residual, innovation   = compute_stance_kinematics_innovation( corrected, foot_positions_body_measured, valid_flags, measurement_noise )
    nis                    = compute_normalized_innovation_squared( residual, innovation ) if residual.size else float( "nan" )
    corrected              = update_state_with_stance_kinematics( corrected, foot_positions_body_measured, valid_flags, measurement_noise )
    if ground_height is not None:
        corrected = update_state_with_foot_heights( corrected, valid_flags, ground_height, noise )
    if orientation_source != OrientationSource.FILTER and rotation_measured is not None:
        corrected = update_state_with_imu_orientation( corrected, rotation_measured, orientation_source, noise )


    return corrected, nis, int( residual.size )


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


    # Reference: contract:se-base-linear-velocity
    # Companion: ../pseudocode/ekf_core.md#get-body-linear-velocity-pseudocode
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


    # Reference: contract:se-base-angular-velocity
    # Companion: ../pseudocode/ekf_core.md#get-body-angular-velocity-pseudocode
    # pseudo-code:
    # w_b = w_m - b_g


    return gyro_measured - state.gyro_bias
