#!/usr/bin/env python3
"""
Created on Tue Dec 01 05:49:15 2026

ROS 2 node: thin wrapper around the contact-aided EKF.

Subscribes
    imu_topic           sensor_msgs/Imu
    joint_states_topic  sensor_msgs/JointState
    foot_force_topics   geometry_msgs/WrenchStamped, one topic per foot, order
                        FL, FR, RL, RR (bridged from the Gazebo foot sensors)
Publishes
    output_topic        nav_msgs/Odometry (pose in odom_frame; twist in base_frame,
                        or in the world/odom frame if twist_frame is "world")
    /tf                 odom_frame -> base_frame, only if publish_tf is true
    /tf_static          odom_frame -> the external odometry's frame (T_WO, camera_init for FAST-LIO),
                        each time the anchor is set, only if publish_odometry_anchor_tf is true

The filter runs once per IMU message: predict with the IMU (gravity magnitude
from the gravity parameter), then correct with forward kinematics from the
latest joint states. A gap between IMU stamps larger than max_dt resets the
time reference and skips that sample. A foot is in stance when its latest
force magnitude exceeds foot_force_threshold. If any foot's force is missing
or older than foot_force_timeout, the filter either assumes all feet are in
stance (assume_stance_without_force) or skips the sample, and logs a throttled
warning either way.

If rolling_foot_radius is positive, the stance feet's nominal world positions
move by the pure-rolling velocity of the foot sphere before each step, which
removes the distance under-read caused by the feet rolling (REPORT.md, Task B).

With orientation_source imu_tilt or imu_full, the IMU message's orientation
(roll and pitch, or all three angles) is also folded in as a measurement
with noise noise.orientation_noise after each kinematics correction; with
filter (the default) it is used only at start-up and in the no-contact hold.

If no foot has been in stance for longer than no_contact_hold_time (the robot
lies on the ground before standing up, or is lifted), the state is
reinitialized on every sample from the IMU orientation and the kinematics at
the current horizontal position, so the unobserved velocity cannot drift.

@author: Andrew Schwebel
"""

from __future__ import annotations

import copy
import dataclasses
import math
from collections import deque

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.experimental import EventsExecutor
from geometry_msgs.msg import WrenchStamped
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Float64MultiArray
from traversability_aware_legged_interfaces.msg import MeasuredFootContact
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from state_estimation.contact import (
    compute_force_magnitude, is_foot_in_stance, is_foot_in_stance_with_hysteresis,
)
from state_estimation.ekf_core import (
    GRAVITY,
    EkfNoise,
    OrientationSource,
    apply_imu_prediction,
    apply_rolling_foot_motion,
    compute_kinematics_measurement_noise,
    compute_rotation_from_quaternion,
    correct_state_at_tick,
    get_initial_state,
    get_reinitialized_state,
    get_valid_stance_flags,
    compute_stance_kinematics_innovation,
    compute_normalized_innovation_squared,
    update_state_estimate,
    update_state_with_foot_heights,
    update_state_with_imu_orientation,
    update_state_with_kinematics,
)
from state_estimation.odometry_fusion import (
    IntersectionCriterion,
    OdometryCovarianceLayout,
    OdometryDegreesOfFreedom,
    OdometryUpdate,
    compute_base_pose_from_odometry_body,
    compute_delayed_odometry_residual,
    compute_estimate_pose_at,
    compute_odometry_covariance_layout,
    compute_odometry_covariance_rotation_map,
    compute_scaled_odometry_covariance,
    compute_odometry_anchor_transform,
    compute_odometry_covariance_in_world,
    compute_odometry_increment_residual,
    compute_odometry_pose_in_world,
    compute_post_update_pose,
    is_odometry_fusion_due,
    is_odometry_increment_consistent,
    is_odometry_time_aligned,
    select_external_odometry_covariance,
    update_state_with_odometry,
    update_state_with_selected_odometry,
)
from state_estimation.odometry_output import TwistFrame
from state_estimation.robot_model.forward_kinematics import (
    compute_foot_angular_velocities_body, compute_foot_positions_body, compute_foot_velocities_body, compute_leg_jacobians_body,
)
from state_estimation.robot_model.go2_constants import BASE_LINK, FOOT_NAMES
from state_estimation.robot_model.rolling_contact import compute_rolling_foot_center_velocities_body
from state_estimation.robot_model.urdf_model import load_leg_kinematics_model
from state_estimation.ros_conversions import (
    convert_anchor_transform_to_message,
    convert_imu_message_to_arrays,
    convert_joint_state_message_to_positions,
    convert_joint_state_message_to_velocities,
    convert_odometry_message_to_pose,
    convert_odometry_message_to_transform,
    convert_seconds_to_stamp,
    convert_stamp_to_seconds,
    convert_state_to_odometry_message,
    convert_wrench_message_to_force,
)


#: Default of max_dt: larger gaps between IMU stamps reset the time reference instead of propagating, s.
MAX_DT              = 0.1

#: Shortest time between repeated missing-force warnings, so a lost sensor does not flood the log, s.
WARN_THROTTLE_S     = 5.0

#: IMU quaternion norm below which the orientation is treated as unset (identity).
MIN_QUATERNION_NORM = 0.5

#: Default URDF path; empty, filled in by the launch file from go2_description.
DEFAULT_URDF_PATH                   = ""

#: Default IMU topic: the ros2_control IMU broadcaster.
DEFAULT_IMU_TOPIC                   = "imu_sensor_broadcaster/imu"

#: Default joint-state topic: the ros2_control joint state broadcaster.
DEFAULT_JOINT_STATES_TOPIC          = "joint_states"

#: Default foot force topics (bridged Gazebo foot sensors), order FL, FR, RL, RR.
DEFAULT_FOOT_FORCE_TOPICS           = [ f"foot_force/{name}" for name in FOOT_NAMES ]

#: Default odometry output topic; set to /odom to feed the controller's FromOdomTopic.
DEFAULT_OUTPUT_TOPIC                = "state_estimation/odom"

#: Default odometry frame: the REP 105 name of the drifting odometry frame.
DEFAULT_ODOM_FRAME                  = "odom"

#: Default base frame: the Go2 URDF root link.
DEFAULT_BASE_FRAME                  = BASE_LINK

#: Default stance force threshold (measured swing 0.5-8 N, stance 33-100 N in simulation), N.
DEFAULT_FOOT_FORCE_THRESHOLD        = 15.0

#: Default age beyond which force readings count as missing (sensors run at 1 kHz), s.
DEFAULT_FOOT_FORCE_TIMEOUT          = 0.05

#: Default missing-force policy: skip samples rather than pin every foot.
DEFAULT_ASSUME_STANCE_WITHOUT_FORCE = False

#: Default correction decimation: every second IMU message (the Python node cannot keep up with 1 kHz).
DEFAULT_IMU_DECIMATION              = 2

#: Default for broadcasting odom -> base; opt-in, the team planner may need it.
DEFAULT_PUBLISH_TF                  = False

#: Default twist frame: base, as REP 105 specifies.
DEFAULT_TWIST_FRAME                 = TwistFrame.BASE

#: Default rolling-foot radius; 0 turns the rolling-foot term off (the Go2 foot sphere is 0.02 m), m.
DEFAULT_ROLLING_FOOT_RADIUS         = 0.0

#: Default time without any stance foot before the state is held from IMU and kinematics; 0 turns it off, s.
DEFAULT_NO_CONTACT_HOLD_TIME        = 0.5

#: Default sensor queue depth: newest sample only, since a deeper queue becomes backlog (50 = 50 ms behind at 1 kHz).
DEFAULT_SENSOR_QOS_DEPTH            = 1

#: Default time between a foot's unchanged measured-contact messages; 0 publishes every force sample, s.
DEFAULT_MEASURED_CONTACT_PERIOD     = 0.0

#: Default orientation source: the IMU orientation only at start-up; imu_tilt and imu_full add it as a measurement.
DEFAULT_ORIENTATION_SOURCE          = OrientationSource.FILTER

#: Default odometry publisher queue depth; consumers want the latest estimate.
DEFAULT_ODOMETRY_QOS_DEPTH          = 10

#: Default IMU decimation mode: stamp (ticks N IMU periods apart in sensor time) | count (every Nth received message).
DEFAULT_IMU_DECIMATION_MODE         = "stamp"

#: Default nominal IMU period of the 1 kHz Gazebo / Go2 IMU (imu_decimation_mode stamp), s.
DEFAULT_IMU_PERIOD                  = 0.001

#: Default joint-state matching: latest (newest received) | at_or_before (newest at or before the IMU stamp).
DEFAULT_JOINT_STATE_MATCHING        = "latest"

#: Time span of joint states kept for at_or_before matching (= max_dt default), s.
JOINT_STATE_HISTORY_SPAN            = 0.1

#: Entries kept for at_or_before after the span trim; bounds the list when source stamps repeat or freeze.
JOINT_STATE_HISTORY_CAPACITY        = 512

#: Contact records kept per foot, about 0.51 s at 1 kHz.
CONTACT_HISTORY_CAPACITY            = 512

#: Default executor: single_threaded (bounded memory) | events (rclpy EventsExecutor, unbounded queue while CPU-bound).
DEFAULT_EXECUTOR                    = "single_threaded"

#: Default IMU propagation: every_sample (decimation sets only the correction rate) | at_tick (before 2026-12-09).
DEFAULT_IMU_PROPAGATION             = "every_sample"

#: Default kinematic update: all (every foot, constant noise) | stance (opt-in; its slip test rejected every foot at trot onset, 2026-12-09).
DEFAULT_KINEMATIC_UPDATE            = "all"

#: Default joint encoder noise sigma_q of eq:se-kinematic-measurement-noise (encoder and backlash; conservative), rad.
DEFAULT_JOINT_POSITION_NOISE        = 0.01

#: Default joint velocity noise sigma_qdot of eq:se-slip-covariance, rad/s.
DEFAULT_JOINT_VELOCITY_NOISE        = 0.05

#: Default allowed stance-foot velocity sigma_slip of eq:se-slip-covariance (rolling and contact compliance), m/s.
DEFAULT_SLIP_VELOCITY_NOISE         = 0.15

#: Default slip gate: chi^2_3 at p = 0.05 on the slip statistic, eq:se-valid-stance-force-and-slip-test, 1.
DEFAULT_SLIP_GATE                   = 7.81

#: Filter poses kept for delayed odometry, about 1 s at 2 ms ticks.
POSE_HISTORY_CAPACITY               = 512

#: Default gravity magnitude, standard gravity 9.81 (Gazebo's default is 9.8; the accelerometer bias absorbs the difference), m/s^2.
DEFAULT_GRAVITY                     = GRAVITY


class StateEstimationNode( Node ):
    """Implements the state_estimation node: converts sensor messages and calls the ROS-independent EKF building blocks.

    Owns the current EkfState and the sensor caches (latest joint state or a short joint-state history, per-foot force
    and contact records, a filter pose history for delayed external odometry). The IMU callback propagates the state and
    runs the correction ticks; the joint-state, foot-force and external-odometry callbacks only update the caches. The
    executor chosen by the executor parameter runs every callback on one thread, so the state needs no locking. After
    construction every parameter except the tuning ones is made read-only; tuning changes apply from the next sample
    (init_* at the next (re)initialization).

    @see design.md
    @see ../pseudocode/state_estimation_node.md
    """


    def __init__( self ) -> None:
        """Declare parameters, load the kinematics, and create subscriptions and publishers."""


        # pseudo-code:
        # read the topics, frames, contact policy, output options, time-gap limit, gravity and EKF noise from the parameters
        # kinematics = load_leg_kinematics_model( urdf_path )
        # state = none until the first IMU sample ; subscribe to the IMU, joint states and four foot forces ; create the publisher


        super().__init__( "state_estimation" )


        urdf_path    = self.declare_parameter( "urdf_path", DEFAULT_URDF_PATH, ParameterDescriptor( description = "Path to the Go2 URDF." ) ).value

        # topic names ( subscribers.<name>.topic_name, publishers.<name>.topic_name ) and publisher rates ( publishers.<name>.fps,
        # Hz; 0 publishes every message ), read once at start; the old *_topic names are read for one release when set
        topic_names = {}
        for name, old_name, default, description in ( ( "subscribers.imu.topic_name", "imu_topic", DEFAULT_IMU_TOPIC, "sensor_msgs/Imu topic." ),
                                                      ( "subscribers.joint_states.topic_name", "joint_states_topic", DEFAULT_JOINT_STATES_TOPIC, "sensor_msgs/JointState topic." ),
                                                      ( "subscribers.external_odometry.topic_name", "external_odometry_topic", "",
                                                        "nav_msgs/Odometry to fuse by covariance intersection (e.g. FAST-LIO /Odometry); empty = off." ),
                                                      ( "publishers.odometry.topic_name", "output_topic", DEFAULT_OUTPUT_TOPIC, "nav_msgs/Odometry output topic." ),
                                                      ( "publishers.measured_contact.topic_name", "", "state_estimation/measured_contact",
                                                        "MeasuredFootContact topic (its rate: measured_contact_period)." ),
                                                      ( "publishers.innovation.topic_name", "", "state_estimation/innovation",
                                                        "Float64MultiArray [ t, NIS_kin, dof_kin, NIS_odo, dof_odo ] topic." ) ):
            topic_names[ name ] = self.declare_parameter( name, default, ParameterDescriptor( description = description ) ).value
            if old_name:
                deprecated_name = self.declare_parameter( old_name, "", ParameterDescriptor( description = f"Deprecated name of {name}." ) ).value
                if deprecated_name:
                    self.get_logger().warning( f"{old_name} is deprecated; use {name}" )
                    topic_names[ name ] = deprecated_name

        #: Most odometry messages per second; 0 publishes every correction, Hz.
        self.__odometry_fps   = float( self.declare_parameter( "publishers.odometry.fps", 0.0,
                                                               ParameterDescriptor( description = "Most odometry messages per second, Hz; 0 publishes every correction." ) ).value )

        #: Whether the innovation message appends the sequential external odometry rejection count.
        self.__include_odometry_rejection_count = bool( self.declare_parameter(
            "publishers.innovation.include_odometry_rejection_count", False,
            ParameterDescriptor( description = "Append the cumulative sequential external odometry increment-gate rejection count." ) ).value )

        #: Most innovation messages per second; 0 publishes every correction, Hz.
        self.__innovation_fps = float( self.declare_parameter( "publishers.innovation.fps", 0.0,
                                                               ParameterDescriptor( description = "Most innovation messages per second, Hz; 0 publishes every correction." ) ).value )
        if not all( math.isfinite( fps ) and fps >= 0.0 for fps in ( self.__odometry_fps, self.__innovation_fps ) ):
            raise RuntimeError( "publishers.<name>.fps must be finite and nonnegative" )

        #: Node-clock time of the last published odometry message, s.
        self.__last_odometry_message_time   = -math.inf

        #: Node-clock time of the last published innovation message, s.
        self.__last_innovation_message_time = -math.inf
        imu_topic    = topic_names[ "subscribers.imu.topic_name" ]
        joint_topic  = topic_names[ "subscribers.joint_states.topic_name" ]
        force_topics = list( self.declare_parameter( "foot_force_topics", DEFAULT_FOOT_FORCE_TOPICS,
                                                     ParameterDescriptor( description = "WrenchStamped topics, order FL, FR, RL, RR." ) ).value )
        output_topic = topic_names[ "publishers.odometry.topic_name" ]

        #: Odometry frame id.
        self.__odom_frame                  = self.declare_parameter( "odom_frame", DEFAULT_ODOM_FRAME, ParameterDescriptor( description = "Odometry frame id." ) ).value

        # base_name and feet_force_threshold are the Legubiao quadruped_ros2_control baseline's names; base_frame and
        # foot_force_threshold are read for one release when set
        #: Base frame id.
        self.__base_frame                  = self.declare_parameter( "base_name", DEFAULT_BASE_FRAME, ParameterDescriptor( description = "Base frame id." ) ).value

        #: Stance when the contact-force magnitude exceeds this, N.
        self.__foot_force_threshold        = float( self.declare_parameter( "feet_force_threshold", DEFAULT_FOOT_FORCE_THRESHOLD,
                                                                            ParameterDescriptor( description = "Stance when |force| exceeds this, N." ) ).value )
        deprecated_base_frame              = self.declare_parameter( "base_frame", "", ParameterDescriptor( description = "Deprecated name of base_name." ) ).value
        deprecated_foot_force_threshold    = float( self.declare_parameter( "foot_force_threshold", float( "nan" ),
                                                                            ParameterDescriptor( description = "Deprecated name of feet_force_threshold." ) ).value )
        if deprecated_base_frame:
            self.get_logger().warning( "base_frame is deprecated; use base_name" )
            self.__base_frame = deprecated_base_frame
        if math.isfinite( deprecated_foot_force_threshold ):
            self.get_logger().warning( "foot_force_threshold is deprecated; use feet_force_threshold" )
            self.__foot_force_threshold = deprecated_foot_force_threshold

        #: Hysteresis release threshold: a stance foot leaves stance below it, N; -1 disables hysteresis.
        self.__foot_force_release_threshold = float( self.declare_parameter( "foot_force_release_threshold", -1.0 ).value )
        if ( not np.isfinite( self.__foot_force_threshold ) or self.__foot_force_threshold <= 0.0
             or not ( self.__foot_force_release_threshold == -1.0
                      or 0.0 < self.__foot_force_release_threshold < self.__foot_force_threshold ) ):
            raise ValueError( "Require a positive foot force threshold and a release threshold below it, or -1 to disable hysteresis" )

        #: Age beyond which force readings count as missing, s.
        self.__foot_force_timeout          = float( self.declare_parameter( "foot_force_timeout", DEFAULT_FOOT_FORCE_TIMEOUT,
                                                                            ParameterDescriptor( description = "Older force readings count as missing, s." ) ).value )

        #: Without forces: true puts all feet in stance, false skips samples.
        self.__assume_stance_without_force = self.declare_parameter( "assume_stance_without_force", DEFAULT_ASSUME_STANCE_WITHOUT_FORCE,
                                                                     ParameterDescriptor( description = "Without forces: true = all feet in stance, false = skip samples." ) ).value

        #: Correction tick every N IMU messages or periods (at least 1).
        self.__imu_decimation              = max( 1, int( self.declare_parameter( "imu_decimation", DEFAULT_IMU_DECIMATION,
                                                                                  ParameterDescriptor( description = "Process every Nth IMU message." ) ).value ) )

        #: Whether odom_frame -> base_frame is broadcast on TF.
        self.__publish_tf                  = bool( self.declare_parameter( "publish_tf", DEFAULT_PUBLISH_TF,
                                                                           ParameterDescriptor( description = "Broadcast odom_frame -> base_frame." ) ).value )

        #: Whether the external odometry anchor odom_frame -> odometry frame (T_WO) is broadcast on /tf_static.
        self.__publish_anchor_tf           = bool( self.declare_parameter( "publish_odometry_anchor_tf", True,
                                                                           ParameterDescriptor( description = "Broadcast the external odometry anchor T_WO as odom_frame -> the odometry's header.frame_id (camera_init for FAST-LIO) on /tf_static, each time it is set." ) ).value )

        #: Frame of the published twist.
        self.__twist_frame                 = TwistFrame( self.declare_parameter( "twist_frame", str( DEFAULT_TWIST_FRAME ),
                                                                                 ParameterDescriptor( description = "Twist frame: base (REP 105) or world." ) ).value )

        #: Foot sphere radius of the rolling-foot term; 0 turns it off, m.
        self.__rolling_foot_radius         = float( self.declare_parameter( "rolling_foot_radius", DEFAULT_ROLLING_FOOT_RADIUS,
                                                                            ParameterDescriptor( description = "Foot sphere radius for the rolling-foot term, m; 0 turns it off." ) ).value )

        #: Time with no stance foot after which the state is reinitialized from IMU and kinematics every sample; 0 turns it off, s.
        self.__no_contact_hold_time        = float( self.declare_parameter( "no_contact_hold_time", DEFAULT_NO_CONTACT_HOLD_TIME,
                                                                            ParameterDescriptor( description = "With no stance foot for longer than this, s, reinitialize from IMU and kinematics every sample; 0 turns it off." ) ).value )
        sensor_qos_depth                   = int( self.declare_parameter( "sensor_qos_depth", DEFAULT_SENSOR_QOS_DEPTH,
                                                                          ParameterDescriptor( description = "Queue depth of the sensor subscriptions; smaller drops stale samples instead of queueing them (lower latency, fewer samples)." ) ).value )

        #: Source of the base orientation after start-up.
        self.__orientation_source          = OrientationSource( self.declare_parameter( "orientation_source", str( DEFAULT_ORIENTATION_SOURCE ),
                                                                                        ParameterDescriptor( description = "filter, imu_tilt (IMU roll and pitch as a measurement) or imu_full (full IMU orientation as a measurement)." ) ).value )

        #: Largest IMU time step propagated; a larger gap resets the time reference and skips the sample, s.
        self.__max_dt                      = float( self.declare_parameter( "max_dt", MAX_DT,
                                                                            ParameterDescriptor( description = "Largest IMU time step propagated, s; a larger gap resets the time reference and skips the sample." ) ).value )
        odometry_qos_depth                 = int( self.declare_parameter( "odometry_qos_depth", DEFAULT_ODOMETRY_QOS_DEPTH,
                                                                          ParameterDescriptor( description = "Queue depth of the odometry publisher." ) ).value )

        #: Smallest time between a foot's measured-contact messages while its flag and touchdown do not change; 0 publishes every sample, s.
        self.__measured_contact_period     = float( self.declare_parameter( "measured_contact_period", DEFAULT_MEASURED_CONTACT_PERIOD,
                                                                            ParameterDescriptor( description = "Smallest time between a foot's measured-contact messages while its flag and touchdown do not change, s; 0 publishes every force sample." ) ).value )

        #: Whether stance feet are measured at the start plane's height (flat ground).
        self.__is_foot_height_measured     = bool( self.declare_parameter( "foot_height_measurement", False,
                                                                            ParameterDescriptor( description = "Measure stance feet at the start plane's height (flat ground; legubiao's KF feet_heights), noise noise.foot_height_noise." ) ).value )
        decimation_mode                    = self.declare_parameter( "imu_decimation_mode", DEFAULT_IMU_DECIMATION_MODE,
                                                                     ParameterDescriptor( description = "count (every Nth received IMU message) or stamp (samples imu_decimation IMU periods apart by stamp)." ) ).value

        #: Nominal IMU period for imu_decimation_mode stamp, s.
        self.__imu_period                  = float( self.declare_parameter( "imu_period", DEFAULT_IMU_PERIOD,
                                                                            ParameterDescriptor( description = "Nominal IMU period for imu_decimation_mode stamp, s." ) ).value )
        joint_matching                     = self.declare_parameter( "joint_state_matching", DEFAULT_JOINT_STATE_MATCHING,
                                                                     ParameterDescriptor( description = "latest (newest received joint state) or at_or_before (newest at or before the IMU stamp)." ) ).value
        if decimation_mode not in ( "count", "stamp" ) or joint_matching not in ( "latest", "at_or_before" ):
            raise ValueError( "imu_decimation_mode must be count or stamp, joint_state_matching latest or at_or_before" )

        #: Whether correction ticks are spaced by IMU stamp (stamp) rather than by message count (count).
        self.__is_stamp_decimated          = decimation_mode == "stamp"

        #: Whether joint states are matched at or before the IMU stamp (at_or_before) rather than newest received (latest).
        self.__is_joint_state_matched      = joint_matching == "at_or_before"
        executor                           = self.declare_parameter( "executor", DEFAULT_EXECUTOR,
                                                                     ParameterDescriptor( description = "single_threaded (bounded memory; samples the node cannot serve are dropped by DDS) or events (rclpy EventsExecutor; its event queue grows without bound while the node is CPU-bound)." ) ).value
        if executor not in ( "single_threaded", "events" ):
            raise ValueError( "executor must be single_threaded or events" )

        #: Gravity magnitude used in the IMU prediction, m/s^2.
        self.__gravity                     = float( self.declare_parameter( "gravity", DEFAULT_GRAVITY,
                                                                            ParameterDescriptor( description = "Gravity magnitude used in the IMU prediction, m/s^2." ) ).value )
        imu_propagation                    = self.declare_parameter( "imu_propagation", DEFAULT_IMU_PROPAGATION,
                                                                     ParameterDescriptor( description = "every_sample (every received IMU sample propagates; imu_decimation sets only the correction rate) or at_tick (one propagation per correction tick)." ) ).value
        kinematic_update                   = self.declare_parameter( "kinematic_update", DEFAULT_KINEMATIC_UPDATE,
                                                                     ParameterDescriptor( description = "all (every foot, constant noise noise.kinematics_noise) or stance (slip-tested stance feet, touchdown re-anchor, Jacobian-propagated noise; opt-in)." ) ).value
        if imu_propagation not in ( "every_sample", "at_tick" ) or kinematic_update not in ( "stance", "all" ):
            raise ValueError( "imu_propagation must be every_sample or at_tick, kinematic_update stance or all" )

        #: Whether every IMU sample propagates (every_sample) rather than one propagation per tick (at_tick).
        self.__is_every_sample_propagated  = imu_propagation == "every_sample"

        #: Whether the kinematic update uses slip-tested stance feet (stance) rather than every foot (all).
        self.__is_stance_conditioned       = kinematic_update == "stance"

        #: Joint encoder noise sigma_q in R_KF = sigma_s^2 I + sigma_q^2 J J^T, rad.
        self.__joint_position_noise        = float( self.declare_parameter( "joint_position_noise", DEFAULT_JOINT_POSITION_NOISE,
                                                                            ParameterDescriptor( description = "Joint encoder noise sigma_q in R_KF = sigma_s^2 I + sigma_q^2 J J^T, rad." ) ).value )

        #: Joint velocity noise sigma_qdot of the slip test, rad/s.
        self.__joint_velocity_noise        = float( self.declare_parameter( "joint_velocity_noise", DEFAULT_JOINT_VELOCITY_NOISE,
                                                                            ParameterDescriptor( description = "Joint velocity noise sigma_qdot of the slip test, rad/s." ) ).value )

        #: Allowed stance-foot velocity sigma_slip of the slip test, m/s.
        self.__slip_velocity_noise         = float( self.declare_parameter( "slip_velocity_noise", DEFAULT_SLIP_VELOCITY_NOISE,
                                                                            ParameterDescriptor( description = "Allowed stance-foot velocity sigma_slip of the slip test, m/s." ) ).value )

        #: Chi-square bound on the slip statistic D^2 (3 DOF); larger values reject fewer feet.
        self.__slip_gate                   = float( self.declare_parameter( "slip_gate", DEFAULT_SLIP_GATE,
                                                                            ParameterDescriptor( description = "Chi-square bound on the slip statistic D^2 (3 DOF); larger values reject fewer feet." ) ).value )


        external_odometry_topic                = topic_names[ "subscribers.external_odometry.topic_name" ]

        #: Largest stamp offset between odometry and IMU accepted by covariance intersection, s.
        self.__external_odometry_max_offset    = float( self.declare_parameter( "external_odometry_max_time_offset", 0.05 ).value )

        #: Chi-square gate of the covariance-intersection update (chi^2_6, p = 0.001).
        self.__external_odometry_gate          = float( self.declare_parameter( "external_odometry_gate", 22.46 ).value )

        # sequential: ordinary EKF update (default, 2026-12-07); covariance_intersection gave FAST-LIO zero weight (omega = 1) in replay
        #: How a gated external odometry pose enters the filter.
        self.__external_odometry_update        = OdometryUpdate( self.declare_parameter( "external_odometry_update", "sequential" ).value )

        #: Largest position increment mismatch per sample before the odometry sample is rejected (sequential), m.
        self.__external_odometry_increment_position_max = float( self.declare_parameter( "external_odometry_increment_position_max", 0.05 ).value )

        #: Largest rotation increment mismatch per sample before the odometry sample is rejected, rad.
        self.__external_odometry_increment_rotation_max = float( self.declare_parameter( "external_odometry_increment_rotation_max", 0.05 ).value )

        #: Anchor policy on a rejected sequential sample (owner test C4, 2026-12-16): reanchor (approved, eq:se-odometry-increment-reference)
        #: re-anchors T_WO at the filter pose; keep leaves T_WO unchanged and only advances the increment reference.
        self.__external_odometry_rejection_anchor = str( self.declare_parameter( "external_odometry_rejection_anchor", "reanchor" ).value )

        #: Criterion that chooses the covariance-intersection weight omega.
        self.__external_odometry_criterion     = IntersectionCriterion( self.declare_parameter( "external_odometry_criterion", "determinant" ).value )

        #: Position standard deviation added to the message covariance, or used when it is not positive definite, m.
        self.__external_odometry_position_std  = float( self.declare_parameter( "external_odometry_position_std", 0.05 ).value )

        #: Rotation standard deviation added to the message covariance, or used when it is not positive definite, rad.
        self.__external_odometry_rotation_std  = float( self.declare_parameter( "external_odometry_rotation_std", 0.02 ).value )

        #: Order and rotation convention of the external odometry pose covariance.
        self.__external_odometry_layout        = OdometryCovarianceLayout( self.declare_parameter( "external_odometry_covariance_layout", "nav_msgs",
                                                                                                   ParameterDescriptor( description = "nav_msgs ((position, rotation), fixed-axis rotation; VIO, localizers) or fast_lio ((rotation, position), body-axis rotation)." ) ).value )

        #: Pose components of the external odometry that are fused (sequential).
        self.__external_odometry_dof           = OdometryDegreesOfFreedom( self.declare_parameter( "external_odometry_dof", "position_yaw",
                                                                                                   ParameterDescriptor( description = "Fused components (sequential): pose, position_yaw (roll and pitch stay with gravity) or planar_yaw." ) ).value )

        #: Oldest odometry stamp fused against the filter's pose history (sequential), s.
        self.__external_odometry_max_delay     = float( self.declare_parameter( "external_odometry_max_delay", 0.2,
                                                                                ParameterDescriptor( description = "Oldest odometry stamp fused against the filter's pose history, s (sequential)." ) ).value )

        #: Scale kappa >= 1 on the odometry covariance: allowance for the shared IMU and time-correlated drift (sequential).
        self.__external_odometry_scale         = float( self.declare_parameter( "external_odometry_covariance_scale", 1.0,
                                                                                ParameterDescriptor( description = "kappa >= 1 on the odometry covariance: allowance for the shared IMU and time-correlated drift (sequential)." ) ).value )

        #: Smallest stamp interval between fused odometry samples; 0 fuses every sample (sequential), s.
        self.__external_odometry_min_interval  = float( self.declare_parameter( "external_odometry_min_interval", 0.0,
                                                                                ParameterDescriptor( description = "Smallest stamp interval between fused odometry samples, s; 0 fuses every sample (sequential)." ) ).value )

        #: Transform T_body,B from the odometry body frame to the base; identity for the Go2 (imu_link = trunk).
        self.__transform_body_base             = np.array( self.declare_parameter( "external_odometry_body_to_base",
                                                                                   np.eye( 4 ).flatten().tolist() ).value, dtype = float ).reshape( 4, 4 )


        defaults     = EkfNoise()

        #: EKF noise and initial-uncertainty standard deviations (noise.* parameters).
        self.__noise = EkfNoise( **{ name : self.declare_parameter( f"noise.{name}", getattr( defaults, name ),
                                                                     ParameterDescriptor( description = f"EKF noise parameter {name}." ) ).value
                                     for name in defaults.__dataclass_fields__ } )


        if len( force_topics ) != len( FOOT_NAMES ):
            raise RuntimeError( f"Parameter 'foot_force_topics' needs {len( FOOT_NAMES )} topics (FL, FR, RL, RR)." )
        if not urdf_path:
            raise RuntimeError( "Parameter 'urdf_path' is empty; point it at the Go2 URDF." )

        #: Pinocchio leg kinematics model loaded from the URDF.
        self.__kinematics = load_leg_kinematics_model( urdf_path )


        #: Filter state; None until the first IMU sample with contacts and joint states.
        self.__state             = None

        #: Stamp of the last propagated IMU sample, s.
        self.__last_imu_time     = None

        #: Node-clock time of the last IMU callback, ns; a backward jump resets the filter.
        self.__last_node_time    = None

        #: Latest joint positions by joint name, rad; None until a joint state arrives.
        self.__joint_positions   = None

        #: Latest joint velocities by joint name, rad/s.
        self.__joint_velocities  = {}

        #: Latest measured contact flags, order FL, FR, RL, RR; None until a force arrives.
        self.__contact_flags     = None

        #: Latest contact-force magnitude per foot, N.
        self.__force_magnitudes  = np.zeros( len( FOOT_NAMES ) )

        #: Stamp of the last swing-to-stance edge per foot, s; 0 when unknown.
        self.__touchdown_times   = np.zeros( len( FOOT_NAMES ) )

        #: Stamp of the last force message per foot, s; NaN before the first.
        self.__last_force_times  = np.full( len( FOOT_NAMES ), np.nan )

        #: Recent (stamp, in_contact) records per foot, for causal contact matching.
        self.__contact_history = [ deque( maxlen = CONTACT_HISTORY_CAPACITY ) for _ in FOOT_NAMES ]

        #: Last published (stamp, in_contact, touchdown) per foot.
        self.__last_contact_messages = [ None ] * len( FOOT_NAMES )

        #: Number of IMU messages received, for count decimation.
        self.__imu_count         = 0

        #: Stamp of the last correction tick, s.
        self.__last_tick_time    = None

        #: Valid stance flags c_valid at the previous tick, for touchdown edges.
        self.__previous_valid_flags = np.zeros( len( FOOT_NAMES ), dtype = bool )

        #: (t, p_hat, R_hat) after each tick, for delayed odometry.
        self.__pose_history      = deque( maxlen = POSE_HISTORY_CAPACITY )

        #: Stamp of the last fused odometry sample, s.
        self.__last_odometry_fused_time = None

        #: (stamp, positions, velocities) joint states kept for joint_state_matching at_or_before.
        self.__joint_state_history = []

        #: Stamp of the last tick with a stance foot, s, for the no-contact hold.
        self.__last_contact_time = None

        #: Latest external odometry sample (t, p, R, Sigma) not yet fused.
        self.__external_odometry_sample = None

        #: Anchor transform T_WO from the odometry frame to the world frame, set at the first aligned sample.
        self.__transform_world_odom     = None

        #: header.frame_id of the latest external odometry message (the frame O of T_WO).
        self.__external_odometry_frame  = ""

        #: (p_odo, R_odo, p_hat, R_hat) in the world frame at the previous odometry sample, after its fusion.
        self.__external_odometry_previous = None

        #: Number of failed sequential external odometry increment checks in the current clock epoch.
        self.__external_odometry_rejection_count = 0


        sensor_qos                       = QoSProfile( reliability = ReliabilityPolicy.BEST_EFFORT, history = HistoryPolicy.KEEP_LAST,
                                                       depth = max( 1, sensor_qos_depth ) )   # 1 kHz sensors; older samples are useless to the filter
        odometry_qos                     = QoSProfile( reliability = ReliabilityPolicy.RELIABLE, history = HistoryPolicy.KEEP_LAST,
                                                       depth = max( 1, odometry_qos_depth ) )   # consumers want the latest estimate

        #: IMU subscription.
        self.__imu_subscription          = self.create_subscription( Imu, imu_topic, self.imu_callback, sensor_qos )

        #: Joint-state subscription.
        self.__joint_states_subscription = self.create_subscription( JointState, joint_topic, self.joint_states_callback, sensor_qos )

        #: Foot force subscriptions, order FL, FR, RL, RR.
        self.__foot_force_subscriptions  = [ self.create_subscription( WrenchStamped, topic,
                                                                       lambda message, i = foot_index: self.foot_force_callback( message, i ),
                                                                       sensor_qos )
                                             for foot_index, topic in enumerate( force_topics ) ]

        #: External odometry subscription; None when its topic is empty.
        self.__external_odometry_subscription = ( self.create_subscription( Odometry, external_odometry_topic, self.external_odometry_callback, sensor_qos )
                                                  if external_odometry_topic else None )

        #: Publisher of the measured foot contacts (reliable; read by the WBC).
        self.__measured_contact_publisher = self.create_publisher( MeasuredFootContact, topic_names[ "publishers.measured_contact.topic_name" ], 10 )

        #: Publisher of the odometry estimate.
        self.__odometry_publisher        = self.create_publisher( Odometry, output_topic, odometry_qos )

        #: Publisher of [ t, NIS_kin, dof_kin, NIS_odo, dof_odo ].
        self.__innovation_publisher      = self.create_publisher( Float64MultiArray, topic_names[ "publishers.innovation.topic_name" ], 10 )

        #: TF broadcaster of odom_frame -> base_frame; None when publish_tf is false.
        self.__transform_broadcaster     = TransformBroadcaster( self ) if self.__publish_tf else None

        #: Static TF broadcaster of the anchor odom_frame -> odometry frame; None when publish_odometry_anchor_tf is false.
        self.__anchor_broadcaster        = StaticTransformBroadcaster( self ) if self.__publish_anchor_tf else None


        # live tuning: the noise standard deviations ( tuning_config.yaml ) can be set from rqt or ros2 param set; every
        # other parameter is read once above, so it is marked read_only here ( after all declarations, which would
        # otherwise run the callback too ). The single-threaded executor runs the callback between samples.
        #: Parameter names that stay live-tunable; every other parameter is made read-only.
        self.__tuning_names = { "joint_position_noise", "joint_velocity_noise", "slip_velocity_noise",
                                *( f"noise.{name}" for name in EkfNoise.__dataclass_fields__ ) }
        for name, parameter in self._parameters.items():
            if name in self.__tuning_names or name == "use_sim_time":
                continue
            descriptor           = copy.deepcopy( self.describe_parameter( name ) )   # describe_parameter returns the stored object
            if descriptor.read_only:
                continue     # already read-only ( rclpy's own, e.g. start_type_description_service )
            descriptor.read_only = True
            self.set_descriptor( name, descriptor )
        self.add_on_set_parameters_callback( self.__on_tuning_parameters )


        self.get_logger().info( f"State estimation running; publishing {output_topic}" )


    def __on_tuning_parameters( self, parameters ) -> SetParametersResult:
        """Range-check and apply live noise changes (positive, finite); used from the next sample, init_* at the next (re)initialisation."""


        for parameter in parameters:
            if parameter.name in self.__tuning_names and not ( math.isfinite( parameter.value ) and parameter.value > 0.0 ):
                return SetParametersResult( successful = False, reason = f"{parameter.name} must be positive and finite" )
        for parameter in parameters:
            if parameter.name not in self.__tuning_names:
                continue
            if parameter.name.startswith( "noise." ):
                self.__noise = dataclasses.replace( self.__noise, **{ parameter.name[ len( "noise." ): ] : float( parameter.value ) } )
            else:
                setattr( self, f"_StateEstimationNode__{parameter.name}", float( parameter.value ) )
            self.get_logger().info( f"tuning: {parameter.name} = {parameter.value} from the next sample" )


        return SetParametersResult( successful = True )


    def joint_states_callback( self, message : JointState ) -> None:
        """
        Store the latest joint angles and rates.

        Parameters
        ----------
        message : JointState
            Joint names, angles (rad), and angular velocities (rad/s).

        Returns
        -------
        None
        """


        # pseudo-code:
        # joint_positions = positions indexed by joint name
        # joint_velocities = velocities indexed by joint name
        # at_or_before: append ( stamp, positions, velocities ) to the history, drop entries older than its span,
        #               then keep at most JOINT_STATE_HISTORY_CAPACITY newest entries (repeated or frozen stamps stop the span trim)


        self.__joint_positions  = convert_joint_state_message_to_positions( message )
        self.__joint_velocities = convert_joint_state_message_to_velocities( message )
        if self.__is_joint_state_matched:
            stamp = convert_stamp_to_seconds( message )
            self.__joint_state_history.append( ( stamp, self.__joint_positions, self.__joint_velocities ) )
            self.__joint_state_history.sort( key = lambda entry: entry[ 0 ] )
            cutoff = self.__joint_state_history[ -1 ][ 0 ] - JOINT_STATE_HISTORY_SPAN
            while len( self.__joint_state_history ) > 1 and self.__joint_state_history[ 1 ][ 0 ] < cutoff:
                self.__joint_state_history.pop( 0 )
            del self.__joint_state_history[ : -JOINT_STATE_HISTORY_CAPACITY ]


    def foot_force_callback( self, message : WrenchStamped, foot_index : int ) -> None:
        """
        Store one foot's force magnitude and stamp and refresh the contact flags.

        Publishes the foot's measured contact with the stamp of its last observed swing-to-stance edge.

        Parameters
        ----------
        message : WrenchStamped
            Timestamped foot force, N.
        foot_index : int
            Index in FL, FR, RL, RR order.

        Returns
        -------
        None
        """


        # Reference: contract:se-foot-force-message
        # Companion: ../pseudocode/state_estimation_node.md#foot-force-callback-pseudocode
        # pseudo-code:
        # if force is not finite, or stamp <= 0, or stamp <= last_force_time[i]: ignore the sample
        # force_magnitude[i] = norm(force)
        # last_force_time[i] = stamp
        # contact_flags = apply the threshold or configured hysteresis to the force magnitudes
        # store the resulting ( stamp, contact flag ) in this foot's bounded history
        # touchdown_time[i] = 0      if foot i is in swing, or the previous sample is missing or older than the timeout
        #                   = stamp  if foot i just changed from swing to stance
        #                   (kept)   otherwise
        # publish MeasuredFootContact( header, i, touchdown_time[i], contact_flags[i] ) if the flag or touchdown changed,
        #     or measured_contact_period has passed since foot i's last message (every sample when the period is 0)


        stamp            = convert_stamp_to_seconds( message )
        previous_stamp   = self.__last_force_times[ foot_index ]
        if stamp <= 0 or stamp <= previous_stamp:
            return                                       # repeated or old stamp: return before any work (executor load, L8)
        previous_contact = self.__contact_flags is not None and self.__contact_flags[ foot_index ]
        magnitude        = compute_force_magnitude( convert_wrench_message_to_force( message ) )
        if not np.isfinite( magnitude ):
            return


        self.__force_magnitudes[ foot_index ] = magnitude
        self.__last_force_times[ foot_index ] = stamp
        is_contact_continuous = np.isfinite( previous_stamp ) and stamp - previous_stamp <= self.__foot_force_timeout
        if self.__foot_force_release_threshold < 0.0:
            self.__contact_flags = is_foot_in_stance( self.__force_magnitudes, self.__foot_force_threshold )
        else:
            previous_flags = self.__contact_flags.copy() if self.__contact_flags is not None else np.zeros( len( FOOT_NAMES ), dtype = bool )
            previous_flags[ foot_index ] = previous_contact and is_contact_continuous
            self.__contact_flags = is_foot_in_stance_with_hysteresis(
                self.__force_magnitudes, previous_flags, self.__foot_force_threshold, self.__foot_force_release_threshold )

        if not self.__contact_flags[ foot_index ] or not is_contact_continuous:
            self.__touchdown_times[ foot_index ] = 0.0
        elif not previous_contact:
            self.__touchdown_times[ foot_index ] = stamp


        # each message costs the Python executor time that the IMU callback needs (four 1 kHz force topics)
        in_contact = bool( self.__contact_flags[ foot_index ] )
        self.__contact_history[ foot_index ].append( ( stamp, in_contact ) )
        touchdown  = float( self.__touchdown_times[ foot_index ] )
        last       = self.__last_contact_messages[ foot_index ]
        if last is not None and last[ 1 ] == in_contact and last[ 2 ] == touchdown and stamp - last[ 0 ] < self.__measured_contact_period:
            return
        self.__last_contact_messages[ foot_index ] = ( stamp, in_contact, touchdown )
        self.__measured_contact_publisher.publish( MeasuredFootContact( header         = message.header,
                                                                        foot_index     = foot_index,
                                                                        touchdown_time = touchdown,
                                                                        in_contact     = in_contact ) )


    def imu_callback( self, message : Imu ) -> None:
        """
        Process an eligible IMU sample, update the filter, and publish the estimate.

        Parameters
        ----------
        message : Imu
            Timestamped orientation, acceleration (m/s^2), and angular velocity (rad/s).

        Returns
        -------
        None
        """


        # Reference: contract:se-imu-tick
        # Companion: ../pseudocode/state_estimation_node.md#imu-callback-pseudocode
        # pseudo-code:
        # if joint states or contact flags are unavailable: return
        # tick = uninitialized, or is_imu_sample_due( t, t_tick, N, T_IMU ) ( stamp ), or every Nth message ( count )      eq:se-correction-tick
        # every_sample and initialized: dt = t - t_last ; dt <= 0: return ; dt > max_dt: t_tick = t, return
        #                               x = apply_imu_prediction( x, imu, c, dt )                                        eq:se-per-sample-step
        # if not tick: return
        # joints = latest | select_joint_state_at_or_before( history, stamp ) ; none: return ; z = forward_kinematics( q )
        # if uninitialized: initialize state, t_last and t_tick; return
        # dt_tick = t - t_tick ; t_tick = t ; skip if dt_tick <= 0 or dt_tick > max_dt
        # if no-contact hold is active: reinitialize state; publish; return
        # if rolling correction enabled: apply rolling foot motion over dt_tick
        # stance: ( at_tick: x = apply_imu_prediction( x, imu, c, dt_tick ) )
        #         J = leg Jacobians ; r_dot = J q_dot ; c_valid = get_valid_stance_flags( x, w_m, z, r_dot, J, c )
        #         x, eta, m = correct_state_at_tick( x, z, c_valid, c_valid_prev, R_KF( J ) [, R_m, h_0] )
        # all:    at_tick: x = update_state_estimate( x, imu, z, c, dt_tick [, R_m, h_0] )
        #         every_sample: eta = NIS of every foot ; x = update_state_with_kinematics( x, z ) [, foot heights, orientation ]
        # append ( t, p, R ) to the pose history ; fuse external odometry ; publish [ t, eta, m, eta_odo, m_odo ] and the odometry


        node_time = self.get_clock().now().nanoseconds
        if self.__last_node_time is not None and node_time < self.__last_node_time:
            self.__state = None
            self.__last_imu_time = None
            self.__last_contact_time = None
            self.__imu_count = 0
            self.__last_tick_time = None
            self.__previous_valid_flags = np.zeros( len( FOOT_NAMES ), dtype = bool )
            self.__pose_history.clear()
            self.__last_odometry_fused_time = None
            self.__external_odometry_sample = None                     # the anchor and the gate reference belong to the old run
            self.__transform_world_odom = None
            self.__external_odometry_previous = None
            self.__external_odometry_rejection_count = 0
            self.__joint_positions = None
            self.__joint_velocities = {}
            self.__joint_state_history.clear()
            self.__force_magnitudes.fill( 0.0 )
            self.__last_force_times.fill( np.nan )
            self.__touchdown_times.fill( 0.0 )
            self.__contact_flags = None
            for history in self.__contact_history:
                history.clear()
            self.__last_contact_messages = [ None ] * len( FOOT_NAMES )
        self.__last_node_time = node_time

        contact = self.__get_contact_flags( convert_stamp_to_seconds( message ) )
        if not self.__has_received_joint_states() or contact is None:
            return

        # Reference: contract:se-imu-propagation-selection; eq:se-imu-decimation-selection
        # every_sample: each received sample propagates the state (eq:se-per-sample-step); the correction runs only at a tick,
        # imu_decimation IMU periods after the last tick in sensor time ( stamp ) or every Nth message ( count ) (eq:se-correction-tick)
        stamp             = convert_stamp_to_seconds( message )
        self.__imu_count += 1
        quat, accel, gyro = convert_imu_message_to_arrays( message )
        is_tick           = ( self.__state is None or ( is_imu_sample_due( stamp, self.__last_tick_time, self.__imu_decimation, self.__imu_period )
                                                        if self.__is_stamp_decimated else self.__imu_count % self.__imu_decimation == 0 ) )
        if self.__state is not None and self.__is_every_sample_propagated:
            dt = stamp - self.__last_imu_time
            if dt <= 0.0:
                return                                   # repeated or out-of-order sample
            self.__last_imu_time = stamp
            if dt > self.__max_dt:
                self.__last_tick_time = stamp            # gap: restart the time reference without propagating
                return
            self.__state = apply_imu_prediction( self.__state, accel, gyro, contact, dt, self.__noise, self.__gravity )
        if not is_tick:
            return


        joints = ( select_joint_state_at_or_before( self.__joint_state_history, stamp ) if self.__is_joint_state_matched
                   else ( stamp, self.__joint_positions, self.__joint_velocities ) )
        if joints is None or stamp - joints[ 0 ] > self.__max_dt:
            return
        _, joint_positions, joint_velocities = joints
        foot_body = compute_foot_positions_body( self.__kinematics, joint_positions )


        if self.__state is None:
            rotation                 = compute_rotation_from_quaternion( quat ) if np.linalg.norm( quat ) > MIN_QUATERNION_NORM else np.eye( 3 )
            self.__state             = get_initial_state( rotation, foot_body, self.__noise )
            self.__last_imu_time     = stamp
            self.__last_tick_time    = stamp
            self.__last_contact_time = stamp
            return


        dt                    = stamp - self.__last_tick_time    # tick interval: the rolling-foot motion and the at_tick propagation
        self.__last_tick_time = stamp
        if not self.__is_every_sample_propagated:
            self.__last_imu_time = stamp
        if dt <= 0.0 or dt > self.__max_dt:
            return


        # no stance foot for longer than the hold time (lying with limp legs, lifted): velocity is unobservable, so
        # hold the state from the IMU orientation and the kinematics instead of integrating the IMU alone
        if np.any( contact ):
            self.__last_contact_time = stamp
        if self.__no_contact_hold_time > 0.0 and stamp - self.__last_contact_time > self.__no_contact_hold_time:
            rotation     = compute_rotation_from_quaternion( quat ) if np.linalg.norm( quat ) > MIN_QUATERNION_NORM else self.__state.rotation
            self.__state = get_reinitialized_state( self.__state, rotation, foot_body, self.__noise )
            self.publish_odometry( message, gyro )
            return


        if self.__rolling_foot_radius > 0.0:
            omega_relative         = compute_foot_angular_velocities_body( self.__kinematics, joint_positions, joint_velocities )
            foot_center_velocities = compute_rolling_foot_center_velocities_body( gyro - self.__state.gyro_bias, omega_relative,
                                                                                  self.__state.rotation, self.__rolling_foot_radius )
            self.__state           = apply_rolling_foot_motion( self.__state, foot_center_velocities, contact, dt )


        # orientation_source imu_tilt / imu_full: the IMU's orientation output as a measurement (an unset quaternion is not used)
        rotation_measured = ( compute_rotation_from_quaternion( quat ) if self.__orientation_source != OrientationSource.FILTER
                              and np.linalg.norm( quat ) > MIN_QUATERNION_NORM else None )
        ground_height     = 0.0 if self.__is_foot_height_measured else None    # h_0 = 0: the feet's mean height at initialization
        nis_kinematics, dof_kinematics = float( "nan" ), 0
        if self.__is_stance_conditioned:
            if not self.__is_every_sample_propagated:
                self.__state = apply_imu_prediction( self.__state, accel, gyro, contact, dt, self.__noise, self.__gravity )
            leg_jacobians   = compute_leg_jacobians_body( self.__kinematics, joint_positions )
            foot_velocities = compute_foot_velocities_body( self.__kinematics, joint_positions, joint_velocities )
            valid_flags     = get_valid_stance_flags( self.__state, gyro, foot_body, foot_velocities, leg_jacobians, contact,
                                                      self.__joint_velocity_noise, self.__slip_velocity_noise, self.__slip_gate )
            kinematic_noise = compute_kinematics_measurement_noise( leg_jacobians, self.__noise.kinematics_noise, self.__joint_position_noise )
            self.__state, nis_kinematics, dof_kinematics = correct_state_at_tick( self.__state, foot_body, valid_flags, self.__previous_valid_flags,
                                                                                  kinematic_noise, self.__noise, rotation_measured,
                                                                                  self.__orientation_source, ground_height )
            self.__previous_valid_flags = valid_flags
        elif not self.__is_every_sample_propagated:
            self.__state = update_state_estimate( self.__state, accel, gyro, foot_body, contact, dt, self.__noise, rotation_measured,
                                                  self.__orientation_source, self.__gravity, ground_height )
        else:

            # every_sample: the state is already propagated to this tick, so only the corrections of update_state_estimate run
            all_feet                       = np.ones( len( FOOT_NAMES ), dtype = bool )
            residual, innovation           = compute_stance_kinematics_innovation( self.__state, foot_body, all_feet,
                                                                                   self.__noise.kinematics_noise**2 * np.eye( 3 * len( FOOT_NAMES ) ) )
            nis_kinematics, dof_kinematics = compute_normalized_innovation_squared( residual, innovation ), residual.size
            self.__state                   = update_state_with_kinematics( self.__state, foot_body, self.__noise )
            if ground_height is not None:
                self.__state = update_state_with_foot_heights( self.__state, contact, ground_height, self.__noise )
            if self.__orientation_source != OrientationSource.FILTER and rotation_measured is not None:
                self.__state = update_state_with_imu_orientation( self.__state, rotation_measured, self.__orientation_source, self.__noise )
        self.__pose_history.append( ( stamp, self.__state.position, self.__state.rotation ) )
        nis_odometry, dof_odometry = self.fuse_external_odometry( stamp )

        # publishers.innovation.fps > 0: skip a message within 1 / fps s of the last published one ( a clock reset publishes at once )
        clock_time = self.get_clock().now().nanoseconds * 1e-9
        if not ( self.__innovation_fps > 0.0 and self.__last_innovation_message_time <= clock_time < self.__last_innovation_message_time + 1.0 / self.__innovation_fps ):
            self.__last_innovation_message_time = clock_time
            innovation_data = [ stamp, nis_kinematics, float( dof_kinematics ), nis_odometry, float( dof_odometry ) ]
            if self.__include_odometry_rejection_count:
                innovation_data.append( float( self.__external_odometry_rejection_count ) )
            self.__innovation_publisher.publish( Float64MultiArray( data = innovation_data ) )
        self.publish_odometry( message, gyro )


    def external_odometry_callback( self, message : Odometry ) -> None:
        """Keep the latest external odometry sample; it is fused once, at the next aligned IMU step."""


        self.__external_odometry_sample = convert_odometry_message_to_pose( message )
        self.__external_odometry_frame  = message.header.frame_id


    def fuse_external_odometry( self, stamp : float ) -> tuple[ float, int ]:
        """
        Fuse the latest external odometry sample (FAST-LIO, VIO or a localizer; odometry-fusion diagram: align, anchor, express in W, update).

        Parameters
        ----------
        stamp : float
            Time of the current estimate, s.

        Returns
        -------
        ( float, int )
            NIS of the fused odometry residual and its dimension; nan and 0 when no sample was fused.
        """


        # Reference: eq:se-odometry-covariance-layout, eq:se-odometry-covariance-scale, eq:se-odometry-delayed-residual,
        #            eq:se-odometry-selection, eq:se-odometry-selected-measurement, eq:se-odometry-post-update-pose,
        #            eq:se-odometry-increment-reference, eq:se-odometry-increment-reference-keep
        # Companion: ../pseudocode/state_estimation_node.md#fuse-external-odometry-pseudocode
        # pseudo-code (sequential):
        # if no sample, or not is_odometry_fusion_due( t_o, t_last_fused, Delta t_fuse ): return
        # if t_o > t: keep the sample for a later tick ; if t - t_o > max_delay: drop it
        # p_hat( t_o ), R_hat( t_o ) = compute_estimate_pose_at( pose history, t_o ) ; none: drop
        # first sample: anchor T_WO at the pose at t_o ; return
        # p_B, R_B = odometry pose in W ; Sigma_o = select_covariance( compute_odometry_covariance_layout( Sigma_msg ) )
        # R_odo = compute_scaled_odometry_covariance( compute_odometry_covariance_rotation_map( R_WO, R_o, layout ), Sigma_o, kappa )
        # r_Delta = compute_odometry_increment_residual( reference, p_B, R_B, p_hat( t_o ), R_hat( t_o ) )
        # if is_odometry_increment_consistent( r_Delta ):
        #     r = compute_delayed_odometry_residual( p_hat( t_o ), R_hat( t_o ), p_B, R_B )
        #     x, eta, m = update_state_with_selected_odometry( x, r, R_odo, R_hat( t_o ), dof )
        #     reference = ( p_B, R_B, compute_post_update_pose( p_hat( t_o ), R_hat( t_o ), p^-, R^-, p^+, R^+ ) )
        # else if rejection_anchor = keep:                               eq:se-odometry-increment-reference-keep (C4 test)
        #     reference = ( p_B, R_B, p_hat( t_o ), R_hat( t_o ) )         T_WO unchanged
        # else:                                                          eq:se-odometry-increment-reference
        #     increment the external odometry rejection count
        #     T_WO = compute_odometry_anchor_transform( p_hat( t_o ), R_hat( t_o ), T_body_B, p_odo, R_odo )
        #     reference = ( p_hat( t_o ), R_hat( t_o ), p_hat( t_o ), R_hat( t_o ) )
        nothing = ( float( "nan" ), 0 )
        if self.__external_odometry_sample is None:
            return nothing
        odom_time, odom_position, odom_rotation, message_covariance = self.__external_odometry_sample
        if self.__external_odometry_update == OdometryUpdate.COVARIANCE_INTERSECTION:
            if not is_odometry_time_aligned( odom_time, stamp, self.__external_odometry_max_offset ):
                return nothing
            self.__external_odometry_sample = None
            if self.__transform_world_odom is None:
                self.__transform_world_odom = compute_odometry_anchor_transform( self.__state.position, self.__state.rotation,
                                                                                 self.__transform_body_base, odom_position, odom_rotation )
                self.publish_anchor_transform( odom_time )
                return nothing
            body_position, body_rotation = compute_odometry_pose_in_world( self.__transform_world_odom, odom_position, odom_rotation )
            base_position, base_rotation = compute_base_pose_from_odometry_body( body_position, body_rotation, self.__transform_body_base )
            covariance_odom              = select_external_odometry_covariance( message_covariance, self.__external_odometry_position_std,
                                                                                self.__external_odometry_rotation_std )
            covariance_world             = compute_odometry_covariance_in_world( self.__transform_world_odom[ :3, :3 ], odom_rotation, covariance_odom )
            self.__state                 = update_state_with_odometry( self.__state, base_position, base_rotation, covariance_world,
                                                                       self.__external_odometry_gate, self.__external_odometry_criterion )
            return nothing


        if odom_time > stamp:
            return nothing                                               # newer than the filter: fuse at a later tick
        self.__external_odometry_sample = None
        if ( not is_odometry_fusion_due( odom_time, self.__last_odometry_fused_time, self.__external_odometry_min_interval )
             or stamp - odom_time > self.__external_odometry_max_delay ):
            return nothing
        history_times, history_positions, history_rotations = ( np.array( column ) for column in zip( *self.__pose_history ) )
        pose_at = compute_estimate_pose_at( history_times, history_positions, history_rotations, odom_time )
        if pose_at is None:
            return nothing
        estimate_position, estimate_rotation = pose_at
        if self.__transform_world_odom is None:
            self.__transform_world_odom       = compute_odometry_anchor_transform( estimate_position, estimate_rotation,
                                                                                   self.__transform_body_base, odom_position, odom_rotation )
            self.__external_odometry_previous = ( estimate_position, estimate_rotation, estimate_position, estimate_rotation )
            self.__last_odometry_fused_time   = odom_time
            self.publish_anchor_transform( odom_time )
            return nothing


        body_position, body_rotation = compute_odometry_pose_in_world( self.__transform_world_odom, odom_position, odom_rotation )
        base_position, base_rotation = compute_base_pose_from_odometry_body( body_position, body_rotation, self.__transform_body_base )
        covariance_odom              = select_external_odometry_covariance( compute_odometry_covariance_layout( message_covariance, self.__external_odometry_layout ),
                                                                            self.__external_odometry_position_std, self.__external_odometry_rotation_std )
        covariance_world             = compute_scaled_odometry_covariance(
            compute_odometry_covariance_rotation_map( self.__transform_world_odom[ :3, :3 ], odom_rotation, self.__external_odometry_layout ),
            covariance_odom, self.__external_odometry_scale )

        # gate on the motion since the previous sample (anchor- and drift-free): a jump of the odometry keeps the unfused estimate
        increment_residual = compute_odometry_increment_residual( *self.__external_odometry_previous[ :2 ], base_position, base_rotation,
                                                                  *self.__external_odometry_previous[ 2: ], estimate_position, estimate_rotation )
        self.__last_odometry_fused_time = odom_time
        if not is_odometry_increment_consistent( increment_residual, self.__external_odometry_increment_position_max,
                                                 self.__external_odometry_increment_rotation_max ):

            # Record the gate result before applying the existing anchor policy.
            self.__external_odometry_rejection_count += 1

            # rejected, keep (C4 test, eq:se-odometry-increment-reference-keep): T_WO unchanged; the increment reference advances to this
            # sample, so the next increment is gated afresh. A persistent frame jump is then fused at the next sample (no reacquisition step).
            if self.__external_odometry_rejection_anchor == "keep":
                self.__external_odometry_previous = ( base_position, base_rotation, estimate_position, estimate_rotation )
                return nothing
            # rejected: re-anchor at the filter pose at t_o, so a persistent jump is absorbed by T_WO instead of fused at the next sample
            self.__transform_world_odom       = compute_odometry_anchor_transform( estimate_position, estimate_rotation,
                                                                                   self.__transform_body_base, odom_position, odom_rotation )
            self.__external_odometry_previous = ( estimate_position, estimate_rotation, estimate_position, estimate_rotation )
            self.publish_anchor_transform( odom_time )
            return nothing
        residual = compute_delayed_odometry_residual( estimate_position, estimate_rotation, base_position, base_rotation )
        position_before, rotation_before = self.__state.position, self.__state.rotation
        self.__state, nis, dof = update_state_with_selected_odometry( self.__state, residual, covariance_world, estimate_rotation,
                                                                      self.__external_odometry_dof )
        self.__external_odometry_previous = ( base_position, base_rotation,
                                              *compute_post_update_pose( estimate_position, estimate_rotation, position_before, rotation_before,
                                                                         self.__state.position, self.__state.rotation ) )
        return nis, dof


    def publish_anchor_transform( self, odom_time : float ) -> None:
        """
        Broadcast the external odometry anchor T_WO as odom_frame -> the odometry's frame on /tf_static.

        Called each time T_WO is set (first sample, re-anchor after a rejected increment), so the odometry's own
        transform ( camera_init -> body for FAST-LIO ) joins the TF tree and its body pose is drawn in odom_frame.

        Parameters
        ----------
        odom_time : float
            Stamp of the external odometry sample that set the anchor, s.
        """

        # REVIEW(2026-12-15): anchor TF broadcast after each T_WO assignment (NMPC cf31f5a)


        # Reference: contract:se-odometry-anchor-transform-message
        # Companion: ../pseudocode/state_estimation_node.md#publish-anchor-transform-pseudocode
        # pseudo-code:
        # if enabled and the odometry frame is known: broadcast_static( convert_anchor_transform_to_message( T_WO, t_o, odom_frame, O ) )
        if self.__anchor_broadcaster is None or not self.__external_odometry_frame:
            return
        self.__anchor_broadcaster.sendTransform( convert_anchor_transform_to_message( self.__transform_world_odom, convert_seconds_to_stamp( odom_time ),
                                                                                      self.__odom_frame, self.__external_odometry_frame ) )


    def publish_odometry( self, imu_message : Imu, gyro : np.ndarray ) -> None:
        """
        Publish the current estimate as nav_msgs/Odometry (and the odom -> base transform if enabled).

        The message is built by convert_state_to_odometry_message with the configured odom frame, base frame,
        twist frame and gyroscope noise. With publishers.odometry.fps > 0, a message within 1 / fps s (node clock)
        of the last published one is skipped; a node clock earlier than the last publication time publishes at once.
        The transform is broadcast for every call when TF publishing is enabled, independently of that rate limit.

        Parameters
        ----------
        imu_message : Imu
            IMU sample supplying the estimate timestamp.
        gyro : np.ndarray
            Gyroscope measurement in the base frame, rad/s, shape (3,).

        Returns
        -------
        None
        """


        # Reference: alg:se-publish-odometry
        # Companion: ../pseudocode/state_estimation_node.md#publish-odometry-pseudocode
        # pseudo-code:
        # odometry = convert_state_to_odometry_message( state, gyro, IMU stamp, frames, twist frame, sigma_g )
        # publish odometry ; if TF is enabled, publish the odom -> base transform


        # twist_frame "base": R^T v, w_b (REP 105); "world": v, R w_b (for OCS2 FromOdomTopic)
        # Covariances: pose = [position, orientation]; twist linear in the published twist frame
        odom = convert_state_to_odometry_message( self.__state, gyro, imu_message.header.stamp, self.__odom_frame, self.__base_frame,
                                                  self.__twist_frame, self.__noise.gyro_noise )


        # publishers.odometry.fps > 0: skip a message within 1 / fps s of the last published one ( a clock reset publishes at once )
        clock_time = self.get_clock().now().nanoseconds * 1e-9
        if not ( self.__odometry_fps > 0.0 and self.__last_odometry_message_time <= clock_time < self.__last_odometry_message_time + 1.0 / self.__odometry_fps ):
            self.__last_odometry_message_time = clock_time
            self.__odometry_publisher.publish( odom )
        if self.__transform_broadcaster is not None:
            self.publish_transform( odom )


    def publish_transform( self, odom : Odometry ) -> None:
        """
        Broadcast odom_frame -> base_frame from the estimate's pose.

        Parameters
        ----------
        odom : Odometry
            The published estimate; its header, child frame and pose define the transform.
        """


        # Reference: alg:se-publish-transform
        # Companion: ../pseudocode/state_estimation_node.md#publish-transform-pseudocode
        # pseudo-code:
        # broadcast convert_odometry_message_to_transform( odom )


        self.__transform_broadcaster.sendTransform( convert_odometry_message_to_transform( odom ) )


    def __has_received_joint_states( self ) -> bool:
        """
        Determine whether a joint state has arrived.

        Returns
        -------
        bool
            True once the first joint state message has been stored.
        """


        # pseudo-code:
        # received = joint_positions is set


        return self.__joint_positions is not None


    def __get_contact_flags( self, stamp : float ) -> np.ndarray | None:
        """
        Get the contact flags for an IMU stamp, applying the missing-force policy.

        Parameters
        ----------
        stamp : float
            IMU stamp, s.

        Returns
        -------
        ndarray of bool, shape (4,) | None
            Flags from the newest eligible samples at or before the IMU stamp;
            all True if forces are missing and assume_stance_without_force;
            otherwise None (skip the sample).
        """


        # Reference: contract:se-force-freshness-gate
        # Companion: ../pseudocode/state_estimation_node.md#get-contact-flags-pseudocode
        # pseudo-code:
        # select the newest flag for each foot with 0 <= stamp - force_stamp <= foot_force_timeout
        # all feet matched: return the selected flags; otherwise apply the missing-force policy


        contact      = np.zeros( len( FOOT_NAMES ), dtype = bool )
        missing_feet = []
        for foot_index, history in enumerate( self.__contact_history ):
            record = next( ( record for record in reversed( history ) if record[ 0 ] <= stamp ), None )
            if record is None or stamp - record[ 0 ] > self.__foot_force_timeout:
                missing_feet.append( FOOT_NAMES[ foot_index ] )
            else:
                contact[ foot_index ] = record[ 1 ]

        if not missing_feet:
            return contact


        missing  = ", ".join( missing_feet )
        fallback = "assuming all feet in stance" if self.__assume_stance_without_force else "skipping IMU samples"

        self.get_logger().warning( f"Foot forces missing or stale for {missing}; {fallback}.", throttle_duration_sec = WARN_THROTTLE_S )


        return np.ones( len( FOOT_NAMES ), dtype = bool ) if self.__assume_stance_without_force else None


def is_imu_sample_due( stamp : float, last_stamp : float, decimation : int, imu_period : float ) -> bool:
    """
    Decide whether an IMU sample is at least decimation IMU periods, less half a period, after the last processed one.

    Parameters
    ----------
    stamp : float
        IMU sample stamp, s.
    last_stamp : float
        Stamp of the last processed IMU sample, s.
    decimation : int
        imu_decimation, N.
    imu_period : float
        Nominal IMU period, s.

    Returns
    -------
    bool
        stamp - last_stamp >= ( N - 1/2 ) T_IMU.
    """


    # Reference: eq:se-correction-tick; eq:se-imu-decimation-selection
    # Companion: state_estimation/pseudocode/state_estimation_node.md#is-imu-sample-due-pseudocode
    # pseudo-code:
    # return stamp - last_stamp >= ( decimation - 0.5 ) * imu_period


    return stamp - last_stamp >= ( decimation - 0.5 ) * imu_period


def select_joint_state_at_or_before( history : list, stamp : float ) -> tuple | None:
    """
    Select the newest buffered joint state at or before an IMU stamp.

    Parameters
    ----------
    history : list
        ( stamp, positions, velocities ) tuples ordered by stamp; stamp in s, positions in rad, velocities in rad/s.
    stamp : float
        IMU sample stamp, s.

    Returns
    -------
    tuple | None
        The selected ( stamp, positions, velocities ), or None if every entry is newer than the IMU stamp.
    """


    # Reference: missing in the index (contract; terrain waypoint handoff A3)
    # Companion: state_estimation/pseudocode/state_estimation_node.md#select-joint-state-at-or-before-pseudocode
    # pseudo-code:
    # j* = the last entry whose stamp <= stamp ( history ordered by stamp ); None if there is none


    for entry in reversed( history ):
        if entry[ 0 ] <= stamp:
            return entry
    return None


def main( args : list[ str ] | None = None ) -> None:
    """
    Create the node and spin it.

    Parameters
    ----------
    args : list[ str ] | None
        Command-line arguments for rclpy; None uses sys.argv.
    """


    # pseudo-code:
    # initialize rclpy ; node = StateEstimationNode()
    # executor = SingleThreadedExecutor if parameter executor is single_threaded, else EventsExecutor
    # spin until shutdown ; destroy the node
    # single_threaded is the default: with sensor_qos_depth 1, DDS keeps only the newest sample per topic, so samples the
    # node cannot serve are dropped and memory stays bounded. The EventsExecutor queues one event per arriving message;
    # while the callbacks fall behind (~10 kHz of sensor messages, CPU-bound in simulation) the queue grows without bound
    # (42-57 MB/min on 2026-12-08) and the samples it serves grow stale.


    rclpy.init( args = args )
    node = StateEstimationNode()
    executor = SingleThreadedExecutor() if node.get_parameter( "executor" ).value == "single_threaded" else EventsExecutor()
    executor.add_node( node )


    try:
        executor.spin()
    except ( KeyboardInterrupt, ExternalShutdownException ):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
