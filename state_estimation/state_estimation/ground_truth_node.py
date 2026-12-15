#!/usr/bin/env python3
"""
Created on Tue Dec 01 10:54:02 2026

ROS 2 node: republish the simulator's true base pose and velocity as Odometry.

Subscribes (Gazebo transport, not ROS)
    /world/<world_name>/dynamic_pose/info   gz.msgs.Pose_V (about 60 Hz)
Publishes
    output_topic   nav_msgs/Odometry, default ground_truth/odom
                   pose in the Gazebo world frame (frame_id world_frame),
                   twist in the base frame (child_frame_id base_frame), the
                   same convention as the estimator's output.

No TF is broadcast, so ground truth cannot be mistaken for the estimate.

Why Gazebo transport instead of ros_gz_bridge: the bridge converts Pose_V to
tf2_msgs/TFMessage or geometry_msgs/PoseArray, and in both cases the entity
names (and, for this topic, the stamps) are lost. Only the position in the
array would identify the robot, which is fragile. The gz Python bindings that
ship with gz_sim_vendor keep names and the sim-time stamp.

@author: Andrew Schwebel
"""

from __future__ import annotations

import numpy as np
import rclpy
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

from state_estimation.ground_truth import GroundTruthDifferentiator, GroundTruthSample, PoseSample, get_base_pose_from_entities
from state_estimation.robot_model.go2_constants import BASE_LINK
from state_estimation.ros_conversions import convert_ground_truth_sample_to_odometry_message


#: Time between "no pose yet" checks, s.
STATUS_PERIOD = 5.0

#: Default Gazebo world name, as in the world SDF.
DEFAULT_WORLD_NAME   = "empty"

#: Default model name given to ros_gz_sim create.
DEFAULT_MODEL_NAME   = "robot"

#: Default reported link: the Go2 URDF root link.
DEFAULT_LINK_NAME    = BASE_LINK

#: Default output frame_id: the Gazebo world, never published as TF.
DEFAULT_WORLD_FRAME  = "world"

#: Default child_frame_id: the estimator's child frame, so the two compare directly.
DEFAULT_BASE_FRAME   = BASE_LINK

#: Default output topic, beside state_estimation/odom; never /odom, so no controller acts on truth.
DEFAULT_OUTPUT_TOPIC = "ground_truth/odom"

#: QoS of the ground-truth publisher: reliable, depth 50 (about 1 s at 60 Hz), because evaluation records every sample.
GROUND_TRUTH_QOS = QoSProfile( reliability = ReliabilityPolicy.RELIABLE, history = HistoryPolicy.KEEP_LAST,
                               depth = 50 )


def convert_pose_v_message_to_entities( message : Pose_V ) -> dict[ str, tuple[ np.ndarray, np.ndarray ] ]:
    """
    Convert a gz.msgs.Pose_V to a name -> (position, quaternion wxyz) dictionary.

    Parameters
    ----------
    message : gz.msgs.Pose_V
        Poses of the world's dynamic entities.

    Returns
    -------
    dict[ str, tuple[ np.ndarray, np.ndarray ] ]
        Position (3,) and quaternion (w, x, y, z) (4,) per entity name.
    """


    # pseudo-code:
    # entities[ name ] = ( position, ( w, x, y, z ) ) for every pose in the message


    return { pose.name : ( np.array( [ pose.position.x, pose.position.y, pose.position.z ] ),
                           np.array( [ pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z ] ) )
             for pose in message.pose }


def convert_pose_v_message_to_seconds( message : Pose_V ) -> float:
    """
    Convert a gz.msgs.Pose_V header stamp to seconds.

    Parameters
    ----------
    message : gz.msgs.Pose_V
        Poses of the world's dynamic entities, stamped with Gazebo sim time.

    Returns
    -------
    float
        sec + 1e-9 nsec, s.
    """


    # pseudo-code:
    # t = sec + 1e-9 nsec


    return message.header.stamp.sec + 1e-9 * message.header.stamp.nsec


class GroundTruthNode( Node ):
    """Implements the ground_truth node: Gazebo base poses republished as nav_msgs/Odometry for evaluation only.

    Owns a GroundTruthDifferentiator fed from the Gazebo Pose_V callback; the twist comes from central differences, so
    each message is one pose period late. Never broadcast on TF, so the estimate cannot consume ground truth.

    @see design.md
    @see ../pseudocode/ground_truth_node.md
    """


    def __init__( self ) -> None:
        """Declare parameters, subscribe to the Gazebo pose stream, and create the publisher."""


        # pseudo-code:
        # read the world, model, link, frames and topics from the parameters
        # differentiator = GroundTruthDifferentiator() ; create the publisher ; subscribe to the Gazebo Pose_V topic ; start the status timer


        super().__init__( "ground_truth" )


        world_name          = self.declare_parameter( "world_name", DEFAULT_WORLD_NAME, ParameterDescriptor( description = "Gazebo world name." ) ).value

        #: Gazebo model of the robot.
        self.__model_name   = self.declare_parameter( "model_name", DEFAULT_MODEL_NAME, ParameterDescriptor( description = "Gazebo model of the robot." ) ).value

        #: Link whose pose is reported.
        self.__link_name    = self.declare_parameter( "link_name", DEFAULT_LINK_NAME, ParameterDescriptor( description = "Link whose pose is reported." ) ).value

        #: frame_id of the output odometry.
        self.__world_frame  = self.declare_parameter( "world_frame", DEFAULT_WORLD_FRAME, ParameterDescriptor( description = "frame_id of the output." ) ).value

        # base_name is the Legubiao quadruped_ros2_control baseline's name; base_frame is read for one release when set
        #: child_frame_id of the output odometry.
        self.__base_frame   = self.declare_parameter( "base_name", DEFAULT_BASE_FRAME, ParameterDescriptor( description = "child_frame_id of the output." ) ).value
        deprecated_base_frame = self.declare_parameter( "base_frame", "", ParameterDescriptor( description = "Deprecated name of base_name." ) ).value
        if deprecated_base_frame:
            self.get_logger().warning( "base_frame is deprecated; use base_name" )
            self.__base_frame = deprecated_base_frame
        output_topic        = self.declare_parameter( "output_topic", DEFAULT_OUTPUT_TOPIC, ParameterDescriptor( description = "nav_msgs/Odometry output topic." ) ).value
        gz_topic            = self.declare_parameter( "gz_pose_topic", f"/world/{world_name}/dynamic_pose/info",
                                                      ParameterDescriptor( description = "Gazebo Pose_V topic." ) ).value


        #: Central-difference differentiator that turns poses into twist.
        self.__differentiator     = GroundTruthDifferentiator()

        #: Number of messages that contained the robot's base pose, for the "no pose yet" check.
        self.__received_count     = 0

        #: Publisher of the ground-truth odometry.
        self.__odometry_publisher = self.create_publisher( Odometry, output_topic, GROUND_TRUTH_QOS )

        #: Gazebo transport node that subscribes to the Pose_V topic.
        self.__gz_node            = GzNode()
        if not self.__gz_node.subscribe( Pose_V, gz_topic, self.pose_v_callback ):
            raise RuntimeError( f"Could not subscribe to Gazebo topic {gz_topic}" )

        #: Timer of the periodic "no pose yet" check.
        self.__status_timer = self.create_timer( STATUS_PERIOD, self.status_timer_callback )


        self.get_logger().info( f"Ground truth: {gz_topic} [{self.__model_name}/{self.__link_name}] -> {output_topic}" )


    def status_timer_callback( self ) -> None:
        """Warn while no pose for the robot model has arrived."""


        # pseudo-code:
        # warn when no pose has been received


        if self.__received_count == 0:
            self.get_logger().warning( f"No pose for model '{self.__model_name}' received yet." )


    def pose_v_callback( self, message : Pose_V ) -> None:
        """
        Differentiate the robot's base pose and publish the ground-truth sample.

        Parameters
        ----------
        message : gz.msgs.Pose_V
            Poses of the world's dynamic entities, stamped with Gazebo sim time.
        """


        # pseudo-code:
        # base = the robot link's pose among the entities, or return when absent
        # sample = differentiator.update_with_pose( ( t, p, q ) ) ; publish it once there are three poses


        # Runs on a Gazebo transport thread; rclpy publishers are thread-safe
        base = get_base_pose_from_entities( convert_pose_v_message_to_entities( message ), self.__model_name, self.__link_name )
        if base is None:
            return


        stamp                 = convert_pose_v_message_to_seconds( message )
        sample                = self.__differentiator.update_with_pose( PoseSample( stamp, base[ 0 ], base[ 1 ] ) )
        self.__received_count += 1
        if sample is not None:
            self.publish_odometry( sample )


    def publish_odometry( self, sample : GroundTruthSample ) -> None:
        """
        Publish one ground-truth sample as nav_msgs/Odometry.

        Parameters
        ----------
        sample : GroundTruthSample
            Pose in the world frame and central-difference twist in the base frame.
        """


        # pseudo-code:
        # publish convert_ground_truth_sample_to_odometry_message( sample, world frame, base frame )


        self.__odometry_publisher.publish( convert_ground_truth_sample_to_odometry_message( sample, self.__world_frame, self.__base_frame ) )


def main( args : list[ str ] | None = None ) -> None:
    """
    Create the node and spin it.

    Parameters
    ----------
    args : list[ str ] | None
        Command-line arguments for rclpy; None uses sys.argv.
    """


    # pseudo-code:
    # initialize rclpy ; node = GroundTruthNode() ; spin until shutdown ; destroy the node


    rclpy.init( args = args )
    node = GroundTruthNode()


    try:
        rclpy.spin( node )
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
