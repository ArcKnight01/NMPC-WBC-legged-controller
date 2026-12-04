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

from state_estimation.ekf_core import compute_quaternion_from_rotation
from state_estimation.ground_truth import GroundTruthDifferentiator, GroundTruthSample, PoseSample, get_base_pose_from_entities
from state_estimation.robot_model.go2_constants import BASE_LINK
from state_estimation.ros_conversions import convert_seconds_to_stamp


STATUS_PERIOD = 5.0   # s between "no pose yet" checks

DEFAULT_WORLD_NAME   = "empty"               # name in the world SDF
DEFAULT_MODEL_NAME   = "robot"               # model name given to ros_gz_sim create
DEFAULT_LINK_NAME    = BASE_LINK             # the Go2 URDF root link
DEFAULT_WORLD_FRAME  = "world"               # Gazebo world; never published as TF
DEFAULT_BASE_FRAME   = BASE_LINK
DEFAULT_OUTPUT_TOPIC = "ground_truth/odom"

GROUND_TRUTH_QOS = QoSProfile( reliability = ReliabilityPolicy.RELIABLE, history = HistoryPolicy.KEEP_LAST,
                               depth = 50 )   # evaluation records every sample; about 1 s at 60 Hz


def convert_pose_v_message_to_entities( message : Pose_V ) -> dict:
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


    return { pose.name : ( np.array( [ pose.position.x, pose.position.y, pose.position.z ] ),
                           np.array( [ pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z ] ) )
             for pose in message.pose }


class GroundTruthNode( Node ):
    """Bridge Gazebo poses to nav_msgs/Odometry with finite-difference twist."""


    def __init__( self ) -> None:
        """Declare parameters, subscribe to the Gazebo pose stream, and create the publisher."""


        super().__init__( "ground_truth" )


        world_name          = self.declare_parameter( "world_name", DEFAULT_WORLD_NAME, ParameterDescriptor( description = "Gazebo world name." ) ).value
        self.__model_name   = self.declare_parameter( "model_name", DEFAULT_MODEL_NAME, ParameterDescriptor( description = "Gazebo model of the robot." ) ).value
        self.__link_name    = self.declare_parameter( "link_name", DEFAULT_LINK_NAME, ParameterDescriptor( description = "Link whose pose is reported." ) ).value
        self.__world_frame  = self.declare_parameter( "world_frame", DEFAULT_WORLD_FRAME, ParameterDescriptor( description = "frame_id of the output." ) ).value
        self.__base_frame   = self.declare_parameter( "base_frame", DEFAULT_BASE_FRAME, ParameterDescriptor( description = "child_frame_id of the output." ) ).value
        output_topic        = self.declare_parameter( "output_topic", DEFAULT_OUTPUT_TOPIC, ParameterDescriptor( description = "nav_msgs/Odometry output topic." ) ).value
        gz_topic            = self.declare_parameter( "gz_pose_topic", f"/world/{world_name}/dynamic_pose/info",
                                                      ParameterDescriptor( description = "Gazebo Pose_V topic." ) ).value


        self.__differentiator     = GroundTruthDifferentiator()
        self.__received_count     = 0
        self.__odometry_publisher = self.create_publisher( Odometry, output_topic, GROUND_TRUTH_QOS )
        self.__gz_node            = GzNode()
        if not self.__gz_node.subscribe( Pose_V, gz_topic, self.pose_v_callback ):
            raise RuntimeError( f"Could not subscribe to Gazebo topic {gz_topic}" )
        self.__status_timer = self.create_timer( STATUS_PERIOD, self.status_timer_callback )


        self.get_logger().info( f"Ground truth: {gz_topic} [{self.__model_name}/{self.__link_name}] -> {output_topic}" )


    def status_timer_callback( self ) -> None:
        """Warn while no pose for the robot model has arrived."""


        if self.__received_count == 0:
            self.get_logger().warning( f"No pose for model '{self.__model_name}' received yet." )


    def pose_v_callback( self, message : Pose_V ) -> None:
        """Differentiate the robot's base pose and publish the ground-truth sample."""


        # Runs on a Gazebo transport thread; rclpy publishers are thread-safe
        base = get_base_pose_from_entities( convert_pose_v_message_to_entities( message ), self.__model_name, self.__link_name )
        if base is None:
            return


        stamp                 = message.header.stamp.sec + 1e-9 * message.header.stamp.nsec
        sample                = self.__differentiator.update_with_pose( PoseSample( stamp, base[ 0 ], base[ 1 ] ) )
        self.__received_count += 1
        if sample is not None:
            self.publish_odometry( sample )


    def publish_odometry( self, sample : GroundTruthSample ) -> None:
        """Publish one ground-truth sample as nav_msgs/Odometry."""


        odom                 = Odometry()
        odom.header.stamp    = convert_seconds_to_stamp( sample.time )
        odom.header.frame_id = self.__world_frame
        odom.child_frame_id  = self.__base_frame


        pose                                                                           = odom.pose.pose
        pose.position.x, pose.position.y, pose.position.z                              = sample.position
        pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z = compute_quaternion_from_rotation( sample.rotation )
        twist                                                                          = odom.twist.twist
        twist.linear.x, twist.linear.y, twist.linear.z                                 = sample.velocity_body
        twist.angular.x, twist.angular.y, twist.angular.z                              = sample.angular_velocity_body


        self.__odometry_publisher.publish( odom )


def main( args = None ) -> None:
    """Create the node and spin it."""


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
