#pragma once
#include <cstdint>
#include <vector>
#include <Eigen/Dense>


namespace locomotion_reference
{

    /**
     * The base state. ALL IN WORLD FRAME.
     */
    struct BaseState
    {

        /// Base position, m, world frame.
        Eigen::Vector3d    p = Eigen::Vector3d::Zero();

        /// Base orientation as a unit quaternion, world frame.
        Eigen::Quaterniond q = Eigen::Quaterniond::Identity();

        /// Base linear velocity, m/s, world frame.
        Eigen::Vector3d    v = Eigen::Vector3d::Zero();

        /// Base angular velocity, rad/s, world frame.
        Eigen::Vector3d    w = Eigen::Vector3d::Zero();
    };


    /**
     * A base twist. THIS ONE IS IN BODY FRAME.
     */
    struct Twist
    {

        /// Linear velocity, m/s, body frame.
        Eigen::Vector3d v = Eigen::Vector3d::Zero();

        /// Angular velocity, rad/s, body frame.
        Eigen::Vector3d w = Eigen::Vector3d::Zero();
    };


    /**
     * This stores which leg maps to which number: FrontLeft 0, FrontRight 1, RearLeft 2, RearRight 3.
     */
    enum class Leg
    {

        /// Front left leg, index 0.
        FrontLeft,

        /// Front right leg, index 1.
        FrontRight,

        /// Rear left leg, index 2.
        RearLeft,

        /// Rear right leg, index 3.
        RearRight
    };


    /**
     * The contact schedule of a GaitSchedule message, without the message type. contacts[ k ] holds from
     * eventTimes[ k ] until eventTimes[ k + 1 ] (the last one until the end of the horizon); a contact mask has
     * bit 3 FL, bit 2 FR, bit 1 RL, bit 0 RR, 1 = stance.
     */
    struct ContactSchedule
    {

        /// Length of the window from eventTimes[ 0 ], s.
        double               horizon = 0.0;

        /// Start time of each contact mask, s (ROS time); eventTimes[ 0 ] is the stamp.
        std::vector<double>  eventTimes;

        /// Contact mask of each interval, the same length as eventTimes.
        std::vector<uint8_t> contacts;
    };
}
