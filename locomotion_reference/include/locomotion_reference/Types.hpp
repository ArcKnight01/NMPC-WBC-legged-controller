#pragma once
#include <cstdint>
#include <vector>
#include <Eigen/Dense>


namespace locomotion_reference
{

    /**
     * Represents the measured state of the floating base, every quantity in the world (odom) frame.
     *
     * convertOdometryMessageToBaseState fills it from the odometry and rotates the body-frame twist into the world frame
     * on the way, so no consumer has to know the estimator's twist frame.
     *
     * @see design.md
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
     * Represents a base twist in the body frame (unlike BaseState); the commanded velocity (cmd_vel) is carried in it.
     *
     * @see design.md
     */
    struct Twist
    {

        /// Linear velocity, m/s, body frame.
        Eigen::Vector3d v = Eigen::Vector3d::Zero();

        /// Angular velocity, rad/s, body frame.
        Eigen::Vector3d w = Eigen::Vector3d::Zero();
    };


    /**
     * Enumerates the legs in the index order of every per-leg array and contact-mask bit: FrontLeft 0, FrontRight 1,
     * RearLeft 2, RearRight 3.
     *
     * Note: the package indexes legs with plain integers in this order; no function in it takes this enum.
     *
     * @see design.md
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
     * Represents the contact schedule of a GaitSchedule message without the ROS message type.
     *
     * contacts[ k ] holds from eventTimes[ k ] until eventTimes[ k + 1 ] (the last one until eventTimes[ 0 ] + horizon);
     * a contact mask has bit 3 FL, bit 2 FR, bit 1 RL, bit 0 RR, 1 = stance. Times are ROS time, s.
     *
     * @see design.md
     * @see ../../pseudocode/GaitScheduleLookup.md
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
