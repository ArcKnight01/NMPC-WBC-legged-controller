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
        Eigen::Vector3d    p = Eigen::Vector3d::Zero();           // Base Position (m)
        Eigen::Quaterniond q = Eigen::Quaterniond::Identity();    // Base Orientation (in Quaternions)
        Eigen::Vector3d    v = Eigen::Vector3d::Zero();           // Base Velocity (m/s)
        Eigen::Vector3d    w = Eigen::Vector3d::Zero();           // Base Angular Velocity (rad/s)
    };


    /**
     * A base twist. THIS ONE IS IN BODY FRAME.
     */
    struct Twist
    {
        Eigen::Vector3d v = Eigen::Vector3d::Zero();    // Velocity (m/s)
        Eigen::Vector3d w = Eigen::Vector3d::Zero();    // Angular Velocity (rad/s)
    };


    /**
     * This stores which leg maps to which number: FrontLeft 0, FrontRight 1, RearLeft 2, RearRight 3.
     */
    enum class Leg
    {
        FrontLeft, FrontRight, RearLeft, RearRight
    };


    /**
     * The contact schedule of a GaitSchedule message, without the message type. contacts[ k ] holds from
     * eventTimes[ k ] until eventTimes[ k + 1 ] (the last one until the end of the horizon); a contact mask has
     * bit 3 FL, bit 2 FR, bit 1 RL, bit 0 RR, 1 = stance.
     */
    struct ContactSchedule
    {
        double               horizon = 0.0;     // Length of the window from eventTimes[ 0 ] (s)
        std::vector<double>  eventTimes;        // Start time of each contact mask (s, ROS time); eventTimes[ 0 ] is the stamp
        std::vector<uint8_t> contacts;          // Contact mask of each interval, the same length as eventTimes
    };
}
