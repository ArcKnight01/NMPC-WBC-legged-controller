#pragma once
#include <Eigen/Dense>

namespace swing_leg_controller{

    // ALL IN WORLD FRAME
    struct BaseState{
        Eigen::Vector3d p = Eigen::Vector3d::Zero();                     // Base Position (m)
        Eigen::Quaterniond q = Eigen::Quaterniond::Identity();     // Base Orientation (in Quaterions)
        Eigen::Vector3d v = Eigen::Vector3d::Zero();                      // Base Velocity (m/s)
        Eigen::Vector3d w = Eigen::Vector3d::Zero();                     //  Base Angular Velocity (rad/s)
    };

    // THIS ONE IS IN BODY FRAME
    struct Twist{
        Eigen::Vector3d v = Eigen::Vector3d::Zero();    // Velocity (m/s)
        Eigen::Vector3d w = Eigen::Vector3d::Zero();    // Angular Velocity (rad/s) 
    };

    // This stores which leg maps to which number
    enum class Leg{
        FrontLeft, FrontRight, RearLeft, RearRight
    };
}