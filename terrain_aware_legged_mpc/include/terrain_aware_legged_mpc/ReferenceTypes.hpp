#pragma once
#include <array>
#include <functional>
#include <vector>

#include <Eigen/Dense>


namespace terrain_aware_legged_mpc
{

    constexpr int NUM_LEGS        = 4;     // legs in the order FL, FR, RL, RR, as OCS2's legged robot model orders its contacts
    constexpr int NUM_JOINTS      = 12;    // hip, thigh, calf of each leg, in the leg order above
    constexpr int STATE_DIMENSION = 24;    // OCS2 centroidal state: l_G/m (3), k_G/m (3), p_b (3), theta_b ZYX (3), q_j (12)
    constexpr int INPUT_DIMENSION = 24;    // OCS2 centroidal input: f_FL, f_FR, f_RL, f_RR (3 each), dq_j (12)

    using StateVector   = Eigen::Matrix<double, STATE_DIMENSION, 1>;
    using InputVector   = Eigen::Matrix<double, INPUT_DIMENSION, 1>;
    using JointVector   = Eigen::Matrix<double, NUM_JOINTS, 1>;
    using ContactFlags  = std::array<bool, NUM_LEGS>;    // true = the foot is in stance, order FL, FR, RL, RR

    /**
     * Planned contact configuration as a function of time.
     *
     * Takes a time, s, on the same clock as the base estimate, and returns the stance flag of each leg, order FL, FR, RL, RR.
     * An empty function means that every foot stays in stance over the whole horizon.
     */
    using ContactScheduleFunction = std::function<ContactFlags( double )>;


    /**
     * Estimated base pose that anchors the reference, from the state estimator.
     */
    struct BaseEstimate
    {
        double          time     = 0.0;                          // time stamp of the estimate, s
        Eigen::Vector3d position = Eigen::Vector3d::Zero();      // base position in the world (odom) frame, m
        Eigen::Vector3d eulerZyx = Eigen::Vector3d::Zero();      // base orientation as (yaw, pitch, roll), ZYX, rad; yaw unwrapped (continuous)
    };


    /**
     * Commanded planar body velocity (the Desired Twist).
     */
    struct CommandedTwist
    {
        Eigen::Vector2d planarVelocity = Eigen::Vector2d::Zero();    // (v_x, v_y) in the heading frame (base frame rotated by yaw only), m/s
        double          yawRate        = 0.0;                        // omega_z about the world z-axis, rad/s
    };


    /**
     * Terrain under the robot that sets the nominal base height and attitude.
     *
     * The default is flat ground at height zero in the world frame; terrain processing fills it once it exists.
     */
    struct TerrainReference
    {
        double supportHeight = 0.0;    // height of the support surface under the base, world frame, m
        double pitch         = 0.0;    // nominal base pitch that follows the terrain slope along the heading, rad
        double roll          = 0.0;    // nominal base roll that follows the terrain slope across the heading, rad
    };


    /**
     * Fixed settings of the reference generator.
     */
    struct ReferenceParameters
    {
        double      horizon                = 1.0;                    // length of the reference, s (OCS2 mpc.timeHorizon)
        double      timeStep               = 0.015;                  // largest spacing between reference knots, s (OCS2 sqp.dt)
        double      nominalBaseHeight      = 0.35;                   // base height above the support surface, m (OCS2 comHeight)
        double      postureConvergenceTime = 0.2;                    // time for height, pitch and roll to reach their nominal values, s
        double      robotMass              = 15.098;                 // total mass of the Go2 URDF, kg
        double      gravity                = 9.81;                   // gravitational acceleration, m/s^2
        JointVector standingJointPositions = JointVector::Zero();    // standing joint angles, rad, order FL, FR, RL, RR x (hip, thigh, calf)
    };


    /**
     * Mode schedule over the horizon in OCS2's convention.
     *
     * modeSequence has one more entry than eventTimes: modeSequence[ 0 ] holds before eventTimes[ 0 ], modeSequence[ i ]
     * between eventTimes[ i - 1 ] and eventTimes[ i ], and the last mode after the last event.
     */
    struct ModeSchedule
    {
        std::vector<double> eventTimes;      // contact switching times, s
        std::vector<int>    modeSequence;    // contact modes 0 to 15, 8 c_FL + 4 c_FR + 2 c_RL + c_RR
    };


    /**
     * Reference over the MPC horizon: the Target Trajectories plus the contact modes.
     */
    struct ReferenceTrajectory
    {
        std::vector<double>      times;           // knot times, s, from the estimate time to the estimate time plus the horizon
        std::vector<StateVector> states;          // x_ref at each knot
        std::vector<InputVector> inputs;          // u_ref at each knot
        std::vector<int>         modes;           // contact mode at each knot
        ModeSchedule             modeSchedule;    // contact switching times and modes over the horizon
    };

}
