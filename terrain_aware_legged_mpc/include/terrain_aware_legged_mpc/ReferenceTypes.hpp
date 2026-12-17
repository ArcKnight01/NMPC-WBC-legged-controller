#pragma once
#include <array>
#include <functional>
#include <vector>

#include <Eigen/Dense>

// MARK: Maybe split this into multiple files?
namespace terrain_aware_legged_mpc
{

    /// Number of legs, in the order FL, FR, RL, RR, as OCS2's legged robot model orders its contacts.
    constexpr int NUM_LEGS        = 4;

    /// Number of actuated joints: hip, thigh, calf of each leg, in the leg order above.
    constexpr int NUM_JOINTS      = 12;

    /// Size of the OCS2 centroidal state: l_G/m (3), k_G/m (3), p_b (3), theta_b ZYX (3), q_j (12).
    constexpr int STATE_DIMENSION = 24;

    /// Size of the OCS2 centroidal input: f_FL, f_FR, f_RL, f_RR (3 each), dq_j (12).
    constexpr int INPUT_DIMENSION = 24;

    /// Centroidal state x, shape (24,), ordered as STATE_DIMENSION.
    using StateVector   = Eigen::Matrix<double, STATE_DIMENSION, 1>;

    /// Centroidal input u, shape (24,), ordered as INPUT_DIMENSION.
    using InputVector   = Eigen::Matrix<double, INPUT_DIMENSION, 1>;

    /// Joint vector, shape (12,), order FL, FR, RL, RR x (hip, thigh, calf).
    using JointVector   = Eigen::Matrix<double, NUM_JOINTS, 1>;

    /// Stance flag of each leg (true = in stance), order FL, FR, RL, RR.
    using ContactFlags  = std::array<bool, NUM_LEGS>;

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

        /// Time stamp of the estimate, s.
        double          time     = 0.0;

        /// Base position in the world (odom) frame, m.
        Eigen::Vector3d position = Eigen::Vector3d::Zero();

        /// Base orientation as (yaw, pitch, roll), ZYX, rad; yaw unwrapped (continuous).
        Eigen::Vector3d eulerZyx = Eigen::Vector3d::Zero();
    };


    /**
     * Commanded planar body velocity (the Desired Twist).
     */
    struct CommandedTwist //TODO: Update this to have spatial 
    {

        /// Planar velocity (v_x, v_y) in the heading frame (base frame rotated by yaw only), m/s.
        Eigen::Vector2d planarVelocity = Eigen::Vector2d::Zero();

        /// Yaw rate omega_z about the world z-axis, rad/s.
        double          yawRate        = 0.0;
    };


    /**
     * Terrain under the robot that sets the nominal base height and attitude.
     *
     * The default is flat ground at height zero in the world frame; terrain processing fills it once it exists.
     */
    struct TerrainReference
    {

        /// Height of the support surface under the base, world frame, m.
        double supportHeight = 0.0;

        /// Nominal base pitch that follows the terrain slope along the heading, rad.
        double pitch         = 0.0;

        /// Nominal base roll that follows the terrain slope across the heading, rad.
        double roll          = 0.0;
    };


    /**
     * Fixed settings of the reference generator.
     */
    struct ReferenceParameters
    {

        /// Length of the reference, s (OCS2 mpc.timeHorizon).
        double      horizon                = 1.0;

        /// Largest spacing between reference knots, s (OCS2 sqp.dt).
        double      timeStep               = 0.015;

        /// Base height above the support surface, m (OCS2 comHeight).
        double      nominalBaseHeight      = 0.35;

        /// Time for height, pitch and roll to reach their nominal values, s.
        double      postureConvergenceTime = 0.2;

        /// Total mass of the Go2 URDF, kg.
        double      robotMass              = 15.098;

        /// Gravitational acceleration, m/s^2.
        double      gravity                = 9.81;

        /// Standing joint angles, rad, order FL, FR, RL, RR x (hip, thigh, calf).
        JointVector standingJointPositions = JointVector::Zero();
    };


    /**
     * Mode schedule over the horizon in OCS2's convention.
     *
     * modeSequence has one more entry than eventTimes: modeSequence[ 0 ] holds before eventTimes[ 0 ], modeSequence[ i ]
     * between eventTimes[ i - 1 ] and eventTimes[ i ], and the last mode after the last event.
     */
    struct ModeSchedule
    {

        /// Contact switching times, s.
        std::vector<double> eventTimes;

        /// Contact modes 0 to 15, 8 c_FL + 4 c_FR + 2 c_RL + c_RR.
        std::vector<int>    modeSequence;
    };


    /**
     * Reference over the MPC horizon: the Target Trajectories plus the contact modes.
     */
    struct ReferenceTrajectory
    {

        /// Knot times, s, from the estimate time to the estimate time plus the horizon.
        std::vector<double>      times;

        /// Reference state x_ref at each knot.
        std::vector<StateVector> states;

        /// Reference input u_ref at each knot.
        std::vector<InputVector> inputs;

        /// Contact mode at each knot.
        std::vector<int>         modes;

        /// Contact switching times and modes over the horizon.
        ModeSchedule             modeSchedule;
    };

}
