#pragma once
#include <array>
#include <string>
#include <Eigen/Dense>
#include <pinocchio/multibody/data.hpp>
#include <pinocchio/multibody/model.hpp>
#include "locomotion_reference/Constants.hpp"


namespace locomotion_reference
{

    /// Number of actuated joints, 3 per leg: hip, thigh, calf.
    constexpr int NUM_JOINTS = 12;

    /// Joint angles in the joint_names order (FL FR RL RR; hip thigh calf), rad.
    using JointVector = Eigen::Matrix<double, NUM_JOINTS, 1>;


    /**
     * Represents the settings of the damped least squares inverse kinematics.
     *
     * @see design.md
     * @see ../../../pseudocode/RobotKinematics.md
     */
    struct InverseKinematicsSettings
    {

        /// Newton iterations per solve.
        int    maximumIterations = 20;

        /// Stop when the foot is this close to the target, m.
        double tolerance         = 1e-5;

        /// Damping lambda of J^T ( J J^T + lambda^2 I )^-1, m; keeps steps bounded near singularities.
        double damping           = 1e-3;
    };


    /**
     * Implements the leg kinematics of the whole robot from its URDF with Pinocchio: foot forward kinematics and
     * per-leg damped least squares inverse kinematics.
     *
     * Fixed-base model built once at construction: every position is in the base frame (the URDF root link). The const
     * methods write the shared Pinocchio scratch data, so one instance must not be used from two threads at once.
     * ROS-free.
     *
     * @see design.md
     * @see ../../../pseudocode/RobotKinematics.md
     */
    class RobotKinematics
    {
        public:

            /**
             * Load the URDF and look up the joints and foot frames.
             *
             * @param urdfPath    Path of the robot's URDF.
             * @param jointNames  The 12 joint names in the order of every joint vector (FL FR RL RR; hip thigh calf).
             * @param footFrames  The 4 foot frame names, FL FR RL RR.
             * @param settings    Inverse kinematics settings.
             * @throws std::invalid_argument when a joint or frame is not in the URDF.
             */
            RobotKinematics( const std::string &                         urdfPath,
                             const std::array<std::string, NUM_JOINTS> & jointNames,
                             const std::array<std::string, NUM_LEGS> &   footFrames,
                             const InverseKinematicsSettings &           settings );

            /**
             * Compute the position of one foot by forward kinematics.
             *
             * @param leg             Leg index, 0 FL, 1 FR, 2 RL, 3 RR.
             * @param jointPositions  All 12 joint angles, rad.
             * @return                Foot position in the base frame, m.
             */
            Eigen::Vector3d computeFootPosition( int leg, const JointVector & jointPositions ) const;

            /**
             * Solve the inverse kinematics of one leg: the hip, thigh and calf angles that put the foot at a position, by
             * damped least squares Newton iterations from the seed, within the URDF joint limits.
             *
             * @param leg           Leg index, 0 FL, 1 FR, 2 RL, 3 RR.
             * @param footPosition  Desired foot position in the base frame, m.
             * @param seed          All 12 joint angles to start from, rad: the measured angles, so the solution stays on
             *                      the same knee branch. Only the leg's own three are changed.
             * @param residual      If given, set to the remaining foot position error of the solution, m: large when the
             *                      target is out of reach (the solution is then the closest point within the joint limits).
             * @return              The leg's hip, thigh and calf angles, rad.
             */
            Eigen::Vector3d solveInverseKinematics( int                     leg,
                                                    const Eigen::Vector3d & footPosition,
                                                    const JointVector &     seed,
                                                    double *                residual = nullptr ) const;

        private:

            /// Fixed-base Pinocchio model of the URDF; its world is the base link, so positions are in the base frame.
            pinocchio::Model                            model;

            /// Scratch for the algorithms.
            mutable pinocchio::Data                     data;

            /// Iteration limit, tolerance and damping of the inverse kinematics.
            InverseKinematicsSettings                   settings;

            /// Index of each joint in Pinocchio's configuration vector.
            std::array<int, NUM_JOINTS>                 qIndices;

            /// Index of each joint in Pinocchio's velocity vector (Jacobian column).
            std::array<int, NUM_JOINTS>                 vIndices;

            /// Frame of each foot, FL FR RL RR.
            std::array<pinocchio::FrameIndex, NUM_LEGS> footFrameIds;

            /**
             * Convert 12 joint angles in the joint_names order into Pinocchio's configuration vector.
             *
             * @param jointPositions  All 12 joint angles, rad, joint_names order.
             * @return                Configuration vector, shape (model.nq), Pinocchio's joint order; the neutral
             *                        configuration in every slot the 12 joints do not fill.
             */
            Eigen::VectorXd convertJointVectorToPinocchioConfiguration( const JointVector & jointPositions ) const;
    };
}
