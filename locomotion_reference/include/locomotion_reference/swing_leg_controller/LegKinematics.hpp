#pragma once
#include <Eigen/Dense>
#include "locomotion_reference/swing_leg_controller/SwingTrajectory.hpp"
#include "locomotion_reference/Types.hpp"


namespace locomotion_reference
{

    /**
     * Represents the geometry of one leg: a hip (abduction) joint about x, then a thigh joint and a calf joint about y.
     * Body frame, m.
     *
     * @see design.md
     * @see ../../../pseudocode/LegKinematics.md
     */
    struct LegGeometry
    {

        /// Hip joint position, m, body frame; e.g. ( +-0.1934, +-0.0465, 0 ) on the Go2.
        Eigen::Vector3d hipPosition;

        /// Thigh joint position relative to the hip joint, m, hip frame; e.g. ( 0, +-0.0955, 0 ).
        Eigen::Vector3d thighOffset;

        /// Thigh joint to calf joint, straight down the thigh, m.
        double          thighLength;

        /// Calf joint to the foot, straight down the calf, m.
        double          calfLength;
    };


    /**
     * Represents the desired joint motion of one leg, joints in the order hip, thigh, calf.
     *
     * @see design.md
     */
    struct JointReference
    {

        /// Desired joint angles, hip thigh calf, rad.
        Eigen::Vector3d positions;

        /// Desired joint velocities, hip thigh calf, rad/s.
        Eigen::Vector3d velocities;

        /// Desired joint accelerations, hip thigh calf, rad/s^2; the feedforward of the tracking law.
        Eigen::Vector3d accelerations;
    };


    /**
     * Represents the measured joint motion of one leg, joints in the order hip, thigh, calf.
     *
     * @see design.md
     */
    struct JointState
    {

        /// Measured joint angles, hip thigh calf, rad.
        Eigen::Vector3d positions;

        /// Measured joint velocities, hip thigh calf, rad/s.
        Eigen::Vector3d velocities;
    };


    /**
     * Implements the analytic kinematics of one leg relative to the body: forward kinematics, its Jacobian, the bias
     * acceleration and numerical inverse kinematics.
     *
     * Holds only the leg geometry. Not used by the running nodes (see the deprecation note); RobotKinematics replaces it.
     *
     * @see design.md
     * @see ../../../pseudocode/LegKinematics.md
     */
    class [[deprecated( "Not wired in (code audit 2026-12-14): only unit tests and the unwired SwingLegController use it; the swing node uses RobotKinematics. See CODE_REVIEW.md" )]] LegKinematics
    {
        public:

            /**
             * Store the leg's geometry.
             *
             * @param geometry  Hip position, thigh offset and link lengths, m.
             */
            LegKinematics( const LegGeometry & geometry );

            /**
             * Compute the foot position from the joint angles (forward kinematics).
             *
             * @param jointPositions  Hip, thigh and calf angles, shape (3), rad.
             * @return                Foot position in the body frame, shape (3), m.
             */
            Eigen::Vector3d computeFootPosition( const Eigen::Vector3d & jointPositions ) const;

            /**
             * Compute the Jacobian of the foot position with respect to the joint angles.
             *
             * @param jointPositions  Hip, thigh and calf angles, shape (3), rad.
             * @return                d( foot position ) / d( joint angles ) in the body frame, shape (3, 3), m/rad.
             */
            Eigen::Matrix3d computeFootJacobian( const Eigen::Vector3d & jointPositions ) const;

            /**
             * Compute the foot acceleration that the joint velocities cause on their own, Jdot * qdot.
             *
             * @param jointPositions   Hip, thigh and calf angles, shape (3), rad.
             * @param jointVelocities  Hip, thigh and calf velocities, shape (3), rad/s.
             * @return                 Jdot * qdot in the body frame, shape (3), m/s^2.
             */
            Eigen::Vector3d computeFootBiasAcceleration( const Eigen::Vector3d & jointPositions,
                                                         const Eigen::Vector3d & jointVelocities ) const;

            /**
             * Solve for the joint angles that put the foot at a position (numerical inverse kinematics, damped least
             * squares Newton iterations from the seed).
             *
             * @param footPosition  Desired foot position in the body frame, shape (3), m.
             * @param jointSeed     Starting joint angles, shape (3), rad: the measured angles, so the solution stays on
             *                      the same knee branch.
             * @return              Hip, thigh and calf angles, shape (3), rad.
             */
            Eigen::Vector3d solveInverseKinematics( const Eigen::Vector3d & footPosition,
                                                    const Eigen::Vector3d & jointSeed ) const;

        private:

            /// The leg's hip position, thigh offset and link lengths, m, used by every kinematic computation.
            LegGeometry geometry;
    };


    /**
     * Build the joint reference of a swing leg from its foot reference: the foot reference relative to the body, then
     * the joint angles by numerical inverse kinematics, the joint velocities and the joint accelerations.
     *
     * @param legKinematics  The leg's kinematics.
     * @param footReference  Desired foot position (m), velocity (m/s) and acceleration (m/s^2), world frame.
     * @param baseState      Measured base position, orientation, velocity and angular velocity, world frame.
     * @param jointSeed      Measured hip, thigh and calf angles, shape (3), rad.
     * @return               Desired joint angles (rad), velocities (rad/s) and accelerations (rad/s^2).
     */
    [[deprecated( "Not wired in (code audit 2026-12-14): only unit tests call it; the swing node solves inverse kinematics with RobotKinematics. See CODE_REVIEW.md" )]]
    JointReference buildJointReference( const LegKinematics &   legKinematics,
                                        const FootReference &   footReference,
                                        const BaseState &       baseState,
                                        const Eigen::Vector3d & jointSeed );
}
