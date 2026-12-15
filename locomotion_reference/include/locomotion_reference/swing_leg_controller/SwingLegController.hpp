#pragma once
#include <memory>
#include <string>
#include <Eigen/Dense>
#include "locomotion_reference/swing_leg_controller/LegKinematics.hpp"


namespace locomotion_reference
{

    /**
     * Feedback gains of a swing leg control law
     */
    struct SwingLegGains
    {

        /// Position gain: joint acceleration per rad of joint angle error, s^-2.
        double kp;

        /// Velocity gain: joint acceleration per rad/s of joint velocity error, s^-1.
        double kd;
    };


    /**
     * A swing leg control law: the joint accelerations that drive a swing leg's joints onto their reference.
     * The whole-body controller turns these accelerations into joint torques through its swing leg task.
     */
    class [[deprecated( "Not wired in (code audit 2026-12-14): only unit tests build it through buildSwingLegController. See CODE_REVIEW.md" )]] SwingLegController
    {
        public:

            /**
             * Destroy the controller; virtual so that a controller owned through a base-class pointer is destroyed fully.
             */
            virtual ~SwingLegController() = default;

            /**
             * Compute the commanded joint accelerations of one swing leg.
             *
             * @param desired   Desired hip, thigh and calf angles (rad), velocities (rad/s) and accelerations (rad/s^2).
             * @param measured  Measured hip, thigh and calf angles (rad) and velocities (rad/s).
             * @return          Commanded hip, thigh and calf accelerations, shape (3), rad/s^2.
             */
            virtual Eigen::Vector3d computeJointAcceleration( const JointReference & desired,
                                                              const JointState &     measured ) const = 0;
    };


    /**
     * A proportional-derivative (PD) law on the joint errors, with the reference acceleration fed forward.
     */
    class [[deprecated( "Not wired in (code audit 2026-12-14): only unit tests build it through buildSwingLegController. See CODE_REVIEW.md" )]] PdSwingLegController : public SwingLegController
    {
        public:

            /**
             * Store the feedback gains.
             *
             * @param gains  Position gain kp (1/s^2) and velocity gain kd (1/s).
             */
            PdSwingLegController( const SwingLegGains & gains );

            /**
             * Compute the commanded joint accelerations of one swing leg: qddot_ref + kp ( q_ref - q ) + kd ( qdot_ref - qdot ).
             *
             * @param desired   Desired hip, thigh and calf angles (rad), velocities (rad/s) and accelerations (rad/s^2).
             * @param measured  Measured hip, thigh and calf angles (rad) and velocities (rad/s).
             * @return          Commanded hip, thigh and calf accelerations, shape (3), rad/s^2.
             */
            Eigen::Vector3d computeJointAcceleration( const JointReference & desired,
                                                      const JointState &     measured ) const override;

        private:

            /// Position gain kp (s^-2) and velocity gain kd (s^-1) of the law.
            SwingLegGains gains;
    };


    /**
     * The project's own swing leg law. It starts as the PD law, so that selecting it changes nothing until
     * computeJointAcceleration is replaced.
     */
    class [[deprecated( "Not wired in (code audit 2026-12-14): only unit tests build it through buildSwingLegController. See CODE_REVIEW.md" )]] CustomSwingLegController : public SwingLegController
    {
        public:

            /**
             * Store the feedback gains.
             *
             * @param gains  Position gain kp (1/s^2) and velocity gain kd (1/s).
             */
            CustomSwingLegController( const SwingLegGains & gains );

            /**
             * Compute the commanded joint accelerations of one swing leg: qddot_ref + kp ( q_ref - q ) + kd ( qdot_ref - qdot ).
             *
             * @param desired   Desired hip, thigh and calf angles (rad), velocities (rad/s) and accelerations (rad/s^2).
             * @param measured  Measured hip, thigh and calf angles (rad) and velocities (rad/s).
             * @return          Commanded hip, thigh and calf accelerations, shape (3), rad/s^2.
             */
            Eigen::Vector3d computeJointAcceleration( const JointReference & desired,
                                                      const JointState &     measured ) const override;

        private:

            /// Position gain kp (s^-2) and velocity gain kd (s^-1) of the law.
            SwingLegGains gains;
    };


    /**
     * Build the swing leg controller named in the configuration.
     *
     * @param name   "custom" for CustomSwingLegController; any other name gives PdSwingLegController ("pd").
     * @param gains  Position gain kp (1/s^2) and velocity gain kd (1/s), passed to the controller.
     * @return       The controller, owned by the caller.
     */
    [[deprecated( "Not wired in (code audit 2026-12-14): only unit tests call it. See CODE_REVIEW.md" )]]
    std::unique_ptr<SwingLegController> buildSwingLegController( const std::string &   name,
                                                                 const SwingLegGains & gains );
}
