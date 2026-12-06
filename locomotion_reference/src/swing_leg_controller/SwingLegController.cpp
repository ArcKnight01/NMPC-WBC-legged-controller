/**
Swing leg control laws for the whole-body controller's swing leg task.

Each law turns the error between a swing leg's joint reference (from the inverse kinematics) and its measured joint
motion into commanded joint accelerations. The whole-body controller then finds joint torques that produce them.
*/

#include "locomotion_reference/swing_leg_controller/SwingLegController.hpp"


namespace locomotion_reference
{

    PdSwingLegController::PdSwingLegController( const SwingLegGains & gains )
    {


        // pseudo-code:
        // gains = ( kp, kd )


        this->gains = gains;
    }


    Eigen::Vector3d PdSwingLegController::computeJointAcceleration( const JointReference & desired,
                                                                    const JointState &     measured ) const
    {


        // pseudo-code:
        // qddot = qddot_ref + kp ( q_ref - q ) + kd ( qdot_ref - qdot )
        //
        // The reference acceleration carries the swing's motion; a spring (kp) and a damper (kd) correct the errors.
        // Near the reference this is the Cartesian PD law with the same gains, since delta p = J delta q.


        return desired.accelerations + gains.kp * ( desired.positions - measured.positions )
                                     + gains.kd * ( desired.velocities - measured.velocities );
    }


    CustomSwingLegController::CustomSwingLegController( const SwingLegGains & gains )
    {


        // pseudo-code:
        // gains = ( kp, kd )


        this->gains = gains;
    }


    Eigen::Vector3d CustomSwingLegController::computeJointAcceleration( const JointReference & desired,
                                                                        const JointState &     measured ) const
    {


        // pseudo-code:
        // qddot = qddot_ref + kp ( q_ref - q ) + kd ( qdot_ref - qdot )
        //
        // Placeholder: the PD law, until the project's own law replaces it.


        return desired.accelerations + gains.kp * ( desired.positions - measured.positions )
                                     + gains.kd * ( desired.velocities - measured.velocities );
    }


    std::unique_ptr<SwingLegController> buildSwingLegController( const std::string &   name,
                                                                 const SwingLegGains & gains )
    {


        // Reference: contract:locomotion-controller-selection
        // Companion: ../../pseudocode/SwingLegController.md#buildswinglegcontroller-pseudocode
        // pseudo-code:
        // controller = CustomSwingLegController( gains )   if name is "custom"
        //              PdSwingLegController( gains )       otherwise


        if ( name == "custom" )
        {
            return std::make_unique<CustomSwingLegController>( gains );
        }


        return std::make_unique<PdSwingLegController>( gains );
    }
}
