/**
Kinematics of one leg relative to the body

Forward kinematics, the Jacobian and numerical inverse kinematics of a hip (about x), thigh (about y) and calf (about y)
chain, and the conversion of a swing leg's foot reference into the joint reference the whole-body controller tracks
*/

#include "locomotion_reference/swing_leg_controller/LegKinematics.hpp"


namespace locomotion_reference
{

    /// Newton iterations of the inverse kinematics; from the measured angles 2 to 3 are enough.
    constexpr int    INVERSE_KINEMATICS_ITERATIONS = 20;

    /// Stop once the foot is this close to its target, m.
    constexpr double INVERSE_KINEMATICS_TOLERANCE  = 1e-6;

    /// Damping of the damped least squares step, keeps the step finite near a straight leg, m.
    constexpr double INVERSE_KINEMATICS_DAMPING    = 1e-3;

    /// Step of the second difference for Jdot * qdot, s.
    constexpr double BIAS_DIFFERENCE_STEP          = 1e-4;


    LegKinematics::LegKinematics( const LegGeometry & geometry )
    {


        // pseudo-code:
        // geometry = hip position, thigh offset, thigh length, calf length


        this->geometry = geometry;
    }


    Eigen::Vector3d LegKinematics::computeFootPosition( const Eigen::Vector3d & jointPositions ) const
    {


        // Reference: eq:leg-foot-position
        // Companion: ../../pseudocode/LegKinematics.md#computefootposition-pseudocode
        // pseudo-code:
        // p = p_hip + Rx( q_hip ) ( p_thigh + Ry( q_thigh ) ( ( 0, 0, -L_thigh ) + Ry( q_calf ) ( 0, 0, -L_calf ) ) )


        const Eigen::Matrix3d hipRotation   = Eigen::AngleAxisd( jointPositions( 0 ), Eigen::Vector3d::UnitX() ).toRotationMatrix();
        const Eigen::Matrix3d thighRotation = Eigen::AngleAxisd( jointPositions( 1 ), Eigen::Vector3d::UnitY() ).toRotationMatrix();
        const Eigen::Matrix3d calfRotation  = Eigen::AngleAxisd( jointPositions( 2 ), Eigen::Vector3d::UnitY() ).toRotationMatrix();


        const Eigen::Vector3d thigh( 0.0, 0.0, -geometry.thighLength );
        const Eigen::Vector3d calf( 0.0, 0.0, -geometry.calfLength );


        return geometry.hipPosition + hipRotation * ( geometry.thighOffset + thighRotation * ( thigh + calfRotation * calf ) );
    }


    Eigen::Matrix3d LegKinematics::computeFootJacobian( const Eigen::Vector3d & jointPositions ) const
    {


        // Reference: eq:leg-foot-jacobian
        // Companion: ../../pseudocode/LegKinematics.md#computefootjacobian-pseudocode
        // pseudo-code:
        // column i = a_i x ( p_foot - p_i )        a revolute joint moves the foot along its axis crossed with the lever arm
        //   hip:   a = x,                      p_i = p_hip
        //   thigh: a = Rx( q_hip ) y,          p_i = p_hip + Rx( q_hip ) p_thigh
        //   calf:  a = Rx( q_hip ) y,          p_i = thigh joint + Rx( q_hip ) Ry( q_thigh ) ( 0, 0, -L_thigh )
        //          (a rotation about y keeps the y axis, so the calf axis is the thigh axis)


        const Eigen::Matrix3d hipRotation   = Eigen::AngleAxisd( jointPositions( 0 ), Eigen::Vector3d::UnitX() ).toRotationMatrix();
        const Eigen::Matrix3d thighRotation = Eigen::AngleAxisd( jointPositions( 1 ), Eigen::Vector3d::UnitY() ).toRotationMatrix();


        const Eigen::Vector3d footPosition       = computeFootPosition( jointPositions );
        const Eigen::Vector3d thighJointPosition = geometry.hipPosition + hipRotation * geometry.thighOffset;
        const Eigen::Vector3d calfJointPosition  = thighJointPosition
                                                 + hipRotation * thighRotation * Eigen::Vector3d( 0.0, 0.0, -geometry.thighLength );


        const Eigen::Vector3d hipAxis   = Eigen::Vector3d::UnitX();
        const Eigen::Vector3d thighAxis = hipRotation * Eigen::Vector3d::UnitY();


        Eigen::Matrix3d jacobian;
        jacobian.col( 0 ) = hipAxis.cross( footPosition - geometry.hipPosition );
        jacobian.col( 1 ) = thighAxis.cross( footPosition - thighJointPosition );
        jacobian.col( 2 ) = thighAxis.cross( footPosition - calfJointPosition );


        return jacobian;
    }


    Eigen::Vector3d LegKinematics::computeFootBiasAcceleration( const Eigen::Vector3d & jointPositions,
                                                                const Eigen::Vector3d & jointVelocities ) const
    {


        // Reference: alg:locomotion-compute-foot-bias-acceleration
        // Companion: ../../pseudocode/LegKinematics.md#computefootbiasacceleration-pseudocode
        // pseudo-code:
        // Along q( t ) = q + qdot t (no joint acceleration), d^2 p / dt^2 = Jdot qdot, so with a small step dt
        // Jdot qdot = ( p( q + qdot dt ) - 2 p( q ) + p( q - qdot dt ) ) / dt^2


        const double dt = BIAS_DIFFERENCE_STEP;


        return ( computeFootPosition( jointPositions + jointVelocities * dt )
                 - 2.0 * computeFootPosition( jointPositions )
                 + computeFootPosition( jointPositions - jointVelocities * dt ) ) / ( dt * dt );
    }


    Eigen::Vector3d LegKinematics::solveInverseKinematics( const Eigen::Vector3d & footPosition,
                                                           const Eigen::Vector3d & jointSeed ) const
    {


        // pseudo-code:
        // q = seed
        // repeat: e = p_target - p( q ); stop when |e| < tolerance
        //         q = q + J^T ( J J^T + lambda^2 I )^-1 e          damped least squares Newton step
        //
        // robust alternative: ( J J^T + lambda^2 I ).ldlt().solve( e )


        Eigen::Vector3d jointPositions = jointSeed;
        for ( int iteration = 0; iteration < INVERSE_KINEMATICS_ITERATIONS; ++iteration )
        {
            const Eigen::Vector3d error = footPosition - computeFootPosition( jointPositions );
            if ( error.norm() < INVERSE_KINEMATICS_TOLERANCE )
            {
                break;
            }


            const Eigen::Matrix3d jacobian = computeFootJacobian( jointPositions );
            const Eigen::Matrix3d damping  = INVERSE_KINEMATICS_DAMPING * INVERSE_KINEMATICS_DAMPING * Eigen::Matrix3d::Identity();
            jointPositions += jacobian.transpose() * ( jacobian * jacobian.transpose() + damping ).inverse() * error;
        }


        return jointPositions;
    }


    JointReference buildJointReference( const LegKinematics &   legKinematics,
                                        const FootReference &   footReference,
                                        const BaseState &       baseState,
                                        const Eigen::Vector3d & jointSeed )
    {


        // Reference: alg:locomotion-build-joint-reference
        // Companion: ../../pseudocode/LegKinematics.md#buildjointreference-pseudocode
        // pseudo-code:
        // R = base orientation,  w = R^T w_world                        base angular velocity in the body frame
        // r      = R^T ( p_ref - p_base )                               foot relative to the body, body frame
        // rdot   = R^T ( v_ref - v_base ) - w x r                       its rate of change as seen from the body
        // rddot  = R^T a_ref                                            (the base's acceleration and rotation are left out;
        //                                                                the tracking law's feedback corrects them)
        // q      = inverse kinematics( r, seed )
        // qdot   = J( q )^-1 rdot
        // qddot  = J( q )^-1 ( rddot - Jdot qdot )
        //
        // robust alternative: J.partialPivLu().solve( ... )


        const Eigen::Matrix3d R               = baseState.q.toRotationMatrix();
        const Eigen::Vector3d angularVelocity = R.transpose() * baseState.w;


        const Eigen::Vector3d footPosition     = R.transpose() * ( footReference.position - baseState.p );
        const Eigen::Vector3d footVelocity     = R.transpose() * ( footReference.velocity - baseState.v ) - angularVelocity.cross( footPosition );
        const Eigen::Vector3d footAcceleration = R.transpose() * footReference.acceleration;


        JointReference jointReference;
        jointReference.positions = legKinematics.solveInverseKinematics( footPosition, jointSeed );


        const Eigen::Matrix3d jacobianInverse = legKinematics.computeFootJacobian( jointReference.positions ).inverse();
        jointReference.velocities    = jacobianInverse * footVelocity;
        jointReference.accelerations = jacobianInverse * ( footAcceleration
                                       - legKinematics.computeFootBiasAcceleration( jointReference.positions, jointReference.velocities ) );


        return jointReference;
    }

}
