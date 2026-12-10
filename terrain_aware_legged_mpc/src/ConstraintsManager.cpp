/**
MPC contact constraints: terrain contact frame, friction cone value, stance and swing equalities, and the
terrain-aware touchdown and clearance terms
*/

#include "terrain_aware_legged_mpc/ConstraintsManager.hpp"

#include <cmath>


namespace terrain_aware_legged_mpc
{

    // 1. Contact selection

    bool isFootInStance( const ocs2::ModeSchedule & modeSchedule, std::size_t footIndex, double time )
    {


        // Reference: contract:mpc-stance-gate
        // Companion: ../pseudocode/ConstraintsManager.md#isfootinstance-pseudocode
        // pseudo-code:
        // c = computeContactFlagsFromMode( modeSchedule.modeAtTime( t ) )
        //
        // return c[ footIndex ] == 1


        const ContactFlags contactFlags = computeContactFlagsFromMode( modeSchedule.modeAtTime( time ) );


        return contactFlags[ footIndex ];
    }


    // 2. Terrain contact geometry

    Eigen::Vector3d getSurfaceNormal( const Foothold & foothold )
    {


        // pseudo-code:
        // n_i = foothold_i.normal        (unit, W; from terrain processing via the foothold planner)


        return foothold.normal;
    }


    double getFrictionCoefficient( const ConstraintParameters & parameters )
    {


        // pseudo-code:
        // mu = configured friction coefficient


        return parameters.frictionCoefficient;
    }


    Eigen::Vector3d computeFirstContactFrameTangent( const Eigen::Vector3d & referenceAxis,
                                                     const Eigen::Vector3d & normal )
    {


        // Reference: contract:mpc-contact-tangent-one
        // Companion: ../pseudocode/ConstraintsManager.md#computefirstcontactframetangent-pseudocode
        // pseudo-code:
        // a_t = a - ( a^T n ) n
        // t_1 = a_t / || a_t ||


        const Eigen::Vector3d projectedAxis = referenceAxis - referenceAxis.dot( normal ) * normal;


        return projectedAxis / projectedAxis.norm();
    }


    Eigen::Vector3d computeSecondContactFrameTangent( const Eigen::Vector3d & normal,
                                                      const Eigen::Vector3d & firstTangent )
    {


        // Reference: contract:mpc-contact-tangent-two
        // Companion: ../pseudocode/ConstraintsManager.md#computesecondcontactframetangent-pseudocode
        // pseudo-code:
        // t_2 = n x t_1


        return normal.cross( firstTangent );
    }


    Eigen::Matrix3d buildContactFrame( const Eigen::Vector3d & referenceAxis,
                                       const Eigen::Vector3d & normal )
    {


        // Reference: contract:mpc-contact-frame
        // Companion: ../pseudocode/ConstraintsManager.md#buildcontactframe-pseudocode
        // pseudo-code:
        // t_1 = computeFirstContactFrameTangent( a, n )
        // t_2 = computeSecondContactFrameTangent( n, t_1 )
        //
        // R_WC = [ t_1  t_2  n ]


        const Eigen::Vector3d firstTangent  = computeFirstContactFrameTangent( referenceAxis, normal );
        const Eigen::Vector3d secondTangent = computeSecondContactFrameTangent( normal, firstTangent );


        Eigen::Matrix3d R_WC;
        R_WC << firstTangent, secondTangent, normal;


        return R_WC;
    }


    // 3. Friction cone (stance)

    Eigen::Vector3d expressContactForceInContactFrame( const Eigen::Matrix3d & contactFrame,
                                                       const Eigen::Vector3d & force )
    {


        // Reference: contract:mpc-contact-force-coordinates
        // Companion: ../pseudocode/ConstraintsManager.md#expresscontactforceincontactframe-pseudocode
        // pseudo-code:
        // f_C = R_WC^T * f_W


        return contactFrame.transpose() * force;
    }


    double computeFrictionConeValue( const Eigen::Vector3d & contactFrameForce,
                                     double                  frictionCoefficient,
                                     double                  coneRegularization )
    {


        // Reference: eq:mpc-friction-cone
        // Companion: ../pseudocode/ConstraintsManager.md#computefrictionconevalue-pseudocode
        // pseudo-code:
        // h_i = mu * f_C,z - sqrt( f_C,x^2 + f_C,y^2 + epsilon^2 )


        return frictionCoefficient * contactFrameForce( 2 )
             - std::sqrt( contactFrameForce( 0 ) * contactFrameForce( 0 ) + contactFrameForce( 1 ) * contactFrameForce( 1 ) + coneRegularization );
    }


    Eigen::Vector3d computeFrictionConeGradient( const Eigen::Vector3d & contactFrameForce,
                                                 double                  frictionCoefficient,
                                                 double                  coneRegularization )
    {


        // pseudo-code:
        // s = sqrt( f_C,x^2 + f_C,y^2 + epsilon^2 ),  dh/df_C = [ -f_C,x / s, -f_C,y / s, mu ]


        const double tangentNorm = std::sqrt( contactFrameForce.head<2>().squaredNorm() + coneRegularization );


        return Eigen::Vector3d( -contactFrameForce( 0 ) / tangentNorm, -contactFrameForce( 1 ) / tangentNorm, frictionCoefficient );
    }


    Eigen::Matrix3d computeFrictionConeHessian( const Eigen::Vector3d & contactFrameForce,
                                                double                  coneRegularization )
    {


        // pseudo-code:
        // s = sqrt( f_C,x^2 + f_C,y^2 + epsilon^2 )
        // d2h/df_C2 = -( 1 / s ) ( I_2 - f_t f_t^T / s^2 ) in the tangential block, 0 elsewhere


        const double          tangentNorm = std::sqrt( contactFrameForce.head<2>().squaredNorm() + coneRegularization );
        const Eigen::Vector2d tangent     = contactFrameForce.head<2>();


        Eigen::Matrix3d hessian = Eigen::Matrix3d::Zero();
        hessian.topLeftCorner<2, 2>() = -( Eigen::Matrix2d::Identity() - tangent * tangent.transpose() / ( tangentNorm * tangentNorm ) ) / tangentNorm;


        return hessian;
    }


    // 4. Contact equalities

    Eigen::Vector3d computeZeroForceResidual( const Eigen::Vector3d & force )
    {


        // Reference: eq:mpc-zero-force-residual
        // Companion: ../pseudocode/ConstraintsManager.md#computezeroforceresidual-pseudocode
        // pseudo-code:
        // r_i = f_i        (required: r_i = 0 when c_i = 0)


        return force;
    }


    Eigen::Vector3d computeZeroVelocityResidual( const Eigen::MatrixXd & footJacobian,
                                                 const Eigen::VectorXd & generalizedVelocity )
    {


        // Reference: contract:mpc-stance-velocity-kernel
        // Companion: ../pseudocode/ConstraintsManager.md#computezerovelocityresidual-pseudocode
        // pseudo-code:
        // r_i = J_i( q ) * qdot        (required: r_i = 0 when c_i = 1)


        return footJacobian * generalizedVelocity;
    }


    double computeNormalVelocityResidual( const Eigen::Vector3d & footVelocity,
                                          const Eigen::Vector3d & referenceFootVelocity,
                                          const Eigen::Vector3d & normal )
    {


        // Reference: contract:mpc-normal-velocity-kernel
        // Companion: ../pseudocode/ConstraintsManager.md#computenormalvelocityresidual-pseudocode
        // pseudo-code:
        // r_i = n^T v_i - n^T v_i_ref( t )        (required: r_i = 0 when c_i = 0; running code: n = z)


        return normal.dot( footVelocity ) - normal.dot( referenceFootVelocity );
    }


    // 5. Terrain-aware additions (tentative)

    Eigen::Vector3d computeTouchdownResidual( const Eigen::Vector3d & footPosition,
                                              const Eigen::Vector3d & footholdPosition )
    {


        // Reference: contract:mpc-touchdown-residual
        // Companion: ../pseudocode/ConstraintsManager.md#computetouchdownresidual-pseudocode
        // pseudo-code:
        // r_i = FK_i( q( t_td,i ) ) - p_td,i        (required: r_i = 0 at touchdown)


        return footPosition - footholdPosition;
    }


    double computeSwingClearanceValue( const Eigen::Vector3d & footPosition,
                                       double                  terrainHeight,
                                       double                  clearance )
    {


        // Reference: contract:mpc-swing-clearance
        // Companion: ../pseudocode/ConstraintsManager.md#computeswingclearancevalue-pseudocode
        // pseudo-code:
        // h_i = p_i,z - h_terrain( p_i,xy ) - d_i( t )


        return footPosition( 2 ) - terrainHeight - clearance;
    }


}  // namespace terrain_aware_legged_mpc
