/**
MPC cost: quadratic tracking of the state and input references, the foot-space input weight, the soft friction
cone penalty, and the cost over the horizon
*/

#include "terrain_aware_legged_mpc/CostManager.hpp"

#include <cmath>


namespace terrain_aware_legged_mpc
{

    // 1. Tracking cost

    Eigen::VectorXd computeStateTrackingResidual( const Eigen::VectorXd & state,
                                                  const Eigen::VectorXd & stateReference )
    {


        // Reference: contract:mpc-state-deviation
        // Companion: ../pseudocode/CostManager.md#computestatetrackingresidual-pseudocode
        // pseudo-code:
        // dx = x - x_ref( t )


        return state - stateReference;
    }


    Eigen::VectorXd computeInputTrackingResidual( const Eigen::VectorXd & input,
                                                  const Eigen::VectorXd & inputReference )
    {


        // Reference: contract:mpc-input-deviation
        // Companion: ../pseudocode/CostManager.md#computeinputtrackingresidual-pseudocode
        // pseudo-code:
        // du = u - u_nom( t )


        return input - inputReference;
    }


    Eigen::MatrixXd computeInputWeightMatrix( const Eigen::MatrixXd & forceWeight,
                                              const Eigen::MatrixXd & footVelocityWeight,
                                              const Eigen::MatrixXd & footJacobian )
    {


        // Reference: contract:mpc-input-weight
        // Companion: ../pseudocode/CostManager.md#computeinputweightmatrix-pseudocode
        // pseudo-code:
        // R = [ R_f   0           ]
        //     [ 0     J^T R_v J   ]
        //
        // J = [ J_1; J_2; J_3; J_4 ]        (12 x 12, foot Jacobians at the nominal posture)


        Eigen::MatrixXd R = Eigen::MatrixXd::Zero( 24, 24 );
        R.topLeftCorner( 12, 12 )     = forceWeight;
        R.bottomRightCorner( 12, 12 ) = footJacobian.transpose() * footVelocityWeight * footJacobian;


        return R;
    }


    double computeTrackingStageCost( const Eigen::VectorXd & stateDeviation,
                                     const Eigen::VectorXd & inputDeviation,
                                     const Eigen::MatrixXd & stateWeight,
                                     const Eigen::MatrixXd & inputWeight )
    {


        // Reference: eq:mpc-stage-cost
        // Companion: ../pseudocode/CostManager.md#computetrackingstagecost-pseudocode
        // pseudo-code:
        // l = 1/2 * dx^T Q dx + 1/2 * du^T R du


        return 0.5 * stateDeviation.dot( stateWeight * stateDeviation ) + 0.5 * inputDeviation.dot( inputWeight * inputDeviation );
    }


    double computeSwingFootCost( const std::array<Eigen::Vector3d, 4> & footPositions,
                                 const std::array<Eigen::Vector3d, 4> & referenceFootPositions,
                                 const ContactFlags &                   contactFlags,
                                 const Eigen::Matrix3d &                footPositionWeight )
    {


        // Reference: contract:mpc-swing-position-cost
        // Companion: ../pseudocode/CostManager.md#computeswingfootcost-pseudocode
        // pseudo-code:
        // l_swing = 1/2 * sum over i with c_i = 0 of ( p_i - p_i_ref )^T W_i ( p_i - p_i_ref )


        double swingFootCost = 0.0;
        for ( std::size_t i = 0; i < 4; i++ )
        {
            if ( !contactFlags[ i ] )
            {
                const Eigen::Vector3d positionError = footPositions[ i ] - referenceFootPositions[ i ];

                swingFootCost += 0.5 * positionError.dot( footPositionWeight * positionError );
            }
        }


        return swingFootCost;
    }


    // 2. Soft constraints as cost

    double computeRelaxedBarrierPenalty( double value, double barrierWeight, double barrierRelaxation )
    {


        // Reference: contract:mpc-relaxed-barrier
        // Companion: ../pseudocode/CostManager.md#computerelaxedbarrierpenalty-pseudocode
        // pseudo-code:
        // p( h ) = -w * ln( h ),                                                        h > delta
        // p( h ) =  w * ( -ln( delta ) + 1/2 * ( ( h - 2*delta ) / delta )^2 - 1/2 ),   h <= delta


        return ( value > barrierRelaxation )
             ? -barrierWeight * std::log( value )
             :  barrierWeight * ( -std::log( barrierRelaxation ) + 0.5 * std::pow( ( value - 2.0 * barrierRelaxation ) / barrierRelaxation, 2 ) - 0.5 );
    }


    double computeCombinedFrictionConeCost( const std::array<double, 4> & penalties,
                                    const ContactFlags &          contactFlags )
    {


        // Reference: contract:mpc-stance-barrier-sum
        // Companion: ../pseudocode/CostManager.md#computecombinedfrictionconecost-pseudocode
        // pseudo-code:
        // l_cone = sum over i with c_i = 1 of p( h_i )


        double frictionConeCost = 0.0;
        for ( std::size_t i = 0; i < 4; i++ )
        {
            frictionConeCost += contactFlags[ i ] ? penalties[ i ] : 0.0;
        }


        return frictionConeCost;
    }


    // 3. Cost over the horizon

    double computeHorizonCost( const std::vector<double> & stageCosts,
                               const std::vector<double> & timeSteps )
    {


        // pseudo-code:
        // J = sum over k = 0, ..., N - 1 of dt_k * l_k        (no terminal cost)


        double horizonCost = 0.0;
        for ( std::size_t k = 0; k < stageCosts.size(); k++ )
        {
            horizonCost += timeSteps[ k ] * stageCosts[ k ];
        }


        return horizonCost;
    }

}  // namespace terrain_aware_legged_mpc
