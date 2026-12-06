/**
 * @file WbcTick.cpp
 * @brief Definitions of one WBC control tick.
 */

#include <pinocchio/fwd.hpp>

#include "terrain_aware_legged_wbc/WbcTick.hpp"

#include <algorithm>
#include <cmath>

#include "terrain_aware_legged_mpc/ReferenceManager.hpp"


namespace terrain_aware_legged_wbc{


    namespace{

        WbcTickResult rejectTick( const std::string & reason )
        {
            WbcTickResult result;
            result.reason = reason;
            return result;
        }

    }  // namespace


    std::array<Eigen::Matrix3d, 4> buildFlatGroundContactFrames()
    {


        // pseudo-code:
        //     return [ I_3, I_3, I_3, I_3 ]


        return { Eigen::Matrix3d::Identity(), Eigen::Matrix3d::Identity(), Eigen::Matrix3d::Identity(), Eigen::Matrix3d::Identity() };
    }


    DesiredJointAccelerationResult updateDesiredJointVelocityHistory( DesiredJointVelocityHistory & history,
                                                                      double                        time,
                                                                      const NominalSample &         sample,
                                                                      const std::vector<double> &   eventTimes,
                                                                      double                        maximumInterval )
    {


        // pseudo-code:
        //     reject t <= t_prev (history unchanged)
        //     previous = history;  history = { t, mode, qdot_j* }
        //     usable pair: previous exists, t - t_prev <= maximumInterval, same mode, no event in ( t_prev, t ]
        //     qddot_j* = ( qdot_j* - qdot_j,prev ) / ( t - t_prev )


        DesiredJointAccelerationResult result;
        if ( history.hasSample && time <= history.time )
        {
            result.reason = "Repeated or regressed derivative time";
            return result;
        }


        const DesiredJointVelocityHistory previous = history;
        history.hasSample = true;
        history.time      = time;
        history.mode      = sample.mode;
        history.velocity  = sample.input.tail<12>();


        const bool isSamePhase = std::upper_bound( eventTimes.begin(), eventTimes.end(), previous.time ) ==
                                 std::upper_bound( eventTimes.begin(), eventTimes.end(), time );
        if ( !previous.hasSample || time - previous.time > maximumInterval || previous.mode != sample.mode || !isSamePhase )
        {
            result.reason = "Derivative history primed; no usable predecessor";
            return result;
        }


        result.isAvailable  = true;
        result.acceleration = computeDesiredJointAcceleration( history.velocity, previous.velocity, time - previous.time );


        return result;
    }


    Eigen::VectorXd packQpRowTolerances( const ContactFlags &            contactFlags,
                                         Eigen::Index                    rowCount,
                                         const WbcAcceptanceTolerances & tolerances )
    {


        // pseudo-code:
        //     [ baseForce 1_3, generalizedTorque 1_15, stanceAcceleration 1_( 3 n_st ), swingForce 1_( 12 - 3 n_st ),
        //       frictionForce 1_( rest ) ]


        const Eigen::Index stanceRows = 3 * std::count( contactFlags.begin(), contactFlags.end(), true );


        Eigen::VectorXd rowTolerances = Eigen::VectorXd::Constant( rowCount, tolerances.frictionForce );
        rowTolerances.segment( 0, 3 ).setConstant( tolerances.baseForce );
        rowTolerances.segment( 3, 15 ).setConstant( tolerances.generalizedTorque );
        rowTolerances.segment( 18, stanceRows ).setConstant( tolerances.stanceAcceleration );
        rowTolerances.segment( 18 + stanceRows, 12 - stanceRows ).setConstant( tolerances.swingForce );


        return rowTolerances;
    }


    WbcTickResult runWbc( const WbcTickInputs &     inputs,
                          const WbcTickParameters & parameters,
                          WbcModelWorkspaces &      workspaces )
    {


        // pseudo-code:
        //     flags, measured = computeMeasuredModelTerms( q, v )
        //     A_G( q* ), v* = A_b^-1 ( m h_bar* - A_j qdot_j* ), desired = computeDesiredModelTerms( q*, v* )
        //     hdot*, a_b* = A_b^-1 ( hdot* - Adot_G v* - A_j qddot_j* )
        //     qp = buildWeightedQp( buildWbcCost( ... ), buildWbcConstraints( ... ) ),  z* = solveWeightedQp( qp )
        //     accept: both statuses, finite, bounds, row residuals;  tau_ff = z*[ 30 : 42 ]


        const WbcAcceptanceTolerances & tolerances = parameters.tolerances;
        const pinocchio::Model &        model      = workspaces.measuredModel->getModel();
        const ContactFlags              flags      = terrain_aware_legged_mpc::computeContactFlagsFromMode( inputs.sample.mode );


        // measured model at ( q, v ); the ZYX chart is singular at pitch = +-90 deg
        const Eigen::VectorXd q = terrain_aware_legged_mpc::getGeneralizedConfigurationFromRigidBodyState( inputs.measuredState );
        const Eigen::VectorXd v = terrain_aware_legged_mpc::buildGeneralizedVelocityFromRigidBodyState( inputs.measuredState );
        if ( std::abs( std::cos( q[ 4 ] ) ) <= tolerances.minimumReciprocalCondition )
        {
            return rejectTick( "Measured ZYX chart near its pitch singularity" );
        }
        const MeasuredModelTerms measured = computeMeasuredModelTerms( model, workspaces.measuredModel->getData(), q, v );


        // desired reconstruction: configuration-only map first, then the base velocity
        const Eigen::VectorXd                         qStar          = getDesiredConfigurationFromPlannedState( inputs.sample.state );
        const Eigen::Matrix<double, 6, 18>            momentumMatrix = terrain_aware_legged_mpc::computeCentroidalMomentumMatrix( *workspaces.desiredModel, qStar );
        const Eigen::FullPivLU<Eigen::Matrix<double, 6, 6>> baseBlock( momentumMatrix.leftCols<6>() );
        if ( !momentumMatrix.allFinite() || baseBlock.rank() < 6 || baseBlock.rcond() < tolerances.minimumReciprocalCondition )
        {
            return rejectTick( "Desired centroidal base block ill-conditioned" );
        }
        const Eigen::VectorXd             vStar          = computeDesiredGeneralizedVelocity( inputs.sample.state, inputs.sample.input, momentumMatrix, parameters.mass );
        const Eigen::Matrix<double, 6, 1> momentumError  = momentumMatrix * vStar - parameters.mass * inputs.sample.state.head<6>();
        if ( momentumError.head<3>().norm() > tolerances.linearMomentum || momentumError.tail<3>().norm() > tolerances.angularMomentum )
        {
            return rejectTick( "Desired velocity reconstruction residual" );
        }
        const DesiredModelTerms desired = computeDesiredModelTerms( workspaces.desiredModel->getModel(), workspaces.desiredModel->getData(), qStar, vStar );


        // desired motion: physical momentum rate and joint acceleration join in the base acceleration
        const Eigen::Matrix<double, 6, 1> momentumRate     = computeDesiredCentroidalMomentumRateFromPlannedContactForces( inputs.sample.input, desired.footPositions,
                                                                                                                         desired.comPosition, parameters.mass );
        const Eigen::Matrix<double, 6, 1> baseAcceleration = computeDesiredBaseAcceleration( momentumRate, momentumMatrix, desired.centroidalMomentumMatrixRate,
                                                                                             vStar, inputs.jointAcceleration );
        const Eigen::Matrix<double, 6, 1> rateError        = momentumMatrix.leftCols<6>() * baseAcceleration + momentumMatrix.rightCols<12>() * inputs.jointAcceleration
                                                             + desired.centroidalMomentumMatrixRate * vStar - momentumRate;
        if ( rateError.head<3>().norm() > tolerances.linearMomentumRate || rateError.tail<3>().norm() > tolerances.angularMomentumRate )
        {
            return rejectTick( "Desired acceleration reconstruction residual" );
        }


        // hard constraints and weighted tasks, from the same frozen contact snapshot
        const WbcConstraintsResult constraints = buildWbcConstraints( measured, flags, inputs.contactFrames, parameters.frictionCoefficient, parameters.torqueLimits );
        const std::vector<Task>    tasks       = buildWbcCost( measured, desired, baseAcceleration, inputs.sample.input, flags, parameters.taskSettings );
        const WeightedQp           qp          = buildWeightedQp( tasks, constraints );


        const QpSolution solution = solveWeightedQp( qp.H, qp.g, qp.bounds, qp.rows, parameters.maximumWorkingSetRecalculations );
        if ( solution.status != qpOASES::SUCCESSFUL_RETURN )
        {
            return rejectTick( "qpOASES initialization or solve failed (status " + std::to_string( solution.status ) + ")" );
        }
        if ( solution.primalStatus != qpOASES::SUCCESSFUL_RETURN )
        {
            return rejectTick( "qpOASES primal retrieval failed" );
        }
        if ( !isQpSolutionValid( solution, qp.rows, qp.bounds, packQpRowTolerances( flags, qp.rows.A.rows(), tolerances ) ) )
        {
            return rejectTick( "QP primal violates a physical row or variable bound" );
        }


        WbcTickResult result;
        result.isAccepted = true;
        result.torque     = getFeedforwardTorque( solution.solution );


        return result;
    }


}  // namespace terrain_aware_legged_wbc
