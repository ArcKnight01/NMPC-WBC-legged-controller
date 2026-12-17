/**
 * @file WbcQpAssembly.cpp
 * @brief Definitions of the WBC weighted QP: constraint and task composition, stacking, qpOASES solve and acceptance.
 */

#include "terrain_aware_legged_wbc/WbcQpAssembly.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>
#include <type_traits>
#include <qpOASES.hpp>


namespace terrain_aware_legged_wbc{


    WbcConstraintsResult buildWbcConstraints( const MeasuredModelTerms &             measured,
                                              const ContactFlags &                   flags,
                                              const std::array<Eigen::Matrix3d, 4> & frames,
                                              double                                 friction,
                                              bool                                   isOuterFrictionPyramid,
                                              const Eigen::Matrix<double, 12, 1> &   limits )
    {


        // Reference: contract:wbc-constraint-assembly
        // Companion: ../pseudocode/WbcQpAssembly.md#buildwbcconstraints-pseudocode
        // pseudo-code:
        //     equalities = [ dynamics( measured ), stance zero acceleration( measured, flags ), swing zero force( flags ) ]
        //     friction   = stance pyramid( outer ? outer pyramid matrix( mu ) : inner pyramid matrix( mu ), R_WC, flags )
        //     bounds     = torque limit bounds( tau_max )


        WbcConstraintsResult constraints;
        constraints.equalities = { buildRigidBodyDynamicsConstraint( measured ),
                                   buildPlannedStanceZeroAccelerationConstraint( measured, flags ),
                                   buildPlannedSwingZeroForceConstraint( flags ) };
        constraints.friction   = buildPlannedStanceFrictionPyramidConstraint( isOuterFrictionPyramid ? computeOuterFrictionPyramidMatrix( friction )
                                                                                                         : computeFrictionPyramidMatrix( friction ), frames, flags );
        constraints.bounds     = buildTorqueLimitBounds( limits );


        return constraints;
    }


    std::vector<Task> buildWbcCost( const MeasuredModelTerms &          measured,
                                    const DesiredModelTerms &           desired,
                                    const Eigen::Matrix<double, 6, 1> & baseAcceleration,
                                    const Eigen::VectorXd &             plannedInput,
                                    const ContactFlags &                flags,
                                    const WbcTaskSettings &             settings )
    {


        // Reference: contract:wbc-cost-assembly
        // Companion: ../pseudocode/WbcQpAssembly.md#buildwbccost-pseudocode
        // pseudo-code:
        //     a_cmd,i = kp ( p_i* - p_i ) + kd ( pdot_i* - pdot_i )        for each planned swing foot
        //     tasks   = [ sqrt( w_base ) base task( a_b* ), sqrt( w_swing ) swing task( a_cmd ), sqrt( w_force ) force task( u* ) ]


        std::array<Eigen::Vector3d, 4> swingCommands = { Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero() };
        for ( size_t i = 0; i < 4; ++i )
        {
            if ( !flags[ i ] )
            {
                swingCommands[ i ] = computeSwingFootAccelerationCommand( desired.footPositions[ i ], desired.footVelocities[ i ],
                                                                          measured.footPositions[ i ], measured.footVelocities[ i ], settings.kp, settings.kd );
            }
        }


        const Task baseTask  = buildBaseAccelerationTrackingTask( baseAcceleration );
        const Task swingTask = buildSwingFootAccelerationTrackingTask( measured, swingCommands, flags );
        const Task forceTask = buildContactForceTrackingTask( plannedInput );


        return { computeWeightedTask( baseTask, settings.baseWeight ),
                 computeWeightedTask( swingTask, settings.swingWeight ),
                 computeWeightedTask( forceTask, settings.forceWeight ) };
    }


    WeightedQp buildWeightedQp( const std::vector<Task> &    weightedTasks,
                                const WbcConstraintsResult & constraints )
    {


        // Reference: contract:wbc-qp-assembly
        // Companion: ../pseudocode/WbcQpAssembly.md#buildweightedqp-pseudocode
        // pseudo-code:
        //     [ A_w, b_w ] = stack( weightedTasks )
        //     H = A_w^T A_w,  g = -A_w^T b_w
        //     rows = [ equalities ; friction ],  bounds = constraints.bounds


        const Task stacked = buildStackedTask( weightedTasks );


        WeightedQp qp;
        qp.H      = computeQpHessian( stacked );
        qp.g      = computeQpGradient( stacked );
        qp.rows   = buildQpConstraintRows( constraints.equalities, { constraints.friction } );
        qp.bounds = constraints.bounds;


        return qp;
    }


    Task buildStackedTask( const std::vector<Task> & weightedTasks )
    {


        // Reference: contract:wbc-qp-stack
        // Companion: ../pseudocode/WbcQpAssembly.md#buildstackedtask-pseudocode
        // pseudo-code:
        //     A_w = vertical concatenation of every A_r
        //     b_w = vertical concatenation of every b_r
        //     return Task{ A_w, b_w }


        Eigen::Index rows = 0;
        for( const Task & task : weightedTasks ) rows += task.A.rows();
        Task stacked{ Eigen::MatrixXd::Zero( rows, 42 ), Eigen::VectorXd::Zero( rows ) };
        Eigen::Index row = 0;
        for( const Task & task : weightedTasks ){
            stacked.A.middleRows( row, task.A.rows() ) = task.A;
            stacked.b.segment( row, task.b.size() ) = task.b;
            row += task.A.rows();
        }
        return stacked;
    }


    Eigen::MatrixXd computeQpHessian( const Task & stackedTask )
    {


        // Reference: eq:wbc-gram-hessian
        // Companion: ../pseudocode/WbcQpAssembly.md#computeqphessian-pseudocode
        // pseudo-code:
        //     H = A_w^T * A_w


        return stackedTask.A.transpose() * stackedTask.A;
    }

    Eigen::VectorXd computeQpGradient( const Task & stackedTask )
    {


        // Reference: eq:wbc-qp-gradient
        // Companion: ../pseudocode/WbcQpAssembly.md#computeqpgradient-pseudocode
        // pseudo-code:
        //     g = -A_w^T * b_w


        return -stackedTask.A.transpose() * stackedTask.b;
    }


    ConstraintRows buildQpConstraintRows( const std::vector<Task> &           equalityConstraints,
                                        const std::vector<InequalityTask> & inequalityConstraints )
    {


        // Reference: contract:wbc-qp-rows
        // Companion: ../pseudocode/WbcQpAssembly.md#buildqpconstraintrows-pseudocode
        // pseudo-code:
        //     [ A_eq, b_eq ]     = buildStackedTask( equalityConstraints )
        //     [ A_ineq, b_ineq ] = vertical concatenation of inequalityConstraints
        //     A   = [ A_eq ; A_ineq ]
        //     lbA = [ b_eq ; -qpOASES::INFTY * ones( rows of A_ineq ) ]
        //     ubA = [ b_eq ; b_ineq ]
        //     return ConstraintRows{ A, lbA, ubA }


        const Task equalities = buildStackedTask( equalityConstraints );
        Eigen::Index rows = equalities.A.rows();
        for( const InequalityTask & task : inequalityConstraints ) rows += task.A.rows();
        ConstraintRows constraints{ Eigen::MatrixXd::Zero( rows, 42 ), Eigen::VectorXd::Constant( rows, -qpOASES::INFTY ), Eigen::VectorXd::Zero( rows ) };
        constraints.A.topRows( equalities.A.rows() ) = equalities.A;
        constraints.lowerA.head( equalities.b.size() ) = equalities.b;
        constraints.upperA.head( equalities.b.size() ) = equalities.b;
        Eigen::Index row = equalities.A.rows();
        for( const InequalityTask & task : inequalityConstraints ){
            constraints.A.middleRows( row, task.A.rows() ) = task.A;
            constraints.upperA.segment( row, task.b.size() ) = task.b;
            row += task.A.rows();
        }
        return constraints;
    }


    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor> convertMatrixToRowMajor( const Eigen::MatrixXd & matrix )
    {


        // Reference: contract:wbc-qp-memory
        // Companion: ../pseudocode/WbcQpAssembly.md#convertmatrixtorowmajor-pseudocode
        // pseudo-code:
        //     return Eigen::Matrix<double, Dynamic, Dynamic, RowMajor>( matrix )        (pass .data() to qpOASES)


        return Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>( matrix );
    }


    QpSolution solveWeightedQp( const Eigen::MatrixXd & H,
                                const Eigen::VectorXd & g,
                                const VariableBounds &  bounds,
                                const ConstraintRows &  constraints,
                                int                     maxWorkingSetRecalculations ,
                                bool                    isRegularised)
    {


        // Reference: contract:wbc-qp-solve
        // Companion: ../pseudocode/WbcQpAssembly.md#solveweightedqp-pseudocode
        // pseudo-code:
        //     reject nonfinite, asymmetric, mis-sized or inverted-bound data before qpOASES sees it
        //     qp = QProblem( 42, rows ), options setToMPC, no regularisation, equalities enabled, silent
        //     status       = qp.init( H, g, A, lower, upper, lbA, ubA, nWSR )        (row-major, cold start)
        //     primalStatus = qp.getPrimalSolution( z* )
        //     return { status, z*, primalStatus }


        static_assert( std::is_same<qpOASES::real_t, double>::value, "The WBC passes double-precision storage to qpOASES" );
        const Eigen::Index rows          = constraints.A.rows();
        const bool         isSizeValid   = H.rows() == 42 && H.cols() == 42 && g.size() == 42 && constraints.A.cols() == 42 &&
                                           constraints.lowerA.size() == rows && constraints.upperA.size() == rows && maxWorkingSetRecalculations > 0;
        const bool         isFinite      = H.allFinite() && g.allFinite() && constraints.A.allFinite() && constraints.lowerA.allFinite() &&
                                           constraints.upperA.allFinite() && bounds.lower.allFinite() && bounds.upper.allFinite();
        const bool         isConsistent  = H.isApprox( H.transpose() ) && ( bounds.lower.array() <= bounds.upper.array() ).all() &&
                                           ( constraints.lowerA.array() <= constraints.upperA.array() ).all();
        if ( !isSizeValid || !isFinite || !isConsistent )
        {
            throw std::invalid_argument( "Invalid WBC quadratic program" );
        }


        const Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor> H_rm = convertMatrixToRowMajor( H );
        const Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor> A_rm = convertMatrixToRowMajor( constraints.A );


        qpOASES::QProblem qp( 42, static_cast<qpOASES::int_t>( rows ) );
        qpOASES::Options  options;
        options.setToMPC();
        // Reference: contract:wbc-qp-regularisation
        // Companion: terrain_aware_legged_wbc/pseudocode/wbc_pseudo.md#r2-regularise-the-qpoases-problem
        options.enableRegularisation = isRegularised ? qpOASES::BT_TRUE : qpOASES::BT_FALSE;    // qp_regularisation
        options.enableEqualities     = qpOASES::BT_TRUE;
        options.printLevel           = qpOASES::PL_NONE;
        qp.setOptions( options );


        qpOASES::int_t nWSR = maxWorkingSetRecalculations;
        QpSolution     result{};
        result.solution.setConstant( std::numeric_limits<double>::quiet_NaN() );
        result.status       = qp.init( H_rm.data(), g.data(), A_rm.data(), bounds.lower.data(), bounds.upper.data(),
                                       constraints.lowerA.data(), constraints.upperA.data(), nWSR );
        result.primalStatus = qp.getPrimalSolution( result.solution.data() );


        return result;
    }


    bool isQpSolutionValid( const QpSolution &      result,
                            const ConstraintRows &  constraints,
                            const VariableBounds &  bounds,
                            const Eigen::VectorXd & rowTolerance )
    {


        // Reference: contract:wbc-qp-admission
        // Companion: ../pseudocode/WbcQpAssembly.md#isqpsolutionvalid-pseudocode
        // pseudo-code:
        //     both statuses SUCCESSFUL_RETURN, z* finite, lower <= z* <= upper
        //     r = A z*,  lbA - r <= tol  and  r - ubA <= tol  row by row


        const bool isSolved          = result.status == qpOASES::SUCCESSFUL_RETURN && result.primalStatus == qpOASES::SUCCESSFUL_RETURN;
        const bool isToleranceValid  = rowTolerance.size() == constraints.A.rows() && rowTolerance.allFinite() && ( rowTolerance.array() >= 0.0 ).all();
        const bool isWithinBounds    = ( result.solution.array() >= bounds.lower.array() ).all() && ( result.solution.array() <= bounds.upper.array() ).all();
        if ( !isSolved || !result.solution.allFinite() || !isToleranceValid || !isWithinBounds )
        {
            return false;
        }


        const Eigen::VectorXd rowValues = constraints.A * result.solution;


        return rowValues.allFinite() && ( ( constraints.lowerA - rowValues ).array() <= rowTolerance.array() ).all() &&
                                        ( ( rowValues - constraints.upperA ).array() <= rowTolerance.array() ).all();
    }


    Eigen::Matrix<double, 12, 1> getFeedforwardTorque( const Eigen::VectorXd & solution )
    {


        // Reference: eq:wbc-torque-slice
        // Companion: ../pseudocode/WbcQpAssembly.md#getfeedforwardtorque-pseudocode
        // pseudo-code:
        //     tau_ff = z_star.segment( 30, 12 )


        return solution.segment( 30, 12 );
    }

}  // namespace terrain_aware_legged_wbc
