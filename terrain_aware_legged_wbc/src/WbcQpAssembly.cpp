#include "terrain_aware_legged_wbc/WbcQpAssembly.hpp"
#include <cmath>
#include <limits>
#include <stdexcept>
#include <type_traits>
#include <qpOASES.hpp>


namespace terrain_aware_legged_wbc{


    WbcConstraintsResult buildWbcConstraints(const MeasuredModelTerms &measured, const ContactFlags &flags, const std::array<Eigen::Matrix3d,4> &frames, double friction, const Eigen::Matrix<double,12,1> &limits)
    {
        return {{buildRigidBodyDynamicsConstraint(measured), buildPlannedStanceZeroAccelerationConstraint(measured,flags),
                 buildPlannedSwingZeroForceConstraint(flags)}, buildPlannedStanceFrictionPyramidConstraint(
                 computeFrictionPyramidMatrix(friction), frames, flags), buildTorqueLimitBounds(limits)};
    }

    std::vector<Task> buildWbcCost(const MeasuredModelTerms &measured, const DesiredModelTerms &desired, const Eigen::Matrix<double,6,1> &baseAcceleration, const Eigen::VectorXd &plannedInput, const ContactFlags &flags, const WbcTaskSettings &settings)
    {
        std::array<Eigen::Vector3d,4> commands;
        for (size_t i=0; i<4; ++i) if (!flags[i])
            commands[i] = computeSwingFootAccelerationCommand(desired.footPositions[i], desired.footVelocities[i],
                measured.footPositions[i], measured.footVelocities[i], settings.kp, settings.kd);
        return {computeWeightedTask(buildBaseAccelerationTrackingTask(baseAcceleration),settings.baseWeight),
                computeWeightedTask(buildSwingFootAccelerationTrackingTask(measured,commands,flags),settings.swingWeight),
                computeWeightedTask(buildContactForceTrackingTask(plannedInput),settings.forceWeight)};
    }

    WeightedQp buildWeightedQp(const std::vector<Task> &weightedTasks, const WbcConstraintsResult &constraints)
    {
        const auto stacked = buildStackedTask(weightedTasks);
        return {computeQpHessian(stacked), computeQpGradient(stacked),
                buildQpConstraintRows(constraints.equalities,{constraints.friction}),constraints.bounds};
    }

    Task buildStackedTask( const std::vector<Task> & weightedTasks )
    {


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
        return stackedTask.A.transpose() * stackedTask.A;
    }

    Eigen::VectorXd computeQpGradient( const Task & stackedTask )
    {


        // pseudo-code:
        //     g = -A_w^T * b_w


        return -stackedTask.A.transpose() * stackedTask.b;
    }


    ConstraintRows buildQpConstraintRows( const std::vector<Task> &           equalityConstraints,
                                        const std::vector<InequalityTask> & inequalityConstraints )
    {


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


        // pseudo-code:
        //     return Eigen::Matrix<double, Dynamic, Dynamic, RowMajor>( matrix )        (pass .data() to qpOASES)


        return Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>( matrix );
    }


    QpSolution solveWeightedQp( const Eigen::MatrixXd & H, const Eigen::VectorXd & g, const VariableBounds & bounds,
                                const ConstraintRows & constraints, int maxWorkingSetRecalculations )
    {
        const auto rows = constraints.A.rows();
        if ( H.rows() != 42 || H.cols() != 42 || g.size() != 42 || constraints.A.cols() != 42 ||
             constraints.lowerA.size() != rows || constraints.upperA.size() != rows || maxWorkingSetRecalculations <= 0 ||
             !H.allFinite() || !H.isApprox(H.transpose()) || !g.allFinite() || !constraints.A.allFinite() ||
             !constraints.lowerA.allFinite() || !constraints.upperA.allFinite() || !bounds.lower.allFinite() || !bounds.upper.allFinite() ||
             (bounds.lower.array() > bounds.upper.array()).any() || (constraints.lowerA.array() > constraints.upperA.array()).any() )
            throw std::invalid_argument("Invalid WBC quadratic program");

        static_assert(std::is_same<qpOASES::real_t, double>::value, "WBC expects double precision qpOASES");
        const auto hessian = convertMatrixToRowMajor(H);
        const auto matrix = convertMatrixToRowMajor(constraints.A);
        qpOASES::QProblem qp(42, rows);
        qpOASES::Options options;
        options.setToMPC();
        options.enableRegularisation = qpOASES::BT_FALSE;
        options.enableEqualities = qpOASES::BT_TRUE;
        options.printLevel = qpOASES::PL_NONE;
        qp.setOptions(options);
        qpOASES::int_t iterations = maxWorkingSetRecalculations;
        QpSolution result{};
        result.solution.setConstant(std::numeric_limits<double>::quiet_NaN());
        result.status = qp.init(hessian.data(), g.data(), matrix.data(), bounds.lower.data(), bounds.upper.data(),
                                constraints.lowerA.data(), constraints.upperA.data(), iterations);
        result.primalStatus = qp.getPrimalSolution(result.solution.data());
        return result;
    }

    bool isQpSolutionValid( const QpSolution & result, const ConstraintRows & constraints,
                            const VariableBounds & bounds, const Eigen::VectorXd &rowTolerance )
    {
        if ( result.status != qpOASES::SUCCESSFUL_RETURN || result.primalStatus != qpOASES::SUCCESSFUL_RETURN ||
             !result.solution.allFinite() || rowTolerance.size() != constraints.A.rows() || !rowTolerance.allFinite() ||
             (rowTolerance.array() < 0).any() || (result.solution.array() < bounds.lower.array()).any() ||
             (result.solution.array() > bounds.upper.array()).any() ) return false;
        const Eigen::VectorXd values = constraints.A * result.solution;
        return values.allFinite() && ((constraints.lowerA - values).array() <= rowTolerance.array()).all() &&
                                     ((values - constraints.upperA).array() <= rowTolerance.array()).all();
    }

    Eigen::Matrix<double, 12, 1> getFeedforwardTorque( const Eigen::VectorXd & solution )
    {


        // pseudo-code:
        //     tau_ff = z_star.segment( 30, 12 )


        return solution.segment( 30, 12 );
    }

}  // namespace terrain_aware_legged_wbc
