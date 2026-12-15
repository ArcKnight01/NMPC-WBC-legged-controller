/**
 * @file WbcQpAssembly.hpp
 * @brief Declarations of the WBC weighted QP assembled for qpOASES: stacked tasks into H and g,
 *        constraint rows and bounds, the solve, its check and the feedforward torques. These functions
 *        wire qpOASES, so their pseudocode is the qpOASES calls themselves.
 */

#pragma once

#include <vector>

#include <Eigen/Dense>

#include <qpOASES.hpp>

#include "terrain_aware_legged_wbc/WbcCost.hpp"


namespace terrain_aware_legged_wbc{


    /**
     * Represents the general constraint rows lowerA <= A z <= upperA in the form qpOASES reads them.
     *
     * Rows are ordered as buildQpConstraintRows stacks them: the equality rows, whose two bounds are equal, then the
     * one-sided friction rows, whose lower bound is -qpOASES::INFTY.
     *
     * @see ../../pseudocode/WbcQpAssembly.md
     */
    struct ConstraintRows{

        /// Constraint matrix acting on z, shape ( n_c, 42 ).
        Eigen::MatrixXd A;

        /// Lower row bounds, shape ( n_c, ); -qpOASES::INFTY on a one-sided friction row.
        Eigen::VectorXd lowerA;

        /// Upper row bounds, shape ( n_c, ); equal to lowerA on an equality row.
        Eigen::VectorXd upperA;
    };

    /**
     * Represents one qpOASES result: the solve status, the primal solution and the retrieval status.
     *
     * The two statuses are kept separately so that each can be checked on its own before any torque is taken.
     *
     * @see ../../pseudocode/WbcQpAssembly.md
     */
    struct QpSolution{

        /// qpOASES::returnValue of QProblem::init; SUCCESSFUL_RETURN when solved.
        int                          status;

        /// Primal solution z* = ( qddot, f, tau ); NaN until getPrimalSolution fills it.
        Eigen::Matrix<double, 42, 1> solution;

        /// qpOASES::returnValue of getPrimalSolution.
        int                          primalStatus;
    };

    /**
     * Represents the swing-foot PD gains and the three task weights of the weighted QP.
     *
     * All five are live-tunable node parameters (swing_kp, swing_kd, base_acceleration_weight, swing_weight,
     * contact_force_weight), range-checked and written between ticks.
     *
     * @see ../../pseudocode/WbcQpAssembly.md
     */
    struct WbcTaskSettings{

        /// Swing-foot position gain, s^-2.
        double kp;

        /// Swing-foot velocity gain, s^-1.
        double kd;

        /// Base acceleration task weight w_base >= 0, cost per (m/s^2)^2 and (rad/s^2)^2.
        double baseWeight;

        /// Swing-foot task weight w_swing >= 0, cost per (m/s^2)^2.
        double swingWeight;

        /// Contact-force task weight w_force >= 0, cost per N^2.
        double forceWeight;
    };

    /**
     * Represents the hard constraints of one tick, all built from the same planned contact flags and contact frames.
     *
     * @see ../../pseudocode/WbcQpAssembly.md
     */
    struct WbcConstraintsResult{

        /// Equality blocks: dynamics (18 rows), planned-stance zero acceleration, planned-swing zero force; 30 rows in all.
        std::vector<Task> equalities;

        /// Planned-stance friction pyramid (inner or outer, per friction_pyramid), 5 rows per stance foot; may be empty.
        InequalityTask    friction;

        /// Independent bounds on z; the torque limits act on z[30:42].
        VariableBounds    bounds;
    };

    /**
     * Represents the weighted QP min 1/2 z^T H z + g^T z in the form qpOASES reads: objective, constraint rows and
     * variable bounds.
     *
     * @see ../../pseudocode/WbcQpAssembly.md
     */
    struct WeightedQp{

        /// Hessian, the Gram matrix A_w^T A_w of the stacked weighted tasks, shape ( 42, 42 ).
        Eigen::MatrixXd H;

        /// Gradient -A_w^T b_w, shape ( 42, ).
        Eigen::VectorXd g;

        /// Constraint rows: the equality rows, then the friction rows.
        ConstraintRows  rows;

        /// Variable bounds lower <= z <= upper.
        VariableBounds  bounds;
    };

    /**
     * Check a qpOASES result before any torque is taken from it.
     *
     * pseudo-code:
     *     reject unless status and primalStatus are both SUCCESSFUL_RETURN and z* is finite
     *     reject unless lower <= z* <= upper on both sides, exactly (the solver keeps active bounds at their value)
     *     r = A z*
     *     reject unless lbA - r <= tolerance and r - ubA <= tolerance, row by row (both finite sides; empty sets pass)
     *
     * @param result        Statuses and z*.
     * @param constraints   Constraint rows and their bounds.
     * @param bounds        Variable bounds on z.
     * @param rowTolerance  One nonnegative tolerance per constraint row, in that row's physical unit.
     * @return              True when every check passes.
     */
    bool isQpSolutionValid( const QpSolution &      result,
                            const ConstraintRows &  constraints,
                            const VariableBounds &  bounds,
                            const Eigen::VectorXd & rowTolerance );

    /**
     * Build the hard constraints of the tick from the measured model and the planned contact flags.
     *
     * pseudo-code:
     *     equalities = [ buildRigidBodyDynamicsConstraint( measured ),
     *                    buildPlannedStanceZeroAccelerationConstraint( measured, flags ),
     *                    buildPlannedSwingZeroForceConstraint( flags ) ]
     *     friction   = buildPlannedStanceFrictionPyramidConstraint( outer ? computeOuterFrictionPyramidMatrix( mu ) : computeFrictionPyramidMatrix( mu ), R_WC, flags )
     *     bounds     = buildTorqueLimitBounds( tau_max )
     *
     * @param measured                M, b, J, Jdot qdot at the measured state.
     * @param flags                   Planned contact flags at the sample, FL, FR, RL, RR.
     * @param frames                  R_WC,i per foot (identity for world_up, frozen terrain frame otherwise).
     * @param friction                mu, dimensionless.
     * @param isOuterFrictionPyramid  True selects the outer pyramid computeOuterFrictionPyramidMatrix( mu ) (encloses the
     *                                Coulomb cone); false selects the inner pyramid computeFrictionPyramidMatrix( mu ).
     * @param limits                  N m, tau_max per joint, controller joint order.
     * @return                        Equalities, friction rows and variable bounds.
     */
    WbcConstraintsResult buildWbcConstraints( const MeasuredModelTerms &             measured,
                                              const ContactFlags &                   flags,
                                              const std::array<Eigen::Matrix3d, 4> & frames,
                                              double                                 friction,
                                              bool                                   isOuterFrictionPyramid,
                                              const Eigen::Matrix<double, 12, 1> &   limits );

    /**
     * Build the three weighted tasks of the tick.
     *
     * pseudo-code:
     *     for each planned swing foot i:
     *         a_cmd,i = computeSwingFootAccelerationCommand( p_i*, pdot_i*, p_i, pdot_i, kp, kd )
     *     return [ computeWeightedTask( buildBaseAccelerationTrackingTask( a_b* ), w_base ),
     *              computeWeightedTask( buildSwingFootAccelerationTrackingTask( measured, a_cmd, flags ), w_swing ),
     *              computeWeightedTask( buildContactForceTrackingTask( u* ), w_force ) ]
     *
     * @param measured          Measured model terms (J, Jdot qdot, foot positions and velocities).
     * @param desired           Desired model terms (foot positions and velocities from the policy).
     * @param baseAcceleration  a_b*, shape (6,), feedforward only.
     * @param plannedInput      u*, shape (24,), planned forces in its first 12 entries.
     * @param flags             Planned contact flags.
     * @param settings          Swing gains and task weights.
     * @return                  The three tasks, each scaled once by sqrt( w_r ).
     */
    std::vector<Task> buildWbcCost( const MeasuredModelTerms &          measured,
                                    const DesiredModelTerms &           desired,
                                    const Eigen::Matrix<double, 6, 1> & baseAcceleration,
                                    const Eigen::VectorXd &             plannedInput,
                                    const ContactFlags &                flags,
                                    const WbcTaskSettings &             settings );

    /**
     * Build the weighted QP from the weighted tasks and the hard constraints.
     *
     * pseudo-code:
     *     stacked = buildStackedTask( weightedTasks )
     *     H       = computeQpHessian( stacked )
     *     g       = computeQpGradient( stacked )
     *     rows    = buildQpConstraintRows( constraints.equalities, [ constraints.friction ] )
     *     return WeightedQp{ H, g, rows, constraints.bounds }
     *
     * @param weightedTasks  Tasks already scaled by sqrt( w_r ).
     * @param constraints    Hard constraints of the tick.
     * @return               H, g, constraint rows and variable bounds.
     */
    WeightedQp buildWeightedQp( const std::vector<Task> &    weightedTasks,
                                const WbcConstraintsResult & constraints );

    // 1. Cost

    /**
     * Build the stacked task from the weighted tasks.
     *
     * pseudo-code:
     *     A_w = vertical concatenation of every A_r
     *     b_w = vertical concatenation of every b_r
     *
     *     return Task{ A_w, b_w }
     *
     * @param weightedTasks  Tasks already scaled by sqrt( w_r ) (base acceleration, swing foot, contact force).
     * @return               A_w, shape ( n_t, 42 ), and b_w.
     */
    Task buildStackedTask( const std::vector<Task> & weightedTasks );

    /**
     * Compute the QP Hessian.
     *
     * pseudo-code:
     *     H = A_w^T * A_w
     *
     * @param stackedTask  A_w, b_w.
     * @return             H, shape (42, 42), symmetric positive semidefinite.
     */
    Eigen::MatrixXd computeQpHessian( const Task & stackedTask );

    /**
     * Compute the QP gradient.
     *
     * pseudo-code:
     *     g = -A_w^T * b_w
     *
     * @param stackedTask  A_w, b_w.
     * @return             g, shape (42,).
     */
    Eigen::VectorXd computeQpGradient( const Task & stackedTask );


    // 2. Constraints

    /**
     * Build the constraint rows and their bounds in qpOASES form.
     *
     * pseudo-code:
     *     [ A_eq, b_eq ]     = buildStackedTask( equalityConstraints )
     *     [ A_ineq, b_ineq ] = vertical concatenation of inequalityConstraints
     *
     *     A   = [ A_eq ; A_ineq ]
     *     lbA = [ b_eq ; -qpOASES::INFTY * ones( rows of A_ineq ) ]
     *     ubA = [ b_eq ; b_ineq ]
     *
     *     return ConstraintRows{ A, lbA, ubA }
     *
     * @param equalityConstraints    Floating-base dynamics, stance no-acceleration, swing zero force.
     * @param inequalityConstraints  One-sided rows A z <= b (the friction pyramid).
     * @return                       A, shape ( 30 + 5 N_st, 42 ), and its bounds.
     */
    ConstraintRows buildQpConstraintRows( const std::vector<Task> &           equalityConstraints,
                                        const std::vector<InequalityTask> & inequalityConstraints );

    /**
     * Convert a matrix to row-major storage, as qpOASES reads H and A.
     *
     * pseudo-code:
     *     return Eigen::Matrix<double, Dynamic, Dynamic, RowMajor>( matrix )        (pass .data() to qpOASES)
     *
     * @param matrix  Column-major Eigen matrix.
     * @return        The same matrix, row-major.
     */
    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor> convertMatrixToRowMajor( const Eigen::MatrixXd & matrix );


    // 3. Solve

    /**
     * Solve the weighted QP with qpOASES, cold-started (the row count changes with the contact mode).
     *
     * pseudo-code:
     *     qpOASES::QProblem qp( 42, A.rows() )
     *
     *     qpOASES::Options options
     *     options.setToMPC()
     *     options.enableEqualities     = qpOASES::BT_TRUE
     *     options.enableRegularisation = isRegularised            (qp_regularisation: qpoases; qpOASES picks epsilon)
     *     options.printLevel           = qpOASES::PL_LOW
     *     qp.setOptions( options )
     *
     *     H_rm = convertMatrixToRowMajor( H ), A_rm = convertMatrixToRowMajor( A )
     *     qpOASES::int_t nWSR = maxWorkingSetRecalculations
     *
     *     status = qp.init( H_rm.data(), g.data(), A_rm.data(),
     *                       bounds.lower.data(), bounds.upper.data(),
     *                       lbA.data(), ubA.data(), nWSR )
     *
     *     z_star = NaN( 42 )
     *
     *     primalStatus = qp.getPrimalSolution( z_star.data() )
     *
     *     return QpSolution{ status, z_star, primalStatus }        (nonfinite or inconsistent input is rejected first)
     *
     * @param H                            Hessian, shape (42, 42).
     * @param g                            Gradient, shape (42,).
     * @param bounds                       Bounds on z: torque limits on z[30:42], +-qpOASES::INFTY elsewhere.
     * @param constraints                  Constraint rows and their bounds.
     * @param maxWorkingSetRecalculations  nWSR, the active-set iteration limit; positive (20 in core_param.yaml).
     * @param isRegularised                qpOASES enableRegularisation (qp_regularisation: qpoases); false keeps it off.
     * @return                             Status and z*.
     * @throws std::invalid_argument  if the data are mis-sized, nonfinite, H is asymmetric or a bound pair is inverted.
     */
    QpSolution solveWeightedQp( const Eigen::MatrixXd & H,
                                const Eigen::VectorXd & g,
                                const VariableBounds &  bounds,
                                const ConstraintRows &  constraints,
                                int                     maxWorkingSetRecalculations,
                                bool                    isRegularised = false );

    /**
     * Get the feedforward joint torques from the QP solution.
     *
     * pseudo-code:
     *     tau_ff = z_star.segment( 30, 12 )
     *
     * @param solution  z*, a valid QP solution.
     * @return          Feedforward joint torques tau_ff, N m, order FL, FR, RL, RR (hip, thigh, calf).
     */
    Eigen::Matrix<double, 12, 1> getFeedforwardTorque( const Eigen::VectorXd & solution );


}  // namespace terrain_aware_legged_wbc
