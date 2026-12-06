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

#include "terrain_aware_legged_wbc/WbcConstraints.hpp"


namespace terrain_aware_legged_wbc{


    /** Constraint rows lowerA <= A z <= upperA; an equality has equal bounds. */
    struct ConstraintRows{
        Eigen::MatrixXd A;         // shape ( n_c, 42 )
        Eigen::VectorXd lowerA;    // shape ( n_c, )
        Eigen::VectorXd upperA;    // shape ( n_c, )
    };

    /** The qpOASES result. */
    struct QpSolution{
        int                          status;      // qpOASES::getSimpleStatus: 0 solved, nonzero failed
        Eigen::Matrix<double, 42, 1> solution;    // z* = ( qddot, f, tau )
    };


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
    // REVIEW: declaration only; see pseudocode/ImplementationReview.md.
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
     * @param inequalityConstraints  Friction pyramid.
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
     *     options.enableEqualities = qpOASES::BT_TRUE
     *     options.printLevel       = qpOASES::PL_LOW
     *     qp.setOptions( options )
     *
     *     H_rm = convertMatrixToRowMajor( H ), A_rm = convertMatrixToRowMajor( A )
     *     qpOASES::int_t nWSR = maxWorkingSetRecalculations
     *
     *     status = qp.init( H_rm.data(), g.data(), A_rm.data(),
     *                       bounds.lower.data(), bounds.upper.data(),
     *                       lbA.data(), ubA.data(), nWSR )
     *
     *     z_star = zeros( 42 )
     *     qp.getPrimalSolution( z_star.data() )
     *
     *     return QpSolution{ qpOASES::getSimpleStatus( status ), z_star }        (0 = solved)
     *
     * @param H                            Hessian, shape (42, 42).
     * @param g                            Gradient, shape (42,).
     * @param bounds                       Bounds on z (torque limits).
     * @param constraints                  Constraint rows and their bounds.
     * @param maxWorkingSetRecalculations  nWSR, the active-set iteration limit (20).
     * @return                             Status and z*.
     */
    // REVIEW: declaration only; see pseudocode/ImplementationReview.md.
    QpSolution solveWeightedQp( const Eigen::MatrixXd & H,
                                const Eigen::VectorXd & g,
                                const VariableBounds &  bounds,
                                const ConstraintRows &  constraints,
                                int                     maxWorkingSetRecalculations );

    /**
     * Check that the QP solution may be sent to the joints.
     *
     * pseudo-code:
     *     if solution.status != 0:            return false        (infeasible, or nWSR reached)
     *     if not z_star.allFinite():          return false
     *
     *     r  = A * z_star
     *     eq = rows with lbA == ubA
     *     if max |r[ eq ] - ubA[ eq ]| > eps_eq:                return false
     *     if max( r[ not eq ] - ubA[ not eq ] ) > eps_ineq:     return false
     *
     *     return true
     *
     * @param solution             Status and z*.
     * @param constraints          Constraint rows and their bounds.
     * @param equalityTolerance    eps_eq, largest equality residual accepted.
     * @param inequalityTolerance  eps_ineq, largest inequality violation accepted.
     * @return                     True when z* is valid; false lets the node hold the last valid torques.
     */
    // REVIEW: declaration only; see pseudocode/ImplementationReview.md.
    bool isQpSolutionValid( const QpSolution &     solution,
                            const ConstraintRows & constraints,
                            double                 equalityTolerance,
                            double                 inequalityTolerance );

    /**
     * Get the feedforward joint torques from the QP solution.
     *
     * pseudo-code:
     *     tau_ff = z_star.segment( 30, 12 )
     *
     * @param solution  z*, a valid QP solution.
     * @return          N*m, tau_ff, order FL, FR, RL, RR (hip, thigh, calf).
     */
    Eigen::Matrix<double, 12, 1> getFeedforwardTorque( const Eigen::VectorXd & solution );


}  // namespace terrain_aware_legged_wbc
