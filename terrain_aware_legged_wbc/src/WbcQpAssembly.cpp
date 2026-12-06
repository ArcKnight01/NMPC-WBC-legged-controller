#include "terrain_aware_legged_wbc/WbcQpAssembly.hpp"
#include <cmath>
#include <qpOASES.hpp>


namespace terrain_aware_legged_wbc{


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


    Eigen::Matrix<double, 12, 1> getFeedforwardTorque( const Eigen::VectorXd & solution )
    {


        // pseudo-code:
        //     tau_ff = z_star.segment( 30, 12 )


        return solution.segment( 30, 12 );
    }

}  // namespace terrain_aware_legged_wbc
