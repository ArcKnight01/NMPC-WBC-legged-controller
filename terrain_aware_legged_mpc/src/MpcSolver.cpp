/**
The MPC solver (OCS2 multiple-shooting SQP with HPIPM) run by the MPC node: set-up, one receding-horizon solve per
timer tick, and the policy to publish. These functions only wire OCS2 objects, so their pseudocode is the OCS2
calls themselves.
*/

#include "terrain_aware_legged_mpc/MpcSolver.hpp"

#include <ocs2_legged_robot/initialization/LeggedRobotInitializer.h>


namespace terrain_aware_legged_mpc
{

    // 1. Solver setup

    std::unique_ptr<ocs2::Initializer> buildInitializer( const ocs2::CentroidalModelInfo &                          centroidalModelInfo,
                                                         const ocs2::legged_robot::SwitchedModelReferenceManager &  referenceManager )
    {


        // pseudo-code:
        // return std::make_unique<ocs2::legged_robot::LeggedRobotInitializer>( centroidalModelInfo,
        //                                                                      referenceManager,
        //                                                                      true )        (extend normalized momentum)


        return std::make_unique<ocs2::legged_robot::LeggedRobotInitializer>( centroidalModelInfo, referenceManager, true );
    }


    std::unique_ptr<ocs2::SqpMpc> buildSqpMpc( const ocs2::mpc::Settings &                                         mpcSettings,
                                               const ocs2::sqp::Settings &                                         sqpSettings,
                                               const ocs2::OptimalControlProblem &                                 problem,
                                               const ocs2::Initializer &                                           initializer,
                                               std::shared_ptr<ocs2::legged_robot::SwitchedModelReferenceManager>  referenceManager )
    {


        // pseudo-code:
        // mpc = std::make_unique<ocs2::SqpMpc>( mpcSettings, sqpSettings, problem, initializer )
        // mpc->getSolverPtr()->setReferenceManager( referenceManager )
        //
        // return mpc


        std::unique_ptr<ocs2::SqpMpc> mpc = std::make_unique<ocs2::SqpMpc>( mpcSettings, sqpSettings, problem, initializer );
        mpc->getSolverPtr()->setReferenceManager( referenceManager );


        return mpc;
    }


    // 2. Solve on the MPC node timer (receding horizon)

    void initializeMpc( ocs2::SqpMpc & mpc, const ocs2::TargetTrajectories & targetTrajectories )
    {


        // pseudo-code:
        // mpc.reset()
        // mpc.getSolverPtr()->getReferenceManager().setTargetTrajectories( targetTrajectories )


        mpc.reset();
        mpc.getSolverPtr()->getReferenceManager().setTargetTrajectories( targetTrajectories );
    }


    bool updateMpc( ocs2::SqpMpc & mpc, const ocs2::SystemObservation & observation )
    {


        // Reference: contract:mpc-solve-request
        // Companion: ../pseudocode/MpcSolver.md#updatempc-pseudocode
        // pseudo-code:
        // return mpc.run( observation.time, observation.state )
        //     - swaps in the buffered references (modifyReferences) and the mode schedule
        //     - warm-starts from the previous solution, runs one SQP iteration (HPIPM)
        //     - false when no new solution was produced


        return mpc.run( observation.time, observation.state );
    }


    MpcPolicy getMpcPolicy( ocs2::SqpMpc & mpc, const ocs2::SystemObservation & observation )
    {


        // Reference: contract:mpc-primal-export
        // Companion: ../pseudocode/MpcSolver.md#getmpcpolicy-pseudocode
        // pseudo-code:
        // mpc.getSolverPtr()->getPrimalSolution( mpc.getSolverPtr()->getFinalTime(), &policy.primalSolution )
        //
        // policy.commandData.mpcInitObservation_    = observation
        // policy.commandData.mpcTargetTrajectories_ = mpc.getSolverPtr()->getReferenceManager().getTargetTrajectories()
        // policy.performanceIndices                 = mpc.getSolverPtr()->getPerformanceIndeces()


        MpcPolicy policy;
        mpc.getSolverPtr()->getPrimalSolution( mpc.getSolverPtr()->getFinalTime(), &policy.primalSolution );

        policy.commandData.mpcInitObservation_    = observation;
        policy.commandData.mpcTargetTrajectories_ = mpc.getSolverPtr()->getReferenceManager().getTargetTrajectories();
        policy.performanceIndices                 = mpc.getSolverPtr()->getPerformanceIndeces();


        return policy;
    }

}  // namespace terrain_aware_legged_mpc
