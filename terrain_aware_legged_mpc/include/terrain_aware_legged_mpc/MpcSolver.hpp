/**
 * @file MpcSolver.hpp
 * @brief Declarations of the MPC solver (OCS2 multiple-shooting SQP with HPIPM) run by the MPC node:
 *        set-up, one receding-horizon solve per timer tick, and the policy to publish. The WBC node
 *        evaluates the published policy. These functions only wire OCS2 objects, so their pseudocode is
 *        the OCS2 calls themselves.
 */

#pragma once

#include <cstddef>
#include <memory>

#include <Eigen/Dense>

#include <ocs2_centroidal_model/CentroidalModelInfo.h>
#include <ocs2_core/initialization/Initializer.h>
#include <ocs2_oc/oc_data/PerformanceIndex.h>
#include <ocs2_core/reference/TargetTrajectories.h>
#include <ocs2_legged_robot/reference_manager/SwitchedModelReferenceManager.h>
#include <ocs2_mpc/CommandData.h>
#include <ocs2_mpc/MPC_Settings.h>
#include <ocs2_mpc/SystemObservation.h>
#include <ocs2_oc/oc_data/PrimalSolution.h>
#include <ocs2_oc/oc_problem/OptimalControlProblem.h>
#include <ocs2_sqp/SqpMpc.h>
#include <ocs2_sqp/SqpSettings.h>


namespace terrain_aware_legged_mpc{


    /** One solved policy and what it was solved from, ready to publish. */
    struct MpcPolicy{

        /// Solution: time, state and input trajectories, mode schedule and controller.
        ocs2::PrimalSolution   primalSolution;

        /// The observation and target trajectories of the solve.
        ocs2::CommandData      commandData;

        /// Performance indices: cost, dynamics and constraint violation of the solution.
        ocs2::PerformanceIndex performanceIndices;
    };


    // 1. Solver setup

    /**
     * Build the initializer that extends the previous solution past the old horizon.
     *
     * pseudo-code:
     *     return std::make_unique<ocs2::legged_robot::LeggedRobotInitializer>( centroidalModelInfo,
     *                                                                          referenceManager,
     *                                                                          true )        (extend normalized momentum)
     *
     * @param centroidalModelInfo  State and input sizes, mass, contact frames.
     * @param referenceManager     Supplies the planned contact flags for the weight-compensating input.
     * @return                     The initializer.
     */
    std::unique_ptr<ocs2::Initializer> buildInitializer( const ocs2::CentroidalModelInfo &                          centroidalModelInfo,
                                                         const ocs2::legged_robot::SwitchedModelReferenceManager &  referenceManager );

    /**
     * Build the multiple-shooting SQP MPC and attach the reference manager.
     *
     * pseudo-code:
     *     mpcSettings = ocs2::mpc::loadSettings( taskFile, "mpc" )        (time horizon 1 s, MPC 100 Hz)
     *     sqpSettings = ocs2::sqp::loadSettings( taskFile, "sqp" )        (dt 0.015 s, RK2, 1 SQP iteration, 3 threads)
     *
     *     mpc = std::make_unique<ocs2::SqpMpc>( mpcSettings, sqpSettings, problem, initializer )
     *     mpc->getSolverPtr()->setReferenceManager( referenceManager )
     *
     *     return mpc
     *
     * @param mpcSettings       MPC settings (horizon, rates).
     * @param sqpSettings       SQP settings (time step, integrator, iterations, threads).
     * @param problem           The assembled optimal control problem; copied once per thread.
     * @param initializer       The initializer.
     * @param referenceManager  Mode schedule, target trajectories and swing references, shared with the node.
     * @return                  The SQP MPC.
     */
    std::unique_ptr<ocs2::SqpMpc> buildSqpMpc( const ocs2::mpc::Settings &                                         mpcSettings,
                                               const ocs2::sqp::Settings &                                         sqpSettings,
                                               const ocs2::OptimalControlProblem &                                 problem,
                                               const ocs2::Initializer &                                           initializer,
                                               std::shared_ptr<ocs2::legged_robot::SwitchedModelReferenceManager>  referenceManager );

    // 2. Solve on the MPC node timer (receding horizon)

    /**
     * Initialize the MPC: clear the previous solution and set the first target.
     *
     * pseudo-code:
     *     mpc.reset()
     *     mpc.getSolverPtr()->getReferenceManager().setTargetTrajectories( targetTrajectories )
     *
     * @param mpc                 The SQP MPC.
     * @param targetTrajectories  The first target (one knot at the current state is enough).
     */
    void initializeMpc( ocs2::SqpMpc & mpc, const ocs2::TargetTrajectories & targetTrajectories );

    /**
     * Update the MPC: one receding-horizon solve from the latest observation.
     *
     * pseudo-code:
     *     return mpc.run( observation.time, observation.state )
     *         - swaps in the buffered references (modifyReferences) and the mode schedule
     *         - warm-starts from the previous solution, runs one SQP iteration (HPIPM)
     *         - false when no new solution was produced
     *
     * @param mpc          The SQP MPC.
     * @param observation  The latest observation.
     * @return             True when a new policy was solved.
     */
    bool updateMpc( ocs2::SqpMpc & mpc, const ocs2::SystemObservation & observation );

    /**
     * Get the solved policy and the data it was solved from, to publish to the WBC.
     *
     * pseudo-code:
     *     mpc.getSolverPtr()->getPrimalSolution( mpc.getSolverPtr()->getFinalTime(), &policy.primalSolution )
     *
     *     policy.commandData.mpcInitObservation_    = observation
     *     policy.commandData.mpcTargetTrajectories_ = mpc.getSolverPtr()->getReferenceManager().getTargetTrajectories()
     *     policy.performanceIndices                 = mpc.getSolverPtr()->getPerformanceIndeces()
     *
     * @param mpc          The SQP MPC, after a successful update.
     * @param observation  The observation the solve started from.
     * @return             The policy, its command data and its performance indices.
     */
    MpcPolicy getMpcPolicy( ocs2::SqpMpc & mpc, const ocs2::SystemObservation & observation );


    // Node or thread
    //
    // The MPC runs as its own node: MpcNode solves on its 100 Hz timer and publishes the policy on
    // mpc_policy, and the WBC node evaluates the policy at its own tick.
    //   - node:   isolation (a stalled solve does not stop the WBC), the policy can be echoed, recorded and
    //             replayed, and the MPC and WBC packages stay independent; but the policy is serialized
    //             (tens of kB per message, sub-ms to a few ms of latency and jitter), both nodes must share
    //             one clock (use_sim_time), and the WBC must reject stale policies (reset_epoch, policy_sequence).
    //   - thread: the policy is swapped by pointer in shared memory (microseconds) on one clock, as legubiao
    //             and legged_control do; but the MPC and the WBC must run in one process.
    //   - middle: MpcNode and WbcNode are composable, so loading both into one container with intra-process
    //             communication passes the policy without serialization while keeping the topics.
    //
    // The thread option below is kept commented out. Its controller half (updateActivePolicy,
    // computePolicySample) runs on the WBC tick, and the WBC is in another package
    // (terrain_aware_legged_wbc), so choosing it means moving that half there, or running the MPC inside the
    // WBC process with a shared ocs2::MPC_MRT_Interface (#include <ocs2_mpc/MPC_MRT_Interface.h>).

    // /** The optimized policy evaluated at one time, handed to the WBC. */
    // struct PolicySample{
    //     Eigen::VectorXd optimizedState;    // x*( t ), shape (24,)
    //     Eigen::VectorXd optimizedInput;    // u*( t ), shape (24,): four contact forces, then joint velocities
    //     std::size_t     plannedMode;       // mode*( t ), from the planned mode schedule
    // };

    // /**
    //  * Build the MPC-MRT interface that runs the MPC on a thread and buffers its policy for the controller.
    //  *
    //  * pseudo-code:
    //  *     return std::make_unique<ocs2::MPC_MRT_Interface>( mpc )
    //  *
    //  * @param mpc  The SQP MPC; must outlive the interface.
    //  * @return     The MPC-MRT interface.
    //  */
    // std::unique_ptr<ocs2::MPC_MRT_Interface> buildMpcMrtInterface( ocs2::SqpMpc & mpc );

    // /**
    //  * Initialize the threaded MPC: solve until the first policy exists.
    //  *
    //  * pseudo-code:
    //  *     mpcMrtInterface.setCurrentObservation( observation )
    //  *     mpcMrtInterface.getReferenceManager().setTargetTrajectories( targetTrajectories )
    //  *
    //  *     while not mpcMrtInterface.initialPolicyReceived():
    //  *         mpcMrtInterface.advanceMpc()
    //  *
    //  * @param mpcMrtInterface     The MPC-MRT interface.
    //  * @param observation         The first observation.
    //  * @param targetTrajectories  The first target.
    //  */
    // void initializeThreadedMpc( ocs2::MPC_MRT_Interface &        mpcMrtInterface,
    //                             const ocs2::SystemObservation &  observation,
    //                             const ocs2::TargetTrajectories & targetTrajectories );

    // /**
    //  * Update the threaded MPC: one receding-horizon solve on the MPC thread.
    //  *
    //  * pseudo-code:
    //  *     mpcMrtInterface.setCurrentObservation( observation )
    //  *     mpcMrtInterface.advanceMpc()        (solve, then copyToBuffer: the new policy waits for the controller)
    //  *
    //  * @param mpcMrtInterface  The MPC-MRT interface.
    //  * @param observation      The latest observation.
    //  */
    // void updateThreadedMpc( ocs2::MPC_MRT_Interface & mpcMrtInterface, const ocs2::SystemObservation & observation );

    // /**
    //  * Update the active policy from the buffer, if a new one is waiting (controller tick, WBC side).
    //  *
    //  * pseudo-code:
    //  *     return mpcMrtInterface.updatePolicy()        (swaps active and buffered policy; false keeps the old one)
    //  *
    //  * @param mpcMrtInterface  The MPC-MRT interface.
    //  * @return                 True when a new policy was swapped in.
    //  */
    // bool updateActivePolicy( ocs2::MPC_MRT_Interface & mpcMrtInterface );

    // /**
    //  * Compute the optimized state, input and planned mode at the current time (controller tick, WBC side).
    //  *
    //  * pseudo-code:
    //  *     mpcMrtInterface.evaluatePolicy( t, x, x_star, u_star, mode )
    //  *         alpha  = ( t - t_k ) / ( t_(k+1) - t_k )
    //  *         x_star = ( 1 - alpha ) * x_k + alpha * x_(k+1)
    //  *         u_star = ( 1 - alpha ) * u_k + alpha * u_(k+1)        (feedforward, no feedback gain)
    //  *         mode   = modeSchedule.modeAtTime( t )                 (piecewise constant, never interpolated)
    //  *
    //  * @param mpcMrtInterface  The MPC-MRT interface.
    //  * @param time             s, t, the current time.
    //  * @param state            x, the current estimated centroidal state, shape (24,).
    //  * @return                 x*( t ), u*( t ), mode*( t ).
    //  */
    // PolicySample computePolicySample( ocs2::MPC_MRT_Interface & mpcMrtInterface,
    //                                   double                    time,
    //                                   const Eigen::VectorXd &   state );


}  // namespace terrain_aware_legged_mpc
