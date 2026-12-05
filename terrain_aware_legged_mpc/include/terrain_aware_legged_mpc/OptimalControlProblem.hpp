/**
 * @file OptimalControlProblem.hpp
 * @brief Declarations of the assembly of the OCS2 optimal control problem from the prediction
 *        model, the cost and the constraints. These functions only wire OCS2 objects, so their
 *        pseudocode is the OCS2 calls themselves.
 */

#pragma once

#include <array>
#include <cstddef>
#include <memory>
#include <string>

#include <Eigen/Dense>

#include <ocs2_centroidal_model/CentroidalModelInfo.h>
#include <ocs2_legged_robot/common/ModelSettings.h>
#include <ocs2_legged_robot/reference_manager/SwitchedModelReferenceManager.h>
#include <ocs2_oc/oc_problem/OptimalControlProblem.h>
#include <ocs2_pinocchio_interface/PinocchioInterface.h>
#include <ocs2_robotic_tools/end_effector/EndEffectorKinematics.h>

#include "terrain_aware_legged_mpc/ConstraintsManager.hpp"
#include "terrain_aware_legged_mpc/CostManager.hpp"


namespace terrain_aware_legged_mpc{


    /** Fixed parameters of the optimal control problem. */
    struct OptimalControlProblemParameters{
        Eigen::MatrixXd      stateWeight;            // Q, shape (24, 24)
        Eigen::MatrixXd      inputWeight;            // R, shape (24, 24), joint block mapped from foot velocities
        ConstraintParameters constraints;            // friction coefficient and cone regularization
        PenaltyParameters    frictionConePenalty;    // relaxed-barrier weight and threshold
    };


    // 1. Prediction model

    /**
     * Set the prediction model of the problem: centroidal dynamics with automatic differentiation.
     *
     * pseudo-code:
     *     problem.dynamicsPtr.reset( new ocs2::legged_robot::LeggedRobotDynamicsAD( pinocchioInterface,
     *                                                                               centroidalModelInfo,
     *                                                                               "dynamics",
     *                                                                               modelSettings ) );
     *
     * @param problem              The OCS2 optimal control problem being assembled.
     * @param pinocchioInterface   The robot model.
     * @param centroidalModelInfo  State and input sizes, mass, contact frames.
     * @param modelSettings        CppAD folder and recompile flag.
     */
    void setPredictionModel( ocs2::OptimalControlProblem &             problem,
                             const ocs2::PinocchioInterface &          pinocchioInterface,
                             const ocs2::CentroidalModelInfo &         centroidalModelInfo,
                             const ocs2::legged_robot::ModelSettings & modelSettings );


    // 2. Cost

    /**
     * Set the quadratic tracking cost of the problem.
     *
     * pseudo-code:
     *     problem.costPtr->add( "baseTrackingCost",
     *                           std::make_unique<ocs2::legged_robot::LeggedRobotStateInputQuadraticCost>( Q, R,
     *                                                                                                     centroidalModelInfo,
     *                                                                                                     referenceManager ) );
     *
     * @param problem              The OCS2 optimal control problem being assembled.
     * @param stateWeight          Q, shape (24, 24).
     * @param inputWeight          R, shape (24, 24).
     * @param centroidalModelInfo  State and input sizes, mass, contact frames.
     * @param referenceManager     Supplies x_ref( t ) and the planned contact flags for u_nom( t ).
     */
    void setTrackingCost( ocs2::OptimalControlProblem &                              problem,
                          const Eigen::MatrixXd &                                    stateWeight,
                          const Eigen::MatrixXd &                                    inputWeight,
                          const ocs2::CentroidalModelInfo &                          centroidalModelInfo,
                          const ocs2::legged_robot::SwitchedModelReferenceManager &  referenceManager );


    // 3. Constraints

    /**
     * Build the CppAD kinematics of one foot, used by the velocity constraints.
     *
     * pseudo-code:
     *     infoCppAd             = centroidalModelInfo.toCppAd()
     *     pinocchioMappingCppAd = ocs2::CentroidalModelPinocchioMappingCppAd( infoCppAd )
     *     velocityUpdate        = [ & ]( state, pinocchioInterfaceAd )
     *                             {
     *                                 q = ocs2::centroidal_model::getGeneralizedCoordinates( state, infoCppAd )
     *                                 ocs2::updateCentroidalDynamics( pinocchioInterfaceAd, infoCppAd, q )
     *                             }
     *
     *     return std::make_unique<ocs2::PinocchioEndEffectorKinematicsCppAd>( pinocchioInterface, pinocchioMappingCppAd,
     *                                                                        { footName }, stateDim, inputDim,
     *                                                                        velocityUpdate, footName,
     *                                                                        modelFolderCppAd, recompileLibrariesCppAd,
     *                                                                        verboseCppAd )
     *
     * @param pinocchioInterface   The robot model.
     * @param centroidalModelInfo  State and input sizes, mass, contact frames.
     * @param modelSettings        CppAD folder and recompile flag.
     * @param footName             Foot frame name (FL_foot, FR_foot, RL_foot, RR_foot).
     * @return                     Position and velocity of the foot as functions of ( x, u ), with derivatives.
     */
    std::unique_ptr<ocs2::EndEffectorKinematics<ocs2::scalar_t>> buildFootKinematics( const ocs2::PinocchioInterface &          pinocchioInterface,
                                                                                      const ocs2::CentroidalModelInfo &         centroidalModelInfo,
                                                                                      const ocs2::legged_robot::ModelSettings & modelSettings,
                                                                                      const std::string &                       footName );

    /**
     * Set the soft friction cone of one foot (active in stance).
     *
     * pseudo-code:
     *     frictionCone = std::make_unique<ocs2::legged_robot::FrictionConeConstraint>(
     *                        referenceManager,
     *                        ocs2::legged_robot::FrictionConeConstraint::Config( mu, epsilon^2 ),
     *                        contactIndex, centroidalModelInfo )
     *
     *     penalty      = std::make_unique<ocs2::RelaxedBarrierPenalty>( ocs2::RelaxedBarrierPenalty::Config( w, delta ) )
     *
     *     problem.softConstraintPtr->add( footName + "_frictionCone",
     *                                     std::make_unique<ocs2::StateInputSoftConstraint>( std::move( frictionCone ),
     *                                                                                       std::move( penalty ) ) )
     *
     *     terrain-aware target: our own cone in the contact frame R_WC from the planned normal,
     *     because FrictionConeConstraint::setSurfaceNormalInWorld throws "not implemented"
     *
     * @param problem              The OCS2 optimal control problem being assembled.
     * @param referenceManager     Supplies the planned contact flag of the foot.
     * @param centroidalModelInfo  State and input sizes, mass, contact frames.
     * @param parameters           mu, epsilon^2, w, delta.
     * @param contactIndex         Foot index, order FL, FR, RL, RR.
     * @param footName             Foot frame name.
     */
    void setFrictionConeConstraint( ocs2::OptimalControlProblem &                              problem,
                                    const ocs2::legged_robot::SwitchedModelReferenceManager &  referenceManager,
                                    const ocs2::CentroidalModelInfo &                          centroidalModelInfo,
                                    const OptimalControlProblemParameters &                    parameters,
                                    std::size_t                                                contactIndex,
                                    const std::string &                                        footName );

    /**
     * Set the contact equality constraints of one foot (zero force, zero velocity, normal velocity).
     *
     * pseudo-code:
     *     problem.equalityConstraintPtr->add( footName + "_zeroForce",
     *         std::make_unique<ocs2::legged_robot::ZeroForceConstraint>( referenceManager, contactIndex,
     *                                                                    centroidalModelInfo ) )
     *
     *     problem.equalityConstraintPtr->add( footName + "_zeroVelocity",
     *         std::make_unique<ocs2::legged_robot::ZeroVelocityConstraintCppAd>( referenceManager, footKinematics,
     *                                                                            contactIndex ) )
     *
     *     problem.equalityConstraintPtr->add( footName + "_normalVelocity",
     *         std::make_unique<ocs2::legged_robot::NormalVelocityConstraintCppAd>( referenceManager, footKinematics,
     *                                                                              contactIndex ) )
     *
     * @param problem              The OCS2 optimal control problem being assembled.
     * @param referenceManager     Supplies the planned contact flag and the swing references of the foot.
     * @param centroidalModelInfo  State and input sizes, mass, contact frames.
     * @param footKinematics       CppAD kinematics of the foot.
     * @param contactIndex         Foot index, order FL, FR, RL, RR.
     * @param footName             Foot frame name.
     */
    void setContactConstraints( ocs2::OptimalControlProblem &                              problem,
                                const ocs2::legged_robot::SwitchedModelReferenceManager &  referenceManager,
                                const ocs2::CentroidalModelInfo &                          centroidalModelInfo,
                                const ocs2::EndEffectorKinematics<ocs2::scalar_t> &        footKinematics,
                                std::size_t                                                contactIndex,
                                const std::string &                                        footName );


    // 4. Shared computation

    /**
     * Set the pre-computation that shares kinematics and swing references between the terms.
     *
     * pseudo-code:
     *     problem.preComputationPtr.reset( new ocs2::legged_robot::LeggedRobotPreComputation(
     *                                          pinocchioInterface, centroidalModelInfo,
     *                                          *referenceManager.getSwingTrajectoryPlanner(), modelSettings ) );
     *
     * @param problem              The OCS2 optimal control problem being assembled.
     * @param pinocchioInterface   The robot model.
     * @param centroidalModelInfo  State and input sizes, mass, contact frames.
     * @param referenceManager     Owns the swing trajectory planner.
     * @param modelSettings        Model settings.
     */
    void setPreComputation( ocs2::OptimalControlProblem &                              problem,
                            const ocs2::PinocchioInterface &                           pinocchioInterface,
                            const ocs2::CentroidalModelInfo &                          centroidalModelInfo,
                            const ocs2::legged_robot::SwitchedModelReferenceManager &  referenceManager,
                            const ocs2::legged_robot::ModelSettings &                  modelSettings );


    // 5. Assembly

    /**
     * Build the optimal control problem from the prediction model, the cost and the constraints.
     *
     * pseudo-code:
     *     ocs2::OptimalControlProblem problem
     *
     *     setPredictionModel( problem, pinocchioInterface, centroidalModelInfo, modelSettings )
     *     setTrackingCost( problem, Q, R, centroidalModelInfo, referenceManager )
     *
     *     for i = 0, ..., 3 ( FL, FR, RL, RR ):
     *         footKinematics = buildFootKinematics( pinocchioInterface, centroidalModelInfo, modelSettings, foot_i )
     *         setFrictionConeConstraint( problem, referenceManager, centroidalModelInfo, parameters, i, foot_i )
     *         setContactConstraints( problem, referenceManager, centroidalModelInfo, *footKinematics, i, foot_i )
     *
     *     setPreComputation( problem, pinocchioInterface, centroidalModelInfo, referenceManager, modelSettings )
     *
     *     no final cost; the solver points problem.targetTrajectoriesPtr at the reference manager's targets
     *
     * @param pinocchioInterface   The robot model.
     * @param centroidalModelInfo  State and input sizes, mass, contact frames.
     * @param referenceManager     Mode schedule, target trajectories and swing references.
     * @param modelSettings        Model settings, including the foot names.
     * @param parameters           Weights, friction and penalty parameters.
     * @return                     The assembled ocs2::OptimalControlProblem, ready for ocs2::SqpMpc.
     */
    ocs2::OptimalControlProblem buildOptimalControlProblem( const ocs2::PinocchioInterface &                           pinocchioInterface,
                                                            const ocs2::CentroidalModelInfo &                          centroidalModelInfo,
                                                            const ocs2::legged_robot::SwitchedModelReferenceManager &  referenceManager,
                                                            const ocs2::legged_robot::ModelSettings &                  modelSettings,
                                                            const OptimalControlProblemParameters &                    parameters );


}  // namespace terrain_aware_legged_mpc
