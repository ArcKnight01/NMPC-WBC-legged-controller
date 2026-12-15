/**
 * @file OptimalControlProblem.hpp
 * @brief Declarations of the assembly of the OCS2 optimal control problem from the prediction
 *        model, the cost and the constraints. Each term is either OCS2's class or the building-block
 *        class of BuildingBlockTerms.hpp (ProblemImplementation chooses); the pseudocode shows both calls.
 */

#pragma once

#include <array>
#include <cstddef>
#include <memory>
#include <string>
#include <vector>

#include <Eigen/Dense>

#include <ocs2_centroidal_model/CentroidalModelInfo.h>
#include <ocs2_legged_robot/common/ModelSettings.h>
#include <ocs2_legged_robot/reference_manager/SwitchedModelReferenceManager.h>
#include <ocs2_oc/oc_problem/OptimalControlProblem.h>
#include <ocs2_pinocchio_interface/PinocchioInterface.h>
#include <ocs2_robotic_tools/end_effector/EndEffectorKinematics.h>

#include "terrain_aware_legged_mpc/ConstraintsManager.hpp"
#include "terrain_aware_legged_mpc/FootholdRegionConstraints.hpp"
#include "terrain_aware_legged_mpc/SwingCollisionConstraints.hpp"
#include "terrain_aware_legged_mpc/CostManager.hpp"


namespace terrain_aware_legged_mpc{


    /** Fixed parameters of the optimal control problem. */
    struct OptimalControlProblemParameters{

        /// State weight Q, shape (24, 24).
        Eigen::MatrixXd      stateWeight;

        /// Input weight R, shape (24, 24): force block as given, joint block J^T R_foot J with the foot Jacobian at the initial state.
        Eigen::MatrixXd      inputWeight;

        /// Friction coefficient and cone regularization.
        ConstraintParameters constraints;

        /// Relaxed-barrier weight and threshold of the friction cone.
        PenaltyParameters    frictionConePenalty;

        /// Gravity vector ( 0, 0, -9.81 ), m/s^2, W; used by the building-block terms.
        Eigen::Vector3d      gravity;

        /// Weight w of the XY touchdown-position cost, cost/m^2; 0 (touchdown_xy_tracking off): term not added.
        double               touchdownWeight = 0;

        /// Add the swing-foot terrain clearance soft constraint.
        bool                 isTerrainClearanceUsed = false;

        /// Required height d of the foot centre above the terrain plane, m; MpcNode passes the foot sphere radius.
        double               terrainClearance       = 0;

        /// Relaxed-barrier weight and threshold (m) of the terrain clearance.
        PenaltyParameters    terrainClearancePenalty = { 0, 0 };

        /// Add the pre-jump foot-placement constraint in the planner's convex region (foothold_mode convex_region).
        bool                 isRegionConstraintUsed = false;

        /// Footprint radius r_patch, m (eq:perceptive-region-constraint-value).
        double               regionFootprintRadius  = 0;

        /// Edge margin m_edge, m.
        double               regionEdgeMargin       = 0;

        /// Relaxed-barrier weight and threshold (m) of the region constraint.
        PenaltyParameters    regionPenalty          = { 0, 0 };

        /// Add the SDF collision constraint on the foot and knee spheres of each swing leg.
        bool                 isSwingCollisionUsed   = false;

        /// Knee sphere frames, order FL, FR, RL, RR (e.g. FL_calf).
        std::vector<std::string> kneeFrameNames;

        /// Foot sphere radius r_l, m.
        double               footSphereRadius       = 0;

        /// Knee sphere radius r_l, m.
        double               kneeSphereRadius       = 0;

        /// Collision clearance m_clr, m (eq:perceptive-link-sdf-clearance).
        double               collisionClearance     = 0;

        /// Relaxed-barrier weight and threshold (m) of the collision constraint.
        PenaltyParameters    collisionPenalty       = { 0, 0 };
    };


    /** Which implementation each term of the problem uses (REVIEW: chosen in MpcNode's constructor; OCS2 by default). */
    struct ProblemImplementation{

        /// Prediction model: LeggedRobotDynamicsAD or BuildingBlockCentroidalDynamics.
        Implementation predictionModel    = Implementation::Ocs2;

        /// Tracking cost: LeggedRobotStateInputQuadraticCost or BuildingBlockTrackingCost.
        Implementation trackingCost       = Implementation::Ocs2;

        /// Friction cone: FrictionConeConstraint (normal z) or BuildingBlockFrictionConeConstraint (terrain normal).
        Implementation frictionCone       = Implementation::Ocs2;

        /// Contact constraints: ZeroForce / ZeroVelocityCppAd / NormalVelocityCppAd or the BuildingBlock ones.
        Implementation contactConstraints = Implementation::Ocs2;
    };


    // 1. Prediction model

    /**
     * Set the prediction model of the problem: centroidal dynamics.
     *
     * pseudo-code:
     *     Ocs2:            problem.dynamicsPtr = std::make_unique<ocs2::legged_robot::LeggedRobotDynamicsAD>( pinocchioInterface,
     *                                                                                                        centroidalModelInfo,
     *                                                                                                        "dynamics", modelSettings )
     *     BuildingBlocks:  problem.dynamicsPtr = std::make_unique<BuildingBlockCentroidalDynamics>( pinocchioInterface, m, g )
     *                      (buildStateDerivative, finite-difference linearization)
     *
     * @param problem              The OCS2 optimal control problem being assembled.
     * @param pinocchioInterface   The robot model.
     * @param centroidalModelInfo  State and input sizes, mass, contact frames.
     * @param modelSettings        CppAD folder and recompile flag.
     * @param gravity              m/s^2, W (building-block path).
     * @param implementation       Ocs2 or BuildingBlocks.
     */
    void setPredictionModel( ocs2::OptimalControlProblem &             problem,
                             const ocs2::PinocchioInterface &          pinocchioInterface,
                             const ocs2::CentroidalModelInfo &         centroidalModelInfo,
                             const ocs2::legged_robot::ModelSettings & modelSettings,
                             const Eigen::Vector3d &                   gravity,
                             Implementation                            implementation );


    // 2. Cost

    /**
     * Set the quadratic tracking cost of the problem.
     *
     * pseudo-code:
     *     Ocs2:            cost = std::make_unique<ocs2::legged_robot::LeggedRobotStateInputQuadraticCost>( Q, R, centroidalModelInfo,
     *                                                                                                      referenceManager )
     *     BuildingBlocks:  cost = std::make_unique<BuildingBlockTrackingCost>( Q, R, m, g, referenceManager )
     *
     *     problem.costPtr->add( "baseTrackingCost", cost )
     *
     * @param problem              The OCS2 optimal control problem being assembled.
     * @param stateWeight          Q, shape (24, 24).
     * @param inputWeight          R, shape (24, 24).
     * @param centroidalModelInfo  State and input sizes, mass, contact frames.
     * @param referenceManager     Supplies x_ref( t ) and the planned contact flags for u_nom( t ).
     * @param gravity              m/s^2, W (building-block path).
     * @param implementation       Ocs2 or BuildingBlocks.
     */
    void setTrackingCost( ocs2::OptimalControlProblem &   problem,
                          const Eigen::MatrixXd &         stateWeight,
                          const Eigen::MatrixXd &         inputWeight,
                          const ocs2::CentroidalModelInfo & centroidalModelInfo,
                          const TerrainAwareReferenceManager & referenceManager,
                          const Eigen::Vector3d &         gravity,
                          Implementation                  implementation );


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
     * The CppAD counterpart of computeFootPositions (PredictionModel.hpp): foot position and velocity from the
     * candidate base pose and joint angles. Touchdown and swing terms consume its output rather than doing FK again.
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
     *     Ocs2:            frictionCone = std::make_unique<ocs2::legged_robot::FrictionConeConstraint>(
     *                                         referenceManager,
     *                                         ocs2::legged_robot::FrictionConeConstraint::Config( mu, epsilon^2 ),
     *                                         contactIndex, centroidalModelInfo )                       (normal fixed to z)
     *     BuildingBlocks:  frictionCone = std::make_unique<BuildingBlockFrictionConeConstraint>( referenceManager, ( mu, epsilon^2 ),
     *                                                                                            contactIndex )   (terrain normal)
     *
     *     penalty      = std::make_unique<ocs2::RelaxedBarrierPenalty>( ocs2::RelaxedBarrierPenalty::Config( w, delta ) )
     *
     *     problem.softConstraintPtr->add( footName + "_frictionCone",
     *                                     std::make_unique<ocs2::StateInputSoftConstraint>( std::move( frictionCone ),
     *                                                                                       std::move( penalty ) ) )
     *
     *     OCS2's FrictionConeConstraint::setSurfaceNormalInWorld throws "not implemented", so the terrain-normal cone
     *     is the building-block class
     *
     * @param problem              The OCS2 optimal control problem being assembled.
     * @param referenceManager     Supplies the planned contact flag of the foot.
     * @param centroidalModelInfo  State and input sizes, mass, contact frames.
     * @param parameters           mu, epsilon^2, w, delta.
     * @param contactIndex         Foot index, order FL, FR, RL, RR.
     * @param footName             Foot frame name.
     * @param implementation       Ocs2 or BuildingBlocks.
     */
    void setFrictionConeConstraint( ocs2::OptimalControlProblem &           problem,
                                    const TerrainAwareReferenceManager &    referenceManager,
                                    const ocs2::CentroidalModelInfo &       centroidalModelInfo,
                                    const OptimalControlProblemParameters & parameters,
                                    std::size_t                             contactIndex,
                                    const std::string &                     footName,
                                    Implementation                          implementation );

    /**
     * Set the contact equality constraints of one foot (zero force, zero velocity, normal velocity).
     *
     * pseudo-code:
     *     zero-velocity configuration g = Ax * p_foot + Av * v_foot + b:
     *         b = 0, Av = I, Ax( 2, 2 ) = k_p when positionErrorGain k_p != 0 (as OCS2's LeggedRobotInterface and legubiao)
     *
     *     Ocs2:
     *         problem.equalityConstraintPtr->add( footName + "_zeroForce",
     *             std::make_unique<ocs2::legged_robot::ZeroForceConstraint>( referenceManager, contactIndex, centroidalModelInfo ) )
     *         problem.equalityConstraintPtr->add( footName + "_zeroVelocity",
     *             std::make_unique<ocs2::legged_robot::ZeroVelocityConstraintCppAd>( referenceManager, footKinematics,
     *                                                                                contactIndex, configuration ) )
     *         problem.equalityConstraintPtr->add( footName + "_normalVelocity",
     *             std::make_unique<ocs2::legged_robot::NormalVelocityConstraintCppAd>( referenceManager, footKinematics, contactIndex ) )
     *
     *     BuildingBlocks: the same three names with
     *         BuildingBlockZeroForceConstraint( referenceManager, contactIndex )
     *         BuildingBlockZeroVelocityConstraint( referenceManager, pinocchioInterface, m, k_p, contactIndex )
     *         BuildingBlockNormalVelocityConstraint( referenceManager, pinocchioInterface, m, k_p, contactIndex )
     *
     *     OCS2's default Config is empty, which leaves the zero-velocity constraint without coefficients, so b and Av
     *     must be given. With k_p != 0 the stance term pulls the foot frame to z = 0 of W (flat ground, and 0.02 m
     *     below where the Go2 foot frame stands): REVIEW before raising k_p above the Go2 task.info value 0.
     *
     * @param problem              The OCS2 optimal control problem being assembled.
     * @param referenceManager     Supplies the planned contact flag and the swing references of the foot.
     * @param centroidalModelInfo  State and input sizes, mass, contact frames.
     * @param pinocchioInterface   The robot model (building-block path).
     * @param footKinematics       CppAD kinematics of the foot (OCS2 path).
     * @param positionErrorGain    k_p, model_settings.positionErrorGain of the task file.
     * @param contactIndex         Foot index, order FL, FR, RL, RR.
     * @param footName             Foot frame name.
     * @param implementation       Ocs2 or BuildingBlocks.
     */
    void setContactConstraints( ocs2::OptimalControlProblem &                       problem,
                                TerrainAwareReferenceManager &                      referenceManager,
                                const ocs2::CentroidalModelInfo &                   centroidalModelInfo,
                                const ocs2::PinocchioInterface &                    pinocchioInterface,
                                const ocs2::EndEffectorKinematics<ocs2::scalar_t> & footKinematics,
                                double                                              positionErrorGain,
                                std::size_t                                         contactIndex,
                                const std::string &                                 footName,
                                Implementation                                      implementation );


    // 4. Shared computation

    /**
     * Set the pre-computation that shares kinematics and swing references between the terms.
     *
     * pseudo-code:
     *     problem.preComputationPtr.reset( new ocs2::legged_robot::LeggedRobotPreComputation(
     *                                          pinocchioInterface, centroidalModelInfo,
     *                                          *referenceManager.getSwingTrajectoryPlanner(), modelSettings ) );
     *
     *     always set: the OCS2 contact constraints read their configurations from it; the building-block terms
     *     ignore it
     *
     * @param problem              The OCS2 optimal control problem being assembled.
     * @param pinocchioInterface   The robot model.
     * @param centroidalModelInfo  State and input sizes, mass, contact frames.
     * @param referenceManager     Owns the swing trajectory planner.
     * @param modelSettings        Model settings.
     */
    void setPreComputation( ocs2::OptimalControlProblem &             problem,
                            const ocs2::PinocchioInterface &          pinocchioInterface,
                            const ocs2::CentroidalModelInfo &         centroidalModelInfo,
                            TerrainAwareReferenceManager &            referenceManager,
                            const ocs2::legged_robot::ModelSettings & modelSettings );


    // 5. Assembly

    /**
     * Build the optimal control problem from the prediction model, the cost and the constraints.
     *
     * pseudo-code:
     *     ocs2::OptimalControlProblem problem
     *
     *     setPredictionModel( problem, pinocchioInterface, centroidalModelInfo, modelSettings, g, implementation.predictionModel )
     *     setTrackingCost( problem, Q, R, centroidalModelInfo, referenceManager, g, implementation.trackingCost )
     *
     *     for i = 0, ..., 3 ( FL, FR, RL, RR ):
     *         footKinematics = buildFootKinematics( pinocchioInterface, centroidalModelInfo, modelSettings, foot_i )
     *         if touchdownWeight > 0:  problem.preJumpCost += TouchdownPositionCost( referenceManager, footKinematics, i, w_td )
     *         if isTerrainClearanceUsed:
     *             problem.stateSoftConstraint += RelaxedBarrier( w, delta ) on TerrainClearanceConstraint( referenceManager, footKinematics, i, d )
     *                                            ( p_i,z - h_plane( p_i,xy ) - d >= 0 in the middle 60 % of each planned swing of leg i )
     *         if isRegionConstraintUsed:        (foothold_mode convex_region; the selected-point cost is then off)
     *             problem.preJumpSoftConstraint += RelaxedBarrier( w, delta ) on RegionPlacementConstraint( referenceManager, footKinematics, i,
     *                                                                                                        r_patch, m_edge )
     *                                            ( h_i,j( x ) >= 0 of eq:perceptive-region-constraint-value at the touchdown event )
     *         if isSwingCollisionUsed:
     *             for ( frame, r ) in ( foot_i, r_foot ), ( knee_i, r_knee ):
     *                 sphereKinematics = buildFootKinematics( pinocchioInterface, centroidalModelInfo, modelSettings, frame )
     *                 problem.stateSoftConstraint += RelaxedBarrier( w, delta ) on SphereCollisionConstraint( referenceManager,
     *                                                                                  sphereKinematics, i, r, m_clr )
     *                                            ( eq:perceptive-sdf-clearance-jacobian in the middle 60 % of each planned swing of leg i )
     *         setFrictionConeConstraint( problem, referenceManager, centroidalModelInfo, parameters, i, foot_i, implementation.frictionCone )
     *         setContactConstraints( problem, referenceManager, centroidalModelInfo, pinocchioInterface, *footKinematics,
     *                                positionErrorGain, i, foot_i, implementation.contactConstraints )
     *
     *     setPreComputation( problem, pinocchioInterface, centroidalModelInfo, referenceManager, modelSettings )
     *
     *     Design change (2026-12-06): the "Terrain Clearance" box was a helper only (computeSwingClearanceValue); it is now
     *     an optional soft constraint against the reference manager's terrain plane (off by default, MpcNode
     *     terrain_clearance). It sees the fitted plane, not the map: it keeps swing feet above sloped ground, not above
     *     individual obstacles.
     *
     *     no final cost; the solver points problem.targetTrajectoriesPtr at the reference manager's targets
     *
     * @param pinocchioInterface   The robot model.
     * @param centroidalModelInfo  State and input sizes, mass, contact frames.
     * @param referenceManager     Mode schedule, target trajectories and swing references.
     * @param modelSettings        Model settings, including the foot names.
     * @param parameters           Weights, friction and penalty parameters.
     * @param implementation       Which implementation each term uses (OCS2 by default).
     * @return                     The assembled ocs2::OptimalControlProblem, ready for ocs2::SqpMpc.
     */
    ocs2::OptimalControlProblem buildOptimalControlProblem( const ocs2::PinocchioInterface &          pinocchioInterface,
                                                            const ocs2::CentroidalModelInfo &         centroidalModelInfo,
                                                            TerrainAwareReferenceManager &            referenceManager,
                                                            const ocs2::legged_robot::ModelSettings & modelSettings,
                                                            const OptimalControlProblemParameters &   parameters,
                                                            const ProblemImplementation &             implementation = ProblemImplementation() );


}  // namespace terrain_aware_legged_mpc
