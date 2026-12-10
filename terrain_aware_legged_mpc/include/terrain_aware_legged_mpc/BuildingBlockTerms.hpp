/**
 * @file BuildingBlockTerms.hpp
 * @brief Declarations of the building-block path of the optimal control problem: OCS2 dynamics, cost and
 *        constraint classes whose values come from this package's building blocks (PredictionModel,
 *        CostManager, ConstraintsManager) instead of OCS2's single calls. Each class is interchangeable with
 *        the OCS2 class named in its comment; OptimalControlProblem.hpp picks one per term.
 *
 * Derivatives: OCS2's classes differentiate with CppAD (or analytically). These classes use central finite
 * differences of the building blocks (the tracking cost and the zero-force constraint are analytic), so they
 * are slower; they exist so every intermediate step of the equation reference runs in the solve and can be
 * inspected or modified.
 *
 * Frames: W is the world frame (z up, gravity-aligned) and B the base frame. The ROS TF2 frame ID of W
 * is odom (REP 105); literal ROS names, topics and configuration keep the name odom.
 */

#pragma once

#include <cstddef>
#include <functional>

#include <Eigen/Dense>

#include <ocs2_core/constraint/StateInputConstraint.h>
#include <ocs2_core/cost/StateInputCost.h>
#include <ocs2_core/dynamics/SystemDynamicsBase.h>
#include <ocs2_pinocchio_interface/PinocchioInterface.h>

#include "terrain_aware_legged_mpc/ConstraintsManager.hpp"
#include "terrain_aware_legged_mpc/ReferenceManager.hpp"


namespace terrain_aware_legged_mpc{


    // 1. Derivatives

    /**
     * Compute the Jacobian of a vector function by central finite differences.
     *
     * pseudo-code:
     *     for each coordinate j of z:
     *         J[ :, j ] = ( g( z + eps * e_j ) - g( z - eps * e_j ) ) / ( 2 * eps )
     *
     * @param function  g( z ).
     * @param point     z.
     * @param step      eps (1e-6 by default).
     * @return          dg/dz, shape ( size of g, size of z ).
     */
    Eigen::MatrixXd computeFiniteDifferenceJacobian( const std::function<Eigen::VectorXd( const Eigen::VectorXd & )> & function,
                                                     const Eigen::VectorXd &                                            point,
                                                     double                                                             step = 1e-6 );


    // 2. Prediction model

    /**
     * Centroidal dynamics from buildStateDerivative (PredictionModel.hpp).
     * Interchangeable with ocs2::legged_robot::LeggedRobotDynamicsAD.
     *
     * pseudo-code:
     *     flow map:     xdot = buildStateDerivative( x, u, model, m, g )
     *     linearized:   A = d xdot / dx,  B = d xdot / du        (computeFiniteDifferenceJacobian)
     */
    class BuildingBlockCentroidalDynamics final : public ocs2::SystemDynamicsBase{
        public:
            BuildingBlockCentroidalDynamics( const ocs2::PinocchioInterface & pinocchioInterface, double robotMass, const Eigen::Vector3d & gravity );

            BuildingBlockCentroidalDynamics * clone() const override;

            ocs2::vector_t computeFlowMap( ocs2::scalar_t time, const ocs2::vector_t & state, const ocs2::vector_t & input,
                                           const ocs2::PreComputation & preComputation ) override;

            ocs2::VectorFunctionLinearApproximation linearApproximation( ocs2::scalar_t time, const ocs2::vector_t & state, const ocs2::vector_t & input,
                                                                         const ocs2::PreComputation & preComputation ) override;

        private:
            BuildingBlockCentroidalDynamics( const BuildingBlockCentroidalDynamics & other ) = default;

            ocs2::PinocchioInterface pinocchioInterface;    // own copy: each solver thread clones the problem
            double                   robotMass;
            Eigen::Vector3d          gravity;
    };


    // 3. Cost

    /**
     * Quadratic tracking cost from computeStateTrackingResidual, computeInputTrackingResidual and
     * computeTrackingStageCost (CostManager.hpp), with u_ref from computeFootForceReference (ReferenceManager.hpp).
     * Interchangeable with ocs2::legged_robot::LeggedRobotStateInputQuadraticCost.
     *
     * pseudo-code:
     *     c       = referenceManager.getContactFlags( t )
     *     x_ref   = targetTrajectories.getDesiredState( t )
     *     u_ref   = [ computeFootForceReference( c_i, N_st, m, g ) for each foot, 0 (12) ]        (as OCS2's weightCompensatingInput)
     *     dx      = computeStateTrackingResidual( x, x_ref ),  du = computeInputTrackingResidual( u, u_ref )
     *     l       = computeTrackingStageCost( dx, du, Q, R )
     *     derivatives (exact): dl/dx = Q dx, dl/du = R du, d2l/dx2 = Q, d2l/du2 = R, d2l/dudx = 0
     */
    class BuildingBlockTrackingCost final : public ocs2::StateInputCost{
        public:
            BuildingBlockTrackingCost( const Eigen::MatrixXd & stateWeight, const Eigen::MatrixXd & inputWeight, double robotMass,
                                       const Eigen::Vector3d & gravity, const TerrainAwareReferenceManager & referenceManager );

            BuildingBlockTrackingCost * clone() const override;

            ocs2::scalar_t getValue( ocs2::scalar_t time, const ocs2::vector_t & state, const ocs2::vector_t & input,
                                     const ocs2::TargetTrajectories & targetTrajectories, const ocs2::PreComputation & preComputation ) const override;

            ocs2::ScalarFunctionQuadraticApproximation getQuadraticApproximation( ocs2::scalar_t time, const ocs2::vector_t & state, const ocs2::vector_t & input,
                                                                                  const ocs2::TargetTrajectories & targetTrajectories,
                                                                                  const ocs2::PreComputation & preComputation ) const override;

        private:
            BuildingBlockTrackingCost( const BuildingBlockTrackingCost & other ) = default;

            std::pair<Eigen::VectorXd, Eigen::VectorXd> computeDeviations( ocs2::scalar_t time, const ocs2::vector_t & state, const ocs2::vector_t & input,
                                                                           const ocs2::TargetTrajectories & targetTrajectories ) const;

            Eigen::MatrixXd                      stateWeight;
            Eigen::MatrixXd                      inputWeight;
            double                               robotMass;
            Eigen::Vector3d                      gravity;
            const TerrainAwareReferenceManager * referenceManager;
    };


    // 4. Constraints

    /**
     * Friction cone of one stance foot in the terrain contact frame, from buildContactFrame,
     * expressContactForceInContactFrame and computeFrictionConeValue (ConstraintsManager.hpp).
     * Interchangeable with ocs2::legged_robot::FrictionConeConstraint (whose normal is fixed to z). Wrapped in
     * ocs2::StateInputSoftConstraint with the relaxed barrier, as OCS2's is.
     *
     * pseudo-code:
     *     active when c_i = 1
     *     n_i  = referenceManager.getContactNormal( i, t )             (eq:mpc-contact-normal: the planned foothold normal
     *                                                                   after the foot's first planned touchdown, else the
     *                                                                   support-plane normal; z on flat ground)
     *     R_WC = buildContactFrame( x axis of W, n_i )                  (eq:mpc-contact-frame-force)
     *     h_i  = computeFrictionConeValue( expressContactForceInContactFrame( R_WC, f_i ), mu, epsilon^2 )
     *     dh/df_i   = R_WC computeFrictionConeGradient( f_C ),  dh/dx = 0          (analytic)
     *     d2h/df_i2 = R_WC computeFrictionConeHessian( f_C ) R_WC^T                 (quadratic order, as OCS2's)
     *
     *     Change (2026-12-09): n was one support-plane normal shared by all feet and all times (getTerrainNormal);
     *     each foot now uses the normal of the surface it stands on at t.
     *
     *     Change (2026-12-06): it was linear order with finite-difference dh/du and no Hessian. Without the cone's
     *     curvature the relaxed-barrier penalty leaves the internal tangential forces undamped: in TestMpcSolve the
     *     standing policy drifted to +-3.6 N fore-aft squeeze, while OCS2's cone keeps it at 0.006 N.
     */
    class BuildingBlockFrictionConeConstraint final : public ocs2::StateInputConstraint{
        public:
            BuildingBlockFrictionConeConstraint( const TerrainAwareReferenceManager & referenceManager, const ConstraintParameters & parameters,
                                                 std::size_t contactIndex );

            BuildingBlockFrictionConeConstraint * clone() const override;

            bool           isActive( ocs2::scalar_t time ) const override;
            std::size_t    getNumConstraints( ocs2::scalar_t time ) const override;
            ocs2::vector_t getValue( ocs2::scalar_t time, const ocs2::vector_t & state, const ocs2::vector_t & input,
                                     const ocs2::PreComputation & preComputation ) const override;
            ocs2::VectorFunctionLinearApproximation getLinearApproximation( ocs2::scalar_t time, const ocs2::vector_t & state, const ocs2::vector_t & input,
                                                                            const ocs2::PreComputation & preComputation ) const override;
            ocs2::VectorFunctionQuadraticApproximation getQuadraticApproximation( ocs2::scalar_t time, const ocs2::vector_t & state, const ocs2::vector_t & input,
                                                                                  const ocs2::PreComputation & preComputation ) const override;

        private:
            BuildingBlockFrictionConeConstraint( const BuildingBlockFrictionConeConstraint & other ) = default;

            const TerrainAwareReferenceManager * referenceManager;
            ConstraintParameters                 parameters;
            std::size_t                          contactIndex;
    };


    /**
     * Zero force on one swing foot, from computeZeroForceResidual (ConstraintsManager.hpp).
     * Interchangeable with ocs2::legged_robot::ZeroForceConstraint.
     *
     * pseudo-code:
     *     active when c_i = 0
     *     r_i = computeZeroForceResidual( f_i ),   dr/du = selection of f_i (exact), dr/dx = 0
     */
    class BuildingBlockZeroForceConstraint final : public ocs2::StateInputConstraint{
        public:
            BuildingBlockZeroForceConstraint( const TerrainAwareReferenceManager & referenceManager, std::size_t contactIndex );

            BuildingBlockZeroForceConstraint * clone() const override;

            bool           isActive( ocs2::scalar_t time ) const override;
            std::size_t    getNumConstraints( ocs2::scalar_t time ) const override;
            ocs2::vector_t getValue( ocs2::scalar_t time, const ocs2::vector_t & state, const ocs2::vector_t & input,
                                     const ocs2::PreComputation & preComputation ) const override;
            ocs2::VectorFunctionLinearApproximation getLinearApproximation( ocs2::scalar_t time, const ocs2::vector_t & state, const ocs2::vector_t & input,
                                                                            const ocs2::PreComputation & preComputation ) const override;

        private:
            BuildingBlockZeroForceConstraint( const BuildingBlockZeroForceConstraint & other ) = default;

            const TerrainAwareReferenceManager * referenceManager;
            std::size_t                          contactIndex;
    };


    /**
     * Zero velocity of one stance foot, from buildGeneralizedVelocityFromCentroidalState, computeFootJacobian,
     * computeFootPositions (PredictionModel.hpp) and computeZeroVelocityResidual (ConstraintsManager.hpp).
     * Interchangeable with ocs2::legged_robot::ZeroVelocityConstraintCppAd with { b = 0, Av = I, Ax( 2, 2 ) = k_p }.
     *
     * pseudo-code:
     *     active when c_i = 1
     *     q    = getConfigurationFromCentroidalState( x )
     *     qdot = buildGeneralizedVelocityFromCentroidalState( x, u, model, m )
     *     r_i  = computeZeroVelocityResidual( computeFootJacobian( model, q, i ), qdot )
     *     r_i,z += k_p * FK_i( q )_z                             (positionErrorGain; 0 in the Go2 task.info)
     *     linearized: dr/dx, dr/du by finite differences
     */
    class BuildingBlockZeroVelocityConstraint final : public ocs2::StateInputConstraint{
        public:
            BuildingBlockZeroVelocityConstraint( const TerrainAwareReferenceManager & referenceManager, const ocs2::PinocchioInterface & pinocchioInterface,
                                                 double robotMass, double positionErrorGain, std::size_t contactIndex );

            BuildingBlockZeroVelocityConstraint * clone() const override;

            bool           isActive( ocs2::scalar_t time ) const override;
            std::size_t    getNumConstraints( ocs2::scalar_t time ) const override;
            ocs2::vector_t getValue( ocs2::scalar_t time, const ocs2::vector_t & state, const ocs2::vector_t & input,
                                     const ocs2::PreComputation & preComputation ) const override;
            ocs2::VectorFunctionLinearApproximation getLinearApproximation( ocs2::scalar_t time, const ocs2::vector_t & state, const ocs2::vector_t & input,
                                                                            const ocs2::PreComputation & preComputation ) const override;

        private:
            BuildingBlockZeroVelocityConstraint( const BuildingBlockZeroVelocityConstraint & other ) = default;

            const TerrainAwareReferenceManager * referenceManager;
            mutable ocs2::PinocchioInterface     pinocchioInterface;    // own copy: Pinocchio data changes on every evaluation
            double                               robotMass;
            double                               positionErrorGain;
            std::size_t                          contactIndex;
    };


    /**
     * Normal velocity of one swing foot along the swing curve, from buildGeneralizedVelocityFromCentroidalState,
     * computeFootJacobian, computeFootPositions (PredictionModel.hpp) and computeNormalVelocityResidual
     * (ConstraintsManager.hpp), with the swing references of OCS2's swing planner.
     * Interchangeable with ocs2::legged_robot::NormalVelocityConstraintCppAd and the configuration that
     * LeggedRobotPreComputation gives it.
     *
     * pseudo-code:
     *     active when c_i = 0
     *     v_i     = computeFootJacobian( model, q, i ) * buildGeneralizedVelocityFromCentroidalState( x, u, model, m )
     *     v_ref   = ( 0, 0, referenceManager.getSwingHeightRateReference( i, t ) )
     *     r_i     = computeNormalVelocityResidual( v_i, v_ref, z )        (n = z, as OCS2's)
     *     r_i    += k_p * ( FK_i( q )_z - referenceManager.getSwingHeightReference( i, t ) )
     *     linearized: dr/dx, dr/du by finite differences
     */
    class BuildingBlockNormalVelocityConstraint final : public ocs2::StateInputConstraint{
        public:
            BuildingBlockNormalVelocityConstraint( TerrainAwareReferenceManager & referenceManager, const ocs2::PinocchioInterface & pinocchioInterface,
                                                   double robotMass, double positionErrorGain, std::size_t contactIndex );

            BuildingBlockNormalVelocityConstraint * clone() const override;

            bool           isActive( ocs2::scalar_t time ) const override;
            std::size_t    getNumConstraints( ocs2::scalar_t time ) const override;
            ocs2::vector_t getValue( ocs2::scalar_t time, const ocs2::vector_t & state, const ocs2::vector_t & input,
                                     const ocs2::PreComputation & preComputation ) const override;
            ocs2::VectorFunctionLinearApproximation getLinearApproximation( ocs2::scalar_t time, const ocs2::vector_t & state, const ocs2::vector_t & input,
                                                                            const ocs2::PreComputation & preComputation ) const override;

        private:
            BuildingBlockNormalVelocityConstraint( const BuildingBlockNormalVelocityConstraint & other ) = default;

            TerrainAwareReferenceManager *   referenceManager;      // non-const: getSwingHeightReference reads OCS2's non-const getSwingTrajectoryPlanner()
            mutable ocs2::PinocchioInterface pinocchioInterface;
            double                           robotMass;
            double                           positionErrorGain;
            std::size_t                      contactIndex;
    };


}  // namespace terrain_aware_legged_mpc
