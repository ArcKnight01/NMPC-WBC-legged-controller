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
     * Implements the centroidal dynamics from buildStateDerivative (PredictionModel.hpp).
     * Interchangeable with ocs2::legged_robot::LeggedRobotDynamicsAD.
     *
     * pseudo-code:
     *     flow map:     xdot = buildStateDerivative( x, u, model, m, g )
     *     linearized:   A = d xdot / dx,  B = d xdot / du        (computeFiniteDifferenceJacobian)
     *
     * @see ../../pseudocode/BuildingBlockTerms.md
     */
    class BuildingBlockCentroidalDynamics final : public ocs2::SystemDynamicsBase{
        public:

            /**
             * Store a copy of the model, the mass and the gravity vector.
             *
             * @param pinocchioInterface  Pinocchio model of the robot, copied.
             * @param robotMass           m, total robot mass, kg.
             * @param gravity             g, gravity vector in W, m/s^2.
             */
            BuildingBlockCentroidalDynamics( const ocs2::PinocchioInterface & pinocchioInterface, double robotMass, const Eigen::Vector3d & gravity );

            /**
             * Copy this term for another solver thread.
             *
             * @return  A new copy, owned by the caller.
             */
            BuildingBlockCentroidalDynamics * clone() const override;

            /**
             * Compute the state derivative xdot = buildStateDerivative( x, u, model, m, g ).
             *
             * @param time            Time on the solver clock, s. Unused.
             * @param state           x, centroidal state, shape (24,).
             * @param input           u, forces of FL, FR, RL, RR (N, W) then joint velocities (rad/s), shape (24,).
             * @param preComputation  Unused; the building blocks need no shared precomputation.
             * @return                xdot, shape (24,).
             */
            ocs2::vector_t computeFlowMap( ocs2::scalar_t time, const ocs2::vector_t & state, const ocs2::vector_t & input,
                                           const ocs2::PreComputation & preComputation ) override;

            /**
             * Linearize the flow map by central finite differences.
             *
             * @param time            Time on the solver clock, s.
             * @param state           x, centroidal state, shape (24,).
             * @param input           u, forces of FL, FR, RL, RR (N, W) then joint velocities (rad/s), shape (24,).
             * @param preComputation  Unused; the building blocks need no shared precomputation.
             * @return                f = xdot, dfdx = A, dfdu = B.
             */
            ocs2::VectorFunctionLinearApproximation linearApproximation( ocs2::scalar_t time, const ocs2::vector_t & state, const ocs2::vector_t & input,
                                                                         const ocs2::PreComputation & preComputation ) override;

        private:

            /**
             * Copy all members; used by clone.
             *
             * @param other  Term to copy.
             */
            BuildingBlockCentroidalDynamics( const BuildingBlockCentroidalDynamics & other ) = default;

            /// Pinocchio model, own copy because each solver thread clones the problem.
            ocs2::PinocchioInterface pinocchioInterface;

            /// m, total robot mass, kg.
            double                   robotMass;

            /// g, gravity vector in W, m/s^2.
            Eigen::Vector3d          gravity;
    };


    // 3. Cost

    /**
     * Implements the quadratic tracking cost from computeStateTrackingResidual, computeInputTrackingResidual and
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
     *
     * @see ../../pseudocode/BuildingBlockTerms.md
     */
    class BuildingBlockTrackingCost final : public ocs2::StateInputCost{
        public:

            /**
             * Store the weights, the mass, the gravity vector and the reference manager that gives the contact flags.
             *
             * @param stateWeight       Q, state weight, shape (24, 24).
             * @param inputWeight       R, input weight, shape (24, 24).
             * @param robotMass         m, total robot mass, kg.
             * @param gravity           g, gravity vector in W, m/s^2.
             * @param referenceManager  Source of the planned contact flags; kept by pointer, not owned.
             */
            BuildingBlockTrackingCost( const Eigen::MatrixXd & stateWeight, const Eigen::MatrixXd & inputWeight, double robotMass,
                                       const Eigen::Vector3d & gravity, const TerrainAwareReferenceManager & referenceManager );

            /**
             * Copy this term for another solver thread.
             *
             * @return  A new copy, owned by the caller.
             */
            BuildingBlockTrackingCost * clone() const override;

            /**
             * Compute the tracking stage cost l = 1/2 dx^T Q dx + 1/2 du^T R du.
             *
             * @param time            Time on the solver clock, s.
             * @param state           x, centroidal state, shape (24,).
             * @param input           u, forces of FL, FR, RL, RR (N, W) then joint velocities (rad/s), shape (24,).
             * @param targetTrajectories  Target trajectories that give x_ref( t ).
             * @param preComputation  Unused; the building blocks need no shared precomputation.
             * @return                l.
             */
            ocs2::scalar_t getValue( ocs2::scalar_t time, const ocs2::vector_t & state, const ocs2::vector_t & input,
                                     const ocs2::TargetTrajectories & targetTrajectories, const ocs2::PreComputation & preComputation ) const override;

            /**
             * Compute the tracking cost and its exact derivatives: Q dx, R du, Q, R and a zero cross term.
             *
             * @param time            Time on the solver clock, s.
             * @param state           x, centroidal state, shape (24,).
             * @param input           u, forces of FL, FR, RL, RR (N, W) then joint velocities (rad/s), shape (24,).
             * @param targetTrajectories  Target trajectories that give x_ref( t ).
             * @param preComputation  Unused; the building blocks need no shared precomputation.
             * @return                f = l, dfdx, dfdu, dfdxx, dfduu, dfdux.
             */
            ocs2::ScalarFunctionQuadraticApproximation getQuadraticApproximation( ocs2::scalar_t time, const ocs2::vector_t & state, const ocs2::vector_t & input,
                                                                                  const ocs2::TargetTrajectories & targetTrajectories,
                                                                                  const ocs2::PreComputation & preComputation ) const override;

        private:

            /**
             * Copy all members; used by clone.
             *
             * @param other  Term to copy.
             */
            BuildingBlockTrackingCost( const BuildingBlockTrackingCost & other ) = default;

            /**
             * Compute the state and input deviations from the references, with u_ref the gravity-compensating forces of the stance feet.
             *
             * @param time            Time on the solver clock, s.
             * @param state           x, centroidal state, shape (24,).
             * @param input           u, forces of FL, FR, RL, RR (N, W) then joint velocities (rad/s), shape (24,).
             * @param targetTrajectories  Target trajectories that give x_ref( t ).
             * @return                ( dx, du ), each shape (24,).
             */
            std::pair<Eigen::VectorXd, Eigen::VectorXd> computeDeviations( ocs2::scalar_t time, const ocs2::vector_t & state, const ocs2::vector_t & input,
                                                                           const ocs2::TargetTrajectories & targetTrajectories ) const;

            /// Q, state weight, shape (24, 24).
            Eigen::MatrixXd                      stateWeight;

            /// R, input weight, shape (24, 24).
            Eigen::MatrixXd                      inputWeight;

            /// m, total robot mass, kg.
            double                               robotMass;

            /// g, gravity vector in W, m/s^2.
            Eigen::Vector3d                      gravity;

            /// Source of the planned contact flags; not owned.
            const TerrainAwareReferenceManager * referenceManager;
    };


    // 4. Constraints

    /**
     * Implements the friction cone of one stance foot in the terrain contact frame, from buildContactFrame,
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
     *
     * @see ../../pseudocode/BuildingBlockTerms.md
     */
    class BuildingBlockFrictionConeConstraint final : public ocs2::StateInputConstraint{
        public:

            /**
             * Store the reference manager, the cone parameters and the foot index.
             *
             * @param referenceManager  Source of the contact flags and contact normals; kept by pointer, not owned.
             * @param parameters        Friction coefficient mu (1) and cone regularization epsilon^2 (N^2).
             * @param contactIndex      i, foot index, order FL, FR, RL, RR.
             */
            BuildingBlockFrictionConeConstraint( const TerrainAwareReferenceManager & referenceManager, const ConstraintParameters & parameters,
                                                 std::size_t contactIndex );

            /**
             * Copy this term for another solver thread.
             *
             * @return  A new copy, owned by the caller.
             */
            BuildingBlockFrictionConeConstraint * clone() const override;

            /**
             * Report whether foot i is in stance at t (the cone applies only to stance feet).
             *
             * @param time  Time on the solver clock, s.
             * @return      true when c_i( t ) = 1.
             */
            bool           isActive( ocs2::scalar_t time ) const override;

            /**
             * Get the number of constraint values of this term.
             *
             * @param time  Unused; the count does not change with time.
             * @return      1, the single smoothed cone value h_i.
             */
            std::size_t    getNumConstraints( ocs2::scalar_t time ) const override;

            /**
             * Compute the friction cone value h_i of the force of foot i in its contact frame.
             *
             * @param time            Time on the solver clock, s.
             * @param state           x, centroidal state, shape (24,).
             * @param input           u, forces of FL, FR, RL, RR (N, W) then joint velocities (rad/s), shape (24,).
             * @param preComputation  Unused; the building blocks need no shared precomputation.
             * @return                h_i, N, shape (1,).
             */
            ocs2::vector_t getValue( ocs2::scalar_t time, const ocs2::vector_t & state, const ocs2::vector_t & input,
                                     const ocs2::PreComputation & preComputation ) const override;

            /**
             * Linearize the friction cone (the value and first derivatives of getQuadraticApproximation).
             *
             * @param time            Time on the solver clock, s.
             * @param state           x, centroidal state, shape (24,).
             * @param input           u, forces of FL, FR, RL, RR (N, W) then joint velocities (rad/s), shape (24,).
             * @param preComputation  Unused; the building blocks need no shared precomputation.
             * @return                f = h_i, dfdx = 0, dfdu with the analytic gradient in the columns of f_i.
             */
            ocs2::VectorFunctionLinearApproximation getLinearApproximation( ocs2::scalar_t time, const ocs2::vector_t & state, const ocs2::vector_t & input,
                                                                            const ocs2::PreComputation & preComputation ) const override;

            /**
             * Compute the friction cone value with its analytic gradient and Hessian in the force of foot i.
             *
             * @param time            Time on the solver clock, s.
             * @param state           x, centroidal state, shape (24,).
             * @param input           u, forces of FL, FR, RL, RR (N, W) then joint velocities (rad/s), shape (24,).
             * @param preComputation  Unused; the building blocks need no shared precomputation.
             * @return                f = h_i, dfdx = 0, dfdu, and dfduu = R_WC H R_WC^T in the block of f_i; dfdxx and dfdux zero.
             */
            ocs2::VectorFunctionQuadraticApproximation getQuadraticApproximation( ocs2::scalar_t time, const ocs2::vector_t & state, const ocs2::vector_t & input,
                                                                                  const ocs2::PreComputation & preComputation ) const override;

        private:

            /**
             * Copy all members; used by clone.
             *
             * @param other  Term to copy.
             */
            BuildingBlockFrictionConeConstraint( const BuildingBlockFrictionConeConstraint & other ) = default;

            /// Source of the contact flags and contact normals; not owned.
            const TerrainAwareReferenceManager * referenceManager;

            /// Friction coefficient mu (1) and cone regularization epsilon^2 (N^2).
            ConstraintParameters                 parameters;

            /// i, foot index, order FL, FR, RL, RR.
            std::size_t                          contactIndex;
    };


    /**
     * Implements the zero-force constraint on one swing foot, from computeZeroForceResidual (ConstraintsManager.hpp).
     * Interchangeable with ocs2::legged_robot::ZeroForceConstraint.
     *
     * pseudo-code:
     *     active when c_i = 0
     *     r_i = computeZeroForceResidual( f_i ),   dr/du = selection of f_i (exact), dr/dx = 0
     *
     * @see ../../pseudocode/BuildingBlockTerms.md
     */
    class BuildingBlockZeroForceConstraint final : public ocs2::StateInputConstraint{
        public:

            /**
             * Store the reference manager and the foot index.
             *
             * @param referenceManager  Source of the contact flags; kept by pointer, not owned.
             * @param contactIndex      i, foot index, order FL, FR, RL, RR.
             */
            BuildingBlockZeroForceConstraint( const TerrainAwareReferenceManager & referenceManager, std::size_t contactIndex );

            /**
             * Copy this term for another solver thread.
             *
             * @return  A new copy, owned by the caller.
             */
            BuildingBlockZeroForceConstraint * clone() const override;

            /**
             * Report whether foot i is in swing at t (the zero-force constraint applies only to swing feet).
             *
             * @param time  Time on the solver clock, s.
             * @return      true when c_i( t ) = 0.
             */
            bool           isActive( ocs2::scalar_t time ) const override;

            /**
             * Get the number of constraint values of this term.
             *
             * @param time  Unused; the count does not change with time.
             * @return      3, one residual per force component.
             */
            std::size_t    getNumConstraints( ocs2::scalar_t time ) const override;

            /**
             * Compute the zero-force residual r_i = f_i of foot i.
             *
             * @param time            Time on the solver clock, s.
             * @param state           x, centroidal state, shape (24,).
             * @param input           u, forces of FL, FR, RL, RR (N, W) then joint velocities (rad/s), shape (24,).
             * @param preComputation  Unused; the building blocks need no shared precomputation.
             * @return                r_i, N, W, shape (3,).
             */
            ocs2::vector_t getValue( ocs2::scalar_t time, const ocs2::vector_t & state, const ocs2::vector_t & input,
                                     const ocs2::PreComputation & preComputation ) const override;

            /**
             * Linearize the zero-force residual exactly: dr/du selects f_i, dr/dx = 0.
             *
             * @param time            Time on the solver clock, s.
             * @param state           x, centroidal state, shape (24,).
             * @param input           u, forces of FL, FR, RL, RR (N, W) then joint velocities (rad/s), shape (24,).
             * @param preComputation  Unused; the building blocks need no shared precomputation.
             * @return                f = r_i, dfdx = 0, dfdu = selection of f_i.
             */
            ocs2::VectorFunctionLinearApproximation getLinearApproximation( ocs2::scalar_t time, const ocs2::vector_t & state, const ocs2::vector_t & input,
                                                                            const ocs2::PreComputation & preComputation ) const override;

        private:

            /**
             * Copy all members; used by clone.
             *
             * @param other  Term to copy.
             */
            BuildingBlockZeroForceConstraint( const BuildingBlockZeroForceConstraint & other ) = default;

            /// Source of the contact flags; not owned.
            const TerrainAwareReferenceManager * referenceManager;

            /// i, foot index, order FL, FR, RL, RR.
            std::size_t                          contactIndex;
    };


    /**
     * Implements the zero-velocity constraint on one stance foot, from buildGeneralizedVelocityFromCentroidalState, computeFootJacobian,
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
     *
     * @see ../../pseudocode/BuildingBlockTerms.md
     */
    class BuildingBlockZeroVelocityConstraint final : public ocs2::StateInputConstraint{
        public:

            /**
             * Store the reference manager, a copy of the model, the mass, the position gain and the foot index.
             *
             * @param referenceManager    Source of the contact flags; kept by pointer, not owned.
             * @param pinocchioInterface  Pinocchio model of the robot, copied.
             * @param robotMass           m, total robot mass, kg.
             * @param positionErrorGain   k_p, gain on the foot height added to the vertical residual, s^-1.
             * @param contactIndex        i, foot index, order FL, FR, RL, RR.
             */
            BuildingBlockZeroVelocityConstraint( const TerrainAwareReferenceManager & referenceManager, const ocs2::PinocchioInterface & pinocchioInterface,
                                                 double robotMass, double positionErrorGain, std::size_t contactIndex );

            /**
             * Copy this term for another solver thread.
             *
             * @return  A new copy, owned by the caller.
             */
            BuildingBlockZeroVelocityConstraint * clone() const override;

            /**
             * Report whether foot i is in stance at t (the zero-velocity constraint applies only to stance feet).
             *
             * @param time  Time on the solver clock, s.
             * @return      true when c_i( t ) = 1.
             */
            bool           isActive( ocs2::scalar_t time ) const override;

            /**
             * Get the number of constraint values of this term.
             *
             * @param time  Unused; the count does not change with time.
             * @return      3, one residual per foot velocity component.
             */
            std::size_t    getNumConstraints( ocs2::scalar_t time ) const override;

            /**
             * Compute the zero-velocity residual of foot i, with k_p times the foot height added to its z component.
             *
             * @param time            Time on the solver clock, s.
             * @param state           x, centroidal state, shape (24,).
             * @param input           u, forces of FL, FR, RL, RR (N, W) then joint velocities (rad/s), shape (24,).
             * @param preComputation  Unused; the building blocks need no shared precomputation.
             * @return                r_i, m/s, W, shape (3,).
             */
            ocs2::vector_t getValue( ocs2::scalar_t time, const ocs2::vector_t & state, const ocs2::vector_t & input,
                                     const ocs2::PreComputation & preComputation ) const override;

            /**
             * Linearize the zero-velocity residual by central finite differences.
             *
             * @param time            Time on the solver clock, s.
             * @param state           x, centroidal state, shape (24,).
             * @param input           u, forces of FL, FR, RL, RR (N, W) then joint velocities (rad/s), shape (24,).
             * @param preComputation  Unused; the building blocks need no shared precomputation.
             * @return                f = r_i, dfdx and dfdu by finite differences.
             */
            ocs2::VectorFunctionLinearApproximation getLinearApproximation( ocs2::scalar_t time, const ocs2::vector_t & state, const ocs2::vector_t & input,
                                                                            const ocs2::PreComputation & preComputation ) const override;

        private:

            /**
             * Copy all members; used by clone.
             *
             * @param other  Term to copy.
             */
            BuildingBlockZeroVelocityConstraint( const BuildingBlockZeroVelocityConstraint & other ) = default;

            /// Source of the contact flags; not owned.
            const TerrainAwareReferenceManager * referenceManager;

            /// Pinocchio model, own copy because its data changes on every evaluation.
            mutable ocs2::PinocchioInterface     pinocchioInterface;

            /// m, total robot mass, kg.
            double                               robotMass;

            /// k_p, gain on the foot height added to the vertical residual, s^-1.
            double                               positionErrorGain;

            /// i, foot index, order FL, FR, RL, RR.
            std::size_t                          contactIndex;
    };


    /**
     * Implements the normal-velocity constraint on one swing foot along the swing curve, from buildGeneralizedVelocityFromCentroidalState,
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
     *
     * @see ../../pseudocode/BuildingBlockTerms.md
     */
    class BuildingBlockNormalVelocityConstraint final : public ocs2::StateInputConstraint{
        public:

            /**
             * Store the reference manager, a copy of the model, the mass, the position gain and the foot index.
             *
             * @param referenceManager    Source of the contact flags and swing references; kept by pointer, not owned.
             * @param pinocchioInterface  Pinocchio model of the robot, copied.
             * @param robotMass           m, total robot mass, kg.
             * @param positionErrorGain   k_p, gain on the foot height error added to the residual, s^-1.
             * @param contactIndex        i, foot index, order FL, FR, RL, RR.
             */
            BuildingBlockNormalVelocityConstraint( TerrainAwareReferenceManager & referenceManager, const ocs2::PinocchioInterface & pinocchioInterface,
                                                   double robotMass, double positionErrorGain, std::size_t contactIndex );

            /**
             * Copy this term for another solver thread.
             *
             * @return  A new copy, owned by the caller.
             */
            BuildingBlockNormalVelocityConstraint * clone() const override;

            /**
             * Report whether foot i is in swing at t (the normal-velocity constraint applies only to swing feet).
             *
             * @param time  Time on the solver clock, s.
             * @return      true when c_i( t ) = 0.
             */
            bool           isActive( ocs2::scalar_t time ) const override;

            /**
             * Get the number of constraint values of this term.
             *
             * @param time  Unused; the count does not change with time.
             * @return      1, the residual along z.
             */
            std::size_t    getNumConstraints( ocs2::scalar_t time ) const override;

            /**
             * Compute the normal-velocity residual of foot i along z against the swing height rate reference, plus k_p times the swing height error.
             *
             * @param time            Time on the solver clock, s.
             * @param state           x, centroidal state, shape (24,).
             * @param input           u, forces of FL, FR, RL, RR (N, W) then joint velocities (rad/s), shape (24,).
             * @param preComputation  Unused; the building blocks need no shared precomputation.
             * @return                r_i, m/s, shape (1,).
             */
            ocs2::vector_t getValue( ocs2::scalar_t time, const ocs2::vector_t & state, const ocs2::vector_t & input,
                                     const ocs2::PreComputation & preComputation ) const override;

            /**
             * Linearize the normal-velocity residual by central finite differences.
             *
             * @param time            Time on the solver clock, s.
             * @param state           x, centroidal state, shape (24,).
             * @param input           u, forces of FL, FR, RL, RR (N, W) then joint velocities (rad/s), shape (24,).
             * @param preComputation  Unused; the building blocks need no shared precomputation.
             * @return                f = r_i, dfdx and dfdu by finite differences.
             */
            ocs2::VectorFunctionLinearApproximation getLinearApproximation( ocs2::scalar_t time, const ocs2::vector_t & state, const ocs2::vector_t & input,
                                                                            const ocs2::PreComputation & preComputation ) const override;

        private:

            /**
             * Copy all members; used by clone.
             *
             * @param other  Term to copy.
             */
            BuildingBlockNormalVelocityConstraint( const BuildingBlockNormalVelocityConstraint & other ) = default;

            /// Source of the contact flags and swing references, not owned; non-const because getSwingHeightReference reads OCS2's non-const getSwingTrajectoryPlanner().
            TerrainAwareReferenceManager *   referenceManager;

            /// Pinocchio model, own copy because its data changes on every evaluation.
            mutable ocs2::PinocchioInterface pinocchioInterface;

            /// m, total robot mass, kg.
            double                           robotMass;

            /// k_p, gain on the foot height error added to the residual, s^-1.
            double                           positionErrorGain;

            /// i, foot index, order FL, FR, RL, RR.
            std::size_t                      contactIndex;
    };


}  // namespace terrain_aware_legged_mpc
