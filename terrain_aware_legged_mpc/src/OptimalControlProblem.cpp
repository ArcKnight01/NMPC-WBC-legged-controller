/**
Assembly of the OCS2 optimal control problem from the prediction model, the cost and the constraints. Each term is
OCS2's class or the building-block class of MpcProblemTerms.hpp, chosen by ProblemImplementation.
*/

#include "terrain_aware_legged_mpc/OptimalControlProblem.hpp"

#include <algorithm>
#include <array>
#include <utility>

#include <pinocchio/fwd.hpp>

#include <ocs2_centroidal_model/AccessHelperFunctions.h>
#include <ocs2_centroidal_model/CentroidalModelPinocchioMapping.h>
#include <ocs2_centroidal_model/ModelHelperFunctions.h>
#include <ocs2_core/penalties/penalties/RelaxedBarrierPenalty.h>
#include <ocs2_core/soft_constraint/StateInputSoftConstraint.h>
#include <ocs2_core/soft_constraint/StateSoftConstraint.h>
#include <ocs2_legged_robot/LeggedRobotPreComputation.h>
#include <ocs2_legged_robot/constraint/EndEffectorLinearConstraint.h>
#include <ocs2_legged_robot/constraint/FrictionConeConstraint.h>
#include <ocs2_legged_robot/constraint/NormalVelocityConstraintCppAd.h>
#include <ocs2_legged_robot/constraint/ZeroForceConstraint.h>
#include <ocs2_legged_robot/constraint/ZeroVelocityConstraintCppAd.h>
#include <ocs2_legged_robot/cost/LeggedRobotQuadraticTrackingCost.h>
#include <ocs2_legged_robot/dynamics/LeggedRobotDynamicsAD.h>
#include <ocs2_pinocchio_interface/PinocchioEndEffectorKinematicsCppAd.h>

#include "terrain_aware_legged_mpc/MpcProblemTerms.hpp"


namespace terrain_aware_legged_mpc
{

    /**
     * Implements the pre-jump XY touchdown cost of one foot. SQP calls a StateCost at the pre-jump state and the exact
     * annotated event time, so the cost is active only at that leg's touchdown event with an accepted foothold.
     *
     * @see ../pseudocode/OptimalControlProblem.md
     */
    class TouchdownPositionCost final : public ocs2::StateCost
    {

        /// Kinematics of one end-effector frame on the centroidal state.
        using Kinematics = ocs2::EndEffectorKinematics<ocs2::scalar_t>;

        public:

            /**
             * Store the reference manager, a clone of the foot kinematics, the leg index and the weight.
             *
             * @param manager  Reference manager holding the accepted footholds (outlives the cost).
             * @param foot     Foot-centre kinematics; cloned.
             * @param index    Leg index, FL, FR, RL, RR.
             * @param w        Weight, cost/m^2.
             */
            TouchdownPositionCost( const TerrainAwareReferenceManager & manager, const Kinematics & foot, size_t index, double w )
                : references( manager ), kinematics( foot.clone() ), leg( index ), weight( w )
            {
            }

            /**
             * Copy this term for another solver thread.
             *
             * @return  A new copy with its own kinematics clone, owned by the caller.
             */
            TouchdownPositionCost * clone() const override
            {
                return new TouchdownPositionCost( references, *kinematics, leg, weight );
            }

            /**
             * Report whether the leg has an accepted touchdown target at this event time.
             *
             * @param time  Event time on the solver clock, s.
             * @return      true when getTouchdownTarget( leg, time ) has a value.
             */
            bool isActive( double time ) const override
            {
                return references.getTouchdownTarget( leg, time ).has_value();
            }

            /**
             * Compute the XY touchdown cost phi = 0.5 w | p_xy( x ) - target |^2 of the foot centre.
             *
             * Unnamed parameters (targetTrajectories, preComputation) are unused.
             *
             * @param time            Event or knot time on the solver clock, s.
             * @param state           x, centroidal state, shape (24,).
             * @return                phi; 0 without a target.
             */
            double getValue( double time, const ocs2::vector_t & state, const ocs2::TargetTrajectories &, const ocs2::PreComputation & ) const override
            {


                // pseudo-code:
                // Reference: eq:mpc-touchdown-xy-cost
                // Companion: terrain_aware_legged_mpc/pseudocode/OptimalControlProblem.md#7a-add-the-xy-touchdown-cost-optional-r17
                // target = references.getTouchdownTarget( leg, t )        (none: zero cost)
                // phi    = 0.5 w | p_xy( x ) - target |^2                (foot centre, odom, m)


                const std::optional<Eigen::Vector2d> target = references.getTouchdownTarget( leg, time );
                if ( !target )
                {
                    return 0.0;
                }


                return 0.5 * weight * ( kinematics->getPosition( state ).front().head<2>() - *target ).squaredNorm();
            }

            /**
             * Compute the XY touchdown cost with its gradient and Gauss-Newton Hessian in the state.
             *
             * Unnamed parameters (targetTrajectories, preComputation) are unused.
             *
             * @param time            Event or knot time on the solver clock, s.
             * @param state           x, centroidal state, shape (24,).
             * @return                f = phi, dfdx = w J_xy^T e, dfdxx = w J_xy^T J_xy; zero without a target.
             */
            ocs2::ScalarFunctionQuadraticApproximation getQuadraticApproximation( double time, const ocs2::vector_t & state,
                                                                                  const ocs2::TargetTrajectories &,
                                                                                  const ocs2::PreComputation & ) const override
            {


                // pseudo-code:
                // Reference: eq:mpc-touchdown-xy-cost
                // Companion: terrain_aware_legged_mpc/pseudocode/OptimalControlProblem.md#7a-add-the-xy-touchdown-cost-optional-r17
                // e = p_xy( x ) - target
                // phi = 0.5 w e^T e,  dphi/dx = w J_xy^T e,  d2phi/dx2 = w J_xy^T J_xy        (Gauss-Newton)


                ocs2::ScalarFunctionQuadraticApproximation cost   = ocs2::ScalarFunctionQuadraticApproximation::Zero( state.size() );
                const std::optional<Eigen::Vector2d>       target = references.getTouchdownTarget( leg, time );
                if ( !target )
                {
                    return cost;
                }


                const ocs2::VectorFunctionLinearApproximation position = kinematics->getPositionLinearApproximation( state ).front();
                const Eigen::Vector2d                         error    = position.f.head<2>() - *target;
                const ocs2::matrix_t                          jacobian = position.dfdx.topRows<2>();
                cost.f     = 0.5 * weight * error.squaredNorm();
                cost.dfdx  = weight * jacobian.transpose() * error;
                cost.dfdxx = weight * jacobian.transpose() * jacobian;


                return cost;
            }

        private:

            /// Reference manager holding the accepted footholds; not owned, outlives the term.
            const TerrainAwareReferenceManager & references;

            /// Foot-centre kinematics, own clone.
            std::unique_ptr<Kinematics>          kinematics;

            /// Leg index, order FL, FR, RL, RR.
            size_t                               leg;

            /// Weight w of the touchdown cost, cost/m^2.
            double                               weight;
    };


    /**
     * Implements the swing-foot clearance above the terrain plane of one foot (the "Terrain Clearance" box;
     * ConstraintsManager's computeSwingClearanceValue). Active in the middle of each planned swing (phase margin at both
     * ends); soft, through a relaxed barrier.
     *
     * @see ../pseudocode/OptimalControlProblem.md
     */
    class TerrainClearanceConstraint final : public ocs2::StateConstraint
    {

        /// Kinematics of one end-effector frame on the centroidal state.
        using Kinematics = ocs2::EndEffectorKinematics<ocs2::scalar_t>;

        /// Swing-phase fraction at each end without clearance (lift-off and touchdown are on the ground).
        static constexpr double SWING_PHASE_MARGIN = 0.2;

        public:

            /**
             * Store the reference manager, a clone of the foot kinematics, the leg index and the clearance.
             *
             * @param manager    Reference manager holding the planned contact flags and the terrain plane (outlives the constraint).
             * @param foot       Foot-centre kinematics; cloned.
             * @param index      Leg index, FL, FR, RL, RR.
             * @param clearance  m, d, required height of the foot centre above the plane (the foot radius keeps the sphere out of it).
             */
            TerrainClearanceConstraint( const TerrainAwareReferenceManager & manager, const Kinematics & foot, size_t index, double clearance )
                : ocs2::StateConstraint( ocs2::ConstraintOrder::Linear ), references( manager ), kinematics( foot.clone() ), leg( index ),
                  minimumClearance( clearance )
            {
            }

            /**
             * Copy this term for another solver thread.
             *
             * @return  A new copy with its own kinematics clone, owned by the caller.
             */
            TerrainClearanceConstraint * clone() const override
            {
                return new TerrainClearanceConstraint( references, *kinematics, leg, minimumClearance );
            }

            /**
             * Report whether the leg is in the middle of a planned swing, outside SWING_PHASE_MARGIN of the lift-off and touchdown.
             *
             * @param time  Time on the solver clock, s.
             * @return      true in swing with both swing ends in the schedule and the swing phase in [ margin, 1 - margin ].
             */
            bool isActive( double time ) const override
            {


                // pseudo-code:
                // active when leg i is planned in swing at t and its swing phase s = ( t - t_lo ) / ( t_td - t_lo ) lies in
                // [ m, 1 - m ], m = SWING_PHASE_MARGIN: d_i( t ) of the clearance equation is zero near lift-off and touchdown,
                // where the foot must be on the ground
                // t_lo, t_td = the mode-schedule switches around t where leg i changes to swing and back to stance


                if ( references.getContactFlags( time )[ leg ] )
                {
                    return false;
                }
                const ocs2::ModeSchedule & schedule = references.getModeSchedule();
                const std::vector<double> & events  = schedule.eventTimes;
                const auto isSwing = [ & ]( size_t phase ){ return !computeContactFlagsFromMode( schedule.modeSequence[ phase ] )[ leg ]; };
                const size_t phase = static_cast<size_t>( std::upper_bound( events.begin(), events.end(), time ) - events.begin() );
                size_t first = phase, last = phase;
                while ( first > 0 && isSwing( first - 1 ) )
                {
                    --first;
                }
                while ( last + 1 < schedule.modeSequence.size() && isSwing( last + 1 ) )
                {
                    ++last;
                }
                if ( first == 0 || last + 1 >= schedule.modeSequence.size() )
                {
                    return false;    // the lift-off or the touchdown is outside the schedule
                }
                const double liftOff   = events[ first - 1 ];
                const double touchdown = events[ last ];
                const double swingPhase = ( time - liftOff ) / ( touchdown - liftOff );


                return swingPhase >= SWING_PHASE_MARGIN && swingPhase <= 1.0 - SWING_PHASE_MARGIN;
            }

            /**
             * Get the number of constraint values of this term.
             *
             * Unnamed parameters (time) are unused.
             *
             * @return      1, the clearance value.
             */
            size_t getNumConstraints( double ) const override
            {
                return 1;
            }

            /**
             * Compute the clearance value of the foot centre above the terrain plane with computeSwingClearanceValue.
             *
             * Unnamed parameters (time, preComputation) are unused.
             *
             * @param state           x, centroidal state, shape (24,).
             * @return                Clearance value, m, shape (1,).
             */
            ocs2::vector_t getValue( double, const ocs2::vector_t & state, const ocs2::PreComputation & ) const override
            {


                // pseudo-code:
                // Reference: eq:mpc-terrain-clearance-residual, contract:mpc-swing-clearance
                // p = FK_i( x )                                         (foot centre, W)
                // h = computeSwingClearanceValue( p, computeTerrainHeightAtPosition( plane, p_xy ), d )        (feasible when h >= 0)


                const Eigen::Vector3d position = kinematics->getPosition( state ).front();
                const TerrainPlane    plane    = references.getTerrainPlane();


                return ocs2::vector_t::Constant( 1, computeSwingClearanceValue( position, computeTerrainHeightAtPosition( plane, position.head<2>() ),
                                                                                minimumClearance ) );
            }

            /**
             * Linearize the clearance value: its gradient ( -b, -c, 1 ) of the plane times the foot position Jacobian.
             *
             * @param time            Time on the solver clock, s.
             * @param state           x, centroidal state, shape (24,).
             * @param preComputation  Passed to getValue.
             * @return                f = clearance value, dfdx = gradient * dp/dx.
             */
            ocs2::VectorFunctionLinearApproximation getLinearApproximation( double time, const ocs2::vector_t & state,
                                                                            const ocs2::PreComputation & preComputation ) const override
            {


                // pseudo-code:
                // h        = getValue( x )
                // dh/dx    = ( -b, -c, 1 ) J_p( x )        (plane z = a + b x + c y;  J_p the foot-position Jacobian)


                const ocs2::VectorFunctionLinearApproximation position = kinematics->getPositionLinearApproximation( state ).front();
                const TerrainPlane                            plane    = references.getTerrainPlane();
                const Eigen::RowVector3d                      gradient( -plane.slopeX, -plane.slopeY, 1.0 );

                ocs2::VectorFunctionLinearApproximation clearance( 1, state.size(), 0 );
                clearance.f    = getValue( time, state, preComputation );
                clearance.dfdx = gradient * position.dfdx;


                return clearance;
            }

        private:

            /**
             * Copy all members, cloning the kinematics; used by clone.
             *
             * @param other  Term to copy.
             */
            TerrainClearanceConstraint( const TerrainClearanceConstraint & other )
                : ocs2::StateConstraint( other ), references( other.references ), kinematics( other.kinematics->clone() ), leg( other.leg ),
                  minimumClearance( other.minimumClearance )
            {
            }

            /// Reference manager holding the planned contact flags, the mode schedule and the terrain plane; not owned, outlives the term.
            const TerrainAwareReferenceManager & references;

            /// Foot-centre kinematics, own clone.
            std::unique_ptr<Kinematics>          kinematics;

            /// Leg index, order FL, FR, RL, RR.
            size_t                               leg;

            /// Required height d of the foot centre above the plane, m.
            double                               minimumClearance;
    };


    /**
     * Implements the foot-placement constraint of one foot in its convex support region (foothold_mode convex_region;
     * Grandia et al., Sec. IV-C). A pre-jump state constraint: active only at the leg's touchdown event with an accepted
     * foothold that carries a region; soft, through a relaxed barrier.
     *
     * @see ../pseudocode/OptimalControlProblem.md
     */
    class RegionPlacementConstraint final : public ocs2::StateConstraint
    {

        /// Kinematics of one end-effector frame on the centroidal state.
        using Kinematics = ocs2::EndEffectorKinematics<ocs2::scalar_t>;

        public:

            /**
             * Store the reference manager, a clone of the foot kinematics, the leg index, the footprint radius and the edge margin.
             *
             * @param manager          Reference manager holding the accepted footholds and their regions (outlives the constraint).
             * @param foot             Foot-centre kinematics; cloned.
             * @param index            Leg index, FL, FR, RL, RR.
             * @param footprintRadius  m, r_patch.
             * @param edgeMargin       m, m_edge.
             */
            RegionPlacementConstraint( const TerrainAwareReferenceManager & manager, const Kinematics & foot, size_t index,
                                       double footprintRadius, double edgeMargin )
                : ocs2::StateConstraint( ocs2::ConstraintOrder::Linear ), references( manager ), kinematics( foot.clone() ), leg( index ),
                  radius( footprintRadius ), margin( edgeMargin )
            {
            }

            /**
             * Copy this term for another solver thread.
             *
             * @return  A new copy with its own kinematics clone, owned by the caller.
             */
            RegionPlacementConstraint * clone() const override
            {
                return new RegionPlacementConstraint( *this );
            }

            /**
             * Report whether the leg has an accepted touchdown region at this event time.
             *
             * @param time  Time on the solver clock, s.
             * @return      true when getTouchdownRegion( leg, time ) has a value.
             */
            bool isActive( double time ) const override
            {
                return references.getTouchdownRegion( leg, time ).has_value();
            }

            /**
             * Get the number of constraint values of this term.
             *
             * @param time  Event time on the solver clock, s.
             * @return      Number of polygon edges of the region; 0 without a region.
             */
            size_t getNumConstraints( double time ) const override
            {
                const std::optional<FootholdRegion> region = references.getTouchdownRegion( leg, time );
                return region ? region->vertices.size() : 0;
            }

            /**
             * Compute the region constraint values of the foot centre in the region's plane chart, one per polygon edge.
             *
             * Unnamed parameters (preComputation) are unused.
             *
             * @param time            Event time on the solver clock, s.
             * @param state           x, centroidal state, shape (24,).
             * @return                One value per edge, m; empty without a region.
             */
            ocs2::vector_t getValue( double time, const ocs2::vector_t & state, const ocs2::PreComputation & ) const override
            {


                // Reference: eq:perceptive-region-constraint-value
                // Companion: ../pseudocode/OptimalControlProblem.md#regionplacementconstraint-pseudocode
                // pseudo-code:
                // region = references.getTouchdownRegion( leg, t )        (none: no rows)
                // u      = computePlaneChartCoordinates( FK_i( x ), o, U )
                // h      = computeRegionConstraintValues( u, region, r_patch, m_edge )        (feasible when h >= 0)


                const std::optional<FootholdRegion> region = references.getTouchdownRegion( leg, time );
                if ( !region )
                {
                    return ocs2::vector_t( 0 );
                }
                const Eigen::Vector3d position = kinematics->getPosition( state ).front();
                const Eigen::Vector2d chart    = computePlaneChartCoordinates( position, region->origin, region->tangentBasis );


                return computeRegionConstraintValues( chart, *region, radius, margin );
            }

            /**
             * Linearize the region constraint values in the state.
             *
             * Unnamed parameters (preComputation) are unused.
             *
             * @param time            Event time on the solver clock, s.
             * @param state           x, centroidal state, shape (24,).
             * @return                f = values, dfdx from computeRegionConstraintJacobian; empty without a region.
             */
            ocs2::VectorFunctionLinearApproximation getLinearApproximation( double time, const ocs2::vector_t & state,
                                                                            const ocs2::PreComputation & ) const override
            {


                // Reference: eq:perceptive-region-constraint-jacobian
                // Companion: ../pseudocode/OptimalControlProblem.md#regionplacementconstraint-pseudocode
                // pseudo-code:
                // h     = computeRegionConstraintValues( computePlaneChartCoordinates( FK_i( x ), o, U ), region, r_patch, m_edge )
                // dh/dx = computeRegionConstraintJacobian( region, J_i( x ) )        (exact: h is affine in the foot position)


                const std::optional<FootholdRegion> region = references.getTouchdownRegion( leg, time );
                if ( !region )
                {
                    return ocs2::VectorFunctionLinearApproximation( 0, state.size(), 0 );
                }
                const ocs2::VectorFunctionLinearApproximation position = kinematics->getPositionLinearApproximation( state ).front();
                const Eigen::Vector2d chart = computePlaneChartCoordinates( position.f, region->origin, region->tangentBasis );

                ocs2::VectorFunctionLinearApproximation values( region->vertices.size(), state.size(), 0 );
                values.f    = computeRegionConstraintValues( chart, *region, radius, margin );
                values.dfdx = computeRegionConstraintJacobian( *region, position.dfdx );


                return values;
            }

        private:

            /**
             * Copy all members, cloning the kinematics; used by clone.
             *
             * @param other  Term to copy.
             */
            RegionPlacementConstraint( const RegionPlacementConstraint & other )
                : ocs2::StateConstraint( other ), references( other.references ), kinematics( other.kinematics->clone() ), leg( other.leg ),
                  radius( other.radius ), margin( other.margin )
            {
            }

            /// Reference manager holding the accepted footholds and their regions; not owned, outlives the term.
            const TerrainAwareReferenceManager & references;

            /// Foot-centre kinematics, own clone.
            std::unique_ptr<Kinematics>          kinematics;

            /// Leg index, order FL, FR, RL, RR.
            size_t                               leg;

            /// Footprint radius r_patch, m.
            double                               radius;

            /// Edge margin m_edge, m.
            double                               margin;
    };


    /**
     * Implements collision avoidance of one sphere (foot or knee) of a swing leg against the signed distance field
     * (Grandia et al., Sec. IV-D). Active in the middle of each planned swing of the leg and only while an SDF is set;
     * rows are dropped where the sphere centre is outside the field (unknown is not clear, and is not treated as free).
     *
     * @see ../pseudocode/OptimalControlProblem.md
     */
    class SphereCollisionConstraint final : public ocs2::StateConstraint
    {

        /// Kinematics of one end-effector frame on the centroidal state.
        using Kinematics = ocs2::EndEffectorKinematics<ocs2::scalar_t>;

        /// Swing-phase fraction at each end without the constraint, as TerrainClearanceConstraint: lift-off and touchdown are on the ground.
        static constexpr double SWING_PHASE_MARGIN = 0.2;

        public:

            /**
             * Store the reference manager, a clone of the sphere kinematics, the leg index, the sphere radius and the clearance.
             *
             * @param manager    Reference manager holding the mode schedule and the SDF (outlives the constraint).
             * @param sphere     Kinematics of the sphere centre frame; cloned.
             * @param index      Leg index, FL, FR, RL, RR.
             * @param sphereRadius  m, r_l.
             * @param clearance  m, m_clr.
             */
            SphereCollisionConstraint( const TerrainAwareReferenceManager & manager, const Kinematics & sphere, size_t index,
                                       double sphereRadius, double clearance )
                : ocs2::StateConstraint( ocs2::ConstraintOrder::Linear ), references( manager ), kinematics( sphere.clone() ), leg( index ),
                  radius( sphereRadius ), minimumClearance( clearance )
            {
            }

            /**
             * Copy this term for another solver thread.
             *
             * @return  A new copy with its own kinematics clone, owned by the caller.
             */
            SphereCollisionConstraint * clone() const override
            {
                return new SphereCollisionConstraint( *this );
            }

            /**
             * Report whether an SDF is set and the leg is in the middle of a planned swing, outside SWING_PHASE_MARGIN of its ends.
             *
             * @param time  Time on the solver clock, s.
             * @return      true with an SDF and the swing phase in [ margin, 1 - margin ].
             */
            bool isActive( double time ) const override
            {


                // pseudo-code:
                // active when an SDF is set and s = computeSwingPhase( modeSchedule, leg, t ) lies in [ m, 1 - m ]


                if ( !references.getSignedDistanceField() )
                {
                    return false;
                }
                const std::optional<double> swingPhase = computeSwingPhase( references.getModeSchedule(), leg, time );


                return swingPhase && *swingPhase >= SWING_PHASE_MARGIN && *swingPhase <= 1.0 - SWING_PHASE_MARGIN;
            }

            /**
             * Get the number of constraint values of this term.
             *
             * Unnamed parameters (time) are unused.
             *
             * @return      1; getValue drops the row when the centre is outside the field.
             */
            size_t getNumConstraints( double ) const override
            {
                return 1;
            }

            /**
             * Compute the collision value of the sphere against the signed distance field.
             *
             * Unnamed parameters (time, preComputation) are unused.
             *
             * @param state           x, centroidal state, shape (24,).
             * @return                Collision value, m, shape (1,); empty when the centre is outside the field.
             */
            ocs2::vector_t getValue( double, const ocs2::vector_t & state, const ocs2::PreComputation & ) const override
            {


                // Reference: eq:perceptive-link-sdf-clearance
                // Companion: ../pseudocode/OptimalControlProblem.md#spherecollisionconstraint-pseudocode
                // pseudo-code:
                // c = FK_l( x );  d = computeSignedDistance( sdf, c )        (none: no row)
                // h = computeSphereCollisionValue( d, r_l, m_clr )


                const std::shared_ptr<const SignedDistanceField> field = references.getSignedDistanceField();
                const Eigen::Vector3d       centre   = kinematics->getPosition( state ).front();
                const std::optional<double> distance = field ? computeSignedDistance( *field, centre ) : std::nullopt;
                if ( !distance )
                {
                    return ocs2::vector_t( 0 );
                }


                return ocs2::vector_t::Constant( 1, computeSphereCollisionValue( *distance, radius, minimumClearance ) );
            }

            /**
             * Linearize the collision value: the SDF gradient times the sphere-centre Jacobian.
             *
             * Unnamed parameters (time, preComputation) are unused.
             *
             * @param state           x, centroidal state, shape (24,).
             * @return                f = collision value, dfdx from computeSphereCollisionJacobian; empty outside the field.
             */
            ocs2::VectorFunctionLinearApproximation getLinearApproximation( double, const ocs2::vector_t & state,
                                                                            const ocs2::PreComputation & ) const override
            {


                // Reference: eq:perceptive-sdf-clearance-jacobian
                // Companion: ../pseudocode/OptimalControlProblem.md#spherecollisionconstraint-pseudocode
                // pseudo-code:
                // h     = computeSphereCollisionValue( computeSignedDistance( sdf, c_l ), r_l, m_clr )
                // dh/dx = computeSphereCollisionJacobian( computeSignedDistanceGradient( sdf, c_l ), J_l( x ) )


                const std::shared_ptr<const SignedDistanceField> field = references.getSignedDistanceField();
                const ocs2::VectorFunctionLinearApproximation centre = kinematics->getPositionLinearApproximation( state ).front();
                const std::optional<double>          distance = field ? computeSignedDistance( *field, centre.f ) : std::nullopt;
                const std::optional<Eigen::Vector3d> gradient = field ? computeSignedDistanceGradient( *field, centre.f ) : std::nullopt;
                if ( !distance || !gradient )
                {
                    return ocs2::VectorFunctionLinearApproximation( 0, state.size(), 0 );
                }

                ocs2::VectorFunctionLinearApproximation value( 1, state.size(), 0 );
                value.f    = ocs2::vector_t::Constant( 1, computeSphereCollisionValue( *distance, radius, minimumClearance ) );
                value.dfdx = computeSphereCollisionJacobian( *gradient, centre.dfdx );


                return value;
            }

        private:

            /**
             * Copy all members, cloning the kinematics; used by clone.
             *
             * @param other  Term to copy.
             */
            SphereCollisionConstraint( const SphereCollisionConstraint & other )
                : ocs2::StateConstraint( other ), references( other.references ), kinematics( other.kinematics->clone() ), leg( other.leg ),
                  radius( other.radius ), minimumClearance( other.minimumClearance )
            {
            }

            /// Reference manager holding the mode schedule and the SDF; not owned, outlives the term.
            const TerrainAwareReferenceManager & references;

            /// Kinematics of the sphere centre frame, own clone.
            std::unique_ptr<Kinematics>          kinematics;

            /// Leg index, order FL, FR, RL, RR.
            size_t                               leg;

            /// Sphere radius r_l, m.
            double                               radius;

            /// Collision clearance m_clr, m.
            double                               minimumClearance;
    };


    // 1. Prediction model

    void setPredictionModel( ocs2::OptimalControlProblem &             problem,
                             const ocs2::PinocchioInterface &          pinocchioInterface,
                             const ocs2::CentroidalModelInfo &         centroidalModelInfo,
                             const ocs2::legged_robot::ModelSettings & modelSettings,
                             const Eigen::Vector3d &                   gravity,
                             Implementation                            implementation )
    {


        // Reference: contract:mpc-dynamics-selection
        // Companion: ../pseudocode/OptimalControlProblem.md#setpredictionmodel-pseudocode
        // pseudo-code:
        // Ocs2:            problem.dynamicsPtr = LeggedRobotDynamicsAD( pinocchioInterface, centroidalModelInfo, "dynamics", modelSettings )
        // Project:  problem.dynamicsPtr = CentroidalDynamics( pinocchioInterface, m, g )


        if ( implementation == Implementation::Project )
        {
            problem.dynamicsPtr = std::make_unique<CentroidalDynamics>( pinocchioInterface, centroidalModelInfo.robotMass, gravity );
            return;
        }

        problem.dynamicsPtr = std::make_unique<ocs2::legged_robot::LeggedRobotDynamicsAD>( pinocchioInterface, centroidalModelInfo, "dynamics", modelSettings );
    }


    // 2. Cost

    void setTrackingCost( ocs2::OptimalControlProblem &   problem,
                          const Eigen::MatrixXd &         stateWeight,
                          const Eigen::MatrixXd &         inputWeight,
                          const ocs2::CentroidalModelInfo & centroidalModelInfo,
                          const TerrainAwareReferenceManager & referenceManager,
                          const Eigen::Vector3d &         gravity,
                          Implementation                  implementation )
    {


        // Reference: contract:mpc-cost-selection
        // Companion: ../pseudocode/OptimalControlProblem.md#settrackingcost-pseudocode
        // pseudo-code:
        // Ocs2:            cost = LeggedRobotStateInputQuadraticCost( Q, R, centroidalModelInfo, referenceManager )
        // Project:  cost = QuadraticStateInputTrackingCost( Q, R, m, g, referenceManager )
        //
        // problem.costPtr->add( "baseTrackingCost", cost )


        if ( implementation == Implementation::Project )
        {
            problem.costPtr->add( "baseTrackingCost",
                                  std::make_unique<QuadraticStateInputTrackingCost>( stateWeight, inputWeight, centroidalModelInfo.robotMass, gravity, referenceManager ) );
            return;
        }

        problem.costPtr->add( "baseTrackingCost",
                              std::make_unique<ocs2::legged_robot::LeggedRobotStateInputQuadraticCost>( stateWeight, inputWeight, centroidalModelInfo, referenceManager ) );
    }


    // 3. Constraints

    std::unique_ptr<ocs2::EndEffectorKinematics<ocs2::scalar_t>> buildFootKinematics( const ocs2::PinocchioInterface &          pinocchioInterface,
                                                                                      const ocs2::CentroidalModelInfo &         centroidalModelInfo,
                                                                                      const ocs2::legged_robot::ModelSettings & modelSettings,
                                                                                      const std::string &                       footName )
    {


        // Reference: contract:mpc-foot-kinematics-adapter
        // Companion: ../pseudocode/OptimalControlProblem.md#buildfootkinematics-pseudocode
        // pseudo-code:
        // infoCppAd             = centroidalModelInfo.toCppAd()
        // pinocchioMappingCppAd = ocs2::CentroidalModelPinocchioMappingCppAd( infoCppAd )
        // velocityUpdate        = [ & ]( state, pinocchioInterfaceAd )
        //                         {
        //                             q = ocs2::centroidal_model::getGeneralizedCoordinates( state, infoCppAd )
        //                             ocs2::updateCentroidalDynamics( pinocchioInterfaceAd, infoCppAd, q )
        //                         }
        //
        // return std::make_unique<ocs2::PinocchioEndEffectorKinematicsCppAd>( pinocchioInterface, pinocchioMappingCppAd,
        //                                                                    { footName }, stateDim, inputDim,
        //                                                                    velocityUpdate, footName,
        //                                                                    modelFolderCppAd, recompileLibrariesCppAd,
        //                                                                    verboseCppAd )


        const ocs2::CentroidalModelInfoCppAd               infoCppAd = centroidalModelInfo.toCppAd();
        const ocs2::CentroidalModelPinocchioMappingCppAd pinocchioMappingCppAd( infoCppAd );

        auto velocityUpdate = [ &infoCppAd ]( const ocs2::ad_vector_t & state, ocs2::PinocchioInterfaceCppAd & pinocchioInterfaceAd )
        {
            const ocs2::ad_vector_t q = ocs2::centroidal_model::getGeneralizedCoordinates( state, infoCppAd );
            ocs2::updateCentroidalDynamics( pinocchioInterfaceAd, infoCppAd, q );
        };


        return std::make_unique<ocs2::PinocchioEndEffectorKinematicsCppAd>( pinocchioInterface, pinocchioMappingCppAd,
                                                                            std::vector<std::string>{ footName },
                                                                            centroidalModelInfo.stateDim, centroidalModelInfo.inputDim,
                                                                            velocityUpdate, footName,
                                                                            modelSettings.modelFolderCppAd, modelSettings.recompileLibrariesCppAd,
                                                                            modelSettings.verboseCppAd );
    }


    void setFrictionConeConstraint( ocs2::OptimalControlProblem &           problem,
                                    const TerrainAwareReferenceManager &    referenceManager,
                                    const ocs2::CentroidalModelInfo &       centroidalModelInfo,
                                    const OptimalControlProblemParameters & parameters,
                                    std::size_t                             contactIndex,
                                    const std::string &                     footName,
                                    Implementation                          implementation )
    {


        // Reference: contract:mpc-friction-registration
        // Companion: ../pseudocode/OptimalControlProblem.md#setfrictionconeconstraint-pseudocode
        // pseudo-code:
        // Ocs2:            frictionCone = FrictionConeConstraint( referenceManager, Config( mu, epsilon^2 ), contactIndex, centroidalModelInfo )
        // Project:  frictionCone = TerrainAlignedFrictionConeConstraint( referenceManager, ( mu, epsilon^2 ), contactIndex )
        //
        // penalty      = std::make_unique<ocs2::RelaxedBarrierPenalty>( ocs2::RelaxedBarrierPenalty::Config( w, delta ) )
        //
        // problem.softConstraintPtr->add( footName + "_frictionCone",
        //                                 std::make_unique<ocs2::StateInputSoftConstraint>( std::move( frictionCone ),
        //                                                                                   std::move( penalty ) ) )


        std::unique_ptr<ocs2::StateInputConstraint> frictionCone;
        if ( implementation == Implementation::Project )
        {
            frictionCone = std::make_unique<TerrainAlignedFrictionConeConstraint>( referenceManager, parameters.constraints, contactIndex );
        }
        else
        {
            frictionCone = std::make_unique<ocs2::legged_robot::FrictionConeConstraint>(
                               referenceManager,
                               ocs2::legged_robot::FrictionConeConstraint::Config( parameters.constraints.frictionCoefficient,
                                                                                   parameters.constraints.coneRegularization ),
                               contactIndex, centroidalModelInfo );
        }

        auto penalty = std::make_unique<ocs2::RelaxedBarrierPenalty>( ocs2::RelaxedBarrierPenalty::Config( parameters.frictionConePenalty.barrierWeight,
                                                                                                          parameters.frictionConePenalty.barrierRelaxation ) );


        problem.softConstraintPtr->add( footName + "_frictionCone",
                                        std::make_unique<ocs2::StateInputSoftConstraint>( std::move( frictionCone ), std::move( penalty ) ) );
    }


    void setContactConstraints( ocs2::OptimalControlProblem &                       problem,
                                TerrainAwareReferenceManager &                      referenceManager,
                                const ocs2::CentroidalModelInfo &                   centroidalModelInfo,
                                const ocs2::PinocchioInterface &                    pinocchioInterface,
                                const ocs2::EndEffectorKinematics<ocs2::scalar_t> & footKinematics,
                                double                                              positionErrorGain,
                                std::size_t                                         contactIndex,
                                const std::string &                                 footName,
                                Implementation                                      implementation )
    {


        // Reference: contract:mpc-contact-equality-selection
        // Companion: ../pseudocode/OptimalControlProblem.md#setcontactconstraints-pseudocode
        // pseudo-code:
        // zero-velocity configuration: b = 0, Av = I, Ax( 2, 2 ) = k_p when k_p != 0
        //
        // Ocs2:            ZeroForceConstraint, ZeroVelocityCppAd( configuration ), NormalVelocityCppAd
        // Project:  SwingFootZeroForceConstraint, StanceFootZeroVelocityConstraint( k_p ),
        //                  SwingFootVerticalVelocityConstraint( k_p )
        //
        // each added as footName + "_zeroForce", "_zeroVelocity", "_normalVelocity"


        if ( implementation == Implementation::Project )
        {
            problem.equalityConstraintPtr->add( footName + "_zeroForce",
                                                std::make_unique<SwingFootZeroForceConstraint>( referenceManager, contactIndex ) );
            problem.equalityConstraintPtr->add( footName + "_zeroVelocity",
                                                std::make_unique<StanceFootZeroVelocityConstraint>( referenceManager, pinocchioInterface, centroidalModelInfo.robotMass,
                                                                                                       positionErrorGain, contactIndex ) );
            problem.equalityConstraintPtr->add( footName + "_normalVelocity",
                                                std::make_unique<SwingFootVerticalVelocityConstraint>( referenceManager, pinocchioInterface, centroidalModelInfo.robotMass,
                                                                                                         positionErrorGain, contactIndex ) );
            return;
        }


        ocs2::legged_robot::EndEffectorLinearConstraint::Config zeroVelocityConfig;
        zeroVelocityConfig.b  = Eigen::VectorXd::Zero( 3 );
        zeroVelocityConfig.Av = Eigen::MatrixXd::Identity( 3, 3 );
        if ( positionErrorGain != 0.0 )
        {
            zeroVelocityConfig.Ax          = Eigen::MatrixXd::Zero( 3, 3 );
            zeroVelocityConfig.Ax( 2, 2 )  = positionErrorGain;
        }


        problem.equalityConstraintPtr->add( footName + "_zeroForce",
                                            std::make_unique<ocs2::legged_robot::ZeroForceConstraint>( referenceManager, contactIndex, centroidalModelInfo ) );

        problem.equalityConstraintPtr->add( footName + "_zeroVelocity",
                                            std::make_unique<ocs2::legged_robot::ZeroVelocityConstraintCppAd>( referenceManager, footKinematics, contactIndex,
                                                                                                               zeroVelocityConfig ) );

        problem.equalityConstraintPtr->add( footName + "_normalVelocity",
                                            std::make_unique<ocs2::legged_robot::NormalVelocityConstraintCppAd>( referenceManager, footKinematics, contactIndex ) );
    }


    // 4. Shared computation

    void setPreComputation( ocs2::OptimalControlProblem &             problem,
                            const ocs2::PinocchioInterface &          pinocchioInterface,
                            const ocs2::CentroidalModelInfo &         centroidalModelInfo,
                            TerrainAwareReferenceManager &            referenceManager,
                            const ocs2::legged_robot::ModelSettings & modelSettings )
    {


        // Reference: contract:mpc-precomputation-registration
        // Companion: ../pseudocode/OptimalControlProblem.md#setprecomputation-pseudocode
        // pseudo-code:
        // problem.preComputationPtr.reset( new ocs2::legged_robot::LeggedRobotPreComputation(
        //                                      pinocchioInterface, centroidalModelInfo,
        //                                      *referenceManager.getSwingTrajectoryPlanner(), modelSettings ) );


        problem.preComputationPtr = std::make_unique<ocs2::legged_robot::LeggedRobotPreComputation>( pinocchioInterface, centroidalModelInfo,
                                                                                                     *referenceManager.getSwingTrajectoryPlanner(),
                                                                                                     modelSettings );
    }


    // 5. Assembly

    ocs2::OptimalControlProblem buildOptimalControlProblem( const ocs2::PinocchioInterface &          pinocchioInterface,
                                                            const ocs2::CentroidalModelInfo &         centroidalModelInfo,
                                                            TerrainAwareReferenceManager &            referenceManager,
                                                            const ocs2::legged_robot::ModelSettings & modelSettings,
                                                            const OptimalControlProblemParameters &   parameters,
                                                            const ProblemImplementation &             implementation )
    {


        // Reference: contract:mpc-problem-assembly
        // Companion: ../pseudocode/OptimalControlProblem.md#buildoptimalcontrolproblem-pseudocode
        // pseudo-code:
        // ocs2::OptimalControlProblem problem
        //
        // setPredictionModel( problem, pinocchioInterface, centroidalModelInfo, modelSettings, g, implementation.predictionModel )
        // setTrackingCost( problem, Q, R, centroidalModelInfo, referenceManager, g, implementation.trackingCost )
        //
        // for i = 0, ..., 3 ( FL, FR, RL, RR ):
        //     footKinematics = buildFootKinematics( pinocchioInterface, centroidalModelInfo, modelSettings, foot_i )
        //     if touchdownWeight > 0:  problem.preJumpCost += TouchdownPositionCost( referenceManager, footKinematics, i, w_td )
        //     if isTerrainClearanceUsed:
        //         problem.stateSoftConstraint += RelaxedBarrier( w, delta ) on TerrainClearanceConstraint( referenceManager, footKinematics, i, d )
        //     if isRegionConstraintUsed:
        //         problem.preJumpSoftConstraint += RelaxedBarrier( w, delta ) on RegionPlacementConstraint( referenceManager, footKinematics, i, r_patch, m_edge )
        //     if isSwingCollisionUsed:
        //         for ( frame, r ) in ( foot_i, r_foot ), ( knee_i, r_knee ):
        //             problem.stateSoftConstraint += RelaxedBarrier( w, delta ) on SphereCollisionConstraint( referenceManager,
        //                 buildFootKinematics( ..., frame ), i, r, m_clr )
        //     setFrictionConeConstraint( problem, referenceManager, centroidalModelInfo, parameters, i, foot_i, implementation.frictionCone )
        //     setContactConstraints( problem, referenceManager, centroidalModelInfo, pinocchioInterface, *footKinematics,
        //                            positionErrorGain, i, foot_i, implementation.contactConstraints )
        //
        // setPreComputation( problem, pinocchioInterface, centroidalModelInfo, referenceManager, modelSettings )
        //
        // no final cost; the solver points problem.targetTrajectoriesPtr at the reference manager's targets


        ocs2::OptimalControlProblem problem;

        setPredictionModel( problem, pinocchioInterface, centroidalModelInfo, modelSettings, parameters.gravity, implementation.predictionModel );
        setTrackingCost( problem, parameters.stateWeight, parameters.inputWeight, centroidalModelInfo, referenceManager, parameters.gravity,
                         implementation.trackingCost );


        for ( std::size_t i = 0; i < centroidalModelInfo.numThreeDofContacts; i++ )
        {
            const std::string & footName = modelSettings.contactNames3DoF[ i ];

            const std::unique_ptr<ocs2::EndEffectorKinematics<ocs2::scalar_t>> footKinematics = buildFootKinematics( pinocchioInterface, centroidalModelInfo,
                                                                                                                    modelSettings, footName );

            if ( parameters.touchdownWeight > 0 )
                problem.preJumpCostPtr->add( footName + "_touchdown_xy", std::make_unique<TouchdownPositionCost>(
                    referenceManager, *footKinematics, i, parameters.touchdownWeight ) );
            if ( parameters.isTerrainClearanceUsed )
            {
                auto penalty = std::make_unique<ocs2::RelaxedBarrierPenalty>( ocs2::RelaxedBarrierPenalty::Config( parameters.terrainClearancePenalty.barrierWeight,
                                                                                                                  parameters.terrainClearancePenalty.barrierRelaxation ) );
                problem.stateSoftConstraintPtr->add( footName + "_terrain_clearance", std::make_unique<ocs2::StateSoftConstraint>(
                    std::make_unique<TerrainClearanceConstraint>( referenceManager, *footKinematics, i, parameters.terrainClearance ), std::move( penalty ) ) );
            }
            if ( parameters.isRegionConstraintUsed )
            {
                auto penalty = std::make_unique<ocs2::RelaxedBarrierPenalty>( ocs2::RelaxedBarrierPenalty::Config( parameters.regionPenalty.barrierWeight,
                                                                                                                  parameters.regionPenalty.barrierRelaxation ) );
                problem.preJumpSoftConstraintPtr->add( footName + "_foothold_region", std::make_unique<ocs2::StateSoftConstraint>(
                    std::make_unique<RegionPlacementConstraint>( referenceManager, *footKinematics, i, parameters.regionFootprintRadius,
                                                                 parameters.regionEdgeMargin ), std::move( penalty ) ) );
            }
            if ( parameters.isSwingCollisionUsed )
            {
                const std::array<std::pair<std::string, double>, 2> spheres = { std::make_pair( footName, parameters.footSphereRadius ),
                                                                                std::make_pair( parameters.kneeFrameNames.at( i ), parameters.kneeSphereRadius ) };
                for ( const auto & [ frameName, sphereRadius ] : spheres )
                {
                    const std::unique_ptr<ocs2::EndEffectorKinematics<ocs2::scalar_t>> sphereKinematics = buildFootKinematics( pinocchioInterface, centroidalModelInfo,
                                                                                                                              modelSettings, frameName );
                    auto penalty = std::make_unique<ocs2::RelaxedBarrierPenalty>( ocs2::RelaxedBarrierPenalty::Config( parameters.collisionPenalty.barrierWeight,
                                                                                                                      parameters.collisionPenalty.barrierRelaxation ) );
                    problem.stateSoftConstraintPtr->add( frameName + "_sdf_collision", std::make_unique<ocs2::StateSoftConstraint>(
                        std::make_unique<SphereCollisionConstraint>( referenceManager, *sphereKinematics, i, sphereRadius, parameters.collisionClearance ),
                        std::move( penalty ) ) );
                }
            }
            setFrictionConeConstraint( problem, referenceManager, centroidalModelInfo, parameters, i, footName, implementation.frictionCone );
            setContactConstraints( problem, referenceManager, centroidalModelInfo, pinocchioInterface, *footKinematics, modelSettings.positionErrorGain,
                                   i, footName, implementation.contactConstraints );
        }


        setPreComputation( problem, pinocchioInterface, centroidalModelInfo, referenceManager, modelSettings );


        return problem;
    }

}  // namespace terrain_aware_legged_mpc
