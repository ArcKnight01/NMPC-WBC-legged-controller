/**
Assembly of the OCS2 optimal control problem from the prediction model, the cost and the constraints. Each term is
OCS2's class or the building-block class of BuildingBlockTerms.hpp, chosen by ProblemImplementation.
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

#include "terrain_aware_legged_mpc/BuildingBlockTerms.hpp"


namespace terrain_aware_legged_mpc
{

    /**
     * Pre-jump XY touchdown cost of one foot. SQP calls a StateCost at the pre-jump state and the exact annotated
     * event time, so the cost is active only at that leg's touchdown event with an accepted foothold.
     */
    class TouchdownPositionCost final : public ocs2::StateCost
    {
        using Kinematics = ocs2::EndEffectorKinematics<ocs2::scalar_t>;

        public:
            /**
             * @param manager  Reference manager holding the accepted footholds (outlives the cost).
             * @param foot     Foot-centre kinematics; cloned.
             * @param index    Leg index, FL, FR, RL, RR.
             * @param w        Weight, cost/m^2.
             */
            TouchdownPositionCost( const TerrainAwareReferenceManager & manager, const Kinematics & foot, size_t index, double w )
                : references( manager ), kinematics( foot.clone() ), leg( index ), weight( w )
            {
            }

            TouchdownPositionCost * clone() const override
            {
                return new TouchdownPositionCost( references, *kinematics, leg, weight );
            }

            bool isActive( double time ) const override
            {
                return references.getTouchdownTarget( leg, time ).has_value();
            }

            double getValue( double time, const ocs2::vector_t & state, const ocs2::TargetTrajectories &, const ocs2::PreComputation & ) const override
            {


                // pseudo-code:
                // target = references.getTouchdownTarget( leg, t )        (none: zero cost)
                // phi    = 0.5 w | p_xy( x ) - target |^2                (foot centre, odom, m)


                const std::optional<Eigen::Vector2d> target = references.getTouchdownTarget( leg, time );
                if ( !target )
                {
                    return 0.0;
                }


                return 0.5 * weight * ( kinematics->getPosition( state ).front().head<2>() - *target ).squaredNorm();
            }

            ocs2::ScalarFunctionQuadraticApproximation getQuadraticApproximation( double time, const ocs2::vector_t & state,
                                                                                  const ocs2::TargetTrajectories &,
                                                                                  const ocs2::PreComputation & ) const override
            {


                // pseudo-code:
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
            const TerrainAwareReferenceManager & references;
            std::unique_ptr<Kinematics>          kinematics;
            size_t                               leg;
            double                               weight;    // cost/m^2
    };


    /**
     * Swing-foot clearance above the terrain plane of one foot (the "Terrain Clearance" box; ConstraintsManager's
     * computeSwingClearanceValue). Active in the middle of each planned swing (phase margin at both ends); soft, through a
     * relaxed barrier.
     */
    class TerrainClearanceConstraint final : public ocs2::StateConstraint
    {
        using Kinematics = ocs2::EndEffectorKinematics<ocs2::scalar_t>;

        static constexpr double SWING_PHASE_MARGIN = 0.2;    // swing-phase fraction at each end without clearance (lift-off and touchdown are on the ground)

        public:
            /**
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

            TerrainClearanceConstraint * clone() const override
            {
                return new TerrainClearanceConstraint( references, *kinematics, leg, minimumClearance );
            }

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

            size_t getNumConstraints( double ) const override
            {
                return 1;
            }

            ocs2::vector_t getValue( double, const ocs2::vector_t & state, const ocs2::PreComputation & ) const override
            {


                // pseudo-code:
                // p = FK_i( x )                                         (foot centre, W)
                // h = computeSwingClearanceValue( p, computeTerrainHeightAtPosition( plane, p_xy ), d )        (feasible when h >= 0)


                const Eigen::Vector3d position = kinematics->getPosition( state ).front();
                const TerrainPlane    plane    = references.getTerrainPlane();


                return ocs2::vector_t::Constant( 1, computeSwingClearanceValue( position, computeTerrainHeightAtPosition( plane, position.head<2>() ),
                                                                                minimumClearance ) );
            }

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
            TerrainClearanceConstraint( const TerrainClearanceConstraint & other )
                : ocs2::StateConstraint( other ), references( other.references ), kinematics( other.kinematics->clone() ), leg( other.leg ),
                  minimumClearance( other.minimumClearance )
            {
            }

            const TerrainAwareReferenceManager & references;
            std::unique_ptr<Kinematics>          kinematics;
            size_t                               leg;
            double                               minimumClearance;    // m, d
    };


    /**
     * Foot-placement constraint of one foot in its convex support region (foothold_mode convex_region; Grandia et al.,
     * Sec. IV-C). A pre-jump state constraint: active only at the leg's touchdown event with an accepted foothold that
     * carries a region; soft, through a relaxed barrier.
     */
    class RegionPlacementConstraint final : public ocs2::StateConstraint
    {
        using Kinematics = ocs2::EndEffectorKinematics<ocs2::scalar_t>;

        public:
            /**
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

            RegionPlacementConstraint * clone() const override
            {
                return new RegionPlacementConstraint( *this );
            }

            bool isActive( double time ) const override
            {
                return references.getTouchdownRegion( leg, time ).has_value();
            }

            size_t getNumConstraints( double time ) const override
            {
                const std::optional<FootholdRegion> region = references.getTouchdownRegion( leg, time );
                return region ? region->vertices.size() : 0;
            }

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
            RegionPlacementConstraint( const RegionPlacementConstraint & other )
                : ocs2::StateConstraint( other ), references( other.references ), kinematics( other.kinematics->clone() ), leg( other.leg ),
                  radius( other.radius ), margin( other.margin )
            {
            }

            const TerrainAwareReferenceManager & references;
            std::unique_ptr<Kinematics>          kinematics;
            size_t                               leg;
            double                               radius;    // m, r_patch
            double                               margin;    // m, m_edge
    };


    /**
     * Collision avoidance of one sphere (foot or knee) of a swing leg against the signed distance field (Grandia et
     * al., Sec. IV-D). Active in the middle of each planned swing of the leg and only while an SDF is set; rows are
     * dropped where the sphere centre is outside the field (unknown is not clear, and is not treated as free).
     */
    class SphereCollisionConstraint final : public ocs2::StateConstraint
    {
        using Kinematics = ocs2::EndEffectorKinematics<ocs2::scalar_t>;

        static constexpr double SWING_PHASE_MARGIN = 0.2;    // as TerrainClearanceConstraint: lift-off and touchdown are on the ground

        public:
            /**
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

            SphereCollisionConstraint * clone() const override
            {
                return new SphereCollisionConstraint( *this );
            }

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

            size_t getNumConstraints( double ) const override
            {
                return 1;
            }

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
            SphereCollisionConstraint( const SphereCollisionConstraint & other )
                : ocs2::StateConstraint( other ), references( other.references ), kinematics( other.kinematics->clone() ), leg( other.leg ),
                  radius( other.radius ), minimumClearance( other.minimumClearance )
            {
            }

            const TerrainAwareReferenceManager & references;
            std::unique_ptr<Kinematics>          kinematics;
            size_t                               leg;
            double                               radius;              // m, r_l
            double                               minimumClearance;    // m, m_clr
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
        // BuildingBlocks:  problem.dynamicsPtr = BuildingBlockCentroidalDynamics( pinocchioInterface, m, g )


        if ( implementation == Implementation::BuildingBlocks )
        {
            problem.dynamicsPtr = std::make_unique<BuildingBlockCentroidalDynamics>( pinocchioInterface, centroidalModelInfo.robotMass, gravity );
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
        // BuildingBlocks:  cost = BuildingBlockTrackingCost( Q, R, m, g, referenceManager )
        //
        // problem.costPtr->add( "baseTrackingCost", cost )


        if ( implementation == Implementation::BuildingBlocks )
        {
            problem.costPtr->add( "baseTrackingCost",
                                  std::make_unique<BuildingBlockTrackingCost>( stateWeight, inputWeight, centroidalModelInfo.robotMass, gravity, referenceManager ) );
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
        // BuildingBlocks:  frictionCone = BuildingBlockFrictionConeConstraint( referenceManager, ( mu, epsilon^2 ), contactIndex )
        //
        // penalty      = std::make_unique<ocs2::RelaxedBarrierPenalty>( ocs2::RelaxedBarrierPenalty::Config( w, delta ) )
        //
        // problem.softConstraintPtr->add( footName + "_frictionCone",
        //                                 std::make_unique<ocs2::StateInputSoftConstraint>( std::move( frictionCone ),
        //                                                                                   std::move( penalty ) ) )


        std::unique_ptr<ocs2::StateInputConstraint> frictionCone;
        if ( implementation == Implementation::BuildingBlocks )
        {
            frictionCone = std::make_unique<BuildingBlockFrictionConeConstraint>( referenceManager, parameters.constraints, contactIndex );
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
        // BuildingBlocks:  BuildingBlockZeroForceConstraint, BuildingBlockZeroVelocityConstraint( k_p ),
        //                  BuildingBlockNormalVelocityConstraint( k_p )
        //
        // each added as footName + "_zeroForce", "_zeroVelocity", "_normalVelocity"


        if ( implementation == Implementation::BuildingBlocks )
        {
            problem.equalityConstraintPtr->add( footName + "_zeroForce",
                                                std::make_unique<BuildingBlockZeroForceConstraint>( referenceManager, contactIndex ) );
            problem.equalityConstraintPtr->add( footName + "_zeroVelocity",
                                                std::make_unique<BuildingBlockZeroVelocityConstraint>( referenceManager, pinocchioInterface, centroidalModelInfo.robotMass,
                                                                                                       positionErrorGain, contactIndex ) );
            problem.equalityConstraintPtr->add( footName + "_normalVelocity",
                                                std::make_unique<BuildingBlockNormalVelocityConstraint>( referenceManager, pinocchioInterface, centroidalModelInfo.robotMass,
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
