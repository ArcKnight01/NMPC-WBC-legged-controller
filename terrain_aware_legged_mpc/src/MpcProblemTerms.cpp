/**
Building-block path of the optimal control problem: OCS2 dynamics, cost and constraint classes whose values come from
this package's building blocks, interchangeable with OCS2's classes
*/

#include "terrain_aware_legged_mpc/MpcProblemTerms.hpp"

#include <pinocchio/fwd.hpp>

#include "terrain_aware_legged_mpc/CostManager.hpp"
#include "terrain_aware_legged_mpc/PredictionModel.hpp"


namespace terrain_aware_legged_mpc
{

    // 1. Derivatives

    Eigen::MatrixXd computeFiniteDifferenceJacobian( const std::function<Eigen::VectorXd( const Eigen::VectorXd & )> & function,
                                                     const Eigen::VectorXd &                                            point,
                                                     double                                                             step )
    {


        // Reference: contract:mpc-central-jacobian
        // Companion: ../pseudocode/MpcProblemTerms.md#computefinitedifferencejacobian-pseudocode
        // pseudo-code:
        // for each coordinate j of z:
        //     J[ :, j ] = ( g( z + eps * e_j ) - g( z - eps * e_j ) ) / ( 2 * eps )


        const Eigen::Index valueSize = function( point ).size();

        Eigen::MatrixXd jacobian( valueSize, point.size() );
        Eigen::VectorXd perturbedPoint = point;
        for ( Eigen::Index j = 0; j < point.size(); j++ )
        {
            perturbedPoint( j ) = point( j ) + step;
            const Eigen::VectorXd forwardValue = function( perturbedPoint );

            perturbedPoint( j ) = point( j ) - step;
            const Eigen::VectorXd backwardValue = function( perturbedPoint );

            perturbedPoint( j ) = point( j );
            jacobian.col( j ) = ( forwardValue - backwardValue ) / ( 2.0 * step );
        }


        return jacobian;
    }


    // 2. Prediction model

    CentroidalDynamics::CentroidalDynamics( const ocs2::PinocchioInterface & pinocchioInterface, double robotMass,
                                                                      const Eigen::Vector3d & gravity )
        : pinocchioInterface( pinocchioInterface ), robotMass( robotMass ), gravity( gravity )
    {
    }


    CentroidalDynamics * CentroidalDynamics::clone() const
    {
        return new CentroidalDynamics( *this ); // Traceability: interface-only
    }


    ocs2::vector_t CentroidalDynamics::computeFlowMap( ocs2::scalar_t /*time*/, const ocs2::vector_t & state, const ocs2::vector_t & input,
                                                                    const ocs2::PreComputation & /*preComputation*/ )
    {


        // pseudo-code:
        // xdot = buildStateDerivative( x, u, model, m, g )


        return buildStateDerivative( state, input, pinocchioInterface, robotMass, gravity );
    }


    ocs2::VectorFunctionLinearApproximation CentroidalDynamics::linearApproximation( ocs2::scalar_t time, const ocs2::vector_t & state,
                                                                                                  const ocs2::vector_t & input,
                                                                                                  const ocs2::PreComputation & preComputation )
    {


        // pseudo-code:
        // f = buildStateDerivative( x, u, model, m, g )
        // A = d f / dx,  B = d f / du        (computeFiniteDifferenceJacobian)


        ocs2::VectorFunctionLinearApproximation approximation;
        approximation.f  = computeFlowMap( time, state, input, preComputation );
        approximation.dfdx = computeFiniteDifferenceJacobian( [ & ]( const Eigen::VectorXd & x ) { return computeFlowMap( time, x, input, preComputation ); }, state );
        approximation.dfdu = computeFiniteDifferenceJacobian( [ & ]( const Eigen::VectorXd & u ) { return computeFlowMap( time, state, u, preComputation ); }, input );


        return approximation;
    }


    // 3. Cost

    QuadraticStateInputTrackingCost::QuadraticStateInputTrackingCost( const Eigen::MatrixXd & stateWeight, const Eigen::MatrixXd & inputWeight, double robotMass,
                                                          const Eigen::Vector3d & gravity, const TerrainAwareReferenceManager & referenceManager )
        : stateWeight( stateWeight ), inputWeight( inputWeight ), robotMass( robotMass ), gravity( gravity ), referenceManager( &referenceManager )
    {
    }


    QuadraticStateInputTrackingCost * QuadraticStateInputTrackingCost::clone() const
    {
        return new QuadraticStateInputTrackingCost( *this ); // Traceability: interface-only
    }


    std::pair<Eigen::VectorXd, Eigen::VectorXd> QuadraticStateInputTrackingCost::computeDeviations( ocs2::scalar_t time, const ocs2::vector_t & state,
                                                                                              const ocs2::vector_t & input,
                                                                                              const ocs2::TargetTrajectories & targetTrajectories ) const
    {


        // Reference: contract:mpc-tracking-deviations
        // Companion: ../pseudocode/MpcProblemTerms.md#computedeviations-pseudocode
        // pseudo-code:
        // c     = referenceManager.getContactFlags( t )
        // x_ref = targetTrajectories.getDesiredState( t )
        // u_ref = [ computeFootForceReference( c_i, N_st, m, g ) for each foot, 0 (12) ]
        // dx    = computeStateTrackingResidual( x, x_ref ),  du = computeInputTrackingResidual( u, u_ref )


        const ocs2::legged_robot::contact_flag_t contactFlags    = referenceManager->getContactFlags( time );
        const ContactFlags                       flags           = { contactFlags[ 0 ], contactFlags[ 1 ], contactFlags[ 2 ], contactFlags[ 3 ] };
        const int                                stanceFootCount = computeStanceFootCount( flags );

        Eigen::VectorXd inputReference = Eigen::VectorXd::Zero( input.size() );
        for ( std::size_t i = 0; i < 4; i++ )
        {
            inputReference.segment<3>( 3 * i ) = computeFootForceReference( flags[ i ], stanceFootCount, robotMass, gravity );
        }


        return { computeStateTrackingResidual( state, targetTrajectories.getDesiredState( time ) ),
                 computeInputTrackingResidual( input, inputReference ) };
    }


    ocs2::scalar_t QuadraticStateInputTrackingCost::getValue( ocs2::scalar_t time, const ocs2::vector_t & state, const ocs2::vector_t & input,
                                                        const ocs2::TargetTrajectories & targetTrajectories, const ocs2::PreComputation & /*preComputation*/ ) const
    {


        // pseudo-code:
        // l = computeTrackingStageCost( dx, du, Q, R )


        const auto [ stateDeviation, inputDeviation ] = computeDeviations( time, state, input, targetTrajectories );


        return computeTrackingStageCost( stateDeviation, inputDeviation, stateWeight, inputWeight );
    }


    ocs2::ScalarFunctionQuadraticApproximation QuadraticStateInputTrackingCost::getQuadraticApproximation( ocs2::scalar_t time, const ocs2::vector_t & state,
                                                                                                     const ocs2::vector_t & input,
                                                                                                     const ocs2::TargetTrajectories & targetTrajectories,
                                                                                                     const ocs2::PreComputation & /*preComputation*/ ) const
    {


        // Reference: contract:mpc-tracking-quadratic
        // Companion: ../pseudocode/MpcProblemTerms.md#mpc-tracking-quadratic-pseudocode
        // pseudo-code:
        // l = computeTrackingStageCost( dx, du, Q, R )
        // dl/dx = Q dx, dl/du = R du, d2l/dx2 = Q, d2l/du2 = R, d2l/dudx = 0


        const auto [ stateDeviation, inputDeviation ] = computeDeviations( time, state, input, targetTrajectories );

        ocs2::ScalarFunctionQuadraticApproximation approximation;
        approximation.f     = computeTrackingStageCost( stateDeviation, inputDeviation, stateWeight, inputWeight );
        approximation.dfdx  = stateWeight * stateDeviation;
        approximation.dfdu  = inputWeight * inputDeviation;
        approximation.dfdxx = stateWeight;
        approximation.dfduu = inputWeight;
        approximation.dfdux = Eigen::MatrixXd::Zero( input.size(), state.size() );


        return approximation;
    }


    // 4. Constraints

    TerrainAlignedFrictionConeConstraint::TerrainAlignedFrictionConeConstraint( const TerrainAwareReferenceManager & referenceManager,
                                                                              const ConstraintParameters & parameters, std::size_t contactIndex )
        : ocs2::StateInputConstraint( ocs2::ConstraintOrder::Quadratic ), referenceManager( &referenceManager ), parameters( parameters ),
          contactIndex( contactIndex )
    {
    }


    TerrainAlignedFrictionConeConstraint * TerrainAlignedFrictionConeConstraint::clone() const
    {
        return new TerrainAlignedFrictionConeConstraint( *this ); // Traceability: interface-only
    }


    bool TerrainAlignedFrictionConeConstraint::isActive( ocs2::scalar_t time ) const
    {
        return referenceManager->getContactFlags( time )[ contactIndex ];
    }


    std::size_t TerrainAlignedFrictionConeConstraint::getNumConstraints( ocs2::scalar_t /*time*/ ) const
    {
        return 1; // Traceability: interface-only
    }


    ocs2::vector_t TerrainAlignedFrictionConeConstraint::getValue( ocs2::scalar_t time, const ocs2::vector_t & /*state*/, const ocs2::vector_t & input,
                                                                  const ocs2::PreComputation & /*preComputation*/ ) const
    {


        // Reference: eq:mpc-friction-cone, eq:mpc-contact-frame-force
        // pseudo-code:
        // n_i  = referenceManager.getContactNormal( i, t )               (eq:mpc-contact-normal)
        // R_WC = buildContactFrame( x axis of W, n_i )                  (eq:mpc-contact-frame-force)
        // h_i  = computeFrictionConeValue( expressContactForceInContactFrame( R_WC, f_i ), mu, epsilon^2 )


        const Eigen::Matrix3d contactFrame      = buildContactFrame( Eigen::Vector3d::UnitX(), referenceManager->getContactNormal( contactIndex, time ) );
        const Eigen::Vector3d contactFrameForce = expressContactForceInContactFrame( contactFrame, input.segment<3>( 3 * contactIndex ) );


        return ( ocs2::vector_t( 1 ) << computeFrictionConeValue( contactFrameForce, getFrictionCoefficient( parameters ),
                                                                  parameters.coneRegularization ) ).finished();
    }


    ocs2::VectorFunctionLinearApproximation TerrainAlignedFrictionConeConstraint::getLinearApproximation( ocs2::scalar_t time, const ocs2::vector_t & state,
                                                                                                         const ocs2::vector_t & input,
                                                                                                         const ocs2::PreComputation & preComputation ) const
    {

        // Reference: contract:mpc-friction-cone-linear-approximation
        // pseudo-code:
        // Evaluate the quadratic approximation and return its value and first derivatives only.


        const ocs2::VectorFunctionQuadraticApproximation quadratic = getQuadraticApproximation( time, state, input, preComputation );
        ocs2::VectorFunctionLinearApproximation          approximation;
        approximation.f    = quadratic.f;
        approximation.dfdx = quadratic.dfdx;
        approximation.dfdu = quadratic.dfdu;


        return approximation;
    }


    ocs2::VectorFunctionQuadraticApproximation TerrainAlignedFrictionConeConstraint::getQuadraticApproximation( ocs2::scalar_t time, const ocs2::vector_t & state,
                                                                                                               const ocs2::vector_t & input,
                                                                                                               const ocs2::PreComputation & /*preComputation*/ ) const
    {

        // Reference: contract:mpc-friction-cone-quadratic-approximation
        // pseudo-code:
        // n_i = referenceManager.getContactNormal( i, t ),  R_WC = buildContactFrame( x axis of W, n_i ),  f_C = R_WC^T f_i
        // h = computeFrictionConeValue( f_C ),  dh/df_i = R_WC dh/df_C,  d2h/df_i2 = R_WC d2h/df_C2 R_WC^T,  x terms 0


        const Eigen::Matrix3d contactFrame      = buildContactFrame( Eigen::Vector3d::UnitX(), referenceManager->getContactNormal( contactIndex, time ) );
        const Eigen::Vector3d contactFrameForce = expressContactForceInContactFrame( contactFrame, input.segment<3>( 3 * contactIndex ) );
        const double          mu                = getFrictionCoefficient( parameters );


        ocs2::VectorFunctionQuadraticApproximation approximation;
        approximation.f    = ( ocs2::vector_t( 1 ) << computeFrictionConeValue( contactFrameForce, mu, parameters.coneRegularization ) ).finished();
        approximation.dfdx = Eigen::MatrixXd::Zero( 1, state.size() );
        approximation.dfdu = Eigen::MatrixXd::Zero( 1, input.size() );
        approximation.dfdu.middleCols<3>( 3 * contactIndex ) = ( contactFrame * computeFrictionConeGradient( contactFrameForce, mu, parameters.coneRegularization ) ).transpose();

        Eigen::MatrixXd inputHessian = Eigen::MatrixXd::Zero( input.size(), input.size() );
        inputHessian.block<3, 3>( 3 * contactIndex, 3 * contactIndex ) = contactFrame * computeFrictionConeHessian( contactFrameForce, parameters.coneRegularization ) * contactFrame.transpose();
        approximation.dfdxx.emplace_back( Eigen::MatrixXd::Zero( state.size(), state.size() ) );
        approximation.dfdux.emplace_back( Eigen::MatrixXd::Zero( input.size(), state.size() ) );
        approximation.dfduu.emplace_back( inputHessian );


        return approximation;
    }


    SwingFootZeroForceConstraint::SwingFootZeroForceConstraint( const TerrainAwareReferenceManager & referenceManager, std::size_t contactIndex )
        : ocs2::StateInputConstraint( ocs2::ConstraintOrder::Linear ), referenceManager( &referenceManager ), contactIndex( contactIndex )
    {
    }


    SwingFootZeroForceConstraint * SwingFootZeroForceConstraint::clone() const
    {
        return new SwingFootZeroForceConstraint( *this ); // Traceability: interface-only
    }


    bool SwingFootZeroForceConstraint::isActive( ocs2::scalar_t time ) const
    {
        return !referenceManager->getContactFlags( time )[ contactIndex ];
    }


    std::size_t SwingFootZeroForceConstraint::getNumConstraints( ocs2::scalar_t /*time*/ ) const
    {
        return 3; // Traceability: interface-only
    }


    ocs2::vector_t SwingFootZeroForceConstraint::getValue( ocs2::scalar_t /*time*/, const ocs2::vector_t & /*state*/, const ocs2::vector_t & input,
                                                               const ocs2::PreComputation & /*preComputation*/ ) const
    {


        // Reference: contract:mpc-swing-force-adapter
        // Companion: ../pseudocode/MpcProblemTerms.md#mpc-swing-force-adapter-pseudocode
        // pseudo-code:
        // r_i = computeZeroForceResidual( f_i )


        return computeZeroForceResidual( input.segment<3>( 3 * contactIndex ) );
    }


    ocs2::VectorFunctionLinearApproximation SwingFootZeroForceConstraint::getLinearApproximation( ocs2::scalar_t time, const ocs2::vector_t & state,
                                                                                                      const ocs2::vector_t & input,
                                                                                                      const ocs2::PreComputation & preComputation ) const
    {


        // pseudo-code:
        // dr/du = selection of f_i (exact), dr/dx = 0


        ocs2::VectorFunctionLinearApproximation approximation;
        approximation.f    = getValue( time, state, input, preComputation );
        approximation.dfdx = Eigen::MatrixXd::Zero( 3, state.size() );
        approximation.dfdu = Eigen::MatrixXd::Zero( 3, input.size() );
        approximation.dfdu.block<3, 3>( 0, 3 * contactIndex ).setIdentity();


        return approximation;
    }


    StanceFootZeroVelocityConstraint::StanceFootZeroVelocityConstraint( const TerrainAwareReferenceManager & referenceManager,
                                                                              const ocs2::PinocchioInterface & pinocchioInterface, double robotMass,
                                                                              double positionErrorGain, std::size_t contactIndex )
        : ocs2::StateInputConstraint( ocs2::ConstraintOrder::Linear ), referenceManager( &referenceManager ), pinocchioInterface( pinocchioInterface ),
          robotMass( robotMass ), positionErrorGain( positionErrorGain ), contactIndex( contactIndex )
    {
    }


    StanceFootZeroVelocityConstraint * StanceFootZeroVelocityConstraint::clone() const
    {
        return new StanceFootZeroVelocityConstraint( *this ); // Traceability: interface-only
    }


    bool StanceFootZeroVelocityConstraint::isActive( ocs2::scalar_t time ) const
    {
        return referenceManager->getContactFlags( time )[ contactIndex ];
    }


    std::size_t StanceFootZeroVelocityConstraint::getNumConstraints( ocs2::scalar_t /*time*/ ) const
    {
        return 3; // Traceability: interface-only
    }


    ocs2::vector_t StanceFootZeroVelocityConstraint::getValue( ocs2::scalar_t /*time*/, const ocs2::vector_t & state, const ocs2::vector_t & input,
                                                                  const ocs2::PreComputation & /*preComputation*/ ) const
    {


        // Reference: contract:mpc-stance-velocity-adapter
        // Companion: ../pseudocode/MpcProblemTerms.md#mpc-stance-velocity-adapter-pseudocode
        // pseudo-code:
        // q    = getConfigurationFromCentroidalState( x )
        // qdot = buildGeneralizedVelocityFromCentroidalState( x, u, model, m )
        // r_i  = computeZeroVelocityResidual( computeFootJacobian( model, q, i ), qdot )
        // r_i,z += k_p * FK_i( q )_z


        const Eigen::VectorXd generalizedConfiguration = getConfigurationFromCentroidalState( state );
        const Eigen::VectorXd generalizedVelocity      = buildGeneralizedVelocityFromCentroidalState( state, input, pinocchioInterface, robotMass );

        Eigen::Vector3d residual = computeZeroVelocityResidual( computeFootJacobian( pinocchioInterface, generalizedConfiguration, contactIndex ),
                                                                generalizedVelocity );

        if ( positionErrorGain != 0.0 )
        {
            residual( 2 ) += positionErrorGain * computeFootPositions( pinocchioInterface, generalizedConfiguration )[ contactIndex ].z();
        }


        return residual;
    }


    ocs2::VectorFunctionLinearApproximation StanceFootZeroVelocityConstraint::getLinearApproximation( ocs2::scalar_t time, const ocs2::vector_t & state,
                                                                                                         const ocs2::vector_t & input,
                                                                                                         const ocs2::PreComputation & preComputation ) const
    {

        // Reference: contract:mpc-stance-velocity-linear-approximation
        // pseudo-code:
        // dr/dx, dr/du by finite differences


        ocs2::VectorFunctionLinearApproximation approximation;
        approximation.f    = getValue( time, state, input, preComputation );
        approximation.dfdx = computeFiniteDifferenceJacobian( [ & ]( const Eigen::VectorXd & x ) { return getValue( time, x, input, preComputation ); }, state );
        approximation.dfdu = computeFiniteDifferenceJacobian( [ & ]( const Eigen::VectorXd & u ) { return getValue( time, state, u, preComputation ); }, input );


        return approximation;
    }


    SwingFootVerticalVelocityConstraint::SwingFootVerticalVelocityConstraint( TerrainAwareReferenceManager & referenceManager,
                                                                                  const ocs2::PinocchioInterface & pinocchioInterface, double robotMass,
                                                                                  double positionErrorGain, std::size_t contactIndex )
        : ocs2::StateInputConstraint( ocs2::ConstraintOrder::Linear ), referenceManager( &referenceManager ), pinocchioInterface( pinocchioInterface ),
          robotMass( robotMass ), positionErrorGain( positionErrorGain ), contactIndex( contactIndex )
    {
    }


    SwingFootVerticalVelocityConstraint * SwingFootVerticalVelocityConstraint::clone() const
    {
        return new SwingFootVerticalVelocityConstraint( *this ); // Traceability: interface-only
    }


    bool SwingFootVerticalVelocityConstraint::isActive( ocs2::scalar_t time ) const
    {
        return !referenceManager->getContactFlags( time )[ contactIndex ];
    }


    std::size_t SwingFootVerticalVelocityConstraint::getNumConstraints( ocs2::scalar_t /*time*/ ) const
    {
        return 1; // Traceability: interface-only
    }


    ocs2::vector_t SwingFootVerticalVelocityConstraint::getValue( ocs2::scalar_t time, const ocs2::vector_t & state, const ocs2::vector_t & input,
                                                                    const ocs2::PreComputation & /*preComputation*/ ) const
    {


        // Reference: contract:mpc-swing-velocity-adapter
        // Companion: ../pseudocode/MpcProblemTerms.md#mpc-swing-velocity-adapter-pseudocode
        // pseudo-code:
        // v_i    = computeFootJacobian( model, q, i ) * buildGeneralizedVelocityFromCentroidalState( x, u, model, m )
        // v_ref  = ( 0, 0, referenceManager.getSwingHeightRateReference( i, t ) )      (OCS2's spline or our swing curve)
        // r_i    = computeNormalVelocityResidual( v_i, v_ref, z )
        // r_i   += k_p * ( FK_i( q )_z - referenceManager.getSwingHeightReference( i, t ) )


        const Eigen::VectorXd generalizedConfiguration = getConfigurationFromCentroidalState( state );
        const Eigen::VectorXd generalizedVelocity      = buildGeneralizedVelocityFromCentroidalState( state, input, pinocchioInterface, robotMass );
        const Eigen::Vector3d footVelocity             = computeFootJacobian( pinocchioInterface, generalizedConfiguration, contactIndex ) * generalizedVelocity;
        const Eigen::Vector3d referenceFootVelocity( 0.0, 0.0, referenceManager->getSwingHeightRateReference( contactIndex, time ) );

        double residual = computeNormalVelocityResidual( footVelocity, referenceFootVelocity, Eigen::Vector3d::UnitZ() );

        if ( positionErrorGain != 0.0 )
        {
            const double footHeight = computeFootPositions( pinocchioInterface, generalizedConfiguration )[ contactIndex ].z();
            residual += positionErrorGain * ( footHeight - referenceManager->getSwingHeightReference( contactIndex, time ) );
        }


        return ( ocs2::vector_t( 1 ) << residual ).finished();
    }


    ocs2::VectorFunctionLinearApproximation SwingFootVerticalVelocityConstraint::getLinearApproximation( ocs2::scalar_t time, const ocs2::vector_t & state,
                                                                                                           const ocs2::vector_t & input,
                                                                                                           const ocs2::PreComputation & preComputation ) const
    {


        // pseudo-code:
        // dr/dx, dr/du by finite differences


        ocs2::VectorFunctionLinearApproximation approximation;
        approximation.f    = getValue( time, state, input, preComputation );
        approximation.dfdx = computeFiniteDifferenceJacobian( [ & ]( const Eigen::VectorXd & x ) { return getValue( time, x, input, preComputation ); }, state );
        approximation.dfdu = computeFiniteDifferenceJacobian( [ & ]( const Eigen::VectorXd & u ) { return getValue( time, state, u, preComputation ); }, input );


        return approximation;
    }

}  // namespace terrain_aware_legged_mpc
