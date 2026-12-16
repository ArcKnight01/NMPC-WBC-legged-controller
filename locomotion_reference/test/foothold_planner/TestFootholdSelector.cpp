/**
Unit tests of FootholdSelector::solveFoothold and computeSwingApexHeight
*/

#include <gtest/gtest.h>

#include <limits>

#include "locomotion_reference/foothold_planner/FootholdSelector.hpp"
#include "locomotion_reference/swing_leg_controller/SwingTrajectory.hpp"


namespace
{

    // Tolerance for heights stored as float in the map
    constexpr double HEIGHT_TOLERANCE = 1e-6;

    // Tolerance for positions computed from cell indices
    constexpr double POSITION_TOLERANCE = 1e-9;

    // Tolerance for normal components computed from heights stored as float
    constexpr double NORMAL_TOLERANCE = 1e-5;

    const float UNKNOWN = std::numeric_limits<float>::quiet_NaN();


    // 30 x 30 cells of 5 cm, cell ( 0, 0 ) centred at the world origin
    constexpr double FOOTHOLD_RESOLUTION = 0.05;
    constexpr int    FOOTHOLD_SIZE       = 30;


    /**
     * Build the step elevation. 4 cm box: cells with centre x >= 0.50 m are 0.04 m high, so the edge lies at x = 0.475 m
     *
     * @return  Elevation, FOOTHOLD_SIZE x FOOTHOLD_SIZE cells, m.
     */
    Eigen::MatrixXf buildStepElevation()
    {
        Eigen::MatrixXf elevation = Eigen::MatrixXf::Zero( FOOTHOLD_SIZE, FOOTHOLD_SIZE );
        elevation.bottomRows( FOOTHOLD_SIZE - 10 ).setConstant( 0.04f );


        return elevation;
    }


    /**
     * Build the foothold test map from an elevation layer, with no variance or traversability layer.
     *
     * @param elevation  Height per cell, m.
     * @return           The map, cell ( 0, 0 ) centred at the world origin, FOOTHOLD_RESOLUTION cells.
     */
    locomotion_reference::TerrainMap buildFootholdMap( const Eigen::MatrixXf & elevation )
    {
        return locomotion_reference::TerrainMap( Eigen::Vector2d::Zero(), FOOTHOLD_RESOLUTION, elevation, Eigen::MatrixXf(), Eigen::MatrixXf() );
    }


    // 2 cm cells, x from 0 to 0.78 m, y from -0.2 to 0.18 m, for the swing height tests
    constexpr double SWING_RESOLUTION = 0.02;
    constexpr int    SWING_ROWS       = 40;
    constexpr int    SWING_COLS       = 20;


    /**
     * Build the swing test map. heights of the swing test map: 0 everywhere except cells with centre x in
     * [ boxStart, boxEnd ], which get boxHeight
     *
     * @param boxStart   Smallest cell centre x of the box, m.
     * @param boxEnd     Largest cell centre x of the box, m.
     * @param boxHeight  Height of the box, m.
     * @return           The map.
     */
    locomotion_reference::TerrainMap buildSwingMap( double boxStart, double boxEnd, float boxHeight )
    {
        Eigen::MatrixXf elevation = Eigen::MatrixXf::Zero( SWING_ROWS, SWING_COLS );

        for ( int i = 0; i < SWING_ROWS; ++i )
        {
            const double x = i * SWING_RESOLUTION;

            if ( x >= boxStart - 1e-9 && x <= boxEnd + 1e-9 )
            {
                elevation.row( i ).setConstant( boxHeight );
            }
        }


        return locomotion_reference::TerrainMap( Eigen::Vector2d( 0.0, -0.2 ), SWING_RESOLUTION, elevation, Eigen::MatrixXf(), Eigen::MatrixXf() );
    }


    /**
     * Compute the smallest gap between the swing curve and the terrain (plus footHeightOffset) over s in
     * [ firstProgress, lastProgress ]
     *
     * @param terrain           Height map, world frame.
     * @param start             Lift-off foot position, world, m.
     * @param end               Touchdown foot position, world, m.
     * @param swingHeight       Apex height of the swing curve, m.
     * @param footHeightOffset  Foot frame height above the contact point, m.
     * @param firstProgress     First swing progress checked.
     * @param lastProgress      Last swing progress checked.
     * @return                  Smallest gap, m; infinite when no sample has a known terrain height.
     */
    double computeMinimumGap( const locomotion_reference::TerrainMap & terrain,
                              const Eigen::Vector3d &                  start,
                              const Eigen::Vector3d &                  end,
                              double                                   swingHeight,
                              double                                   footHeightOffset,
                              double                                   firstProgress,
                              double                                   lastProgress )
    {
        const locomotion_reference::SwingTrajectory trajectory( 0.0 );
        const int                                   sampleCount = 2001;
        double                                      minimumGap  = std::numeric_limits<double>::infinity();

        for ( int k = 0; k < sampleCount; ++k )
        {
            const double                              s         = firstProgress + ( lastProgress - firstProgress ) * k / ( sampleCount - 1 );
            const locomotion_reference::FootReference reference = trajectory.computeFootReference( start, end, s, 1.0, swingHeight );
            const std::optional<double>               ground    = terrain.computeElevation( reference.position.head<2>() );

            if ( ground )
            {
                minimumGap = std::min( minimumGap, reference.position.z() - ( *ground + footHeightOffset ) );
            }
        }


        return minimumGap;
    }

}


// ---------------------------------------------------------------- solveFoothold

TEST( FootholdSelector, FlatMapKeepsTheNominalFootholdAndSetsItsHeight )
{
    locomotion_reference::FootholdSelectorParameters parameters;
    parameters.footHeightOffset = 0.02;
    const locomotion_reference::FootholdSelector selector( parameters );
    const locomotion_reference::TerrainMap       terrain = buildFootholdMap( Eigen::MatrixXf::Constant( FOOTHOLD_SIZE, FOOTHOLD_SIZE, 0.3f ) );

    const Eigen::Vector2d                     nominal( 0.512, 0.437 );
    const locomotion_reference::FootholdResult result = selector.solveFoothold( nominal, terrain, std::nullopt, -1.0 );

    EXPECT_TRUE( result.isFromMap );
    EXPECT_NEAR( result.position.x(), nominal.x(), POSITION_TOLERANCE );
    EXPECT_NEAR( result.position.y(), nominal.y(), POSITION_TOLERANCE );
    EXPECT_NEAR( result.position.z(), 0.32, HEIGHT_TOLERANCE );
    EXPECT_NEAR( result.cost, 2.0, HEIGHT_TOLERANCE );    // no traversability or variance layer: w_t q_missing + w_v P_missing = 1 + 1
    EXPECT_NEAR( result.normal.x(), 0.0, NORMAL_TOLERANCE );
    EXPECT_NEAR( result.normal.y(), 0.0, NORMAL_TOLERANCE );
    EXPECT_NEAR( result.normal.z(), 1.0, NORMAL_TOLERANCE );
}


TEST( FootholdSelector, NominalOnTheLowSideOfAStepEdgeMovesOffTheEdgeDownwards )
{
    // default parameters; edge at x = 0.475, nominal 1.5 cm before it
    const locomotion_reference::FootholdSelector selector( locomotion_reference::FootholdSelectorParameters{} );
    const locomotion_reference::TerrainMap       terrain = buildFootholdMap( buildStepElevation() );

    const locomotion_reference::FootholdResult result = selector.solveFoothold( Eigen::Vector2d( 0.46, 0.70 ), terrain, std::nullopt, -1.0 );

    EXPECT_TRUE( result.isFromMap );
    EXPECT_NEAR( result.position.x(), 0.40, POSITION_TOLERANCE );
    EXPECT_NEAR( result.position.y(), 0.70, POSITION_TOLERANCE );
    EXPECT_NEAR( result.position.z(), 0.0, HEIGHT_TOLERANCE );

    const std::optional<double> spread = terrain.computeElevationSpread( result.position.head<2>(), 0.05 );
    ASSERT_TRUE( spread.has_value() );
    EXPECT_LT( *spread, 0.015 );
}


TEST( FootholdSelector, NominalOnTheHighSideOfAStepEdgeMovesOntoTheBox )
{
    // default parameters; edge at x = 0.475, nominal 1.5 cm past it
    const locomotion_reference::FootholdSelector selector( locomotion_reference::FootholdSelectorParameters{} );
    const locomotion_reference::TerrainMap       terrain = buildFootholdMap( buildStepElevation() );

    const locomotion_reference::FootholdResult result = selector.solveFoothold( Eigen::Vector2d( 0.49, 0.70 ), terrain, std::nullopt, -1.0 );

    EXPECT_TRUE( result.isFromMap );
    EXPECT_NEAR( result.position.x(), 0.55, POSITION_TOLERANCE );
    EXPECT_NEAR( result.position.y(), 0.70, POSITION_TOLERANCE );
    EXPECT_NEAR( result.position.z(), 0.04, HEIGHT_TOLERANCE );

    const std::optional<double> spread = terrain.computeElevationSpread( result.position.head<2>(), 0.05 );
    ASSERT_TRUE( spread.has_value() );
    EXPECT_LT( *spread, 0.015 );
}


TEST( FootholdSelector, UnmappedAreaFallsBackToTheNominalFoothold )
{
    const locomotion_reference::FootholdSelector selector( locomotion_reference::FootholdSelectorParameters{} );
    const Eigen::Vector2d                        nominal( 0.5, 0.5 );


    // every cell unknown
    const locomotion_reference::TerrainMap unknownMap = buildFootholdMap( Eigen::MatrixXf::Constant( FOOTHOLD_SIZE, FOOTHOLD_SIZE, UNKNOWN ) );
    const locomotion_reference::FootholdResult unknownResult = selector.solveFoothold( nominal, unknownMap, std::nullopt, 0.123 );
    EXPECT_FALSE( unknownResult.isFromMap );
    EXPECT_TRUE( unknownResult.isUnknown );
    EXPECT_DOUBLE_EQ( unknownResult.position.x(), nominal.x() );
    EXPECT_DOUBLE_EQ( unknownResult.position.y(), nominal.y() );
    EXPECT_DOUBLE_EQ( unknownResult.position.z(), 0.123 );
    EXPECT_DOUBLE_EQ( unknownResult.cost, 0.0 );
    EXPECT_DOUBLE_EQ( unknownResult.normal.x(), 0.0 );
    EXPECT_DOUBLE_EQ( unknownResult.normal.y(), 0.0 );
    EXPECT_DOUBLE_EQ( unknownResult.normal.z(), 1.0 );


    // nominal far outside a valid map
    const locomotion_reference::TerrainMap     flatMap       = buildFootholdMap( Eigen::MatrixXf::Zero( FOOTHOLD_SIZE, FOOTHOLD_SIZE ) );
    const Eigen::Vector2d                      farAway( 5.0, -4.0 );
    const locomotion_reference::FootholdResult outsideResult = selector.solveFoothold( farAway, flatMap, Eigen::Vector2d( 5.0, -4.0 ), 0.123 );
    EXPECT_FALSE( outsideResult.isFromMap );
    EXPECT_TRUE( outsideResult.isUnknown );
    EXPECT_DOUBLE_EQ( outsideResult.position.x(), farAway.x() );
    EXPECT_DOUBLE_EQ( outsideResult.position.y(), farAway.y() );
    EXPECT_DOUBLE_EQ( outsideResult.position.z(), 0.123 );
    EXPECT_DOUBLE_EQ( outsideResult.normal.x(), 0.0 );
    EXPECT_DOUBLE_EQ( outsideResult.normal.y(), 0.0 );
    EXPECT_DOUBLE_EQ( outsideResult.normal.z(), 1.0 );


    // empty map
    const locomotion_reference::TerrainMap     emptyMap    = locomotion_reference::TerrainMap();
    const locomotion_reference::FootholdResult emptyResult = selector.solveFoothold( nominal, emptyMap, std::nullopt, 0.123 );
    EXPECT_FALSE( emptyResult.isFromMap );
    EXPECT_DOUBLE_EQ( emptyResult.position.z(), 0.123 );
    EXPECT_DOUBLE_EQ( emptyResult.normal.x(), 0.0 );
    EXPECT_DOUBLE_EQ( emptyResult.normal.y(), 0.0 );
    EXPECT_DOUBLE_EQ( emptyResult.normal.z(), 1.0 );
}


TEST( FootholdSelector, NormalOnASlopedMapMatchesThePlane )
{
    // plane z = a x + b y through the cell centres, a = 0.1, b = 0.05: wherever the foothold lands, its normal is
    // ( -a, -b, 1 ) / sqrt( a^2 + b^2 + 1 ) = ( -0.099381, -0.049690, 0.993808 )
    const double    a = 0.1;
    const double    b = 0.05;
    Eigen::MatrixXf elevation( FOOTHOLD_SIZE, FOOTHOLD_SIZE );
    for ( int i = 0; i < FOOTHOLD_SIZE; ++i )
    {
        for ( int j = 0; j < FOOTHOLD_SIZE; ++j )
        {
            elevation( i, j ) = static_cast<float>( a * i * FOOTHOLD_RESOLUTION + b * j * FOOTHOLD_RESOLUTION );
        }
    }
    const locomotion_reference::FootholdSelector selector( locomotion_reference::FootholdSelectorParameters{} );
    const locomotion_reference::TerrainMap       terrain = buildFootholdMap( elevation );

    const locomotion_reference::FootholdResult result = selector.solveFoothold( Eigen::Vector2d( 0.70, 0.70 ), terrain, std::nullopt, -1.0 );

    EXPECT_TRUE( result.isFromMap );
    EXPECT_NEAR( result.position.z(), a * result.position.x() + b * result.position.y(), HEIGHT_TOLERANCE );
    EXPECT_NEAR( result.normal.x(), -0.099381, NORMAL_TOLERANCE );
    EXPECT_NEAR( result.normal.y(), -0.049690, NORMAL_TOLERANCE );
    EXPECT_NEAR( result.normal.z(), 0.993808, NORMAL_TOLERANCE );
}


TEST( FootholdSelector, StickinessBreaksATieTowardsThePreviousSelection )
{
    // nominal exactly on the edge, with a strong edge weight: the spots 7.5 cm either side tie
    locomotion_reference::FootholdSelectorParameters parameters;
    parameters.edgeWeight = 100.0;
    const locomotion_reference::FootholdSelector selector( parameters );
    const locomotion_reference::TerrainMap       terrain = buildFootholdMap( buildStepElevation() );
    const Eigen::Vector2d                        nominal( 0.475, 0.70 );


    const locomotion_reference::FootholdResult noPrevious = selector.solveFoothold( nominal, terrain, std::nullopt, -1.0 );
    EXPECT_TRUE( std::abs( noPrevious.position.x() - 0.40 ) < 1e-6 || std::abs( noPrevious.position.x() - 0.55 ) < 1e-6 );


    const locomotion_reference::FootholdResult towardsHigh = selector.solveFoothold( nominal, terrain, Eigen::Vector2d( 0.56, 0.70 ), -1.0 );
    EXPECT_NEAR( towardsHigh.position.x(), 0.55, POSITION_TOLERANCE );
    EXPECT_NEAR( towardsHigh.position.y(), 0.70, POSITION_TOLERANCE );
    EXPECT_NEAR( towardsHigh.position.z(), 0.04, HEIGHT_TOLERANCE );


    const locomotion_reference::FootholdResult towardsLow = selector.solveFoothold( nominal, terrain, Eigen::Vector2d( 0.39, 0.70 ), -1.0 );
    EXPECT_NEAR( towardsLow.position.x(), 0.40, POSITION_TOLERANCE );
    EXPECT_NEAR( towardsLow.position.y(), 0.70, POSITION_TOLERANCE );
    EXPECT_NEAR( towardsLow.position.z(), 0.0, HEIGHT_TOLERANCE );
}


TEST( FootholdSelector, HighVarianceAndLowTraversabilityAreAvoided )
{
    const locomotion_reference::FootholdSelector selector( locomotion_reference::FootholdSelectorParameters{} );
    const Eigen::MatrixXf                        elevation = Eigen::MatrixXf::Zero( FOOTHOLD_SIZE, FOOTHOLD_SIZE );
    const Eigen::Vector2d                        nominal( 0.50, 0.70 );


    // cells with centre x <= 0.50 m have variance 0.01 m^2 (cost 1); the next cell over costs 100 * 0.05^2 = 0.25
    Eigen::MatrixXf variance = Eigen::MatrixXf::Zero( FOOTHOLD_SIZE, FOOTHOLD_SIZE );
    variance.topRows( 11 ).setConstant( 0.01f );
    const locomotion_reference::TerrainMap     noisyMap      = locomotion_reference::TerrainMap( Eigen::Vector2d::Zero(), FOOTHOLD_RESOLUTION, elevation, variance, Eigen::MatrixXf() );
    const locomotion_reference::FootholdResult varianceResult = selector.solveFoothold( nominal, noisyMap, std::nullopt, -1.0 );
    EXPECT_TRUE( varianceResult.isFromMap );
    EXPECT_NEAR( varianceResult.position.x(), 0.55, POSITION_TOLERANCE );
    EXPECT_NEAR( varianceResult.position.y(), 0.70, POSITION_TOLERANCE );
    EXPECT_NEAR( varianceResult.cost, 1.25, HEIGHT_TOLERANCE );    // 0.25 + w_t q_missing = 1: this map has no traversability layer


    // the same with traversability 0 (cost 1) instead
    Eigen::MatrixXf traversability = Eigen::MatrixXf::Ones( FOOTHOLD_SIZE, FOOTHOLD_SIZE );
    traversability.topRows( 11 ).setConstant( 0.0f );
    const locomotion_reference::TerrainMap     roughMap             = locomotion_reference::TerrainMap( Eigen::Vector2d::Zero(), FOOTHOLD_RESOLUTION, elevation, Eigen::MatrixXf(), traversability );
    const locomotion_reference::FootholdResult traversabilityResult = selector.solveFoothold( nominal, roughMap, std::nullopt, -1.0 );
    EXPECT_TRUE( traversabilityResult.isFromMap );
    EXPECT_NEAR( traversabilityResult.position.x(), 0.55, POSITION_TOLERANCE );
    EXPECT_NEAR( traversabilityResult.position.y(), 0.70, POSITION_TOLERANCE );
}


TEST( FootholdSelector, NominalNearTheMapBorderOnlyUsesCellsInsideTheMap )
{
    const locomotion_reference::FootholdSelector selector( locomotion_reference::FootholdSelectorParameters{} );
    const locomotion_reference::TerrainMap       terrain = buildFootholdMap( Eigen::MatrixXf::Constant( FOOTHOLD_SIZE, FOOTHOLD_SIZE, 0.1f ) );


    // just outside the map, but cells within the search radius are known: moves onto the nearest one
    const locomotion_reference::FootholdResult result = selector.solveFoothold( Eigen::Vector2d( -0.05, 0.50 ), terrain, std::nullopt, -1.0 );
    EXPECT_TRUE( result.isFromMap );
    EXPECT_NEAR( result.position.x(), 0.0, POSITION_TOLERANCE );
    EXPECT_NEAR( result.position.y(), 0.50, POSITION_TOLERANCE );
    EXPECT_NEAR( result.position.z(), 0.1, HEIGHT_TOLERANCE );
}


// ---------------------------------------------------------------- computeSwingApexHeight

TEST( SwingApexHeight, FlatGroundReturnsTheMinimum )
{
    // clearance / bump( 0.15 ) = 0.02 / 0.26 = 0.077 < 0.08, so the minimum already clears
    const locomotion_reference::TerrainMap terrain = buildSwingMap( 1.0, 1.0, 0.0f );

    EXPECT_DOUBLE_EQ( locomotion_reference::computeSwingApexHeight( terrain, Eigen::Vector3d( 0.2, 0.0, 0.0 ), Eigen::Vector3d( 0.5, 0.0, 0.0 ),
                                                                     0.08, 0.25, 0.02, 0.0 ), 0.08 );

    // foot frame 2 cm above the contact point
    EXPECT_DOUBLE_EQ( locomotion_reference::computeSwingApexHeight( terrain, Eigen::Vector3d( 0.2, 0.0, 0.02 ), Eigen::Vector3d( 0.5, 0.0, 0.02 ),
                                                                     0.08, 0.25, 0.02, 0.02 ), 0.08 );
}


TEST( SwingApexHeight, EmptyOrUnknownMapReturnsTheMinimum )
{
    const locomotion_reference::TerrainMap emptyMap;
    EXPECT_DOUBLE_EQ( locomotion_reference::computeSwingApexHeight( emptyMap, Eigen::Vector3d( 0.2, 0.0, 0.0 ), Eigen::Vector3d( 0.5, 0.0, 0.0 ),
                                                                     0.08, 0.25, 0.02, 0.0 ), 0.08 );

    const locomotion_reference::TerrainMap unknownMap( Eigen::Vector2d::Zero(), 0.05, Eigen::MatrixXf::Constant( 10, 10, UNKNOWN ),
                                                       Eigen::MatrixXf(), Eigen::MatrixXf() );
    EXPECT_DOUBLE_EQ( locomotion_reference::computeSwingApexHeight( unknownMap, Eigen::Vector3d( 0.1, 0.1, 0.0 ), Eigen::Vector3d( 0.4, 0.1, 0.0 ),
                                                                     0.08, 0.25, 0.02, 0.0 ), 0.08 );
}


TEST( SwingApexHeight, BumpMidwayRaisesTheSwingSoTheFootClearsIt )
{
    // 10 cm high, 10 cm long box halfway between lift-off and touchdown
    const locomotion_reference::TerrainMap terrain = buildSwingMap( 0.30, 0.40, 0.10f );
    const Eigen::Vector3d                  start( 0.15, 0.0, 0.0 );
    const Eigen::Vector3d                  end( 0.55, 0.0, 0.0 );
    const double                           clearance = 0.02;

    const double swingHeight = locomotion_reference::computeSwingApexHeight( terrain, start, end, 0.08, 0.25, clearance, 0.0 );

    EXPECT_GT( swingHeight, 0.10 + clearance );
    EXPECT_LT( swingHeight, 0.25 );


    // the old fixed height would hit the box
    EXPECT_LT( computeMinimumGap( terrain, start, end, 0.08, 0.0, 0.0, 1.0 ), 0.0 );


    // the planned height never touches the terrain, and keeps the clearance in the checked range
    // up to the discretisation between samples (half a cell)
    EXPECT_GE( computeMinimumGap( terrain, start, end, swingHeight, 0.0, 0.0, 1.0 ), -HEIGHT_TOLERANCE );
    EXPECT_GE( computeMinimumGap( terrain, start, end, swingHeight, 0.0, 0.15, 0.85 ), clearance - 0.005 );
}


TEST( SwingApexHeight, StepUpToTheEndRaisesTheSwingSensibly )
{
    // touchdown on top of a 10 cm box that starts at x = 0.40 m
    const locomotion_reference::TerrainMap terrain = buildSwingMap( 0.40, 1.0, 0.10f );
    const Eigen::Vector3d                  start( 0.20, 0.0, 0.0 );
    const Eigen::Vector3d                  end( 0.50, 0.0, 0.10 );
    const double                           clearance = 0.02;

    const double swingHeight = locomotion_reference::computeSwingApexHeight( terrain, start, end, 0.08, 0.25, clearance, 0.0 );

    // the clearance fades toward touchdown, so the nominal 0.08 m may already be enough here,
    // but the foot must never cut into the box
    EXPECT_GE( swingHeight, 0.08 );
    EXPECT_LT( swingHeight, 0.25 );
    EXPECT_GE( computeMinimumGap( terrain, start, end, swingHeight, 0.0, 0.0, 1.0 ), -HEIGHT_TOLERANCE );
    EXPECT_GE( computeMinimumGap( terrain, start, end, swingHeight, 0.0, 0.15, 0.85 ), 0.0 );


    // with a low nominal apex the step forces a higher swing
    const double lowNominalHeight = locomotion_reference::computeSwingApexHeight( terrain, start, end, 0.02, 0.25, clearance, 0.0 );
    EXPECT_GT( lowNominalHeight, 0.02 );
    EXPECT_GE( computeMinimumGap( terrain, start, end, lowNominalHeight, 0.0, 0.0, 1.0 ), -HEIGHT_TOLERANCE );


    // stepping down the same box needs no more than stepping up
    const double stepDownHeight = locomotion_reference::computeSwingApexHeight( terrain, end, start, 0.08, 0.25, clearance, 0.0 );
    EXPECT_LE( stepDownHeight, swingHeight + 1e-9 );
    EXPECT_GE( computeMinimumGap( terrain, end, start, stepDownHeight, 0.0, 0.0, 1.0 ), -HEIGHT_TOLERANCE );
}


TEST( SwingApexHeight, TallObstacleClampsToTheMaximum )
{
    const locomotion_reference::TerrainMap terrain = buildSwingMap( 0.30, 0.40, 0.50f );

    EXPECT_DOUBLE_EQ( locomotion_reference::computeSwingApexHeight( terrain, Eigen::Vector3d( 0.15, 0.0, 0.0 ), Eigen::Vector3d( 0.55, 0.0, 0.0 ),
                                                                     0.08, 0.25, 0.02, 0.0 ), 0.25 );
}

TEST( FootholdSelector, RequiredTerrainScoreRejectsUnknownAndLethalCells )
{
    const Eigen::MatrixXf elevation = Eigen::MatrixXf::Zero( 7, 7 );
    Eigen::MatrixXf score = Eigen::MatrixXf::Constant( 7, 7, UNKNOWN );
    score( 3, 3 ) = 0.0f;
    score( 3, 4 ) = 0.8f;
    const locomotion_reference::TerrainMap terrain( Eigen::Vector2d::Zero(), FOOTHOLD_RESOLUTION, elevation, Eigen::MatrixXf(), score );
    locomotion_reference::FootholdSelectorParameters parameters;
    parameters.requireTraversability = true;
    const Eigen::Vector2d nominal = FOOTHOLD_RESOLUTION * Eigen::Vector2d( 3.0, 3.0 );
    const auto selected = locomotion_reference::FootholdSelector( parameters ).solveFoothold( nominal, terrain, std::nullopt, 0.0 );
    ASSERT_TRUE( selected.isFromMap );
    EXPECT_NEAR( selected.position.x(), nominal.x(), POSITION_TOLERANCE );
    EXPECT_NEAR( selected.position.y(), 4.0 * FOOTHOLD_RESOLUTION, POSITION_TOLERANCE );
}


TEST( FootholdSelector, RequiredTerrainScoreCannotBorrowHeightFromNeighbor )
{
    Eigen::MatrixXf       elevation = Eigen::MatrixXf::Constant( 7, 7, 0.20f );
    Eigen::MatrixXf       score     = Eigen::MatrixXf::Zero( 7, 7 );
    const Eigen::Vector2d nominal   = FOOTHOLD_RESOLUTION * Eigen::Vector2d( 3.0, 3.0 );

    elevation( 3, 3 ) = UNKNOWN;
    score( 3, 3 )     = 0.8f;
    const locomotion_reference::TerrainMap terrain( Eigen::Vector2d::Zero(), FOOTHOLD_RESOLUTION, elevation, Eigen::MatrixXf(), score );
    locomotion_reference::FootholdSelectorParameters parameters;
    parameters.requireTraversability = true;

    ASSERT_TRUE( terrain.computeElevation( nominal ).has_value() );
    EXPECT_FALSE( locomotion_reference::FootholdSelector( parameters ).solveFoothold( nominal, terrain, std::nullopt, 0.0 ).isFromMap );
}


TEST( FootholdSelector, GroundTruthMapUsesElevationAndFootOffset )
{
    constexpr float       boardHeight = 0.20f;
    const Eigen::MatrixXf elevation   = Eigen::MatrixXf::Constant( 7, 7, boardHeight );
    const Eigen::MatrixXf variance    = Eigen::MatrixXf::Zero( 7, 7 );
    const Eigen::MatrixXf score       = Eigen::MatrixXf::Ones( 7, 7 );
    const Eigen::Vector2d nominal     = FOOTHOLD_RESOLUTION * Eigen::Vector2d( 3.0, 3.0 );
    const locomotion_reference::TerrainMap terrain( Eigen::Vector2d::Zero(), FOOTHOLD_RESOLUTION, elevation, variance, score );
    locomotion_reference::FootholdSelectorParameters parameters;
    parameters.footHeightOffset = 0.02;

    const auto selected = locomotion_reference::FootholdSelector( parameters ).solveFoothold( nominal, terrain, std::nullopt, 0.0 );
    ASSERT_TRUE( selected.isFromMap );
    EXPECT_NEAR( selected.position.z(), boardHeight + parameters.footHeightOffset, POSITION_TOLERANCE );
}


TEST( FootholdSelector, RejectedKnownTerrainIsNotUnknown )
{
    // every cell has a known height but a zero score: rejected, so not from the map, yet not unknown
    const Eigen::MatrixXf                  elevation = Eigen::MatrixXf::Zero( 7, 7 );
    const Eigen::MatrixXf                  score     = Eigen::MatrixXf::Zero( 7, 7 );
    const locomotion_reference::TerrainMap terrain( Eigen::Vector2d::Zero(), FOOTHOLD_RESOLUTION, elevation, Eigen::MatrixXf(), score );
    locomotion_reference::FootholdSelectorParameters parameters;
    parameters.requireTraversability = true;
    const Eigen::Vector2d nominal  = FOOTHOLD_RESOLUTION * Eigen::Vector2d( 3.0, 3.0 );
    const auto            selected = locomotion_reference::FootholdSelector( parameters ).solveFoothold( nominal, terrain, std::nullopt, 0.0 );
    EXPECT_FALSE( selected.isFromMap );
    EXPECT_FALSE( selected.isUnknown );
}


// ---------------------------------------------------------------- updatePlantedFoothold, selectSwingApexHeight

TEST( PlantedFoothold, OnlyTheSwingToStanceChangePlantsTheSwingTarget )
{
    const Eigen::Vector3d                target( 0.3, 0.1, 0.02 );
    const std::optional<Eigen::Vector3d> none;
    const std::optional<Eigen::Vector3d> planted = Eigen::Vector3d( 0.0, 0.1, 0.02 );

    // swing -> stance: planted at the swing target
    EXPECT_TRUE( locomotion_reference::updatePlantedFoothold( none, false, true, target )->isApprox( target ) );

    // stance -> stance, stance -> swing, swing -> swing: unchanged
    EXPECT_TRUE( locomotion_reference::updatePlantedFoothold( planted, true, true, target )->isApprox( *planted ) );
    EXPECT_TRUE( locomotion_reference::updatePlantedFoothold( planted, true, false, target )->isApprox( *planted ) );
    EXPECT_TRUE( locomotion_reference::updatePlantedFoothold( planted, false, false, target )->isApprox( *planted ) );
    EXPECT_FALSE( locomotion_reference::updatePlantedFoothold( none, true, false, target ).has_value() );
}


TEST( SelectSwingApexHeight, UnknownPlantedGivesTheMinimumElseTheTerrainCheck )
{
    // 10 cm box halfway between lift-off and touchdown: the check raises the apex above 0.10 + d_c
    const locomotion_reference::TerrainMap terrain = buildSwingMap( 0.30, 0.40, 0.10f );
    const Eigen::Vector3d                  start( 0.15, 0.0, 0.0 );
    const Eigen::Vector3d                  end( 0.55, 0.0, 0.0 );

    EXPECT_DOUBLE_EQ( locomotion_reference::selectSwingApexHeight( terrain, std::nullopt, end, 0.08, 0.25, 0.02, 0.0 ), 0.08 );
    EXPECT_DOUBLE_EQ( locomotion_reference::selectSwingApexHeight( terrain, start, end, 0.08, 0.25, 0.02, 0.0 ),
                      locomotion_reference::computeSwingApexHeight( terrain, start, end, 0.08, 0.25, 0.02, 0.0 ) );
    EXPECT_GT( locomotion_reference::selectSwingApexHeight( terrain, start, end, 0.08, 0.25, 0.02, 0.0 ), 0.12 );
}


TEST( FootholdSelector, MissingTraversabilityIsNotCheaperThanKnownTerrain )
{
    // nominal ( 0.50, 0.70 ) lies in a band of missing traversability ( cells with centre x <= 0.50 m, NaN ); the rest has 1.
    // Missing costs w_t q_missing = 1, the next cell over 100 * 0.05^2 = 0.25 with a score of 1: the selector moves to it.
    // (Before item 05 a missing score added nothing, so the nominal cell, cost 0, won.) No variance layer: + w_v P_missing
    // = 1 on every candidate, which moves no choice.
    const locomotion_reference::FootholdSelector selector( locomotion_reference::FootholdSelectorParameters{} );
    const Eigen::MatrixXf                        elevation = Eigen::MatrixXf::Zero( FOOTHOLD_SIZE, FOOTHOLD_SIZE );
    Eigen::MatrixXf                              traversability = Eigen::MatrixXf::Ones( FOOTHOLD_SIZE, FOOTHOLD_SIZE );
    traversability.topRows( 11 ).setConstant( UNKNOWN );
    const locomotion_reference::TerrainMap       map( Eigen::Vector2d::Zero(), FOOTHOLD_RESOLUTION, elevation, Eigen::MatrixXf(), traversability );

    const locomotion_reference::FootholdResult result = selector.solveFoothold( Eigen::Vector2d( 0.50, 0.70 ), map, std::nullopt, -1.0 );

    EXPECT_NEAR( result.position.x(), 0.55, POSITION_TOLERANCE );
    EXPECT_NEAR( result.cost, 0.25 + 1.0, HEIGHT_TOLERANCE );
    EXPECT_TRUE( result.isProvisional );    // the chosen cell has no variance
}


TEST( FootholdSelector, ProvisionalOnlyWhenTheChosenCellLacksData )
{
    const locomotion_reference::FootholdSelector selector( locomotion_reference::FootholdSelectorParameters{} );
    const Eigen::MatrixXf                        zeros = Eigen::MatrixXf::Zero( FOOTHOLD_SIZE, FOOTHOLD_SIZE );
    const Eigen::MatrixXf                        ones  = Eigen::MatrixXf::Ones( FOOTHOLD_SIZE, FOOTHOLD_SIZE );

    // every layer present: verified
    const locomotion_reference::TerrainMap full( Eigen::Vector2d::Zero(), FOOTHOLD_RESOLUTION, zeros, zeros, ones );
    EXPECT_FALSE( selector.solveFoothold( Eigen::Vector2d( 0.50, 0.70 ), full, std::nullopt, -1.0 ).isProvisional );

    // outside the map: the fallback is provisional
    const locomotion_reference::FootholdResult fallback = selector.solveFoothold( Eigen::Vector2d( 5.0, 5.0 ), full, std::nullopt, -1.0 );
    EXPECT_FALSE( fallback.isFromMap );
    EXPECT_TRUE( fallback.isProvisional );
}


// Reference: alg:locomotion-solve-foothold (08.02).
TEST( FootholdSelector, QueryCountsLeaveTheSelectedFootholdUnchanged )
{
    locomotion_reference::FootholdSelectorParameters parameters;
    parameters.searchRadius = 0.0;
    const locomotion_reference::FootholdSelector selector( parameters );
    const Eigen::Vector2d nominal = Eigen::Vector2d::Constant( FOOTHOLD_RESOLUTION / 2.0 );
    const Eigen::MatrixXf elevation = Eigen::MatrixXf::Constant( 2, 2, 0.3f );
    const Eigen::MatrixXf inferred = Eigen::MatrixXf::Ones( 2, 2 );
    const locomotion_reference::TerrainMap terrain( Eigen::Vector2d::Zero(), FOOTHOLD_RESOLUTION, elevation, {}, {}, inferred );
    locomotion_reference::FootholdQueryCounts queryCounts;

    const auto selected = selector.solveFoothold( nominal, terrain, std::nullopt, 0.0, &queryCounts );
    EXPECT_TRUE( selected.position.isApprox( selector.solveFoothold( nominal, terrain, std::nullopt, 0.0 ).position ) );
    EXPECT_GT( queryCounts.bilinear, 0u );
    EXPECT_EQ( queryCounts.bilinear, queryCounts.inferred );
    EXPECT_EQ( queryCounts.fallback, 0u );

    const auto fallback = selector.solveFoothold( nominal, locomotion_reference::TerrainMap(), std::nullopt, 0.1, &queryCounts );
    EXPECT_FALSE( fallback.isFromMap );
    EXPECT_GT( queryCounts.missing, 0u );
    EXPECT_EQ( queryCounts.fallback, 1u );
}


// eq:locomotion-variance-admission
TEST( ConfidenceSelection, VarianceBoundAdmitsOnlyFiniteVarianceUpToTheMaximum )
{
    EXPECT_TRUE( locomotion_reference::isWithinVarianceBound( std::nullopt, false, 0.01 ) );
    EXPECT_TRUE( locomotion_reference::isWithinVarianceBound( 1.0, false, 0.01 ) );
    EXPECT_TRUE( locomotion_reference::isWithinVarianceBound( 0.01, true, 0.01 ) );
    EXPECT_TRUE( locomotion_reference::isWithinVarianceBound( 0.0, true, 0.01 ) );
    EXPECT_FALSE( locomotion_reference::isWithinVarianceBound( 0.011, true, 0.01 ) );
    EXPECT_FALSE( locomotion_reference::isWithinVarianceBound( std::nullopt, true, 0.01 ) );
    EXPECT_FALSE( locomotion_reference::isWithinVarianceBound( std::numeric_limits<double>::infinity(), true, 0.01 ) );
    EXPECT_FALSE( locomotion_reference::isWithinVarianceBound( -0.001, true, 0.01 ) );
}


// eq:locomotion-support-class
TEST( ConfidenceSelection, OnlyKnownInferredSupportIsRankedLast )
{
    EXPECT_EQ( locomotion_reference::computeSupportClass( true, true ), 1 );
    EXPECT_EQ( locomotion_reference::computeSupportClass( false, true ), 0 );
    EXPECT_EQ( locomotion_reference::computeSupportClass( std::nullopt, true ), 0 );
    EXPECT_EQ( locomotion_reference::computeSupportClass( true, false ), 0 );
}


// eq:locomotion-preferred-candidate
TEST( ConfidenceSelection, SupportClassComesBeforeCostAndTiesKeepTheEarlier )
{
    EXPECT_TRUE( locomotion_reference::isPreferredCandidate( 0, 5.0, 1, 1.0 ) );
    EXPECT_FALSE( locomotion_reference::isPreferredCandidate( 1, 1.0, 0, 5.0 ) );
    EXPECT_TRUE( locomotion_reference::isPreferredCandidate( 0, 1.0, 0, 2.0 ) );
    EXPECT_FALSE( locomotion_reference::isPreferredCandidate( 0, 2.0, 0, 2.0 ) );
}


// eq:locomotion-outer-ring
TEST( OuterRing, RadiusIsCappedByTheReachAndTheRingExcludesTheDisc )
{
    EXPECT_DOUBLE_EQ( locomotion_reference::computeOuterSearchRadius( 0.10, 0.10, 0.25 ), 0.20 );
    EXPECT_DOUBLE_EQ( locomotion_reference::computeOuterSearchRadius( 0.10, 0.10, 0.15 ), 0.15 );
    EXPECT_DOUBLE_EQ( locomotion_reference::computeOuterSearchRadius( 0.10, 0.0, 0.0 ), 0.0 );

    // offsets and radii that are exact in binary, so the boundaries are tested without rounding
    const Eigen::Vector2d nominal = Eigen::Vector2d::Zero();
    EXPECT_FALSE( locomotion_reference::isInOuterRing( Eigen::Vector2d( 0.125, 0.0 ), nominal, 0.125, 0.25 ) );
    EXPECT_TRUE( locomotion_reference::isInOuterRing( Eigen::Vector2d( 0.1875, 0.0 ), nominal, 0.125, 0.25 ) );
    EXPECT_TRUE( locomotion_reference::isInOuterRing( Eigen::Vector2d( 0.0, 0.25 ), nominal, 0.125, 0.25 ) );
    EXPECT_FALSE( locomotion_reference::isInOuterRing( Eigen::Vector2d( 0.0, 0.3125 ), nominal, 0.125, 0.25 ) );
}


// alg:locomotion-solve-foothold-confidence-ring: the variance bound moves the selection off cells above P_max
TEST( ConfidenceSelection, VarianceBoundExcludesCellsAboveTheMaximum )
{
    const Eigen::MatrixXf elevation = Eigen::MatrixXf::Zero( FOOTHOLD_SIZE, FOOTHOLD_SIZE );
    const Eigen::Vector2d nominal( 0.50, 0.70 );

    // x <= 0.50 m: variance 0.002 m^2 (cost 0.2 < 0.25 of moving one cell), so the default stays at the nominal foothold
    Eigen::MatrixXf variance = Eigen::MatrixXf::Zero( FOOTHOLD_SIZE, FOOTHOLD_SIZE );
    variance.topRows( 11 ).setConstant( 0.002f );
    const locomotion_reference::TerrainMap terrain( Eigen::Vector2d::Zero(), FOOTHOLD_RESOLUTION, elevation, variance, Eigen::MatrixXf() );

    locomotion_reference::FootholdSelectorParameters parameters;
    const auto defaultResult = locomotion_reference::FootholdSelector( parameters ).solveFoothold( nominal, terrain, std::nullopt, -1.0 );
    EXPECT_NEAR( defaultResult.position.x(), 0.50, POSITION_TOLERANCE );

    parameters.enableVarianceBound = true;
    parameters.maximumVariance     = 0.001;
    const auto boundedResult = locomotion_reference::FootholdSelector( parameters ).solveFoothold( nominal, terrain, std::nullopt, -1.0 );
    EXPECT_TRUE( boundedResult.isFromMap );
    EXPECT_NEAR( boundedResult.position.x(), 0.55, POSITION_TOLERANCE );
    EXPECT_NEAR( boundedResult.position.y(), 0.70, POSITION_TOLERANCE );

    // no variance layer: every candidate is missing P, so the bound leaves only the fallback
    const auto missingResult = locomotion_reference::FootholdSelector( parameters ).solveFoothold( nominal, buildFootholdMap( elevation ), std::nullopt, -1.0 );
    EXPECT_FALSE( missingResult.isFromMap );
    EXPECT_FALSE( missingResult.isUnknown );
}


// alg:locomotion-solve-foothold-confidence-ring: measured support first; unknown provenance ranked with measured
TEST( ConfidenceSelection, MeasuredSupportIsPreferredOverCheaperInferredSupport )
{
    const Eigen::MatrixXf elevation = Eigen::MatrixXf::Zero( FOOTHOLD_SIZE, FOOTHOLD_SIZE );
    const Eigen::Vector2d nominal( 0.50, 0.70 );
    Eigen::MatrixXf       inferred = Eigen::MatrixXf::Zero( FOOTHOLD_SIZE, FOOTHOLD_SIZE );
    inferred.topRows( 11 ).setConstant( 1.0f );
    const locomotion_reference::TerrainMap maskedMap( Eigen::Vector2d::Zero(), FOOTHOLD_RESOLUTION, elevation, {}, {}, inferred );

    locomotion_reference::FootholdSelectorParameters parameters;
    const auto defaultResult = locomotion_reference::FootholdSelector( parameters ).solveFoothold( nominal, maskedMap, std::nullopt, -1.0 );
    EXPECT_NEAR( defaultResult.position.x(), 0.50, POSITION_TOLERANCE );

    parameters.preferMeasuredSupport = true;
    const locomotion_reference::FootholdSelector selector( parameters );
    const auto preferredResult = selector.solveFoothold( nominal, maskedMap, std::nullopt, -1.0 );
    EXPECT_TRUE( preferredResult.isFromMap );
    EXPECT_GT( preferredResult.position.x(), 0.52 );

    // no mask: provenance unknown, ranked with measured, so the selection is unchanged
    const auto unmaskedResult = selector.solveFoothold( nominal, buildFootholdMap( elevation ), std::nullopt, -1.0 );
    EXPECT_NEAR( unmaskedResult.position.x(), 0.50, POSITION_TOLERANCE );

    // every candidate inferred: the inferred winner is still used
    const locomotion_reference::TerrainMap allInferredMap( Eigen::Vector2d::Zero(), FOOTHOLD_RESOLUTION, elevation, {}, {},
                                                           Eigen::MatrixXf::Ones( FOOTHOLD_SIZE, FOOTHOLD_SIZE ) );
    const auto inferredResult = selector.solveFoothold( nominal, allInferredMap, std::nullopt, -1.0 );
    EXPECT_TRUE( inferredResult.isFromMap );
    EXPECT_NEAR( inferredResult.position.x(), 0.50, POSITION_TOLERANCE );
}


// alg:locomotion-solve-foothold-confidence-ring: the ring is searched only when the disc has no admissible candidate
TEST( OuterRing, EmptyDiscUsesTheRingWithItsOwnHeightElseTheFallback )
{
    // known terrain 0.1 m high only for x >= 0.70 m; nominal at x = 0.50 m, disc r_1 = 0.10 m reaches no known height
    Eigen::MatrixXf elevation = Eigen::MatrixXf::Constant( FOOTHOLD_SIZE, FOOTHOLD_SIZE, UNKNOWN );
    elevation.bottomRows( FOOTHOLD_SIZE - 14 ).setConstant( 0.1f );
    const locomotion_reference::TerrainMap terrain = buildFootholdMap( elevation );
    const Eigen::Vector2d                  nominal( 0.50, 0.70 );

    locomotion_reference::FootholdSelectorParameters parameters;
    const auto defaultResult = locomotion_reference::FootholdSelector( parameters ).solveFoothold( nominal, terrain, std::nullopt, -1.0 );
    EXPECT_FALSE( defaultResult.isFromMap );

    parameters.outerRadiusExtension = 0.10;
    parameters.maximumReach         = 0.25;
    const auto ringResult = locomotion_reference::FootholdSelector( parameters ).solveFoothold( nominal, terrain, std::nullopt, -1.0 );
    const double distance = ( ringResult.position.head<2>() - nominal ).norm();
    EXPECT_TRUE( ringResult.isFromMap );
    EXPECT_GT( distance, 0.10 );
    EXPECT_LE( distance, 0.20 + POSITION_TOLERANCE );
    EXPECT_NEAR( ringResult.position.z(), 0.1, HEIGHT_TOLERANCE );

    // reach equal to the disc radius: no ring, existing fallback
    parameters.maximumReach = 0.10;
    const auto cappedResult = locomotion_reference::FootholdSelector( parameters ).solveFoothold( nominal, terrain, std::nullopt, -1.0 );
    EXPECT_FALSE( cappedResult.isFromMap );

    // a known disc keeps the original winner even with the ring enabled
    parameters.maximumReach = 0.25;
    const locomotion_reference::TerrainMap flatMap = buildFootholdMap( Eigen::MatrixXf::Zero( FOOTHOLD_SIZE, FOOTHOLD_SIZE ) );
    const auto discResult = locomotion_reference::FootholdSelector( parameters ).solveFoothold( nominal, flatMap, std::nullopt, -1.0 );
    EXPECT_TRUE( discResult.position.head<2>().isApprox( nominal ) );
}
