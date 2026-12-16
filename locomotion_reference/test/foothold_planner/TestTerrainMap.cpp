/**
Unit tests of TerrainMap: interpolation, unknown cells, map bounds, edge spread, segment maxima and surface normals
*/

#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "locomotion_reference/foothold_planner/TerrainMap.hpp"


namespace
{

    // Tolerance for heights stored as float in the map
    constexpr double HEIGHT_TOLERANCE = 1e-6;

    // Tolerance for normal components: float height errors divided by the 2 * RESOLUTION baseline of the differences
    constexpr double NORMAL_TOLERANCE = 1e-5;

    // 20 x 20 cells of 5 cm, cell ( 0, 0 ) centred at the world origin, so centres run from 0 to 0.95 m
    constexpr double RESOLUTION = 0.05;
    constexpr int    SIZE       = 20;

    const float UNKNOWN = std::numeric_limits<float>::quiet_NaN();


    /**
     * Build the test map from an elevation layer, with no variance or traversability layer.
     *
     * @param elevation  Height per cell, m.
     * @return           The map, cell ( 0, 0 ) centred at the world origin, RESOLUTION cells.
     */
    locomotion_reference::TerrainMap buildMap( const Eigen::MatrixXf & elevation )
    {
        return locomotion_reference::TerrainMap( Eigen::Vector2d::Zero(), RESOLUTION, elevation, Eigen::MatrixXf(), Eigen::MatrixXf() );
    }

}


TEST( TerrainMap, FlatMapReturnsItsHeightEverywhereInside )
{
    const locomotion_reference::TerrainMap terrain = buildMap( Eigen::MatrixXf::Constant( SIZE, SIZE, 0.3f ) );

    ASSERT_FALSE( terrain.isEmpty() );
    EXPECT_EQ( terrain.getRows(), SIZE );
    EXPECT_EQ( terrain.getColumns(), SIZE );

    const std::optional<double> height = terrain.computeElevation( Eigen::Vector2d( 0.512, 0.437 ) );
    ASSERT_TRUE( height.has_value() );
    EXPECT_NEAR( *height, 0.3, HEIGHT_TOLERANCE );

    const std::optional<double> cornerHeight = terrain.computeElevation( Eigen::Vector2d( 0.0, 0.0 ) );
    ASSERT_TRUE( cornerHeight.has_value() );
    EXPECT_NEAR( *cornerHeight, 0.3, HEIGHT_TOLERANCE );
}


TEST( TerrainMap, BilinearInterpolationBetweenCellCentres )
{
    // row index i grows with +x, column index j with +y
    Eigen::MatrixXf elevation( 2, 2 );
    elevation << 0.0f, 0.2f,
                 0.1f, 0.4f;
    const locomotion_reference::TerrainMap terrain = buildMap( elevation );


    // a quarter of the way along x between two heights
    const std::optional<double> alongX = terrain.computeElevation( Eigen::Vector2d( 0.25 * RESOLUTION, 0.0 ) );
    ASSERT_TRUE( alongX.has_value() );
    EXPECT_NEAR( *alongX, 0.025, HEIGHT_TOLERANCE );


    // full bilinear: 0.75 * 0.5 * 0 + 0.25 * 0.5 * 0.1 + 0.75 * 0.5 * 0.2 + 0.25 * 0.5 * 0.4 = 0.1375
    const std::optional<double> inside = terrain.computeElevation( Eigen::Vector2d( 0.25 * RESOLUTION, 0.5 * RESOLUTION ) );
    ASSERT_TRUE( inside.has_value() );
    EXPECT_NEAR( *inside, 0.1375, HEIGHT_TOLERANCE );
}


TEST( TerrainMap, UnknownNeighbourFallsBackToNearestValidCell )
{
    Eigen::MatrixXf elevation = Eigen::MatrixXf::Constant( SIZE, SIZE, 0.2f );
    elevation( 5, 5 ) = 0.25f;
    elevation( 6, 5 ) = UNKNOWN;
    const locomotion_reference::TerrainMap terrain = buildMap( elevation );


    // between cell ( 5, 5 ) and the unknown cell ( 6, 5 ), nearer ( 5, 5 )
    const std::optional<double> nearKnown = terrain.computeElevation( Eigen::Vector2d( 5.3 * RESOLUTION, 5.0 * RESOLUTION ) );
    ASSERT_TRUE( nearKnown.has_value() );
    EXPECT_NEAR( *nearKnown, 0.25, HEIGHT_TOLERANCE );


    // inside the unknown cell: ( 5, 5 ) at 0.7 cells is nearer than ( 6, 4 ), ( 6, 6 ) at 1.04 cells
    const std::optional<double> insideUnknown = terrain.computeElevation( Eigen::Vector2d( 5.7 * RESOLUTION, 5.0 * RESOLUTION ) );
    ASSERT_TRUE( insideUnknown.has_value() );
    EXPECT_NEAR( *insideUnknown, 0.25, HEIGHT_TOLERANCE );
}


TEST( TerrainMap, UnknownNeighbourhoodReturnsNothing )
{
    Eigen::MatrixXf elevation = Eigen::MatrixXf::Constant( SIZE, SIZE, 0.2f );
    elevation.block( 8, 8, 5, 5 ).setConstant( UNKNOWN );
    const locomotion_reference::TerrainMap terrain = buildMap( elevation );

    EXPECT_FALSE( terrain.computeElevation( Eigen::Vector2d( 10.0 * RESOLUTION, 10.0 * RESOLUTION ) ).has_value() );
    EXPECT_FALSE( terrain.computeElevationSpread( Eigen::Vector2d( 10.0 * RESOLUTION, 10.0 * RESOLUTION ), 0.05 ).has_value() );
}


TEST( TerrainMap, OutsideTheMapReturnsNothing )
{
    const locomotion_reference::TerrainMap terrain = buildMap( Eigen::MatrixXf::Constant( SIZE, SIZE, 0.3f ) );


    // within half a cell beyond the outermost centres: inside, edge value
    EXPECT_TRUE( terrain.isInside( Eigen::Vector2d( -0.02, 0.5 ) ) );
    EXPECT_TRUE( terrain.isInside( Eigen::Vector2d( 0.97, 0.97 ) ) );
    const std::optional<double> edgeHeight = terrain.computeElevation( Eigen::Vector2d( -0.02, 0.97 ) );
    ASSERT_TRUE( edgeHeight.has_value() );
    EXPECT_NEAR( *edgeHeight, 0.3, HEIGHT_TOLERANCE );


    // beyond that: outside
    EXPECT_FALSE( terrain.isInside( Eigen::Vector2d( -0.03, 0.5 ) ) );
    EXPECT_FALSE( terrain.isInside( Eigen::Vector2d( 0.5, 0.98 ) ) );
    EXPECT_FALSE( terrain.computeElevation( Eigen::Vector2d( -0.03, 0.5 ) ).has_value() );
    EXPECT_FALSE( terrain.computeElevation( Eigen::Vector2d( 0.5, 0.98 ) ).has_value() );
    EXPECT_FALSE( terrain.computeElevation( Eigen::Vector2d( 5.0, -3.0 ) ).has_value() );
    EXPECT_FALSE( terrain.computeElevationSpread( Eigen::Vector2d( 5.0, -3.0 ), 0.05 ).has_value() );
}


TEST( TerrainMap, SpreadIsLargeAtAStepEdgeAndZeroOnFlatGround )
{
    // 4 cm step: cells with centre x >= 0.50 m are 0.04 m high, the edge lies at x = 0.475 m
    Eigen::MatrixXf elevation = Eigen::MatrixXf::Zero( SIZE, SIZE );
    elevation.bottomRows( SIZE - 10 ).setConstant( 0.04f );
    const locomotion_reference::TerrainMap terrain = buildMap( elevation );


    const std::optional<double> flatSpread = terrain.computeElevationSpread( Eigen::Vector2d( 0.25, 0.5 ), 0.05 );
    ASSERT_TRUE( flatSpread.has_value() );
    EXPECT_NEAR( *flatSpread, 0.0, HEIGHT_TOLERANCE );

    const std::optional<double> topSpread = terrain.computeElevationSpread( Eigen::Vector2d( 0.75, 0.5 ), 0.05 );
    ASSERT_TRUE( topSpread.has_value() );
    EXPECT_NEAR( *topSpread, 0.0, HEIGHT_TOLERANCE );

    const std::optional<double> edgeSpread = terrain.computeElevationSpread( Eigen::Vector2d( 0.475, 0.5 ), 0.05 );
    ASSERT_TRUE( edgeSpread.has_value() );
    EXPECT_NEAR( *edgeSpread, 0.04, HEIGHT_TOLERANCE );


    // a cell centre exactly one radius away still counts
    const std::optional<double> oneRadiusAway = terrain.computeElevationSpread( Eigen::Vector2d( 0.45, 0.5 ), 0.05 );
    ASSERT_TRUE( oneRadiusAway.has_value() );
    EXPECT_NEAR( *oneRadiusAway, 0.04, HEIGHT_TOLERANCE );


    // a radius smaller than half a cell still uses the containing cell
    const std::optional<double> tinyRadius = terrain.computeElevationSpread( Eigen::Vector2d( 0.46, 0.5 ), 0.001 );
    ASSERT_TRUE( tinyRadius.has_value() );
    EXPECT_NEAR( *tinyRadius, 0.0, HEIGHT_TOLERANCE );
}


TEST( TerrainMap, SegmentMaximumFindsABump )
{
    Eigen::MatrixXf elevation = Eigen::MatrixXf::Zero( SIZE, SIZE );
    elevation( 10, 10 ) = 0.1f;
    const locomotion_reference::TerrainMap terrain = buildMap( elevation );


    const std::optional<double> overBump = terrain.computeMaximumElevationAlongSegment( Eigen::Vector2d( 0.1, 0.5 ),
                                                                                         Eigen::Vector2d( 0.9, 0.5 ) );
    ASSERT_TRUE( overBump.has_value() );
    EXPECT_NEAR( *overBump, 0.1, HEIGHT_TOLERANCE );


    const std::optional<double> besideBump = terrain.computeMaximumElevationAlongSegment( Eigen::Vector2d( 0.1, 0.8 ),
                                                                                           Eigen::Vector2d( 0.9, 0.8 ) );
    ASSERT_TRUE( besideBump.has_value() );
    EXPECT_NEAR( *besideBump, 0.0, HEIGHT_TOLERANCE );


    // a zero-length segment is a single sample
    const std::optional<double> point = terrain.computeMaximumElevationAlongSegment( Eigen::Vector2d( 0.5, 0.5 ),
                                                                                      Eigen::Vector2d( 0.5, 0.5 ) );
    ASSERT_TRUE( point.has_value() );
    EXPECT_NEAR( *point, 0.1, HEIGHT_TOLERANCE );


    // entirely outside the map
    EXPECT_FALSE( terrain.computeMaximumElevationAlongSegment( Eigen::Vector2d( 2.0, 2.0 ), Eigen::Vector2d( 3.0, 2.0 ) ).has_value() );
}


TEST( TerrainMap, EmptyMapAnswersNothing )
{
    const locomotion_reference::TerrainMap terrain;
    const Eigen::Vector2d                  position( 0.0, 0.0 );

    EXPECT_TRUE( terrain.isEmpty() );
    EXPECT_FALSE( terrain.isInside( position ) );
    EXPECT_EQ( terrain.getRows(), 0 );
    EXPECT_EQ( terrain.getColumns(), 0 );
    EXPECT_FALSE( terrain.computeElevation( position ).has_value() );
    EXPECT_FALSE( terrain.getVariance( position ).has_value() );
    EXPECT_FALSE( terrain.getTraversability( position ).has_value() );
    EXPECT_FALSE( terrain.computeElevationSpread( position, 0.1 ).has_value() );
    EXPECT_FALSE( terrain.computeMaximumElevationAlongSegment( position, Eigen::Vector2d( 1.0, 0.0 ) ).has_value() );
    EXPECT_FALSE( terrain.computeSurfaceNormal( position ).has_value() );
}


TEST( TerrainMap, VarianceAndTraversabilityLayers )
{
    const Eigen::MatrixXf elevation      = Eigen::MatrixXf::Zero( SIZE, SIZE );
    Eigen::MatrixXf       variance       = Eigen::MatrixXf::Constant( SIZE, SIZE, 0.001f );
    Eigen::MatrixXf       traversability = Eigen::MatrixXf::Constant( SIZE, SIZE, 0.8f );
    variance( 3, 4 )       = UNKNOWN;
    traversability( 3, 4 ) = UNKNOWN;
    const locomotion_reference::TerrainMap terrain( Eigen::Vector2d::Zero(), RESOLUTION, elevation, variance, traversability );


    const std::optional<double> knownVariance       = terrain.getVariance( Eigen::Vector2d( 0.51, 0.49 ) );
    const std::optional<double> knownTraversability = terrain.getTraversability( Eigen::Vector2d( 0.51, 0.49 ) );
    ASSERT_TRUE( knownVariance.has_value() );
    ASSERT_TRUE( knownTraversability.has_value() );
    EXPECT_NEAR( *knownVariance, 0.001, HEIGHT_TOLERANCE );
    EXPECT_NEAR( *knownTraversability, 0.8, HEIGHT_TOLERANCE );


    // the cell containing ( 0.16, 0.19 ) is ( 3, 4 ), which is unknown
    EXPECT_FALSE( terrain.getVariance( Eigen::Vector2d( 0.16, 0.19 ) ).has_value() );
    EXPECT_FALSE( terrain.getTraversability( Eigen::Vector2d( 0.16, 0.19 ) ).has_value() );


    // missing layers
    const locomotion_reference::TerrainMap elevationOnly = buildMap( elevation );
    EXPECT_FALSE( elevationOnly.getVariance( Eigen::Vector2d( 0.5, 0.5 ) ).has_value() );
    EXPECT_FALSE( elevationOnly.getTraversability( Eigen::Vector2d( 0.5, 0.5 ) ).has_value() );
}


TEST( TerrainMap, SurfaceNormalOnFlatGroundPointsUp )
{
    const locomotion_reference::TerrainMap terrain = buildMap( Eigen::MatrixXf::Constant( SIZE, SIZE, 0.3f ) );

    const std::optional<Eigen::Vector3d> normal = terrain.computeSurfaceNormal( Eigen::Vector2d( 0.512, 0.437 ) );
    ASSERT_TRUE( normal.has_value() );
    EXPECT_NEAR( normal->x(), 0.0, NORMAL_TOLERANCE );
    EXPECT_NEAR( normal->y(), 0.0, NORMAL_TOLERANCE );
    EXPECT_NEAR( normal->z(), 1.0, NORMAL_TOLERANCE );
}


TEST( TerrainMap, SurfaceNormalOnAPlaneMatchesItsGradient )
{
    // plane z = a x + b y through the cell centres; its upward unit normal is ( -a, -b, 1 ) / sqrt( a^2 + b^2 + 1 )
    // with a = 0.2, b = -0.1: ( -0.2, 0.1, 1 ) / sqrt( 1.05 ) = ( -0.195180, 0.097590, 0.975900 )
    const double    a = 0.2;
    const double    b = -0.1;
    Eigen::MatrixXf elevation( SIZE, SIZE );
    for ( int i = 0; i < SIZE; ++i )
    {
        for ( int j = 0; j < SIZE; ++j )
        {
            elevation( i, j ) = static_cast<float>( a * i * RESOLUTION + b * j * RESOLUTION );
        }
    }
    const locomotion_reference::TerrainMap terrain = buildMap( elevation );


    // inside the map: central differences
    const std::optional<Eigen::Vector3d> inside = terrain.computeSurfaceNormal( Eigen::Vector2d( 0.512, 0.437 ) );
    ASSERT_TRUE( inside.has_value() );
    EXPECT_NEAR( inside->x(), -0.195180, NORMAL_TOLERANCE );
    EXPECT_NEAR( inside->y(), 0.097590, NORMAL_TOLERANCE );
    EXPECT_NEAR( inside->z(), 0.975900, NORMAL_TOLERANCE );
    EXPECT_NEAR( inside->norm(), 1.0, NORMAL_TOLERANCE );


    // on the last cell centre in x and y the samples one cell further are outside: one-sided differences, same plane
    const std::optional<Eigen::Vector3d> corner = terrain.computeSurfaceNormal( Eigen::Vector2d( 0.95, 0.95 ) );
    ASSERT_TRUE( corner.has_value() );
    EXPECT_NEAR( corner->x(), -0.195180, NORMAL_TOLERANCE );
    EXPECT_NEAR( corner->y(), 0.097590, NORMAL_TOLERANCE );
    EXPECT_NEAR( corner->z(), 0.975900, NORMAL_TOLERANCE );
}


TEST( TerrainMap, SurfaceNormalOfAnUnknownAreaIsNothing )
{
    // unknown block of cells 8 .. 12 in both directions: the centre and the samples one cell away find no valid cell
    Eigen::MatrixXf elevation = Eigen::MatrixXf::Constant( SIZE, SIZE, 0.2f );
    elevation.block( 8, 8, 5, 5 ).setConstant( UNKNOWN );
    const locomotion_reference::TerrainMap terrain = buildMap( elevation );

    EXPECT_FALSE( terrain.computeSurfaceNormal( Eigen::Vector2d( 10.0 * RESOLUTION, 10.0 * RESOLUTION ) ).has_value() );


    // outside the map
    EXPECT_FALSE( terrain.computeSurfaceNormal( Eigen::Vector2d( 5.0, -3.0 ) ).has_value() );
}


TEST( TerrainEstimate, BuildingBlocksByHand )
{
    // f_u = 0.25, f_v = 0.5: ( 0.75 * 0.5, 0.25 * 0.5, 0.75 * 0.5, 0.25 * 0.5 )
    EXPECT_TRUE( locomotion_reference::computeBilinearWeights( 0.25, 0.5 ).isApprox( Eigen::Vector4d( 0.375, 0.125, 0.375, 0.125 ) ) );

    // a missing value with zero weight is ignored; with positive weight the result is missing
    const double nan = std::numeric_limits<double>::quiet_NaN();
    EXPECT_NEAR( *locomotion_reference::computeSupportVariance( Eigen::Vector4d( 0.5, 0.5, 0, 0 ), Eigen::Vector4d( 0.01, 0.03, nan, nan ) ), 0.02, 1e-12 );
    EXPECT_FALSE( locomotion_reference::computeSupportVariance( Eigen::Vector4d( 0.5, 0.5, 0, 0 ), Eigen::Vector4d( 0.01, nan, 0, 0 ) ) );
    EXPECT_NEAR( *locomotion_reference::computeSupportTraversability( Eigen::Vector4d( 0.5, 0.5, 0, 0 ), Eigen::Vector4d( 1.0, 0.2, 0.0, 0.0 ) ), 0.2, 1e-12 );
    EXPECT_FALSE( locomotion_reference::computeSupportTraversability( Eigen::Vector4d( 1, 0, 0, 0 ), Eigen::Vector4d( nan, 1, 1, 1 ) ) );
}


TEST( TerrainEstimate, VarianceAndScoreShareTheHeightSupport )
{
    // 3 x 3 cells of 1 m from the origin, flat; cell ( 1, 1 ) lethal (score 0), variance 0.01 except 0.05 at ( 1, 1 ).
    // At ( 0.4, 0.4 ) the height is interpolated over cells ( 0..1, 0..1 ) with w = ( 0.36, 0.24, 0.24, 0.16 ):
    // tau = 0 (the lethal cell carries weight; the containing cell ( 0, 0 ) alone scored 1 before),
    // P = 0.84 * 0.01 + 0.16 * 0.05 = 0.0164.
    Eigen::MatrixXf elevation = Eigen::MatrixXf::Zero( 3, 3 );
    Eigen::MatrixXf variance  = Eigen::MatrixXf::Constant( 3, 3, 0.01f );
    Eigen::MatrixXf traversability = Eigen::MatrixXf::Ones( 3, 3 );
    variance( 1, 1 )       = 0.05f;
    traversability( 1, 1 ) = 0.0f;
    const locomotion_reference::TerrainMap map( Eigen::Vector2d::Zero(), 1.0, elevation, variance, traversability );

    const locomotion_reference::TerrainEstimate estimate = map.queryTerrainEstimate( Eigen::Vector2d( 0.4, 0.4 ) );
    EXPECT_EQ( estimate.provenance, locomotion_reference::TerrainProvenance::interpolated );
    EXPECT_NEAR( *estimate.height, 0.0, 1e-9 );
    EXPECT_NEAR( *estimate.traversability, 0.0, 1e-9 );
    EXPECT_NEAR( *estimate.variance, 0.0164, 1e-6 );
    EXPECT_NEAR( *map.getTraversability( Eigen::Vector2d( 0.4, 0.4 ) ), 1.0, 1e-9 );   // the containing-cell query, unchanged

    // ( 1, 0 ) unknown height: the block is invalid, the nearest valid cell ( 0, 0 ) supplies all three values
    elevation( 1, 0 ) = std::numeric_limits<float>::quiet_NaN();
    const locomotion_reference::TerrainMap holed( Eigen::Vector2d::Zero(), 1.0, elevation, variance, traversability );
    const locomotion_reference::TerrainEstimate nearest = holed.queryTerrainEstimate( Eigen::Vector2d( 0.4, 0.4 ) );
    EXPECT_EQ( nearest.provenance, locomotion_reference::TerrainProvenance::nearest_cell );
    EXPECT_NEAR( *nearest.traversability, 1.0, 1e-9 );
    EXPECT_NEAR( *nearest.variance, 0.01, 1e-7 );

    // outside: nothing
    EXPECT_EQ( map.queryTerrainEstimate( Eigen::Vector2d( 10.0, 0.0 ) ).provenance, locomotion_reference::TerrainProvenance::none );
}


// Reference: alg:locomotion-query-terrain-estimate (08.02).
TEST( TerrainMap, QueryReportsInferenceOnlyOnPositiveWeightSupport )
{
    const Eigen::MatrixXf elevation = Eigen::MatrixXf::Constant( 2, 2, 0.3f );
    Eigen::MatrixXf inferred = Eigen::MatrixXf::Zero( 2, 2 );
    inferred( 1, 1 ) = 1.0f;
    const locomotion_reference::TerrainMap terrain( Eigen::Vector2d::Zero(), RESOLUTION, elevation, {}, {}, inferred );

    const auto corner = terrain.queryTerrainEstimate( Eigen::Vector2d::Zero() );
    ASSERT_TRUE( corner.hasInferredSupport.has_value() );
    EXPECT_FALSE( *corner.hasInferredSupport );

    const auto centre = terrain.queryTerrainEstimate( Eigen::Vector2d::Constant( RESOLUTION / 2.0 ) );
    ASSERT_TRUE( centre.hasInferredSupport.has_value() );
    EXPECT_TRUE( *centre.hasInferredSupport );
    ASSERT_TRUE( centre.height.has_value() );
    EXPECT_NEAR( *centre.height, 0.3, HEIGHT_TOLERANCE );

    std::optional<bool> directSupport;
    EXPECT_TRUE( terrain.getRawElevation( Eigen::Vector2d::Constant( RESOLUTION ), &directSupport ).has_value() );
    ASSERT_TRUE( directSupport.has_value() );
    EXPECT_TRUE( *directSupport );

    const auto unknown = buildMap( elevation ).queryTerrainEstimate( Eigen::Vector2d::Zero() );
    EXPECT_FALSE( unknown.hasInferredSupport.has_value() );
}
