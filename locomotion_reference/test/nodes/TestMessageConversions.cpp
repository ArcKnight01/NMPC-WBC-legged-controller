/**
Unit tests of convertGridMapToTerrainMap's layer choice: elevation_layer and variance_layer pick which grid map layers are
read as the height and its variance (default elevation and variance), so the foothold planner can read a filtered layer
such as filled_elevation. No ROS node or executor runs; only grid_map and the TerrainMap.
*/

#include <gtest/gtest.h>

#include <grid_map_core/GridMap.hpp>

#include "locomotion_reference/nodes/MessageConversions.hpp"


namespace
{

    // Tolerance for heights stored as float in the map
    constexpr double HEIGHT_TOLERANCE = 1e-6;

    // A 1 m x 1 m map at 0.1 m: raw elevation 0.2 m with a 0.5 m spike, filtered height 0.2 m everywhere
    grid_map::GridMap createTwoLayerMap()
    {
        grid_map::GridMap gridMap( { "elevation", "variance", "filled_elevation", "filled_variance" } );
        gridMap.setFrameId( "odom" );
        gridMap.setGeometry( grid_map::Length( 1.0, 1.0 ), 0.1, grid_map::Position( 0.0, 0.0 ) );
        gridMap["elevation"].setConstant( 0.2f );
        gridMap["variance"].setConstant( 0.01f );
        gridMap["filled_elevation"].setConstant( 0.2f );
        gridMap["filled_variance"].setConstant( 0.002f );
        gridMap.atPosition( "elevation", grid_map::Position( 0.05, 0.05 ) ) = 0.5f;
        return gridMap;
    }

}


TEST( ConvertGridMapToTerrainMap, DefaultLayersReadElevationAndVariance )
{
    const locomotion_reference::TerrainMap terrain = locomotion_reference::convertGridMapToTerrainMap( createTwoLayerMap() );

    EXPECT_NEAR( *terrain.getRawElevation( Eigen::Vector2d( 0.05, 0.05 ) ), 0.5, HEIGHT_TOLERANCE );
    EXPECT_NEAR( *terrain.getVariance( Eigen::Vector2d( 0.05, 0.05 ) ), 0.01, HEIGHT_TOLERANCE );
}


TEST( ConvertGridMapToTerrainMap, ConfiguredLayersReadTheFilteredHeight )
{
    const locomotion_reference::TerrainMap terrain =
        locomotion_reference::convertGridMapToTerrainMap( createTwoLayerMap(), "traversability", "filled_elevation", "filled_variance" );

    EXPECT_NEAR( *terrain.getRawElevation( Eigen::Vector2d( 0.05, 0.05 ) ), 0.2, HEIGHT_TOLERANCE );
    EXPECT_NEAR( *terrain.getVariance( Eigen::Vector2d( 0.05, 0.05 ) ), 0.002, HEIGHT_TOLERANCE );
}


TEST( ConvertGridMapToTerrainMap, MissingVarianceLayerLeavesNoVariance )
{
    const locomotion_reference::TerrainMap terrain =
        locomotion_reference::convertGridMapToTerrainMap( createTwoLayerMap(), "traversability", "filled_elevation", "plane_variance" );

    EXPECT_NEAR( *terrain.getRawElevation( Eigen::Vector2d( -0.25, 0.35 ) ), 0.2, HEIGHT_TOLERANCE );
    EXPECT_FALSE( terrain.getVariance( Eigen::Vector2d( -0.25, 0.35 ) ).has_value() );
}
