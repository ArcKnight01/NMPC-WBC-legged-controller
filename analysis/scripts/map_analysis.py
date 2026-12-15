#!/usr/bin/env python3
"""
Created on Sun Dec 13 2026

Final maps of a run: the last elevation map and costmap in a bag, compared with the world's exact ground truth height.

    python3 map_analysis.py <bag> [--map-topic /elevation_mapping_node/elevation_map_terrain] [--costmap-topic /costmap]
                            [--world go2_terrain_course] [--output-dir ../figures/maps_<bag>] [--show]

A bag is a folder in analysis/data/ (or a path), recorded with record_bag:=true. Every panel is in the odometry frame
(the map's frame; spawn at the origin facing +x) with the run's trajectories on top:

    elevation          h( c ), the map's elevation layer (raw), last message of --map-topic
    ground truth       h_gt( c ), the world's exact height (worlds/meshes/<world>_heights.npz) at the cell centre,
                       shifted by the run's spawn: EVALUATION ONLY
    elevation error    e( c ) = h( c ) - h_gt( c ), and e( c ) - median( e ) (the constant odometry z offset removed)
    variance           P( c ), the map's variance layer where h( c ) is known (log scale)
    footprint cost     footprint_cost of --costmap-topic (white cheap, dark expensive, red at or above 20 or lethal)
    terrain class      min over headings of footprint_class_<deg>: 0 infeasible, 1 unknown, 2 provisional, 3 assessed

The map is built in the estimated frame, so with estimated odometry e( c ) also holds the estimator's drift.
Figures: final_maps.png (dpi 150); map_stats.csv.
"""

import argparse
import pathlib

import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
import rosbag2_py
from matplotlib.colors import BoundaryNorm, ListedColormap, LogNorm
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

from goal_trajectory_analysis import WORLDS_DIR, get_run
from read_bags import ANALYSIS_ROOT


def read_last_message( bag : pathlib.Path, topic : str ):
    """Read the last message of a topic in a bag, deserialized; None if the bag has no such topic."""


    reader = rosbag2_py.SequentialReader()
    reader.open( rosbag2_py.StorageOptions( uri = str( bag ), storage_id = "" ), rosbag2_py.ConverterOptions( "", "" ) )
    types = { t.name : t.type for t in reader.get_all_topics_and_types() }
    if topic not in types:
        return None
    reader.set_filter( rosbag2_py.StorageFilter( topics = [ topic ] ) )
    last = None
    while reader.has_next():
        _, data, _ = reader.read_next()
        last = data
    return None if last is None else deserialize_message( last, get_message( types[ topic ] ) )


def get_grid_map_layer( grid_map, name : str ) -> np.ndarray:
    """
    Return a grid_map_msgs/GridMap layer as a [ row, column ] array, the circular buffer unrolled.

    Parameters
    ----------
    grid_map : grid_map_msgs/msg/GridMap
        Map message; its layers are stored column-major and start at ( outer_start_index, inner_start_index ).
    name : str
        Layer name; raises ValueError when the map has no such layer.

    Returns
    -------
    ndarray, shape (rows, columns)
        Layer values in the layer's unit; row 0 at max x, column 0 at max y, NaN for unknown cells.
    """


    a = grid_map.data[ list( grid_map.layers ).index( name ) ]
    columns, rows = a.layout.dim[ 0 ].size, a.layout.dim[ 1 ].size        # column-major storage
    layer = np.array( a.data, dtype = float ).reshape( columns, rows ).T
    return np.roll( layer, ( -grid_map.outer_start_index, -grid_map.inner_start_index ), axis = ( 0, 1 ) )


def get_grid_map_cell_centres( grid_map ) -> tuple[ np.ndarray, np.ndarray ]:
    """Compute x( row ), y( column ) of the cell centres: x = c_x + L_x / 2 - ( i + 1/2 ) r, y = c_y + L_y / 2 - ( j + 1/2 ) r."""


    r, c = grid_map.info.resolution, grid_map.info.pose.position
    rows, columns = round( grid_map.info.length_x / r ), round( grid_map.info.length_y / r )
    x = c.x + grid_map.info.length_x / 2 - ( np.arange( rows ) + 0.5 ) * r
    y = c.y + grid_map.info.length_y / 2 - ( np.arange( columns ) + 0.5 ) * r
    return x, y


def get_ground_truth_heights( x : np.ndarray, y : np.ndarray, world : str, spawn : list ) -> np.ndarray | None:
    """
    Sample h_gt at the odom-frame cell centres ( x, y ) from the world's exact ground truth height grid.

    Each centre is moved to the world frame, ( x + spawn_x, y + spawn_y ), and takes the grid sample whose axis values are
    the first at or above it on each axis (searchsorted), which is within one grid spacing of the nearest sample.

    Parameters
    ----------
    x : ndarray, shape (R,)
        Cell-centre x of each map row, m, odom frame.
    y : ndarray, shape (C,)
        Cell-centre y of each map column, m, odom frame.
    world : str
        World name or path; its stem selects worlds/meshes/<stem>_heights.npz.
    spawn : list of float
        Spawn x, y in the world frame, m.

    Returns
    -------
    ndarray, shape (R, C), or None
        h_gt, m; NaN outside the grid; None when the world has no height grid.
    """


    heights = WORLDS_DIR / "meshes" / f"{pathlib.Path( world ).stem}_heights.npz"
    if not heights.is_file():
        return None
    grid = np.load( heights )
    xw, yw = x + spawn[ 0 ], y + spawn[ 1 ]
    i = np.clip( np.searchsorted( grid[ "x_axis" ], xw ), 0, len( grid[ "x_axis" ] ) - 1 )
    j = np.clip( np.searchsorted( grid[ "y_axis" ], yw ), 0, len( grid[ "y_axis" ] ) - 1 )
    h = grid[ "height" ][ i[ :, None ], j[ None, : ] ].astype( float )
    outside_x = ( xw < grid[ "x_axis" ][ 0 ] ) | ( xw > grid[ "x_axis" ][ -1 ] )
    outside_y = ( yw < grid[ "y_axis" ][ 0 ] ) | ( yw > grid[ "y_axis" ][ -1 ] )
    h[ outside_x, : ] = np.nan
    h[ :, outside_y ] = np.nan
    return h


def plot_layer( ax, layer : np.ndarray, x : np.ndarray, y : np.ndarray, title : str, label : str, **options ) -> None:
    """Plot one map layer in the odom frame (x up, y left, as seen from above); unknown cells blue."""


    extent = [ y[ 0 ] + ( y[ 0 ] - y[ 1 ] ) / 2, y[ -1 ] - ( y[ 0 ] - y[ 1 ] ) / 2, x[ -1 ] - ( x[ 0 ] - x[ 1 ] ) / 2, x[ 0 ] + ( x[ 0 ] - x[ 1 ] ) / 2 ]
    image = ax.imshow( np.ma.masked_invalid( layer ), extent = extent, origin = "upper", interpolation = "nearest", **options )
    ax.set_facecolor( "#4a6fd0" )
    ax.set_title( title, fontsize = 10 )
    ax.set_xlabel( "y (m, odom, +y left)" )
    ax.set_ylabel( "x (m, odom)" )
    plt.colorbar( image, ax = ax, label = label, shrink = 0.75 )


def plot_trajectories( ax, run : dict ) -> None:
    """Plot the ground truth, estimate, last planned path and goal poses, in the odom frame (horizontal axis y)."""


    if run[ "planned" ] is not None and len( run[ "planned" ] ):
        ax.plot( run[ "planned" ][ :, 1 ], run[ "planned" ][ :, 0 ], "k:", linewidth = 1.0, label = "last planned path" )
    ax.plot( run[ "estimate" ][ "y" ], run[ "estimate" ][ "x" ], "-.", color = "orange", linewidth = 1.2, label = "estimate" )
    ax.plot( run[ "truth" ][ "y" ], run[ "truth" ][ "x" ], "-", color = "lime", linewidth = 1.5, label = "ground truth" )
    if run[ "goals" ] is not None:
        ax.plot( run[ "goals" ][ "y" ], run[ "goals" ][ "x" ], "k*", markersize = 10, label = "goal poses" )
    ax.legend( loc = "lower left", fontsize = 7 )


def main() -> None:
    """Plot the final elevation map and costmap of one bag against the exact ground truth height and write the map statistics."""


    parser = argparse.ArgumentParser( description = __doc__, formatter_class = argparse.RawDescriptionHelpFormatter )
    parser.add_argument( "bag", help = "bag folder (analysis/data/<name> or a path)" )
    parser.add_argument( "--map-topic", default = "/elevation_mapping_node/elevation_map_terrain" )
    parser.add_argument( "--costmap-topic", default = "/costmap" )
    parser.add_argument( "--world", default = "go2_terrain_course", help = "world when the bag has no <bag>.run.yaml (spawn ( 0, 0 ))" )
    parser.add_argument( "--output-dir", type = pathlib.Path, default = None, help = "default: analysis/figures/maps_<bag>" )
    parser.add_argument( "--show", action = "store_true" )
    arguments = parser.parse_args()

    run = get_run( arguments.bag, pathlib.Path( arguments.bag ).name, 0.5, arguments.world )
    bag = pathlib.Path( arguments.bag ).expanduser()
    elevation_map = read_last_message( bag, arguments.map_topic )
    if elevation_map is None:
        raise SystemExit( f"{bag.name}: no {arguments.map_topic}" )
    costmap = read_last_message( bag, arguments.costmap_topic )

    x, y      = get_grid_map_cell_centres( elevation_map )
    h         = get_grid_map_layer( elevation_map, "elevation" )
    P         = get_grid_map_layer( elevation_map, "variance" )
    P[ ~np.isfinite( h ) ] = np.nan                                     # variance of unmeasured cells is the initial value, not data
    world     = run[ "description" ].get( "world", arguments.world )
    h_gt      = get_ground_truth_heights( x, y, world, run[ "description" ].get( "spawn", [ 0.0, 0.0 ] ) )
    e         = h - h_gt if h_gt is not None else np.full_like( h, np.nan )
    e_offset  = np.nanmedian( e ) if np.isfinite( e ).any() else np.nan

    figure, axes = plt.subplots( 2, 3, figsize = ( 24, 15 ) )
    plot_layer( axes[ 0, 0 ], h, x, y, f"elevation (raw), {arguments.map_topic}", "h (m)", cmap = "viridis" )
    if h_gt is not None:
        plot_layer( axes[ 0, 1 ], h_gt, x, y, f"exact ground truth height ({pathlib.Path( world ).stem})", "h_gt (m)", cmap = "viridis",
                    vmin = np.nanmin( h ), vmax = np.nanmax( h ) )
    limit = 0.10
    plot_layer( axes[ 0, 2 ], e - e_offset, x, y, f"elevation error h - h_gt - median ( median {e_offset:+.3f} m removed)",
                "e (m, + map above truth)", cmap = "RdBu_r", vmin = -limit, vmax = limit )
    plot_layer( axes[ 1, 0 ], P, x, y, "variance (raw)", "P (m^2, log)", cmap = "magma",
                norm = LogNorm( vmin = max( np.nanmin( P[ P > 0 ] ), 1e-6 ) if ( P > 0 ).any() else 1e-6, vmax = max( np.nanmax( P ), 1e-5 ) ) )
    stats = { "bag" : bag.name, "known_cells" : int( np.isfinite( h ).sum() ),
              "error_median_m" : e_offset, "error_rms_m" : float( np.sqrt( np.nanmean( e ** 2 ) ) ),
              "error_rms_offset_removed_m" : float( np.sqrt( np.nanmean( ( e - e_offset ) ** 2 ) ) ),
              "error_p95_abs_offset_removed_m" : float( np.nanpercentile( np.abs( e - e_offset ), 95 ) ),
              "variance_median_m2" : float( np.nanmedian( P ) ) }
    if costmap is not None:
        xc, yc = get_grid_map_cell_centres( costmap )
        cost   = get_grid_map_layer( costmap, "footprint_cost" )
        cost[ np.isinf( cost ) ] = 1e9
        greys  = plt.get_cmap( "Greys" ).copy()
        greys.set_over( "red" )
        plot_layer( axes[ 1, 1 ], cost, xc, yc, f"footprint_cost, {arguments.costmap_topic}", "cost (red: >= 20 or lethal)",
                    cmap = greys, vmin = 1, vmax = 20 )
        classes = [ n for n in costmap.layers if n.startswith( "footprint_class_" ) ]
        if classes:
            kappa = np.nanmin( np.stack( [ get_grid_map_layer( costmap, n ) for n in classes ] ), axis = 0 )
            plot_layer( axes[ 1, 2 ], kappa, xc, yc, "terrain class, worst over headings", "0 infeasible, 1 unknown, 2 provisional, 3 assessed",
                        cmap = ListedColormap( [ "red", "#4a6fd0", "gold", "#2ca02c" ] ), norm = BoundaryNorm( [ -0.5, 0.5, 1.5, 2.5, 3.5 ], 4 ) )
            for k, name in enumerate( [ "infeasible", "unknown", "provisional", "assessed" ] ):
                stats[ f"class_{name}_fraction" ] = float( np.mean( kappa[ np.isfinite( kappa ) ] == k ) )
    else:
        for ax in axes[ 1, 1: ]:
            ax.text( 0.5, 0.5, f"no {arguments.costmap_topic} in this bag\n(use_costmap:=false)", ha = "center", va = "center", transform = ax.transAxes )
            ax.set_axis_off()
    for ax in axes.flat:
        if ax.has_data():
            plot_trajectories( ax, run )
    figure.suptitle( f"Final maps: {bag.name}" )
    figure.tight_layout()

    output = arguments.output_dir or ANALYSIS_ROOT / "figures" / f"maps_{bag.name}"
    output.mkdir( parents = True, exist_ok = True )
    figure.savefig( output / "final_maps.png", dpi = 150 )
    pd.DataFrame( [ stats ] ).to_csv( output / "map_stats.csv", index = False )
    print( pd.Series( stats ).to_string() )
    print( f"figures: {output}" )
    if arguments.show:
        plt.show()


if __name__ == "__main__":
    main()
