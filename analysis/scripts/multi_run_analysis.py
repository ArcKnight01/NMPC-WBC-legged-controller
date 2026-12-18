#!/usr/bin/env python3
"""
Created on Tue Dec 15 2026
Repeated runs of one test, combined to average out run-to-run noise. Each --group is one test: a label and its bags
(e.g. three runs of the same settings). Per group, one plot per figure (groups side by side when 2 or 3 are compared):
    goal_trajectories_multi.png  every run's ground truth and estimate overlaid on the terrain, the mean ground-truth
                                 path, the goals, and the goals reached per run and on average
    final_map_elevation.png, final_map_variance.png, final_map_footprint_cost.png (when a costmap was recorded),
    final_map_traversability.png (when the map has geometric_traversability or traversability)
                                 the final elevation, its reported variance, the costmap's footprint cost (lethal cells
                                 bright red) and the traversability (0 lethal to 1 free), each averaged over the group's runs on one odom grid (cells need 2 valid runs)
    elevation_error_signed.png, elevation_error_rms.png
                                 the mean signed and root-mean-square error of the final elevation against the exact ground
                                 truth height (cm)
    heading_yaw.png, heading_route_distance.png, heading_waypoints_passed.png
                                 route, simulator and estimated yaw (degrees, unwrapped), the simulator's cross-track error
                                 and the waypoints passed (a step), on a time axis from when both streams were available,
                                 with each run's first event (stumble, off route or turn-back) marked
    lateral_drift.png            signed cross-track error to the route (positive left) of the simulator and the estimate,
                                 with the waypoint passes marked
    bspline_references.png, bspline_tracking_error.png, bspline_command.png
                                 with follower_reference bspline: every published B-spline reference, the estimate's
                                 distance to the reference in force, and the command
    multi_run.csv                one row per run: goals or waypoints reached, first event time and kind, mean and
                                 maximum cross-track error, final yaw and position error
    python3 multi_run_analysis.py --group pitch1 <bag> <bag> <bag> --group pitch0 <bag> <bag> <bag>
        [--map-topic /elevation_mapping_node/elevation_map_terrain] [--costmap-topic /costmap] [--tolerance 0.5]
        [--pass-radius 0.6] [--tilt-limit 0.35] [--cross-track-limit 0.5] [--turn-back-limit 2.0]
        [--world go2_terrain_course] [--output-dir ../figures/multi_<first label>] [--show]
Figures follow traversability docs/coding-standards/plotting-format.md (figure_format.py): title, subtitle from the run
settings, legend below the panels, caption leading with the result.
A bag is a folder in analysis/data/ or a path (traversability's analysis/data holds the route-test bags). Ground truth
is shifted by its first sample into the odom frame and is used for evaluation only.
The reference path is the route of <bag>.run.yaml (route_start_frame, fixed routes) or, without one, the goals sent.
"""
import argparse
import pathlib
import matplotlib
import matplotlib.lines
import matplotlib.patches
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from matplotlib.colors import LogNorm
from figure_format import ( ESTIMATE_STYLE, LETHAL_COLOR, NO_DATA_COLOR, ROUTE_STYLE, SIMULATOR_STYLE, START_STYLE, create_figure,
                            finish_figure, get_group_subtitles, get_result_line, insert_gaps, set_panel_heading )
from goal_trajectory_analysis import get_run, plot_terrain
from map_analysis import get_grid_map_cell_centres, get_grid_map_layer, get_ground_truth_heights, read_last_message
from read_bags import ANALYSIS_ROOT, read_bag


#: Odom-frame grid on which the final maps of a group are averaged: x and y bounds (m) and cell size (m).
GRID_BOUNDS = ( -7.0, 8.0, -6.0, 10.0 )
GRID_CELL   = 0.05


def resample_path_by_arc_length( xy : np.ndarray, sample_count : int, arc_length : float ) -> np.ndarray:
    """
    Resample a path at equal steps of arc length from its start up to a given arc length.

    s_0 = 0, s_k = s_(k-1) + | p_k - p_(k-1) |;  for u_j = j / ( M - 1 ) * L, j = 0..M-1:  q_j = p( u_j ), linear in s.

    Parameters
    ----------
    xy : ndarray, shape (n, 2)
        p_k, path points, m.
    sample_count : int
        M, number of samples.
    arc_length : float
        L <= s_last, m: the arc length the samples span.

    Returns
    -------
    ndarray, shape (M, 2)
        q_j, m.
    """


    # Reference: 07.07 eq:eval-arc-length-resample
    # Companion: 07.07 eq:eval-arc-length-resample
    # pseudo-code:
    # s = cumulative sum of | p_k - p_(k-1) |, starting at 0;  u = linspace( 0, L, M );  q = interp( u, s, p ) per axis


    s = np.concatenate( ( [ 0.0 ], np.cumsum( np.hypot( *np.diff( xy, axis = 0 ).T ) ) ) )
    u = np.linspace( 0.0, arc_length, sample_count )
    return np.column_stack( ( np.interp( u, s, xy[ :, 0 ] ), np.interp( u, s, xy[ :, 1 ] ) ) )


def compute_mean_path( paths : list[ np.ndarray ], sample_count : int = 400 ) -> np.ndarray:
    """
    Average paths point by point at equal arc length, over the length every run covered:
    L = min over r of s_last^r;  qbar_j = ( 1 / R ) sum_r q_j^r( L ).

    Parameters
    ----------
    paths : list of ndarray, shape (n_r, 2)
        The R runs' paths, m.
    sample_count : int
        M, samples per path.

    Returns
    -------
    ndarray, shape (M, 2)
        qbar_j, m. It ends where the shortest run ended; the overlaid runs show the rest.
    """


    # Reference: 07.07 eq:eval-mean-path
    # Companion: 07.07 eq:eval-mean-path
    # pseudo-code:
    # L = min over r of the arc length of path_r;  for each run r: q^r = resample_path_by_arc_length( path_r, M, L );  qbar = mean over r of q^r


    arc_length = min( np.sum( np.hypot( *np.diff( p, axis = 0 ).T ) ) for p in paths )
    return np.mean( [ resample_path_by_arc_length( p, sample_count, arc_length ) for p in paths ], axis = 0 )


def compute_cross_track_error( points : np.ndarray, polyline : np.ndarray ) -> np.ndarray:
    """
    Distance from each point to a polyline: d( p ) = min over segments i of | p - clamp-projection of p onto [ a_i, b_i ] |.

    For segment [ a, b ]: lambda = clip( ( p - a ) . ( b - a ) / | b - a |^2, 0, 1 ),  c = a + lambda ( b - a ),  d_i = | p - c |.

    Parameters
    ----------
    points : ndarray, shape (n, 2)
        p, m.
    polyline : ndarray, shape (m, 2)
        Reference path vertices, m (m >= 2).

    Returns
    -------
    ndarray, shape (n,)
        d( p ), m.
    """


    # Reference: 07.07 eq:eval-cross-track-error
    # Companion: 07.07 eq:eval-cross-track-error
    # pseudo-code:
    # for each segment ( a, b ): lambda = clip( ( p - a ) . ( b - a ) / | b - a |^2, 0, 1 );  d_i = | p - ( a + lambda ( b - a ) ) |
    # d = min over segments of d_i


    a, b = polyline[ :-1 ], polyline[ 1: ]
    ab = b - a
    length_squared = np.maximum( np.sum( ab * ab, axis = 1 ), 1e-12 )
    ap = points[ :, None, : ] - a[ None, :, : ]
    lam = np.clip( np.sum( ap * ab[ None ], axis = 2 ) / length_squared[ None ], 0.0, 1.0 )
    closest = a[ None ] + lam[ :, :, None ] * ab[ None ]
    return np.min( np.hypot( *( points[ :, None, : ] - closest ).transpose( 2, 0, 1 ) ), axis = 1 )


def compute_waypoint_advances( truth : pd.DataFrame, waypoints : np.ndarray, pass_radius : float ) -> list[ float ]:
    """
    Times at which the ground truth reaches each waypoint in order: t_i = first t > t_(i-1) with | p( t ) - w_i | < r_pass.

    Parameters
    ----------
    truth : DataFrame
        Columns t (s), x, y (m).
    waypoints : ndarray, shape (m, 2)
        w_i, m, in order.
    pass_radius : float
        r_pass, m (the follower's pass_radius).

    Returns
    -------
    list of float
        t_i, s, for the waypoints reached; it ends at the first waypoint never reached.
    """


    # Reference: 07.07 eq:eval-waypoint-advances
    # Companion: 07.07 eq:eval-waypoint-advances
    # pseudo-code:
    # t_prev = -inf;  for each w_i: hits = t > t_prev with | p - w_i | < r;  if none: stop;  t_i = first hit;  t_prev = t_i


    times, previous = [], -np.inf
    t, xy = truth[ "t" ].to_numpy(), truth[ [ "x", "y" ] ].to_numpy()
    for w in waypoints:
        hits = np.flatnonzero( ( t > previous ) & ( np.hypot( *( xy - w ).T ) < pass_radius ) )
        if not len( hits ):
            break
        previous = t[ hits[ 0 ] ]
        times.append( previous )
    return times


def compute_reference_heading( points : np.ndarray, polyline : np.ndarray ) -> np.ndarray:
    """
    Heading of the closest reference segment at each point: psi_ref( p ) = atan2( b_y - a_y, b_x - a_x ) of the segment that
    attains the cross-track distance d( p ).

    Parameters
    ----------
    points : ndarray, shape (n, 2)
        p, m.
    polyline : ndarray, shape (m, 2)
        Reference path vertices, m.

    Returns
    -------
    ndarray, shape (n,)
        psi_ref, rad.
    """


    # Reference: 07.07 eq:eval-reference-heading
    # Companion: 07.07 eq:eval-reference-heading
    # pseudo-code:
    # i*( p ) = argmin over segments of d_i( p ) (as compute_cross_track_error);  psi_ref = atan2( ab_y, ab_x ) of segment i*


    a, b = polyline[ :-1 ], polyline[ 1: ]
    ab = b - a
    length_squared = np.maximum( np.sum( ab * ab, axis = 1 ), 1e-12 )
    ap = points[ :, None, : ] - a[ None, :, : ]
    lam = np.clip( np.sum( ap * ab[ None ], axis = 2 ) / length_squared[ None ], 0.0, 1.0 )
    closest = a[ None ] + lam[ :, :, None ] * ab[ None ]
    nearest = np.argmin( np.hypot( *( points[ :, None, : ] - closest ).transpose( 2, 0, 1 ) ), axis = 1 )
    return np.arctan2( ab[ nearest, 1 ], ab[ nearest, 0 ] )


def find_first_event( truth : pd.DataFrame, cross_track : np.ndarray, reference_heading : np.ndarray, tilt_limit : float,
                      cross_track_limit : float, turn_back_limit : float ) -> tuple[ float, str ]:
    """
    First stumble or turn-back: the earliest t with |roll| or |pitch| > tilt_limit (stumble), d > cross_track_limit (off route)
    or | wrap( yaw - psi_ref ) | > turn_back_limit (turn-back), all from ground truth.

    Returns
    -------
    (float, str)
        t_event (s; the run's end when none) and its kind ("stumble", "off route", "turn-back" or "none").
    """


    # Reference: 07.07 eq:eval-first-event
    # Companion: 07.07 eq:eval-first-event
    # pseudo-code:
    # for each test ( stumble, off route, turn-back ): t_k = first t where it holds;  event = the smallest t_k


    t = truth[ "t" ].to_numpy()
    heading_error = np.angle( np.exp( 1j * ( truth[ "yaw" ].to_numpy() - reference_heading ) ) )
    tests = { "stumble"   : ( np.abs( truth[ "roll" ] ) > tilt_limit ) | ( np.abs( truth[ "pitch" ] ) > tilt_limit ),
              "off route" : cross_track > cross_track_limit,
              "turn-back" : np.abs( heading_error ) > turn_back_limit }
    firsts = { kind : t[ np.flatnonzero( np.asarray( mask ) )[ 0 ] ] for kind, mask in tests.items() if np.asarray( mask ).any() }
    if not firsts:
        return t[ -1 ], "none"
    kind = min( firsts, key = firsts.get )
    return firsts[ kind ], kind


def get_reference_path( run : dict ) -> np.ndarray | None:
    """The route of <bag>.run.yaml (route_start_frame, odom frame, from the spawn) or the goals sent; None without either."""


    route = run[ "description" ].get( "route_start_frame" )
    if route:
        return np.vstack( ( [ 0.0, 0.0 ], np.reshape( route, ( -1, 2 ) ) ) )
    goals = run[ "goals" ]
    return None if goals is None else np.vstack( ( [ 0.0, 0.0 ], goals[ [ "x", "y" ] ].to_numpy() ) )


#: Further final-map layers read when present (owner 2026-12-18): the hole-filled elevation and variance the footholds read,
#: the terrain features behind traversability, the foot-contact ground prior and the inferred-cell mask.
EXTRA_MAP_LAYERS     = [ "filled_elevation", "filled_variance", "slope", "step", "roughness", "prior_elevation", "inferred" ]

#: Further costmap layers read when present (planner runs): the thresholded, inflated planning traversability and the follower's free corridor.
EXTRA_COSTMAP_LAYERS = [ "planning_traversability", "corridor_free" ]


#: Extra layers in the per-run analysis (owner 2026-12-18); slope, step, roughness, prior elevation and the planning layers
#: appear only in the report figures (final_report_plots.py).
PER_RUN_EXTRA_LAYERS = [ "filled_elevation", "filled_variance", "inferred" ]


def get_extra_layer_styles( finite ) -> list[ tuple ]:
    """( layer, heading, imshow options, colour bar label, note ) for the extra layers; finite( name ) gives a layer's finite values."""


    def span( name ):
        v = finite( name )
        return ( { "vmin" : np.percentile( v, 1 ), "vmax" : np.percentile( v, 99 ) } if v.size else { "vmin" : 0.0, "vmax" : 1.0 } )
    def log_span( name ):
        v = finite( name ); v = v[ v > 0 ]
        return { "norm" : LogNorm( max( np.percentile( v, 1 ), 1e-6 ), max( np.percentile( v, 99 ), 1e-5 ) ) if v.size else LogNorm( 1e-6, 1e-3 ) }
    return [ ( "filled_elevation", "hole-filled elevation", { "cmap" : "terrain", **span( "filled elevation" ) }, "Elevation (m)",
               "The elevation with holes filled: the layer the foothold heights read." ),
             ( "filled_variance", "hole-filled elevation variance", { "cmap" : "viridis", **log_span( "filled variance" ) }, "Variance (m², log scale)",
               "Variance of the filled elevation (reset-range values of 100 m² and above excluded)." ),
             ( "slope", "slope", { "cmap" : "magma", **span( "slope" ) }, "Slope (rad)", "Local surface slope, one input to traversability." ),
             ( "step", "step height", { "cmap" : "magma", **span( "step" ) }, "Step (m)", "Local step height, one input to traversability." ),
             ( "roughness", "roughness", { "cmap" : "magma", **span( "roughness" ) }, "Roughness (m)", "Local roughness, one input to traversability." ),
             ( "prior_elevation", "foot-contact ground prior", { "cmap" : "terrain", **span( "prior elevation" ) }, "Elevation (m)",
               "Ground heights from the feet in contact, used as a prior where the sensors see nothing." ),
             ( "inferred", "inferred cells", { "cmap" : "Blues", "vmin" : 0.0, "vmax" : 1.0 }, "Fraction of runs inferred",
               "1 where the cell was filled by inference rather than measured." ),
             ( "planning_traversability", "planning traversability", { "cmap" : "RdYlGn", "vmin" : 0.0, "vmax" : 1.0 }, "Traversability (0 lethal to 1 free)",
               "Cell traversability thresholded and disk-inflated for the planner." ),
             ( "corridor_free", "free corridor", { "cmap" : "RdYlGn", "vmin" : 0.0, "vmax" : 1.0 }, "Free fraction (1 free)",
               "The follower's corridor: free cells after eroding by the robot envelope." ) ]


def get_final_layers( bag : pathlib.Path, map_topic : str, costmap_topic : str, run : dict ) -> dict:
    """Final elevation, its error against the exact ground truth height, variance, traversability ( geometric_traversability, else
    traversability ) and footprint cost, with their cell centres."""


    layers = {}
    elevation_map = read_last_message( bag, map_topic )
    if elevation_map is not None:
        x, y = get_grid_map_cell_centres( elevation_map )
        h = get_grid_map_layer( elevation_map, "elevation" )
        h_gt = get_ground_truth_heights( x, y, run[ "description" ].get( "world", "go2_terrain_course" ),
                                         run[ "description" ].get( "spawn", [ 0.0, 0.0 ] ) )
        layers[ "elevation" ] = ( x, y, h )
        if h_gt is not None:
            e = h - h_gt
            layers[ "elevation error" ] = ( x, y, e - np.nanmedian( e ) if np.isfinite( e ).any() else e )
        if "variance" in elevation_map.layers:
            layers[ "variance" ] = ( x, y, np.where( np.isfinite( h ), get_grid_map_layer( elevation_map, "variance" ), np.nan ) )
        for name in ( "geometric_traversability", "traversability" ):        # the first present; NaN is unknown
            if name in elevation_map.layers:
                layers[ "traversability" ] = ( x, y, get_grid_map_layer( elevation_map, name ) )
                break
        for name in EXTRA_MAP_LAYERS:                                     # owner 2026-12-18: the other mapper layers too
            if name in elevation_map.layers:
                layers[ name.replace( "_", " " ) ] = ( x, y, get_grid_map_layer( elevation_map, name ) )
    costmap = read_last_message( bag, costmap_topic )
    if costmap is not None and "footprint_cost" in costmap.layers:
        x, y = get_grid_map_cell_centres( costmap )
        layers[ "footprint cost" ] = ( x, y, get_grid_map_layer( costmap, "footprint_cost" ) )
    if costmap is not None:
        x, y = get_grid_map_cell_centres( costmap )
        for name in EXTRA_COSTMAP_LAYERS:
            if name in costmap.layers:
                layers[ name.replace( "_", " " ) ] = ( x, y, get_grid_map_layer( costmap, name ) )
    return layers


def accumulate_on_grid( total : np.ndarray, count : np.ndarray, x : np.ndarray, y : np.ndarray, layer : np.ndarray ) -> None:
    """
    Add a layer to the common odom grid by nearest cell: S( g ) += v( c ), N( g ) += 1 for each finite cell c, g = cell of c.
    The group mean is S / N where N > 0.
    """


    # Reference: 07.07 eq:eval-map-mean
    # Companion: 07.07 eq:eval-map-mean
    # pseudo-code:
    # for each map cell c with finite v: g = ( floor( ( x_c - x_min ) / dc ), floor( ( y_c - y_min ) / dc ) );  S[ g ] += v;  N[ g ] += 1


    xs, ys = np.meshgrid( x, y, indexing = "ij" )
    i = np.floor( ( xs - GRID_BOUNDS[ 0 ] ) / GRID_CELL ).astype( int )
    j = np.floor( ( ys - GRID_BOUNDS[ 2 ] ) / GRID_CELL ).astype( int )
    valid = np.isfinite( layer ) & ( i >= 0 ) & ( i < total.shape[ 0 ] ) & ( j >= 0 ) & ( j < total.shape[ 1 ] )
    np.add.at( total, ( i[ valid ], j[ valid ] ), layer[ valid ] )
    np.add.at( count, ( i[ valid ], j[ valid ] ), 1 )


def get_group_heading( label : str, runs : list[ dict ] ) -> str:
    """A panel heading: the group label with underscores as spaces and the run count."""


    return f"{label.replace( '_', ' ' )}  ({len( runs )} run{'s' if len( runs ) > 1 else ''})"


def plot_trajectory_groups( groups : list[ tuple[ str, list[ dict ] ] ], task : str = "waypoints" ) -> plt.Figure:
    """One panel per group: terrain, the commanded route, each run's estimate and simulator trajectory, their mean and the start."""


    all_runs = [ r for _, runs in groups for r in runs ]
    subtitle, details = get_group_subtitles( groups )
    heading_lines = 1 + max( d.count( "\n" ) + 1 if d else 0 for d in details.values() )
    multi = any( len( runs ) > 1 for _, runs in groups )
    route_name = "waypoint route" if task == "waypoints" else "goal-pose route"
    figure, axes = create_figure( f"Following the {route_name}" if len( groups ) == 1 else f"{route_name.capitalize()} following, compared",
                                  subtitle, 1, len( groups ), heading_lines = heading_lines, panel_size = ( 6.5, 6.5 ),
                                  legend_lines = 2, caption_lines = 2 + len( groups ), wspace = 0.25 )
    handles, bounds = {}, []
    for ax, ( label, runs ) in zip( axes[ 0 ], groups ):
        plot_terrain( ax, runs[ 0 ][ "description" ] )
        reference = get_reference_path( runs[ 0 ] )
        goals = runs[ 0 ][ "goals" ]
        if reference is not None:
            handles[ "Commanded route" ], = ax.plot( reference[ :, 0 ], reference[ :, 1 ], marker = "o", markersize = 4, label = "Commanded route", **ROUTE_STYLE )
        elif goals is not None:
            handles[ "Commanded goals" ], = ax.plot( goals[ "x" ], goals[ "y" ], marker = "o", markersize = 5, label = "Commanded goals", **ROUTE_STYLE )
        for run in runs:
            handles[ "Estimated trajectory" ], = ax.plot( run[ "estimate" ][ "x" ], run[ "estimate" ][ "y" ], alpha = 0.9 if len( runs ) == 1 else 0.5,
                                                          label = "Estimated trajectory", **{ **ESTIMATE_STYLE, "linewidth" : 1.8 if len( runs ) == 1 else 1.0 } )
            handles[ "Simulator trajectory" ], = ax.plot( run[ "truth" ][ "x" ], run[ "truth" ][ "y" ], alpha = 0.9 if len( runs ) == 1 else 0.5,
                                                          label = "Simulator trajectory", **{ **SIMULATOR_STYLE, "linewidth" : 1.8 if len( runs ) == 1 else 1.0 } )
        if len( runs ) > 1:
            mean = compute_mean_path( [ r[ "truth" ][ [ "x", "y" ] ].to_numpy() for r in runs ] )
            handles[ "Simulator trajectory, mean of runs" ], = ax.plot( mean[ :, 0 ], mean[ :, 1 ], color = "#5c0a0a", linewidth = 2.6,
                                                                        label = "Simulator trajectory, mean of runs" )
        handles[ "Start" ], = ax.plot( 0.0, 0.0, label = "Start", **START_STYLE )
        set_panel_heading( ax, get_group_heading( label, runs ), details[ label ] )
        ax.set_xlabel( "x position (m)" )
        ax.set_ylabel( "y position (m)" )
        traces = np.vstack( [ r[ k ][ [ "x", "y" ] ].to_numpy() for r in runs for k in ( "truth", "estimate" ) ]
                            + ( [ reference ] if reference is not None else [] ) )
        bounds.append( ( np.nanmin( traces, axis = 0 ) - 0.8, np.nanmax( traces, axis = 0 ) + 0.8 ) )
        ax.set_aspect( "equal" )
        ax.grid( alpha = 0.25 )
    low, high = np.min( [ b[ 0 ] for b in bounds ], axis = 0 ), np.max( [ b[ 1 ] for b in bounds ], axis = 0 )
    for ax in axes[ 0 ]:                                  # the same limits in every panel
        ax.set_xlim( low[ 0 ], high[ 0 ] )
        ax.set_ylim( low[ 1 ], high[ 1 ] )
    notes = []
    if len( groups ) > 1:
        notes += [ f"{label.replace( '_', ' ' )}: {get_result_line( runs ) or 'no recorded result'}" for label, runs in groups ]
    notes.append( "Simulator path: scoring only, shifted to the start for this overlay." )
    if multi:
        notes.append( "Mean of runs: equal arc length, up to the shortest run." )
    result = get_result_line( groups[ 0 ][ 1 ] ) if len( groups ) == 1 else "Each panel's recorded result is listed below."
    return finish_figure( figure, list( handles.values() ), result, notes )


def get_mean_layers( runs : list[ dict ], bags : dict, map_topic : str, costmap_topic : str ) -> dict:
    """Each layer's sum and count over the runs on the common grid, plus the footprint cost's lethal ( inf ) count per cell."""


    shape = ( int( round( ( GRID_BOUNDS[ 1 ] - GRID_BOUNDS[ 0 ] ) / GRID_CELL ) ), int( round( ( GRID_BOUNDS[ 3 ] - GRID_BOUNDS[ 2 ] ) / GRID_CELL ) ) )
    names = [ "elevation", "elevation error", "squared elevation error", "variance", "traversability", "footprint cost", "lethal" ] + \
            [ n.replace( "_", " " ) for n in EXTRA_MAP_LAYERS + EXTRA_COSTMAP_LAYERS ]
    sums = { n : ( np.zeros( shape ), np.zeros( shape ) ) for n in names }
    for run in runs:
        layers = get_final_layers( bags[ id( run ) ], map_topic, costmap_topic, run )
        for name, ( x, y, layer ) in layers.items():
            if name in ( "variance", "filled variance" ):
                layer = np.where( layer < 100.0, layer, np.nan )          # the mapper's reset-range variance is excluded
            if name == "footprint cost":
                accumulate_on_grid( *sums[ "lethal" ], x, y, np.where( np.isnan( layer ), np.nan, np.isinf( layer ).astype( float ) ) )
            accumulate_on_grid( *sums[ name ], x, y, layer )
            if name == "elevation error":
                accumulate_on_grid( *sums[ "squared elevation error" ], x, y, layer ** 2 )
    return sums


def get_cell_mean( total : np.ndarray, count : np.ndarray, minimum_runs : int ) -> np.ndarray:
    """The cell mean S / N where at least minimum_runs runs contributed; blank ( NaN ) elsewhere."""


    return np.where( count >= minimum_runs, total / np.maximum( count, 1 ), np.nan )


def plot_mean_maps( groups : list[ tuple[ str, list[ dict ] ] ], bags : dict, map_topic : str, costmap_topic : str ) -> dict:
    """
    One figure per layer, one panel per group on the common odom grid: the final maps ( elevation, reported variance,
    footprint cost with lethal cells bright red, when a costmap was recorded ) and the elevation error against the simulator
    terrain ( mean signed, root mean square ). Returns { file stem : figure }.
    Cells with fewer than two valid runs are blank; a group of one run shows its final snapshot.
    """


    extent = [ GRID_BOUNDS[ 0 ], GRID_BOUNDS[ 1 ], GRID_BOUNDS[ 2 ], GRID_BOUNDS[ 3 ] ]
    subtitle, details = get_group_subtitles( groups )
    heading_lines = 1 + max( d.count( "\n" ) + 1 if d else 0 for d in details.values() )
    sums = { label : get_mean_layers( runs, bags, map_topic, costmap_topic ) for label, runs in groups }
    minimum = { label : 2 if len( runs ) > 1 else 1 for label, runs in groups }
    means = { label : { name : get_cell_mean( *sums[ label ][ name ], minimum[ label ] ) for name in sums[ label ] } for label, _ in groups }
    finite = lambda name : np.concatenate( [ m[ name ][ np.isfinite( m[ name ] ) ].ravel() for m in means.values() ] + [ np.array( [] ) ] )
    elevation, variance = finite( "elevation" ), finite( "variance" )
    cost = finite( "footprint cost" )
    limits = { "elevation" : ( np.percentile( elevation, 1 ), np.percentile( elevation, 99 ) ) if elevation.size else ( 0.0, 1.0 ),
               "variance" : ( max( np.percentile( variance, 1 ), 1e-6 ), max( np.percentile( variance, 99 ), 1e-5 ) ) if variance.size else ( 1e-6, 1e-3 ),
               "footprint cost" : ( max( cost.min(), 1e-3 ), max( cost.max(), 1.1 ) ) if cost.size else ( 1.0, 10.0 ) }
    runs_note = "; ".join( f"{label.replace( '_', ' ' )}: {len( runs )} run{'s' if len( runs ) > 1 else ''}"
                           + ( ", cells need 2 valid runs" if len( runs ) > 1 else ", one snapshot, not an average" ) for label, runs in groups )

    has_cost = any( sums[ label ][ "footprint cost" ][ 1 ].any() for label, _ in groups )
    valid = np.any( [ sums[ label ][ "elevation" ][ 1 ] > 0 for label, _ in groups ], axis = 0 )
    if valid.any():                                       # crop to the mapped cells, with a 0.5 m margin
        i, j = np.nonzero( valid )
        extent_view = [ GRID_BOUNDS[ 0 ] + GRID_CELL * i.min() - 0.5, GRID_BOUNDS[ 0 ] + GRID_CELL * ( i.max() + 1 ) + 0.5,
                        GRID_BOUNDS[ 2 ] + GRID_CELL * j.min() - 0.5, GRID_BOUNDS[ 2 ] + GRID_CELL * ( j.max() + 1 ) + 0.5 ]
    else:
        extent_view = extent
    trajectory_handle = matplotlib.lines.Line2D( [], [], color = SIMULATOR_STYLE[ "color" ], linewidth = 1.0, label = "Simulator trajectory (scoring only)" )
    no_data_handle = matplotlib.patches.Patch( color = NO_DATA_COLOR, label = "No data" )
    shared_limits = " Colour limits are shared across panels (1st to 99th percentile)." if len( groups ) > 1 else " Colour limits: 1st to 99th percentile."

    def draw_map_panel( figure, ax, label, runs, values, options, unit, extend, empty ):
        ax.set_facecolor( NO_DATA_COLOR )
        image = ax.imshow( np.ma.masked_invalid( values.T ), extent = extent, origin = "lower", interpolation = "nearest", **options )
        figure.colorbar( image, ax = ax, label = unit, shrink = 0.8, extend = extend )
        set_panel_heading( ax, get_group_heading( label, runs ), details[ label ] )
        if empty:
            ax.text( 0.5, 0.5, f"No map recorded on\n{map_topic}", transform = ax.transAxes, ha = "center", va = "center", color = "#475569" )
        ax.set_xlim( extent_view[ 0 ], extent_view[ 1 ] )
        ax.set_ylim( extent_view[ 2 ], extent_view[ 3 ] )
        ax.set_aspect( "equal" )
        ax.set_xlabel( "x position (m)" )
        ax.set_ylabel( "y position (m)" )

    figures = {}
    layers = [ ( "final_map_elevation", "Final terrain map: mean elevation", "elevation", map_topic,
                 { "cmap" : "terrain", "vmin" : limits[ "elevation" ][ 0 ], "vmax" : limits[ "elevation" ][ 1 ] }, "Elevation (m)",
                 [ "Elevation is in the odometry frame." ] ),
               ( "final_map_variance", "Final terrain map: mean reported elevation variance", "variance", map_topic,
                 { "cmap" : "viridis", "norm" : LogNorm( *limits[ "variance" ] ) }, "Variance (m², log scale)",
                 [ "Variance is the mapper's mean reported variance (reset-range values of 100 m² and above excluded), not the spread across runs." ] ),
               ( "final_map_footprint_cost", "Final costmap: mean footprint cost", "footprint cost", costmap_topic,
                 { "cmap" : "Greys", "norm" : LogNorm( *limits[ "footprint cost" ] ) }, "Cost per metre (log scale)",
                 [ "Footprint cost averages only finite nonlethal costs; a cell lethal in any run is bright red." ] ),
               ( "final_map_traversability", "Final terrain map: mean traversability", "traversability", map_topic,
                 { "cmap" : "RdYlGn", "vmin" : 0.0, "vmax" : 1.0 }, "Traversability (0 lethal to 1 free)",
                 [ "The mapper's geometric_traversability layer (else traversability); unknown cells are blank." ] ) ]
    layers += [ ( f"final_map_{key}", f"Final {'costmap' if key in EXTRA_COSTMAP_LAYERS else 'terrain map'}: mean {heading}", key.replace( "_", " " ),
                  costmap_topic if key in EXTRA_COSTMAP_LAYERS else map_topic, options, unit, [ note ] )
                for key, heading, options, unit, note in get_extra_layer_styles( finite ) if key in PER_RUN_EXTRA_LAYERS ]
    present = lambda name : any( sums[ label ][ name ][ 1 ].any() for label, _ in groups )
    layers = [ l for l in layers if present( l[ 2 ] ) ]
    for key, title, name, topic, options, unit, layer_notes in layers:
        figure, axes = create_figure( title, subtitle, 1, len( groups ), heading_lines = heading_lines, panel_size = ( 6.0, 6.0 ),
                                      legend_lines = 1, caption_lines = 4 + len( groups ) // 2, wspace = 0.35 )
        for ax, ( label, runs ) in zip( axes[ 0 ], groups ):
            draw_map_panel( figure, ax, label, runs, means[ label ][ name ], options, unit, "neither", not sums[ label ][ name ][ 1 ].any() )
            if name == "footprint cost":
                lethal = sums[ label ][ "lethal" ][ 0 ] > 0
                ax.imshow( np.ma.masked_where( ~lethal.T, np.ones_like( lethal.T, dtype = float ) ), extent = extent, origin = "lower",
                           interpolation = "nearest", cmap = matplotlib.colors.ListedColormap( [ LETHAL_COLOR ] ) )
            for run in runs:
                ax.plot( run[ "truth" ][ "x" ], run[ "truth" ][ "y" ], color = SIMULATOR_STYLE[ "color" ], linewidth = 0.8, alpha = 0.8 )
        handles = [ matplotlib.patches.Patch( color = LETHAL_COLOR, label = "Lethal in any run" ) ] * ( name == "footprint cost" ) + [ trajectory_handle, no_data_handle ]
        figures[ key ] = finish_figure( figure, handles, f"Final {name} from the last recorded message of each bag ({topic}), on one 5 cm odom-frame grid.",
                                        [ runs_note + "." ] + layer_notes + ( [ shared_limits.strip() ] if name != "traversability" else [ "Fixed colour limits 0 to 1." ] )
                                        + ( [ f"No footprint costmap was recorded ({costmap_topic} absent: planner off)." ] if not has_cost and name == "elevation" else [] ) )

    summary, signed, rms = [], {}, {}
    for label, runs in groups:
        signed[ label ], squared = means[ label ][ "elevation error" ] * 100.0, means[ label ][ "squared elevation error" ] * 1e4
        rms[ label ] = np.sqrt( squared )
        valid = np.isfinite( signed[ label ] )
        summary.append( f"{label.replace( '_', ' ' )}: {int( valid.sum() ):,} cells, mean absolute error {np.nanmean( np.abs( signed[ label ] ) ):.1f} cm, "
                        f"RMS error {np.sqrt( np.nanmean( squared ) ):.1f} cm" if valid.any() else f"{label.replace( '_', ' ' )}: no valid cells" )
    for key, title, values, options, unit, extend in [
            ( "elevation_error_signed", "Mapped elevation error against the simulator terrain: mean signed error", signed,
              { "cmap" : "RdBu_r", "vmin" : -5.0, "vmax" : 5.0 }, "Map − simulator terrain (cm)", "both" ),
            ( "elevation_error_rms", "Mapped elevation error against the simulator terrain: root-mean-square error", rms,
              { "cmap" : "viridis", "vmin" : 0.0, "vmax" : 5.0 }, "Error magnitude (cm)", "max" ) ]:
        figure, axes = create_figure( title, subtitle, 1, len( groups ), heading_lines = heading_lines, panel_size = ( 6.0, 6.0 ),
                                      legend_lines = 1, caption_lines = 4 + len( groups ), wspace = 0.35 )
        for ax, ( label, runs ) in zip( axes[ 0 ], groups ):
            draw_map_panel( figure, ax, label, runs, values[ label ], options, unit, extend, not np.isfinite( values[ label ] ).any() )
        figures[ key ] = finish_figure( figure, [ no_data_handle ], summary[ 0 ] + "." if len( summary ) == 1 else
                                        "Per group, summary errors below include all valid cells.",
                                        ( summary if len( summary ) > 1 else [] ) +
                                        [ "Simulator terrain is the scoring reference. Each map's median offset is removed (odometry frame height vs world).",
                                          "Colour bars saturate at 5 cm; summary errors are computed before clipping. " + runs_note + "." ] )
    return figures


def compute_signed_cross_track_error( points : np.ndarray, polyline : np.ndarray ) -> np.ndarray:
    """
    Signed distance from each point to a polyline, positive to the left of the route direction:
    d_s( p ) = sign( ab_x ( p - c )_y - ab_y ( p - c )_x ) d( p ), with ab the direction of the nearest segment, c the nearest
    point on it (as compute_cross_track_error) and d( p ) the unsigned cross-track distance (eq:eval-cross-track-error).

    Parameters
    ----------
    points : ndarray, shape (n, 2)
        p, m.
    polyline : ndarray, shape (m, 2)
        Reference path vertices, m (m >= 2).

    Returns
    -------
    ndarray, shape (n,)
        d_s( p ), m; positive left of the route, negative right.
    """


    # pseudo-code:
    # for each segment ( a, b ): lambda = clip( ( p - a ) . ( b - a ) / | b - a |^2, 0, 1 );  c_i = a + lambda ( b - a )
    # i* = argmin over segments of | p - c_i |;  d_s = sign( ab_i* x ( p - c_i* ) ) d( p )


    a, b = polyline[ :-1 ], polyline[ 1: ]
    ab = b - a
    length_squared = np.maximum( np.sum( ab * ab, axis = 1 ), 1e-12 )
    ap = points[ :, None, : ] - a[ None, :, : ]
    lam = np.clip( np.sum( ap * ab[ None ], axis = 2 ) / length_squared[ None ], 0.0, 1.0 )
    closest = a[ None ] + lam[ :, :, None ] * ab[ None ]
    nearest = np.argmin( np.hypot( *( points[ :, None, : ] - closest ).transpose( 2, 0, 1 ) ), axis = 1 )
    offset = points - closest[ np.arange( len( points ) ), nearest ]
    cross = ab[ nearest, 0 ] * offset[ :, 1 ] - ab[ nearest, 1 ] * offset[ :, 0 ]
    return np.sign( cross ) * compute_cross_track_error( points, polyline )


def plot_heading_events( groups : list[ tuple[ str, list[ dict ] ] ], arguments ) -> tuple[ dict, list[ dict ] ]:
    """
    Three figures, one panel per group, on one time axis from when both the simulator and estimate streams were available:
    base yaw ( route, simulator, estimate; degrees, unwrapped ), the simulator's cross-track error to the route, and the
    waypoints passed ( a step ). Returns ( { file stem : figure }, the per-run table rows ).
    """


    subtitle, details = get_group_subtitles( groups )
    heading_lines = 1 + max( d.count( "\n" ) + 1 if d else 0 for d in details.values() )
    titles = { "heading_yaw" : ( "Base yaw over time", ( 7.5, 4.2 ) ),
               "heading_route_distance" : ( "Simulator distance to the commanded route over time", ( 7.5, 3.6 ) ),
               "heading_waypoints_passed" : ( "Waypoints passed over time", ( 7.5, 3.2 ) ) }
    panels = { key : create_figure( title, subtitle, 1, len( groups ), heading_lines = heading_lines, panel_size = size, legend_lines = 1,
                                    caption_lines = 3 + len( groups ), wspace = 0.25 ) for key, ( title, size ) in titles.items() }
    rows, kinds = [], []
    handles = { key : {} for key in panels }
    for column, ( label, runs ) in enumerate( groups ):
        top, middle, bottom = ( panels[ key ][ 1 ][ 0 ][ column ] for key in titles )
        for k, run in enumerate( runs ):
            reference = get_reference_path( run )
            truth, estimate = run[ "truth" ], run[ "estimate" ]
            if reference is None or len( reference ) < 2:
                continue
            xy = truth[ [ "x", "y" ] ].to_numpy()
            d = compute_cross_track_error( xy, reference )
            psi_ref = compute_reference_heading( xy, reference )
            t_event, kind = find_first_event( truth, d, psi_ref, arguments.tilt_limit, arguments.cross_track_limit, arguments.turn_back_limit )
            kinds.append( f"{label.replace( '_', ' ' )} run {k + 1}: " + ( f"first event {kind} at {t_event - truth[ 't' ].iloc[ 0 ]:.1f} s"
                                                                          if kind != "none" else "no stumble, off-route or turn-back event" ) )
            advances = compute_waypoint_advances( truth, reference[ 1: ], arguments.pass_radius )
            alpha = 1.0 if len( runs ) == 1 else 0.6
            t_origin = max( truth[ "t" ].iloc[ 0 ], estimate[ "t" ].iloc[ 0 ] )
            t_truth, t_estimate = truth[ "t" ].to_numpy() - t_origin, estimate[ "t" ].to_numpy() - t_origin
            if kind != "none":
                for key, ax in zip( titles, ( top, middle, bottom ) ):
                    handles[ key ][ "First event" ] = ax.axvline( t_event - t_origin, color = "#7c3aed", linestyle = ( 0, ( 4, 2, 1, 2 ) ),
                                                                  linewidth = 1.2, label = "First event (stumble, off route or turn-back)" )
            yaw = handles[ "heading_yaw" ]
            yaw[ "Route heading" ], = top.plot( *insert_gaps( t_truth, np.degrees( np.unwrap( psi_ref ) ), 0.5 ), alpha = alpha,
                                                label = "Route heading", **{ **ROUTE_STYLE, "linewidth" : 1.4 } )
            yaw[ "Simulator yaw" ], = top.plot( *insert_gaps( t_truth, np.degrees( np.unwrap( truth[ "yaw" ] ) ), 0.5 ), alpha = alpha,
                                                label = "Simulator yaw", **{ **SIMULATOR_STYLE, "linewidth" : 1.6 } )
            yaw[ "Estimated yaw" ], = top.plot( *insert_gaps( t_estimate, np.degrees( np.unwrap( estimate[ "yaw" ] ) ), 0.5 ), alpha = alpha,
                                                label = "Estimated yaw", **{ **ESTIMATE_STYLE, "linewidth" : 1.6 } )
            handles[ "heading_route_distance" ][ "Simulator" ], = middle.plot( *insert_gaps( t_truth, d, 0.5 ), alpha = alpha,
                                                                               label = "Simulator distance to route", **{ **SIMULATOR_STYLE, "linewidth" : 1.4 } )
            handles[ "heading_waypoints_passed" ][ "Passed" ], = bottom.step(
                np.concatenate( [ [ t_truth[ 0 ] ], np.asarray( advances ) - t_origin, [ t_truth[ -1 ] ] ] ),
                np.concatenate( [ [ 0 ], np.arange( 1, len( advances ) + 1 ), [ len( advances ) ] ] ),
                where = "post", color = "#475569", linewidth = 1.6, alpha = alpha, label = "Waypoints passed (simulator)" )
            yaw_error = np.angle( np.exp( 1j * ( np.interp( truth[ "t" ].iloc[ -1 ], estimate[ "t" ], np.unwrap( estimate[ "yaw" ] ) )
                                                    - truth[ "yaw" ].iloc[ -1 ] ) ) )
            position_error = np.hypot( estimate[ "x" ].iloc[ -1 ] - truth[ "x" ].iloc[ -1 ], estimate[ "y" ].iloc[ -1 ] - truth[ "y" ].iloc[ -1 ] )
            rows.append( { "group" : label, "run" : k + 1, "bag" : run[ "bag" ], "waypoints_reached" : len( advances ),
                           "waypoints" : len( reference ) - 1, "first_event" : kind, "first_event_s" : t_event - truth[ "t" ].iloc[ 0 ],
                           "cross_track_mean_m" : float( np.mean( d ) ), "cross_track_max_m" : float( np.max( d ) ),
                           "final_yaw_error_deg" : float( np.degrees( yaw_error ) ), "final_position_error_m" : float( position_error ) } )
        handles[ "heading_route_distance" ][ "Limit" ] = middle.axhline( arguments.cross_track_limit, color = "#94a3b8", linestyle = ":", linewidth = 1.0,
                                                                         label = f"Off-route limit ({arguments.cross_track_limit} m)" )
        for ax, ylabel in ( ( top, "Unwrapped base yaw (°)" ), ( middle, "Simulator distance to route (m)" ), ( bottom, "Waypoints passed" ) ):
            ax.grid( alpha = 0.25 )
            set_panel_heading( ax, get_group_heading( label, runs ), details[ label ] )
            ax.set_ylabel( ylabel )
            ax.set_xlabel( "Time since both streams were available (simulation s)" )
    if len( groups ) > 1:
        for figure, axes in panels.values():
            low = min( a.get_ylim()[ 0 ] for a in axes[ 0 ] )
            high = max( a.get_ylim()[ 1 ] for a in axes[ 0 ] )
            for a in axes[ 0 ]:
                a.set_ylim( low, high )
    result = get_result_line( groups[ 0 ][ 1 ] ) if len( groups ) == 1 else "Each panel's recorded result is listed below."
    common = ( [ f"{label.replace( '_', ' ' )}: {get_result_line( runs ) or 'no recorded result'}" for label, runs in groups ] if len( groups ) > 1 else [] ) + kinds
    event = f"First event: tilt over {arguments.tilt_limit} rad, simulator over {arguments.cross_track_limit} m from the route, or a turn-back."
    extra = { "heading_yaw" : [ "Yaw is unwrapped, in degrees, with no heading offset removed; the estimate is in its odometry frame, the simulator in the world frame (scoring only).",
                                "Gaps mark missing samples (over 0.5 s)." ],
              "heading_route_distance" : [ event + " Unsigned distance to the nearest route segment; gaps mark missing samples (over 0.5 s)." ],
              "heading_waypoints_passed" : [ f"A waypoint counts as passed when the simulator trajectory comes within {arguments.pass_radius} m of it, in route order." ] }
    figures = { key : finish_figure( figure, list( handles[ key ].values() ), result, common + extra[ key ] ) for key, ( figure, _ ) in panels.items() }
    return figures, rows


def plot_lateral_drift( groups : list[ tuple[ str, list[ dict ] ] ], arguments ) -> plt.Figure:
    """
    One panel per group: the signed cross-track error to the commanded route over time ( positive left of the route
    direction ), of the simulator trajectory and of the estimate, with the waypoint passes as light vertical lines.
    """


    subtitle, details = get_group_subtitles( groups )
    heading_lines = 1 + max( d.count( "\n" ) + 1 if d else 0 for d in details.values() )
    figure, axes = create_figure( "Lateral drift from the commanded route over time", subtitle, 1, len( groups ), heading_lines = heading_lines,
                                  panel_size = ( 7.5, 4.2 ), legend_lines = 1, caption_lines = 3 + len( groups ), wspace = 0.25 )
    handles, extremes = {}, []
    for ax, ( label, runs ) in zip( axes[ 0 ], groups ):
        for k, run in enumerate( runs ):
            reference = get_reference_path( run )
            truth, estimate = run[ "truth" ], run[ "estimate" ]
            if reference is None or len( reference ) < 2:
                continue
            alpha = 1.0 if len( runs ) == 1 else 0.6
            t_origin = max( truth[ "t" ].iloc[ 0 ], estimate[ "t" ].iloc[ 0 ] )
            t_truth, t_estimate = truth[ "t" ].to_numpy() - t_origin, estimate[ "t" ].to_numpy() - t_origin
            d_truth = compute_signed_cross_track_error( truth[ [ "x", "y" ] ].to_numpy(), reference )
            d_estimate = compute_signed_cross_track_error( estimate[ [ "x", "y" ] ].to_numpy(), reference )
            for t_pass in compute_waypoint_advances( truth, reference[ 1: ], arguments.pass_radius ):
                handles[ "Waypoint passed" ] = ax.axvline( t_pass - t_origin, color = "#cbd5e1", linewidth = 0.9, zorder = 0,
                                                           label = "Waypoint passed (simulator)" )
            handles[ "Simulator" ], = ax.plot( *insert_gaps( t_truth, d_truth, 0.5 ), alpha = alpha, label = "Simulator trajectory (scoring only)",
                                               **{ **SIMULATOR_STYLE, "linewidth" : 1.6 } )
            handles[ "Estimate" ], = ax.plot( *insert_gaps( t_estimate, d_estimate, 0.5 ), alpha = alpha, label = "Estimated trajectory",
                                              **{ **ESTIMATE_STYLE, "linewidth" : 1.4 } )
            left, right = int( np.argmax( d_truth ) ), int( np.argmin( d_truth ) )
            extremes.append( f"{label.replace( '_', ' ' )} run {k + 1}: simulator furthest left {max( d_truth[ left ], 0.0 ):.2f} m at {t_truth[ left ]:.1f} s, "
                             f"furthest right {max( -d_truth[ right ], 0.0 ):.2f} m at {t_truth[ right ]:.1f} s" )
        ax.axhline( 0.0, color = "#94a3b8", linewidth = 0.8 )
        ax.grid( alpha = 0.25 )
        set_panel_heading( ax, get_group_heading( label, runs ), details[ label ] )
        ax.set_ylabel( "Signed distance to route, left + (m)" )
        ax.set_xlabel( "Time since both streams were available (simulation s)" )
    if len( groups ) > 1:
        low, high = min( a.get_ylim()[ 0 ] for a in axes[ 0 ] ), max( a.get_ylim()[ 1 ] for a in axes[ 0 ] )
        for a in axes[ 0 ]:
            a.set_ylim( low, high )
    return finish_figure( figure, list( handles.values() ), extremes[ 0 ] + "." if len( extremes ) == 1 else "Per run, the largest excursions are listed below.",
                          ( extremes if len( extremes ) > 1 else [] ) +
                          [ "Signed cross-track error: distance to the nearest commanded-route segment, positive left of the segment's direction.",
                            "The estimate is in its odometry frame; the simulator trajectory is shifted to the start (scoring only). Gaps mark missing samples (over 0.5 s)." ] )


def read_all_paths( bag : pathlib.Path, topic : str ) -> list[ tuple[ float, np.ndarray ] ]:
    """Every nav_msgs/Path message of a topic: ( receive time s, ( N, 2 ) x, y ); empty when the bag lacks the topic."""


    reader = rosbag2_py.SequentialReader()
    reader.open( rosbag2_py.StorageOptions( uri = str( bag ), storage_id = "" ), rosbag2_py.ConverterOptions( "", "" ) )
    types = { t.name : t.type for t in reader.get_all_topics_and_types() }
    if topic not in types:
        return []
    reader.set_filter( rosbag2_py.StorageFilter( topics = [ topic ] ) )
    paths = []
    while reader.has_next():
        _, data, stamp = reader.read_next()
        message = deserialize_message( data, get_message( types[ topic ] ) )
        if message.poses:
            paths.append( ( stamp * 1e-9, np.array( [ [ p.pose.position.x, p.pose.position.y ] for p in message.poses ] ) ) )
    return paths


def plot_bspline_debug( groups : list[ tuple[ str, list[ dict ] ] ], bags : dict ) -> dict:
    """
    B-spline follower debugging, three figures with one panel per group: every published reference
    (/waypoint_follower/reference) with the runs on top, the estimate's distance to the reference in force at each time
    (eq:eval-cross-track-error against the latest reference, which is what the follower tracks; the estimate, since the
    follower steers by it), and the command. Empty when no run recorded the reference (follower_reference waypoint, or a
    bag from before 0750165).
    """


    references = { id( r ) : read_all_paths( bags[ id( r ) ], "/waypoint_follower/reference" ) for _, runs in groups for r in runs }
    if not any( references.values() ):
        return {}
    subtitle, details = get_group_subtitles( groups )
    heading_lines = 1 + max( d.count( "\n" ) + 1 if d else 0 for d in details.values() )
    titles = { "bspline_references" : ( "B-spline follower references", ( 7.0, 7.0 ) ),
               "bspline_tracking_error" : ( "Estimate distance to the B-spline reference in force", ( 7.5, 3.6 ) ),
               "bspline_command" : ( "Velocity command over time", ( 7.5, 3.6 ) ) }
    panels = { key : create_figure( title, subtitle, 1, len( groups ), heading_lines = heading_lines, panel_size = size,
                                    legend_lines = 1 if key != "bspline_references" else 2, caption_lines = 2, wspace = 0.25 )
               for key, ( title, size ) in titles.items() }
    handles = { key : {} for key in panels }
    for column, ( label, runs ) in enumerate( groups ):
        top, middle, bottom = ( panels[ key ][ 1 ][ 0 ][ column ] for key in titles )
        plot_terrain( top, runs[ 0 ][ "description" ] )
        h_top = handles[ "bspline_references" ]
        for k, run in enumerate( runs ):
            paths = references[ id( run ) ]
            for _, xy in paths[ :: max( 1, len( paths ) // 40 ) ]:
                h_top[ "Published B-spline references" ], = top.plot( xy[ :, 0 ], xy[ :, 1 ], "-", color = "#64748b", linewidth = 0.6, alpha = 0.5,
                                                                      label = "Published B-spline references (every 40th)" )
            h_top[ "Estimated trajectory" ], = top.plot( run[ "estimate" ][ "x" ], run[ "estimate" ][ "y" ], label = "Estimated trajectory", **ESTIMATE_STYLE )
            h_top[ "Simulator trajectory" ], = top.plot( run[ "truth" ][ "x" ], run[ "truth" ][ "y" ], label = "Simulator trajectory (scoring only)", **SIMULATOR_STYLE )
            if not paths:
                continue
            times = np.array( [ t for t, _ in paths ] )
            estimate = run[ "estimate" ]
            t0 = run[ "truth" ][ "t" ].iloc[ 0 ]
            in_force = np.searchsorted( times, estimate[ "t" ].to_numpy(), side = "right" ) - 1
            error = np.full( len( estimate ), np.nan )
            for j in np.unique( in_force[ in_force >= 0 ] ):
                rows = np.flatnonzero( in_force == j )
                if len( paths[ j ][ 1 ] ) >= 2:
                    error[ rows ] = compute_cross_track_error( estimate[ [ "x", "y" ] ].to_numpy()[ rows ], paths[ j ][ 1 ] )
            handles[ "bspline_tracking_error" ][ "Estimate" ], = middle.plot( *insert_gaps( estimate[ "t" ] - t0, error, 0.5 ), label = "Estimated trajectory",
                                                                              **{ **ESTIMATE_STYLE, "linewidth" : 1.2 } )
            command = run.get( "command" )
            if command is not None:
                h = handles[ "bspline_command" ]
                h[ "v_x" ], = bottom.plot( *insert_gaps( command[ "t" ] - t0, command[ "vx" ], 0.5 ), "-", color = "#0f172a", linewidth = 1.0, label = "Command v_x (m/s)" )
                h[ "v_y" ], = bottom.plot( *insert_gaps( command[ "t" ] - t0, command[ "vy" ], 0.5 ), ":", color = "#7c3aed", linewidth = 1.2, label = "Command v_y (m/s)" )
                h[ "w_z" ], = bottom.plot( *insert_gaps( command[ "t" ] - t0, command[ "wz" ], 0.5 ), "--", color = "#d97706", linewidth = 1.0, label = "Command ω_z (rad/s)" )
        for ax in ( top, middle, bottom ):
            set_panel_heading( ax, get_group_heading( label, runs ), details[ label ] )
        top.set_aspect( "equal" )
        top.set_xlabel( "x position (m)" )
        top.set_ylabel( "y position (m)" )
        middle.set_ylabel( "Estimate to reference in force (m)" )
        bottom.set_ylabel( "/cmd_vel (m/s, rad/s)" )
        for ax in ( middle, bottom ):
            ax.set_xlabel( "Time since the simulator stream started (simulation s)" )
            ax.grid( alpha = 0.25 )
    result = get_result_line( groups[ 0 ][ 1 ] ) if len( groups ) == 1 else "Per group, see the panels."
    notes = { "bspline_references" : [ "Simulator trajectory: scoring only, shifted to the start." ],
              "bspline_tracking_error" : [ "Distance to the reference in force: the estimate against the latest published B-spline, which is what the follower tracks.",
                                           "Gaps mark missing samples (over 0.5 s)." ],
              "bspline_command" : [ "The follower's /cmd_vel. Gaps mark missing samples (over 0.5 s)." ] }
    return { key : finish_figure( figure, list( handles[ key ].values() ), result, notes[ key ] ) for key, ( figure, _ ) in panels.items() }


def main() -> None:
    """Combine the repeated runs of each --group and write the figures (one plot each) and the per-run table."""


    parser = argparse.ArgumentParser( description = __doc__, formatter_class = argparse.RawDescriptionHelpFormatter )
    parser.add_argument( "--group", nargs = "+", action = "append", required = True, metavar = "LABEL BAG", help = "a label, then its bags" )
    parser.add_argument( "--map-topic", default = "/elevation_mapping_node/elevation_map_terrain" )
    parser.add_argument( "--costmap-topic", default = "/costmap" )
    parser.add_argument( "--tolerance", type = float, default = 0.5, help = "m: a goal counts as reached within this (ground truth)" )
    parser.add_argument( "--pass-radius", type = float, default = 0.6, help = "m: a route waypoint counts as passed within this" )
    parser.add_argument( "--tilt-limit", type = float, default = 0.35, help = "rad: |roll| or |pitch| above this is a stumble" )
    parser.add_argument( "--cross-track-limit", type = float, default = 0.5, help = "m: cross-track error above this is off route" )
    parser.add_argument( "--turn-back-limit", type = float, default = 2.0, help = "rad: heading error to the route above this is a turn-back" )
    parser.add_argument( "--world", default = "go2_terrain_course" )
    parser.add_argument( "--task", choices = ( "waypoints", "goals" ), default = "waypoints", help = "route kind, for the trajectory heading" )
    parser.add_argument( "--output-dir", type = pathlib.Path, default = None )
    parser.add_argument( "--show", action = "store_true" )
    arguments = parser.parse_args()

    groups, bags = [], {}
    for label, *paths in arguments.group:
        if not paths:
            raise SystemExit( f"--group {label}: give at least one bag" )
        runs = []
        for path in paths:
            run = get_run( path, label, arguments.tolerance, arguments.world )
            run[ "command" ] = read_bag( path, topics = [ "/cmd_vel" ] ).get( "/cmd_vel" )
            bag = pathlib.Path( path ).expanduser()
            bags[ id( run ) ] = bag if bag.exists() else ANALYSIS_ROOT / "data" / path
            runs.append( run )
        groups.append( ( label, runs ) )

    output = arguments.output_dir or ANALYSIS_ROOT / "figures" / f"multi_{groups[ 0 ][ 0 ]}"
    output.mkdir( parents = True, exist_ok = True )

    def save( stem : str, figure : plt.Figure, dpi : int ) -> None:
        figure.savefig( output / f"{stem}.png", dpi = dpi )
        if not arguments.show:
            plt.close( figure )

    save( "goal_trajectories_multi", plot_trajectory_groups( groups, arguments.task ), 150 )
    for stem, figure in plot_mean_maps( groups, bags, arguments.map_topic, arguments.costmap_topic ).items():
        save( stem, figure, 130 )
    figures, rows = plot_heading_events( groups, arguments )
    for stem, figure in figures.items():
        save( stem, figure, 150 )
    save( "lateral_drift", plot_lateral_drift( groups, arguments ), 150 )
    for stem, figure in plot_bspline_debug( groups, bags ).items():
        save( stem, figure, 140 )
    table = pd.DataFrame( rows )
    table.to_csv( output / "multi_run.csv", index = False )
    print( table.to_string( index = False, float_format = lambda v : f"{v:.2f}" ) )
    print( f"figures: {output}" )
    if arguments.show:
        plt.show()


if __name__ == "__main__":
    main()
