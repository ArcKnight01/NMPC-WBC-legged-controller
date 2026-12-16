#!/usr/bin/env python3
"""
Created on Tue Dec 15 2026
Repeated runs of one test, combined to average out run-to-run noise. Each --group is one test: a label and its bags
(e.g. three runs of the same settings). Per group:
    goal_trajectories_multi.png  every run's ground truth and estimate overlaid on the terrain, the mean ground-truth
                                 path, the goals, and the goals reached per run and on average
    final_maps_mean.png          the final elevation map, its error against the exact ground truth height, its variance
                                 and the costmap's footprint cost, each averaged over the group's runs on one odom grid
    heading_events.png           reference, ground-truth and estimated heading, and ground-truth cross-track error with
                                 the waypoint advances, with time measured from each run's first event (stumble or
                                 turn-back), so the order of events can be read across runs
    bspline_debug.png            with follower_reference bspline: every published B-spline reference, the estimate's
                                 distance to the reference in force, and the command
    multi_run.csv                one row per run: goals or waypoints reached, first event time and kind, mean and
                                 maximum cross-track error, final yaw and position error
    python3 multi_run_analysis.py --group pitch1 <bag> <bag> <bag> --group pitch0 <bag> <bag> <bag>
        [--map-topic /elevation_mapping_node/elevation_map_terrain] [--costmap-topic /costmap] [--tolerance 0.5]
        [--pass-radius 0.6] [--tilt-limit 0.35] [--cross-track-limit 0.5] [--turn-back-limit 2.0]
        [--world go2_terrain_course] [--output-dir ../figures/multi_<first label>] [--show]
A bag is a folder in analysis/data/ or a path (traversability's analysis/data holds the route-test bags). Ground truth
is shifted by its first sample into the odom frame and is used for evaluation only.
The reference path is the route of <bag>.run.yaml (route_start_frame, fixed routes) or, without one, the goals sent.
"""
import argparse
import pathlib
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from matplotlib.colors import LogNorm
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


def get_final_layers( bag : pathlib.Path, map_topic : str, costmap_topic : str, run : dict ) -> dict:
    """Final elevation, its error against the exact ground truth height, variance and footprint cost, with their cell centres."""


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
    costmap = read_last_message( bag, costmap_topic )
    if costmap is not None and "footprint_cost" in costmap.layers:
        x, y = get_grid_map_cell_centres( costmap )
        layers[ "footprint cost" ] = ( x, y, get_grid_map_layer( costmap, "footprint_cost" ) )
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


def plot_trajectory_groups( groups : list[ tuple[ str, list[ dict ] ] ] ) -> plt.Figure:
    """One panel per group: terrain, each run's ground truth and estimate, the mean ground-truth path and the goals."""


    figure, axes = plt.subplots( 1, len( groups ), figsize = ( 8.0 * len( groups ), 8.0 ), sharex = True, sharey = True, squeeze = False )
    for ax, ( label, runs ) in zip( axes[ 0 ], groups ):
        plot_terrain( ax, runs[ 0 ][ "description" ] )
        for k, run in enumerate( runs ):
            ax.plot( run[ "estimate" ][ "x" ], run[ "estimate" ][ "y" ], "-.", color = "tab:blue", alpha = 0.45, linewidth = 1.0,
                     label = "estimate (each run)" if k == 0 else None )
            ax.plot( run[ "truth" ][ "x" ], run[ "truth" ][ "y" ], "-", color = "tab:red", alpha = 0.45, linewidth = 1.2,
                     label = "ground truth (each run)" if k == 0 else None )
        mean = compute_mean_path( [ r[ "truth" ][ [ "x", "y" ] ].to_numpy() for r in runs ] )
        ax.plot( mean[ :, 0 ], mean[ :, 1 ], "-", color = "darkred", linewidth = 2.5, label = "ground truth, mean of runs (equal arc length, up to the shortest run)" )
        reference = get_reference_path( runs[ 0 ] )
        goals = runs[ 0 ][ "goals" ]
        if goals is not None:
            ax.quiver( goals[ "x" ], goals[ "y" ], np.cos( goals[ "yaw" ] ), np.sin( goals[ "yaw" ] ), color = "tab:green",
                       angles = "xy", scale_units = "xy", scale = 3.0, width = 0.006, label = "goal poses" )
            for i, ( gx, gy ) in enumerate( zip( goals[ "x" ], goals[ "y" ] ) ):
                ax.annotate( str( i + 1 ), ( gx, gy ), textcoords = "offset points", xytext = ( 6, 6 ), color = "darkgreen", fontsize = 9 )
        elif reference is not None:
            ax.plot( reference[ :, 0 ], reference[ :, 1 ], "o--", color = "tab:green", markersize = 4, label = "route" )
        ax.plot( 0.0, 0.0, "k^", markersize = 9, label = "spawn" )
        reached = [ int( r[ "table" ][ "reached" ].sum() ) for r in runs if "table" in r ]
        total = len( runs[ 0 ][ "table" ] ) if "table" in runs[ 0 ] else 0
        summary = f", goals reached {reached} of {total} (mean {np.mean( reached ):.1f})" if reached else ""
        ax.set_title( f"{label}: {len( runs )} runs{summary}", fontsize = 10 )
        ax.set_xlabel( "x (m, odom)" )
        ax.set_ylabel( "y (m, odom)" )
        ax.set_aspect( "equal" )
        ax.grid( alpha = 0.3 )
        ax.legend( loc = "best", fontsize = 8 )
    figure.suptitle( "Repeated runs: trajectories overlaid, with the mean ground-truth path (ground truth shifted by the spawn)" )
    figure.tight_layout()
    return figure


def plot_mean_maps( groups : list[ tuple[ str, list[ dict ] ] ], bags : dict, map_topic : str, costmap_topic : str ) -> plt.Figure:
    """One row per group, one column per layer: the layer averaged over the group's runs on the common odom grid."""


    names = [ "elevation", "elevation error", "variance", "footprint cost" ]
    shape = ( int( round( ( GRID_BOUNDS[ 1 ] - GRID_BOUNDS[ 0 ] ) / GRID_CELL ) ), int( round( ( GRID_BOUNDS[ 3 ] - GRID_BOUNDS[ 2 ] ) / GRID_CELL ) ) )
    extent = [ GRID_BOUNDS[ 0 ], GRID_BOUNDS[ 1 ], GRID_BOUNDS[ 2 ], GRID_BOUNDS[ 3 ] ]
    figure, axes = plt.subplots( len( groups ), len( names ), figsize = ( 6.0 * len( names ), 6.5 * len( groups ) ), squeeze = False )
    for row, ( label, runs ) in zip( axes, groups ):
        sums = { n : ( np.zeros( shape ), np.zeros( shape ) ) for n in names }
        for run in runs:
            for name, ( x, y, layer ) in get_final_layers( bags[ id( run ) ], map_topic, costmap_topic, run ).items():
                accumulate_on_grid( *sums[ name ], x, y, layer )
        for ax, name in zip( row, names ):
            total, count = sums[ name ]
            mean = np.where( count > 0, total / np.maximum( count, 1 ), np.nan )
            options = { "elevation" : { "cmap" : "terrain" }, "elevation error" : { "cmap" : "RdBu_r", "vmin" : -0.15, "vmax" : 0.15 },
                        "variance" : { "cmap" : "viridis", "norm" : LogNorm() if np.nanmax( mean, initial = 0 ) > 0 else None },
                        "footprint cost" : { "cmap" : "Greys" } }[ name ]
            image = ax.imshow( np.ma.masked_invalid( mean.T ), extent = extent, origin = "lower", interpolation = "nearest", **options )
            plt.colorbar( image, ax = ax, shrink = 0.7 )
            for run in runs:
                ax.plot( run[ "truth" ][ "x" ], run[ "truth" ][ "y" ], "-", color = "lime", linewidth = 0.8, alpha = 0.7 )
            ax.set_title( f"{label}: {name}, mean of {int( count.max() ) if count.any() else 0} runs per cell", fontsize = 9 )
            ax.set_aspect( "equal" )
            ax.set_xlabel( "x (m, odom)" )
            ax.set_ylabel( "y (m, odom)" )
    figure.suptitle( "Final maps averaged over repeated runs (elevation error: median offset removed; ground truth for evaluation only)" )
    figure.tight_layout()
    return figure


def plot_heading_events( groups : list[ tuple[ str, list[ dict ] ] ], arguments ) -> tuple[ plt.Figure, list[ dict ] ]:
    """Per group: heading (reference, ground truth, estimate) and cross-track error with waypoint advances, time from the first event."""


    figure, axes = plt.subplots( 2, len( groups ), figsize = ( 8.0 * len( groups ), 8.0 ), sharex = "col", squeeze = False )
    rows = []
    for column, ( label, runs ) in enumerate( groups ):
        top, bottom = axes[ 0 ][ column ], axes[ 1 ][ column ]
        for k, run in enumerate( runs ):
            reference = get_reference_path( run )
            truth, estimate = run[ "truth" ], run[ "estimate" ]
            if reference is None or len( reference ) < 2:
                continue
            xy = truth[ [ "x", "y" ] ].to_numpy()
            d = compute_cross_track_error( xy, reference )
            psi_ref = compute_reference_heading( xy, reference )
            t_event, kind = find_first_event( truth, d, psi_ref, arguments.tilt_limit, arguments.cross_track_limit, arguments.turn_back_limit )
            advances = compute_waypoint_advances( truth, reference[ 1: ], arguments.pass_radius )
            color = f"C{k}"
            top.plot( truth[ "t" ] - t_event, np.unwrap( psi_ref ), ":", color = color, linewidth = 1.0, label = "reference" if k == 0 else None )
            top.plot( truth[ "t" ] - t_event, np.unwrap( truth[ "yaw" ] ), "-", color = color, linewidth = 1.5, label = "ground truth" if k == 0 else None )
            top.plot( estimate[ "t" ] - t_event, np.unwrap( estimate[ "yaw" ] ), "--", color = color, linewidth = 1.0, label = "estimate" if k == 0 else None )
            bottom.plot( truth[ "t" ] - t_event, d, "-", color = color, linewidth = 1.2, label = f"run {k + 1}: first {kind}" )
            for i, t_i in enumerate( advances ):
                bottom.axvline( t_i - t_event, color = color, alpha = 0.25, linewidth = 0.8 )
                bottom.annotate( str( i + 1 ), ( t_i - t_event, 0 ), color = color, fontsize = 7 )
            yaw_error = np.angle( np.exp( 1j * ( np.interp( truth[ "t" ].iloc[ -1 ], estimate[ "t" ], np.unwrap( estimate[ "yaw" ] ) )
                                                    - truth[ "yaw" ].iloc[ -1 ] ) ) )
            position_error = np.hypot( estimate[ "x" ].iloc[ -1 ] - truth[ "x" ].iloc[ -1 ], estimate[ "y" ].iloc[ -1 ] - truth[ "y" ].iloc[ -1 ] )
            rows.append( { "group" : label, "run" : k + 1, "bag" : run[ "bag" ], "waypoints_reached" : len( advances ),
                           "waypoints" : len( reference ) - 1, "first_event" : kind, "first_event_s" : t_event - truth[ "t" ].iloc[ 0 ],
                           "cross_track_mean_m" : float( np.mean( d ) ), "cross_track_max_m" : float( np.max( d ) ),
                           "final_yaw_error_deg" : float( np.degrees( yaw_error ) ), "final_position_error_m" : float( position_error ) } )
        for ax in ( top, bottom ):
            ax.axvline( 0.0, color = "k", linewidth = 1.0 )
            ax.grid( alpha = 0.3 )
            ax.legend( loc = "best", fontsize = 7 )
        top.set_title( f"{label}: heading (dotted reference, solid ground truth, dashed estimate)", fontsize = 9 )
        top.set_ylabel( "yaw (rad, unwrapped)" )
        bottom.set_title( "ground-truth cross-track error; vertical lines: waypoint advances", fontsize = 9 )
        bottom.set_ylabel( "cross-track error (m)" )
        bottom.set_xlabel( "time from the first event (s)" )
    figure.suptitle( "Order of events: estimate leaving a steady ground truth (estimator) vs both turning together (reference or controller)" )
    figure.tight_layout()
    return figure, rows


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


def plot_bspline_debug( groups : list[ tuple[ str, list[ dict ] ] ], bags : dict ) -> plt.Figure | None:
    """
    B-spline follower debugging, per group: every published reference (/waypoint_follower/reference) with the runs on top,
    the estimate's distance to the reference in force at each time (eq:eval-cross-track-error against the latest
    reference, which is what the follower tracks; the estimate, since the follower steers by it), and the command.
    None when no run recorded the reference (follower_reference waypoint, or a bag from before 926dfe9).
    """


    references = { id( r ) : read_all_paths( bags[ id( r ) ], "/waypoint_follower/reference" ) for _, runs in groups for r in runs }
    if not any( references.values() ):
        return None
    figure, axes = plt.subplots( 3, len( groups ), figsize = ( 8.0 * len( groups ), 13.0 ), squeeze = False,
                                 gridspec_kw = { "height_ratios" : [ 2.2, 1, 1 ] } )
    for column, ( label, runs ) in enumerate( groups ):
        top, middle, bottom = axes[ 0 ][ column ], axes[ 1 ][ column ], axes[ 2 ][ column ]
        plot_terrain( top, runs[ 0 ][ "description" ] )
        for k, run in enumerate( runs ):
            color, paths = f"C{k}", references[ id( run ) ]
            for _, xy in paths[ :: max( 1, len( paths ) // 40 ) ]:
                top.plot( xy[ :, 0 ], xy[ :, 1 ], "-", color = "grey", linewidth = 0.5, alpha = 0.4 )
            top.plot( run[ "truth" ][ "x" ], run[ "truth" ][ "y" ], "-", color = color, linewidth = 1.5, label = f"run {k + 1} ground truth" )
            top.plot( run[ "estimate" ][ "x" ], run[ "estimate" ][ "y" ], "--", color = color, linewidth = 1.0 )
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
            middle.plot( estimate[ "t" ] - t0, error, "-", color = color, linewidth = 1.0, label = f"run {k + 1}" )
            command = run.get( "command" )
            if command is not None:
                bottom.plot( command[ "t" ] - t0, command[ "vx" ], "-", color = color, linewidth = 1.0, label = f"run {k + 1} v_x" )
                bottom.plot( command[ "t" ] - t0, command[ "vy" ], ":", color = color, linewidth = 1.0, label = f"run {k + 1} v_y" )
                bottom.plot( command[ "t" ] - t0, command[ "wz" ], "--", color = color, linewidth = 0.8, label = f"run {k + 1} w_z" )
        top.set_title( f"{label}: B-spline references (grey, every published one), ground truth (solid), estimate (dashed)", fontsize = 9 )
        top.set_aspect( "equal" )
        top.legend( loc = "best", fontsize = 7 )
        middle.set_title( "estimate's distance to the reference in force (what the follower tracks)", fontsize = 9 )
        middle.set_ylabel( "m" )
        bottom.set_title( "command /cmd_vel: v_x, v_y (m/s), w_z (rad/s)", fontsize = 9 )
        bottom.set_xlabel( "time from the run start (s)" )
        for ax in ( middle, bottom ):
            ax.grid( alpha = 0.3 )
            ax.legend( loc = "best", fontsize = 6, ncol = 3 )
    figure.suptitle( "B-spline follower debugging (ground truth for evaluation only)" )
    figure.tight_layout()
    return figure


def main() -> None:
    """Combine the repeated runs of each --group and write the three figures and the per-run table."""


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
    plot_trajectory_groups( groups ).savefig( output / "goal_trajectories_multi.png", dpi = 180 )
    plot_mean_maps( groups, bags, arguments.map_topic, arguments.costmap_topic ).savefig( output / "final_maps_mean.png", dpi = 120 )
    figure, rows = plot_heading_events( groups, arguments )
    figure.savefig( output / "heading_events.png", dpi = 150 )
    bspline = plot_bspline_debug( groups, bags )
    if bspline is not None:
        bspline.savefig( output / "bspline_debug.png", dpi = 140 )
    table = pd.DataFrame( rows )
    table.to_csv( output / "multi_run.csv", index = False )
    print( table.to_string( index = False, float_format = lambda v : f"{v:.2f}" ) )
    print( f"figures: {output}" )
    if arguments.show:
        plt.show()


if __name__ == "__main__":
    main()
