#!/usr/bin/env python3
"""
Created on Mon Dec  7 2026

Goal-pose runs side by side (e.g. the Legubiao quadruped_ros2_control baseline with CuPy against our MPC-WBC controller
implementation with CuPy): per bag, the ground-truth and estimated trajectories, the goal poses sent to path_planner
(/goal_pose, typed with traversability launch/send_goal_poses.py or RViz's 2D Goal Pose), the last planned path (/path),
and the terrain heights under them.

    python3 goal_trajectory_analysis.py <bag> <bag> [--labels baseline ours] [--tolerance 0.5] [--world go2_terrain_course]
        [--output-dir ../figures/<name>] [--show]

A bag is a folder in analysis/data/ (or a path), recorded with record_bag:=true (config/bag_topics.yaml holds /goal_pose
from 2026-12-07). Per bag, in the odometry frame (spawn at the origin facing +x):

    goals        every /goal_pose message: position and heading, numbered in the order sent
    planned path /path, last message (the plan toward the last goal)
    estimate     the odometry the follower steered by (feedback_odometry of <bag>.run.yaml, else /odom)
    ground truth /ground_truth/odom minus its first sample (the spawn): EVALUATION ONLY
    terrain      the world's exact ground truth height (worlds/meshes/<world>_heights.npz), shifted by the run's spawn

Per goal i, sent at t_i and followed by goal i+1 at t_(i+1) (the run's end for the last):

    d_i = min over t_i <= t < t_(i+1) of | p_truth( t ) - g_i |,   reached_i = d_i < tolerance

Figures: goal_trajectories (png, dpi 180); goals.csv (one row per run and goal).

@author: Aidan Carrier
"""

import argparse
import pathlib

import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
import yaml

from read_bags import ANALYSIS_ROOT, read_bag
from trajectory_analysis import get_estimate_topic


#: Topics read from each bag (ground truth, goals, planned path and both odometry estimates).
TOPICS     = [ "/ground_truth/odom", "/goal_pose", "/path", "/odom", "/state_estimation/odom" ]

#: Folder of the Gazebo worlds, whose meshes/<world>_heights.npz hold the exact ground truth height grids.
WORLDS_DIR = ANALYSIS_ROOT.parents[ 1 ] / "traversability_gazebo" / "worlds"   # traversability/src/traversability_gazebo/worlds (worlds moved there from traversability/worlds)


def get_run_description( bag : pathlib.Path ) -> dict:
    """Read the bag's sibling <bag>.run.yaml (fixed_route_test), or return an empty dict."""


    run_file = bag.parent / f"{bag.name}.run.yaml"
    return ( yaml.safe_load( run_file.read_text() ) or {} ) if run_file.is_file() else {}


def get_goal_distances( truth : pd.DataFrame, goals : pd.DataFrame ) -> np.ndarray:
    """
    Compute d_i = min over t_i <= t < t_(i+1) of | p_truth( t ) - g_i |, the closest ground-truth approach to each goal.

    Parameters
    ----------
    truth : DataFrame
        Columns t (s), x, y (m), in the odometry frame.
    goals : DataFrame
        Columns t (s, when sent), x, y (m), in the order sent; the last goal's window runs to the end of the run.

    Returns
    -------
    ndarray, shape (len( goals ),)
        d_i, m; NaN when no ground-truth sample falls in the window.
    """


    # pseudo-code:
    # for each goal i: window = truth rows with t_i <= t < t_(i+1) ( t_(last+1) = inf );  d_i = min | ( x, y ) - g_i |


    sent = goals[ "t" ].to_numpy()
    ends = np.append( sent[ 1: ], np.inf )
    distances = np.full( len( goals ), np.nan )
    for i, ( start, end ) in enumerate( zip( sent, ends ) ):
        window = truth[ ( truth[ "t" ] >= start ) & ( truth[ "t" ] < end ) ]
        if len( window ):
            distances[ i ] = np.hypot( window[ "x" ] - goals[ "x" ].iloc[ i ], window[ "y" ] - goals[ "y" ].iloc[ i ] ).min()
    return distances


def get_run( bag : str, label : str, tolerance : float, world : str = "" ) -> dict:
    """
    Read the series and the per-goal table of one run.

    Parameters
    ----------
    bag : str
        Bag folder, or a name in analysis/data/.
    label : str
        Panel title and the run column of goals.csv.
    tolerance : float
        Distance within which a goal counts as reached, m.
    world : str
        World for the terrain contours when <bag>.run.yaml names none (the spawn is then taken as ( 0, 0 )); empty: none.

    Returns
    -------
    dict
        label, bag, estimate_topic, truth (shifted by its first sample), estimate, goals, planned (last /path),
        description (run.yaml contents) and, when goals were sent, table (goal, t, x, y, yaw, closest_m, reached).
    """


    data           = read_bag( bag, topics = TOPICS )
    description    = get_run_description( data.uri )
    if world and not description.get( "world" ):          # interactive runs write no <bag>.run.yaml: world from --world, spawn ( 0, 0 )
        description = { "world" : world, "spawn" : [ 0.0, 0.0 ] }
    estimate_topic = get_estimate_topic( data.uri )
    truth, estimate, goals = data.get( "/ground_truth/odom" ), data.get( estimate_topic ), data.get( "/goal_pose" )
    if truth is None or estimate is None:
        raise SystemExit( f"{data.uri}: needs /ground_truth/odom and {estimate_topic}" )
    if goals is None:
        print( f"{data.uri.name}: no /goal_pose messages (recorded before 2026-12-07, or no goal sent)" )

    truth = truth.copy()
    origin = description.get( "truth_origin", [ truth[ "x" ].iloc[ 0 ], truth[ "y" ].iloc[ 0 ] ] )   # a recovered bag that lost its start names the spawn
    truth[ "x" ] -= origin[ 0 ]                                # ground truth into the odom frame (spawned facing +x)
    truth[ "y" ] -= origin[ 1 ]
    run = { "label" : label, "bag" : data.uri.name, "estimate_topic" : estimate_topic, "truth" : truth, "estimate" : estimate,
            "goals" : goals, "planned" : data.paths.get( "/path" ), "description" : description }
    if goals is not None:
        table = goals[ [ "t", "x", "y", "yaw" ] ].copy()
        table.insert( 0, "goal", np.arange( 1, len( goals ) + 1 ) )
        table[ "closest_m" ] = get_goal_distances( truth, goals )
        table[ "reached" ]   = table[ "closest_m" ] < tolerance
        table.insert( 0, "run", label )
        run[ "table" ] = table
    return run


def plot_terrain( ax, description : dict ) -> None:
    """Draw contours of the world's exact ground truth height, shifted by the spawn into the odom frame (if the world has one)."""


    world = pathlib.Path( str( description.get( "world", "" ) ) )
    heights = WORLDS_DIR / "meshes" / f"{world.stem}_heights.npz"
    if not world.stem or not heights.is_file():
        return
    grid = np.load( heights )
    spawn = description.get( "spawn", [ 0.0, 0.0 ] )
    x, y = grid[ "x_axis" ] - spawn[ 0 ], grid[ "y_axis" ] - spawn[ 1 ]
    image = ax.contourf( x, y, grid[ "height" ].T, levels = 20, cmap = "terrain", alpha = 0.45 )
    ax.contour( x, y, grid[ "height" ].T, levels = 20, colors = "k", linewidths = 0.3, alpha = 0.4 )
    plt.colorbar( image, ax = ax, label = "Simulator terrain height (m)", shrink = 0.7 )


def plot_runs( runs : list[ dict ] ) -> plt.Figure:
    """Plot one panel per run, shared axes: terrain, planned path, goals, estimate and ground truth."""


    figure, axes = plt.subplots( 1, len( runs ), figsize = ( 8.0 * len( runs ), 8.0 ), sharex = True, sharey = True, squeeze = False )
    for ax, run in zip( axes[ 0 ], runs ):
        plot_terrain( ax, run[ "description" ] )
        if run[ "planned" ] is not None and len( run[ "planned" ] ):
            ax.plot( run[ "planned" ][ :, 0 ], run[ "planned" ][ :, 1 ], "k:", linewidth = 1.2, label = "last planned path (/path)" )
        ax.plot( run[ "estimate" ][ "x" ], run[ "estimate" ][ "y" ], "-.", color = "tab:blue", label = f"estimate ({run[ 'estimate_topic' ]})" )
        ax.plot( run[ "truth" ][ "x" ], run[ "truth" ][ "y" ], "-", color = "tab:red", linewidth = 2.0, label = "ground truth" )
        goals = run[ "goals" ]
        if goals is not None:
            ax.quiver( goals[ "x" ], goals[ "y" ], np.cos( goals[ "yaw" ] ), np.sin( goals[ "yaw" ] ), color = "tab:green",
                       angles = "xy", scale_units = "xy", scale = 3.0, width = 0.006, label = "goal poses (/goal_pose)" )
            for i, ( gx, gy ) in enumerate( zip( goals[ "x" ], goals[ "y" ] ) ):
                ax.annotate( str( i + 1 ), ( gx, gy ), textcoords = "offset points", xytext = ( 6, 6 ), color = "darkgreen", fontsize = 9 )
        ax.plot( 0.0, 0.0, "k^", markersize = 9, label = "spawn" )
        reached = "" if "table" not in run else f", {int( run[ 'table' ][ 'reached' ].sum() )}/{len( run[ 'table' ] )} goals reached"
        ax.set_title( f"{run[ 'label' ]}{reached}\n{run[ 'bag' ]}", fontsize = 10 )
        ax.set_xlabel( "x (m, odom)" )
        ax.set_ylabel( "y (m, odom)" )
        ax.set_aspect( "equal" )
        ax.grid( alpha = 0.3 )
        ax.legend( loc = "best", fontsize = 8 )
    figure.suptitle( "Goal-pose runs: trajectories, goals and planned path (ground truth shifted by the spawn)" )
    figure.tight_layout()
    return figure


def main() -> None:
    """Plot the goal-pose runs given on the command line and write the figure and the per-goal table."""


    parser = argparse.ArgumentParser( description = __doc__, formatter_class = argparse.RawDescriptionHelpFormatter )
    parser.add_argument( "bags", nargs = "+", help = "bag folders (analysis/data/<name> or paths), e.g. the baseline first" )
    parser.add_argument( "--labels", nargs = "+", help = "one label per bag (default: bag names)" )
    parser.add_argument( "--tolerance", type = float, default = 0.5, help = "m: a goal counts as reached within this (ground truth)" )
    parser.add_argument( "--output-dir", type = pathlib.Path, default = None, help = "default: analysis/figures/goals_<first bag>" )
    parser.add_argument( "--world", default = "go2_terrain_course", help = "world for the terrain contours when a bag has no <bag>.run.yaml (spawn ( 0, 0 ))" )
    parser.add_argument( "--show", action = "store_true" )
    arguments = parser.parse_args()

    labels = arguments.labels or [ pathlib.Path( b ).name for b in arguments.bags ]
    if len( labels ) != len( arguments.bags ):
        raise SystemExit( "give one label per bag" )
    runs = [ get_run( bag, label, arguments.tolerance, arguments.world ) for bag, label in zip( arguments.bags, labels ) ]

    output = arguments.output_dir or ANALYSIS_ROOT / "figures" / f"goals_{runs[ 0 ][ 'bag' ]}"
    output.mkdir( parents = True, exist_ok = True )
    plot_runs( runs ).savefig( output / "goal_trajectories.png", dpi = 180 )
    tables = [ run[ "table" ] for run in runs if "table" in run ]
    if tables:
        table = pd.concat( tables, ignore_index = True )
        table.to_csv( output / "goals.csv", index = False )
        print( table.to_string( index = False, float_format = lambda v : f"{v:.2f}" ) )
    print( f"figures: {output}" )
    if arguments.show:
        plt.show()


if __name__ == "__main__":
    main()
