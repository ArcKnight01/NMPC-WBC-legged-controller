#!/usr/bin/env python3
"""
Created on Wed Dec 16 2026
Figure layout and labels of the plotting format (traversability docs/coding-standards/plotting-format.md): a bold title
naming the comparison, a subtitle on its own lines with the recorded settings as readable labels (what used ground truth
as a test input, what only as a scoring reference), the panels, the legend below them, then a caption that leads with
the result. Sizes are fixed in inches so the header, legend and caption keep their space at any panel count.
    figure, axes = create_figure( title, subtitle_lines, rows, columns )
    ... draw on axes ...
    finish_figure( figure, handles, result, notes )
Settings come from each bag's <bag>.run.yaml `settings` block and, for the temporary edits of a test runner, from the
results tables in ~/sim_tools (one_test_results.md, overnight_results.md): the row whose bag column names the bag.
"""
import pathlib
import re
import textwrap
import matplotlib.pyplot as plt
import numpy as np


#: Colours and line styles of the trace types (plotting-format.md, trajectory overlays).
ROUTE_STYLE      = { "color" : "#1a7f37", "linestyle" : "--", "linewidth" : 2.0 }
ESTIMATE_STYLE   = { "color" : "#3a87b7", "linestyle" : "-.", "linewidth" : 2.0 }
SIMULATOR_STYLE  = { "color" : "#b22222", "linestyle" : "-",  "linewidth" : 2.0 }
START_STYLE      = { "color" : "#0f172a", "marker" : "^", "markersize" : 10, "linestyle" : "none" }
TITLE_COLOR      = "#0f172a"
SUBTITLE_COLOR   = "#334155"
NO_DATA_COLOR    = "#e9eef3"
LETHAL_COLOR     = "#ff1a1a"

#: Fixed heights (inches) of the figure parts around the panels.
TITLE_HEIGHT     = 0.75
SUBTITLE_LINE    = 0.27
LEGEND_LINE      = 0.32
CAPTION_LINE     = 0.30
SIDE_MARGIN      = 0.9

#: Readable labels of the run.yaml settings and of their values.
SETTING_LABELS = {
    "odometry"          : ( "Odometry", { "state_estimation" : "State estimation (EKF)", "estimated" : "State estimation (EKF)",
                                          "ground_truth" : "Ground truth",
                                          "gt" : "Ground truth" } ),
    "external_odometry" : ( "External odometry", { "none" : "Off", "lio" : "FAST-LIO", "" : "Off" } ),
    "footholds"         : ( "Foothold heights", { "gt" : "Ground truth", "elevation_mapping" : "Elevation map" } ),
    "profile"           : ( "Controller profile", {} ),
    "mapping"           : ( "Elevation mapping", { "cupy" : "CuPy", "custom" : "Custom", "gt" : "Ground truth", "none" : "Off" } ),
    "gait_period"       : ( "Trot period (s)", {} ),
    "pitch_weight"      : ( "Terrain pitch weight", {} ),
    "roll_weight"       : ( "Terrain roll weight", {} ),
}

#: Readable labels of the parameters a test runner edits (results-table "file:key=value" entries).
EDIT_LABELS = {
    "terrain_source"                : "Terrain source",
    "terrain_swing_heights"         : "Terrain swing heights",
    "terrain_preview.enabled"       : "Terrain preview",
    "terrain_attitude.pitch_weight" : "Terrain pitch weight",
    "terrain_attitude.roll_weight"  : "Terrain roll weight",
    "control_deadline"              : "WBC deadline (s)",
    "forward_speed"                 : "Forward speed (m/s)",
    "control_period"                : "Follower period (s)",
    "update_variance_fps"           : "Variance rate (Hz)",
    "imu_decimation"                : "IMU decimation",
}

RESULTS_TABLES = [ pathlib.Path( "~/sim_tools/one_test_results.md" ).expanduser(),
                   pathlib.Path( "~/sim_tools/overnight_results.md" ).expanduser() ]


def get_readable( text ) -> str:
    """A setting value as a readable label: underscores to spaces, first letter capital, booleans as On and Off."""


    text = str( text )
    if text.lower() in ( "true", "false" ):
        return "On" if text.lower() == "true" else "Off"
    text = text.replace( "_", " " )
    return text[ : 1 ].upper() + text[ 1 : ]


def get_runner_edits( bag : str ) -> dict:
    """The temporary edits a test runner made for this bag ( key : value ), from the results-table row naming the bag."""


    name = pathlib.Path( str( bag ) ).name
    for table in RESULTS_TABLES:
        if not table.is_file():
            continue
        for line in table.read_text().splitlines():
            if name in line:
                return { key.split( "." )[ -1 ] if key.split( "." )[ -1 ] in EDIT_LABELS else key : value
                         for key, value in re.findall( r"[\w]+\.yaml:([\w.]+)=([^;|\s]+)", line ) }
    return {}


def describe_settings( runs : list[ dict ] ) -> dict:
    """
    The settings of a group of runs as readable ( label : value ), from each run's run.yaml `settings` and its runner edits.
    A setting that differs between the runs is written as the values joined by ' / '.
    """


    described = {}
    for run in runs:
        settings = dict( run[ "description" ].get( "settings", {} ) )
        if not settings:                                    # runs from before the settings block: the top-level keys
            settings = { "odometry" : run[ "description" ].get( "odometry_source", "" ),
                         "profile" : run[ "description" ].get( "profile", "" ),
                         "mapping" : run[ "description" ].get( "mapping_source", "" ) }
        values = {}
        for key, ( label, names ) in SETTING_LABELS.items():
            if key in settings and settings[ key ] not in ( None, "" ):
                values[ label ] = names.get( str( settings[ key ] ), get_readable( settings[ key ] ) )
        for key, value in get_runner_edits( run.get( "bag", "" ) ).items():
            label = EDIT_LABELS.get( key.split( "." )[ -1 ], EDIT_LABELS.get( key, get_readable( key ) ) )
            values[ label ] = get_readable( value )
        for label, value in values.items():
            described.setdefault( label, [] )
            if value not in described[ label ]:
                described[ label ].append( value )
    return { label : " / ".join( values ) for label, values in described.items() }


def describe_ground_truth( runs : list[ dict ] ) -> str:
    """Which test inputs were ground truth, and what ground truth served only to score the run."""


    if not any( run[ "description" ].get( "settings" ) for run in runs ):
        return "Ground truth as a test input: not recorded (run before the settings record)"
    settings = describe_settings( runs )
    inputs = [ name for label, name in ( ( "Odometry", "odometry" ), ( "Foothold heights", "foothold heights" ),
                                         ( "Elevation mapping", "elevation map" ) )
               if "Ground truth" in settings.get( label, "" ) ]
    used = "Ground truth as a test input: " + ( ", ".join( inputs ) if inputs else "none" )
    return used + "  ·  Scoring only: simulator trajectory and terrain"


def get_subtitle_lines( runs : list[ dict ], keys : list[ str ] | None = None, extra : list[ str ] | None = None ) -> list[ str ]:
    """
    Subtitle lines: the main settings ( Odometry, External odometry, Foothold heights, Controller profile ), then the
    other settings that are not their defaults, then the ground-truth statement. keys limits the main settings.
    """


    settings = describe_settings( runs )
    main = keys or [ "Odometry", "External odometry", "Foothold heights", "Controller profile" ]
    first = [ f"{label}: {settings[ label ]}" for label in main if label in settings ]
    rest  = [ f"{label}: {value}" for label, value in settings.items() if label not in main ]
    lines = [ "  ·  ".join( first[ i : i + 2 ] ) for i in range( 0, len( first ), 2 ) ]
    lines += [ "  ·  ".join( rest[ i : i + 4 ] ) for i in range( 0, len( rest ), 4 ) ]
    lines += ( extra or [] ) + [ describe_ground_truth( runs ) ]
    return lines


def get_group_subtitles( groups : list[ tuple[ str, list[ dict ] ] ] ) -> tuple[ list[ str ], dict ]:
    """
    For a comparison of groups: the subtitle lines of the settings all groups share, and per group the settings that
    differ ( label : "Setting: value · ..." ), written under each panel heading. One group: all settings in the subtitle.
    """


    if len( groups ) == 1:
        return get_subtitle_lines( groups[ 0 ][ 1 ] ), { groups[ 0 ][ 0 ] : "" }
    described = { label : describe_settings( runs ) for label, runs in groups }
    truth = { label : describe_ground_truth( runs ).split( "  ·  " )[ 0 ] for label, runs in groups }
    keys = list( dict.fromkeys( k for d in described.values() for k in d ) )
    values = { k : { d[ k ] for d in described.values() if k in d } for k in keys }
    common = [ k for k in keys if len( values[ k ] ) == 1 ]          # one recorded value; groups that did not record it are noted
    recorded_truth = { t for t in truth.values() if "not recorded" not in t }
    shared = [ f"{k}: {next( iter( values[ k ] ) )}" for k in common ]
    lines = [ "  ·  ".join( shared[ i : i + 4 ] ) for i in range( 0, len( shared ), 4 ) ]
    if len( recorded_truth ) == 1:
        lines.append( next( iter( recorded_truth ) ) + "  ·  Scoring only: simulator trajectory and terrain" )
    else:
        lines.append( "Scoring only: simulator trajectory and terrain  ·  Settings that differ are under each panel heading" )
    for label, _ in groups:
        missing = [ k.lower() for k in keys if k not in described[ label ] ]
        if missing:
            lines.append( f"{label.replace( '_', ' ' )}: run before the settings record; not recorded: {', '.join( missing )}" )
    differing = { label : "\n".join( [ f"{k}: {described[ label ][ k ]}" for k in keys if k not in common and k in described[ label ] ]
                                     + ( [ truth[ label ] ] if len( recorded_truth ) > 1 and "not recorded" not in truth[ label ] else [] ) )
                  for label, _ in groups }
    return lines, differing


def create_figure( title : str, subtitle_lines : list[ str ], rows : int, columns : int,
                   panel_size : tuple[ float, float ] = ( 6.0, 6.0 ), legend_lines : int = 2, caption_lines : int = 2,
                   panel_titles : bool = True, heading_lines : int = 1, **gridspec ) -> tuple[ plt.Figure, np.ndarray ]:
    """
    A figure with a fixed header ( title, subtitle ), a grid of rows x columns panels and a fixed footer ( legend,
    caption ); returns the figure and the axes as a [ row, column ] array.
    """


    width_estimate = max( panel_size[ 0 ] * columns + SIDE_MARGIN * 2.0, 9.0 )
    characters = int( ( width_estimate - 2.0 * SIDE_MARGIN ) * 72.0 / ( 10.5 * 0.56 ) )
    wrapped = []
    for line in subtitle_lines:                           # wrap between "  ·  " items, then inside an item that is still too long
        current = ""
        for item in line.split( "  ·  " ):
            if current and len( current ) + 5 + len( item ) > characters:
                wrapped.append( current )
                current = item
            else:
                current = f"{current}  ·  {item}" if current else item
        wrapped += textwrap.wrap( current, characters ) or [ "" ]
    subtitle_lines = wrapped
    title_lines = textwrap.wrap( title, int( ( width_estimate - 2.0 * SIDE_MARGIN ) * 72.0 / ( 20.0 * 0.6 ) ) ) or [ title ]   # a one-panel figure is too narrow for a long title
    title_height = TITLE_HEIGHT + 0.36 * ( len( title_lines ) - 1 )
    header = title_height + SUBTITLE_LINE * len( subtitle_lines ) + ( 0.45 if panel_titles else 0.2 ) + 0.2 * ( heading_lines - 1 )
    footer = LEGEND_LINE * legend_lines + 0.35 + CAPTION_LINE * ( caption_lines + 1 ) + 0.3
    width  = max( panel_size[ 0 ] * columns + SIDE_MARGIN * 2.0, 9.0 )
    height = panel_size[ 1 ] * rows + header + footer + 0.85
    figure = plt.figure( figsize = ( width, height ) )
    left   = SIDE_MARGIN / width
    figure.text( left, 1.0 - 0.25 / height, "\n".join( title_lines ), fontsize = 20, fontweight = "bold", color = TITLE_COLOR, va = "top" )
    for i, line in enumerate( subtitle_lines ):
        figure.text( left, 1.0 - ( title_height + 0.12 + SUBTITLE_LINE * i ) / height, line, fontsize = 11.5 if i == 0 else 10.5,
                     fontweight = "bold" if i == 0 else "normal", color = SUBTITLE_COLOR, va = "top" )
    grid = figure.add_gridspec( rows, columns, left = left, right = 1.0 - SIDE_MARGIN / width * 0.6, top = 1.0 - header / height,
                                bottom = ( footer + 0.85 ) / height, **gridspec )
    axes = np.array( [ [ figure.add_subplot( grid[ r, c ] ) for c in range( columns ) ] for r in range( rows ) ] )
    figure._format = { "height" : height, "width" : width, "footer" : footer, "legend_lines" : legend_lines, "left" : left, "caption_lines" : caption_lines }
    return figure, axes


def set_panel_heading( ax, heading : str, details : str = "" ) -> None:
    """A panel heading in bold, with the panel's own settings ( details, one per line ) in grey below it."""


    lines = details.count( "\n" ) + 1 if details else 0
    if details:
        ax.set_title( details, loc = "left", fontsize = 9.5, color = SUBTITLE_COLOR, linespacing = 1.3 )
    ax.annotate( heading, xy = ( 0.0, 1.0 ), xycoords = "axes fraction", xytext = ( 0, 4 + 12.6 * lines + ( 4 if lines else 0 ) ), textcoords = "offset points",
                 fontsize = 12, fontweight = "bold", color = TITLE_COLOR, va = "bottom", ha = "left" )


def finish_figure( figure : plt.Figure, handles : list, result : str, notes : list[ str ] ) -> plt.Figure:
    """Draw the legend below the panels, a rule, then the caption: the result in bold and the notes in grey."""


    layout = figure._format
    height, width, left = layout[ "height" ], layout[ "width" ], layout[ "left" ]
    caption_top = layout[ "footer" ] - LEGEND_LINE * layout[ "legend_lines" ] - 0.35
    if handles:
        columns = int( np.ceil( len( handles ) / layout[ "legend_lines" ] ) )
        figure.legend( handles = handles, loc = "upper center", bbox_to_anchor = ( 0.5, ( layout[ "footer" ] + 0.05 ) / height ),
                       ncol = columns, frameon = False, fontsize = 11 )
    if layout[ "caption_lines" ] == 0:                    # no caption block (final report figures, owner 2026-12-18)
        return figure
    figure.add_artist( plt.Line2D( [ left, 1.0 - left ], [ ( caption_top + 0.15 ) / height ] * 2, color = "#d0d5db", linewidth = 1.0,
                                   transform = figure.transFigure ) )
    characters = int( ( width * ( 1.0 - 2.0 * left ) ) * 72.0 / ( 10.5 * 0.56 ) )
    result_lines = textwrap.wrap( result, int( characters * 0.84 ) )
    figure.text( left, caption_top / height, "\n".join( result_lines ), fontsize = 12.5, fontweight = "bold", color = TITLE_COLOR,
                 va = "top", linespacing = 1.4 )
    wrapped = [ line for note in notes for line in textwrap.wrap( note.strip(), characters ) ]
    figure.text( left, ( caption_top - CAPTION_LINE * len( result_lines ) - 0.12 ) / height, "\n".join( wrapped ),
                 fontsize = 10.5, color = SUBTITLE_COLOR, va = "top", linespacing = 1.5 )
    return figure


def insert_gaps( t : np.ndarray, values : np.ndarray, max_gap : float ) -> tuple[ np.ndarray, np.ndarray ]:
    """Insert a NaN after each sample followed by a time step longer than max_gap, so missing data shows as a gap."""


    t, values = np.asarray( t, dtype = float ), np.asarray( values, dtype = float )
    breaks = np.flatnonzero( np.diff( t ) > max_gap ) + 1
    return np.insert( t, breaks, np.nan ), np.insert( values, breaks, np.nan )


def get_result_line( runs : list[ dict ] ) -> str:
    """The caption's result: each run's recorded termination line (run.yaml), shortened to plain words."""


    lines = []
    for run in runs:
        line = str( run[ "description" ].get( "termination", {} ).get( "line", "" ) )
        match = re.search( r"RESULT (\w+): (\d+)/(\d+) waypoints in ([\d.]+) s", line )
        if match:
            kind, reached, total, seconds = match.groups()
            if kind == "COMPLETED" and reached == total:
                lines.append( f"All {total} waypoints reached in {seconds} s of simulation time" )
            elif kind == "FELL":
                lines.append( f"Fell after {reached} of {total} waypoints, at {seconds} s of simulation time" )
            else:
                lines.append( f"{get_readable( kind.lower() )}: {reached} of {total} waypoints in {seconds} s of simulation time" )
    if not lines:
        return ""
    if len( lines ) == 1:
        return lines[ 0 ] + "."
    return "; ".join( f"run {k + 1}: {line[ : 1 ].lower() + line[ 1 : ]}" for k, line in enumerate( lines ) ) + "."
