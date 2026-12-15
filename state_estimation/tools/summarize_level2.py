#!/usr/bin/env python3
"""
Created on Wed Dec 02 00:40:00 2026

Collect the per-run shadow-mode CSVs (tools/evaluate_shadow_run.py) into the Level 2 results table.

Usage
-----
python3 tools/summarize_level2.py <in_dir> <out_dir> <run> [<run> ...]

Reads <in_dir>/<run>_shadow_metrics.csv and, for waypoint runs,
<in_dir>/<run>_shadow_corners.csv. Writes <out_dir>/level2_results.csv (one
row per run and estimator, plus per-scenario and overall means of the
absolute errors), <out_dir>/level2_corners.csv and <out_dir>/level2_results.md.

@author: Andrew Schwebel
"""

from __future__ import annotations

import csv
import os
import sys

import numpy as np

#: (metric key, table heading, format) of each summarized metric.
COLUMNS      = [ ( "dist_error_pct", "Distance error", "{:+.1f} %" ), ( "final_xy_err_m", "Final xy error", "{:.3f} m" ),
                 ( "final_pos_err_m", "Final 3D error", "{:.3f} m" ), ( "vel_rmse_mps", "Velocity RMSE", "{:.3f} m/s" ),
                 ( "roll_rms_deg", "Roll RMS", "{:.2f}°" ), ( "pitch_rms_deg", "Pitch RMS", "{:.2f}°" ),
                 ( "yaw_final_deg", "Final yaw error", "{:+.1f}°" ), ( "yaw_rms_deg", "Yaw RMS", "{:.1f}°" ) ]

#: Estimator key -> table label.
LABELS       = { "builtin" : "built-in (live)", "mine" : "this EKF (live shadow)", "replay" : "this EKF (replay, all samples)" }

#: Order in which estimators appear in the tables.
ORDER        = [ "builtin", "mine", "replay" ]


def load_rows( path : str ) -> list[ dict ]:
    """
    Load a CSV as a list of dicts (empty if the file does not exist).

    Parameters
    ----------
    path : str
        CSV path.

    Returns
    -------
    list[ dict ]
        One dict per data row, keyed by the header (values are strings).
    """


    # pseudo-code:
    # if the file is missing: return [] ;  else: return its rows as dicts


    if not os.path.exists( path ):
        return []
    with open( path ) as csv_file:
        return list( csv.DictReader( csv_file ) )


def compute_mean_absolute( rows : list[ dict ], key : str ) -> float:
    """
    Mean of |value| over rows with a finite value (NaN if none).

    Parameters
    ----------
    rows : list[ dict ]
        Rows with a numeric (or numeric-string) value under key.
    key : str
        Column to average.

    Returns
    -------
    float
        mean_k | x_k | over the finite x_k, in the column's unit; NaN if there are none.
    """


    # pseudo-code:
    # mean_k | x_k |  over finite x_k


    values = np.array( [ float( row[ key ] ) for row in rows ], dtype = float )
    values = values[ np.isfinite( values ) ]


    return float( np.mean( np.abs( values ) ) ) if values.size else float( "nan" )


def build_summary_rows( rows : list[ dict ] ) -> list[ dict ]:
    """
    Per scenario and overall, per estimator: the mean absolute value of every COLUMNS metric.

    Parameters
    ----------
    rows : list[ dict ]
        Per-run metric rows with "scenario" and "estimator" keys.

    Returns
    -------
    list[ dict ]
        One row per group (each scenario in first-seen order, then "all") and estimator present in it, in ORDER.
    """


    # pseudo-code:
    # for each group in ( scenarios..., all ) and each estimator: row = mean |metric| over its runs


    out = []
    for scenario in [ *dict.fromkeys( row[ "scenario" ] for row in rows ), "all" ]:
        for estimator in ORDER:
            group = [ row for row in rows if row[ "estimator" ] == estimator and scenario in ( "all", row[ "scenario" ] ) ]
            if group:
                out.append( { "run" : f"mean of abs., {scenario} ({len( group )} runs)", "scenario" : scenario, "estimator" : estimator,
                              **{ key : compute_mean_absolute( group, key ) for key, _, _ in COLUMNS } } )


    return out


def convert_value_to_text( value : str | float | None, fmt : str ) -> str:
    """
    Format a CSV value for the Markdown table ('–' for NaN or empty).

    Parameters
    ----------
    value : str, float or None
        Cell value (a CSV string, a float from the summary, or None if missing).
    fmt : str
        str.format template for the number, e.g. "{:.3f} m".

    Returns
    -------
    str
        fmt applied to float( value ), or "–" if the value is not a finite number.
    """


    # pseudo-code:
    # x = float( value ) ;  return "–" if that fails or x is not finite, else fmt( x )


    try:
        number = float( value )
    except ( TypeError, ValueError ):
        return "–"


    return "–" if not np.isfinite( number ) else fmt.format( number )


def save_markdown( path : str, rows : list[ dict ], summary : list[ dict ], corners : list[ dict ] ) -> None:
    """
    Write the per-run table, the means and the corner table as Markdown.

    Parameters
    ----------
    path : str
        Output Markdown path.
    rows : list[ dict ]
        Per-run metric rows.
    summary : list[ dict ]
        Mean rows from build_summary_rows.
    corners : list[ dict ]
        Waypoint corner rows (may be empty, then the corner table is left out).
    """


    # pseudo-code:
    # title and description ;  per-run table: one line per row with every COLUMNS value
    # means table: one line per summary row (formats without the sign)
    # if corners: corner table with the true corner distance and every estimator's error ;  write the lines


    header = "| Run | Estimator | " + " | ".join( title for _, title, _ in COLUMNS ) + " |\n|---|---|" + "---|" * len( COLUMNS ) + "\n"
    lines  = [ "# Level 2: built-in estimator vs this EKF on the same runs (shadow mode)\n\n",
               "Errors against Gazebo ground truth over the run window (1 s after trotting starts to the trot stop; "
               "the stand segment for the standing run), estimates aligned once at the window start by translation and yaw. "
               "Distance error: (estimated - true) path length / true path length.\n\n", "## Per run\n\n", header ]
    for row in rows:
        lines.append( f"| {row['run']} | {LABELS[ row['estimator'] ]} | " + " | ".join( convert_value_to_text( row[ key ], fmt ) for key, _, fmt in COLUMNS ) + " |\n" )
    lines += [ "\n## Means of the absolute errors\n\n", header.replace( "| Run |", "| Group |" ) ]
    for row in summary:
        lines.append( f"| {row['run']} | {LABELS[ row['estimator'] ]} | " + " | ".join( convert_value_to_text( row[ key ], fmt.replace( "+", "" ) ) for key, _, fmt in COLUMNS ) + " |\n" )
    if corners:
        present    = { key[ :-6 ] for row in corners for key in row if key.endswith( "_err_m" ) }
        estimators = [ estimator for estimator in ORDER if estimator in present ]
        lines     += [ "\n## Waypoint corners\n\n",
                       "`corner_dist`: true distance from the robot to the corner when the follower (on the built-in /odom) "
                       "declared it reached (within 0.2 m), odom tied to the world at the start of the walk. "
                       "The other columns: each estimate's horizontal error at that instant.\n\n",
                       "| Run | Corner | Event | Time (s) | Corner distance | " + " | ".join( f"{LABELS[ e ]} error" for e in estimators ) + " |\n",
                       "|---|---|---|---|---|" + "---|" * len( estimators ) + "\n" ]
        for row in corners:
            lines.append( f"| {row['run']} | ({float( row['wp_x'] ):.0f}, {float( row['wp_y'] ):.0f}) | {row['event']} | {float( row['time_s'] ):.1f} | "
                          f"{float( row['corner_dist_m'] ):.3f} m | " + " | ".join( convert_value_to_text( row.get( e + "_err_m" ), "{:.3f} m" ) for e in estimators ) + " |\n" )
    with open( path, "w" ) as markdown_file:
        markdown_file.writelines( lines )


def save_csv( path : str, rows : list[ dict ] ) -> None:
    """
    Save rows (union of keys, in first-seen order) as CSV.

    Parameters
    ----------
    path : str
        Output CSV path.
    rows : list[ dict ]
        Rows; a missing key is written empty, floats with 5 significant digits.
    """


    # pseudo-code:
    # header = union of the row keys in first-seen order ;  for each row: write its values ( "%.5g" for floats )


    keys = list( dict.fromkeys( key for row in rows for key in row ) )
    with open( path, "w", newline = "" ) as csv_file:
        writer = csv.DictWriter( csv_file, fieldnames = keys )
        writer.writeheader()
        writer.writerows( { key : ( f"{row[ key ]:.5g}" if isinstance( row.get( key ), float ) else row.get( key, "" ) ) for key in keys } for row in rows )


def main() -> None:
    """Collect the runs given on the command line and write the tables."""


    # pseudo-code:
    # rows = shadow metric rows of every run, sorted by run order then ORDER ;  corners = their corner rows
    # summary = build_summary_rows( rows ) ;  write level2_results.csv, level2_corners.csv and level2_results.md


    in_dir, out_dir, runs = sys.argv[ 1 ], sys.argv[ 2 ], sys.argv[ 3: ]
    rows    = [ row for run in runs for row in load_rows( os.path.join( in_dir, f"{run}_shadow_metrics.csv" ) ) ]
    rows    = sorted( rows, key = lambda row : ( runs.index( row[ "run" ] ), ORDER.index( row[ "estimator" ] ) ) )
    corners = [ row for run in runs for row in load_rows( os.path.join( in_dir, f"{run}_shadow_corners.csv" ) ) ]
    summary = build_summary_rows( rows )


    os.makedirs( out_dir, exist_ok = True )
    save_csv( os.path.join( out_dir, "level2_results.csv" ), rows + summary )
    if corners:
        save_csv( os.path.join( out_dir, "level2_corners.csv" ), corners )
    save_markdown( os.path.join( out_dir, "level2_results.md" ), rows, summary, corners )

    print( f"{len( rows )} rows, {len( corners )} corner rows -> {out_dir}" )


if __name__ == "__main__":
    main()
