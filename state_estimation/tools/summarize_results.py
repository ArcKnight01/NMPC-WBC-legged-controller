#!/usr/bin/env python3
"""
Created on Tue Dec 01 11:41:39 2026

Collect per-run metrics CSVs into one summary CSV and a Markdown table.

Usage: python3 tools/summarize_results.py <output_prefix> <metrics_csv> [<metrics_csv> ...]
Writes <output_prefix>.csv and <output_prefix>.md.

@author: Andrew Schwebel
"""

from __future__ import annotations

import csv
import math
import sys

#: (key, table heading, format or None) of each column of the results table.
COLUMNS = (
    ( "run", "run", None ),
    ( "estimate", "estimate", None ),
    ( "duration_s", "window (s)", "{:.0f}" ),
    ( "dist_gt_m", "dist truth (m)", "{:.2f}" ),
    ( "dist_est_m", "dist EKF (m)", "{:.2f}" ),
    ( "dist_error_pct", "dist err (%)", "{:+.1f}" ),
    ( "speed_error_pct", "mean speed err (%)", "{:+.1f}" ),
    ( "proj_speed_error_pct", "projected speed err (%)", "{:+.1f}" ),
    ( "final_xy_err_m", "final xy err (m)", "{:.3f}" ),
    ( "final_z_err_m", "final z err (m)", "{:+.3f}" ),
    ( "vel_rmse_mps", "vel RMSE (m/s)", "{:.3f}" ),
    ( "roll_rms_deg", "roll RMS (°)", "{:.2f}" ),
    ( "pitch_rms_deg", "pitch RMS (°)", "{:.2f}" ),
    ( "yaw_final_deg", "final yaw err (°)", "{:+.2f}" ),
    ( "gt_yaw_turned_deg", "truth yaw turned (°)", "{:+.0f}" ),
    ( "fall_time", "fell", None ),
)


def get_rows( paths : list[ str ] ) -> list[ dict ]:
    """
    Read every metrics CSV into one list of rows.

    Parameters
    ----------
    paths : list[ str ]
        Per-run metrics CSV paths (tools/evaluate_run.py or tools/replay_bag.py).

    Returns
    -------
    list[ dict ]
        All data rows, in file order, keyed by each file's header (values are strings).
    """


    # pseudo-code:
    # rows = concatenation of the rows of every CSV


    rows = []
    for path in paths:
        with open( path ) as f:
            rows.extend( csv.DictReader( f ) )


    return rows


def get_cell( row : dict, key : str, fmt : str | None ) -> str:
    """
    Get the Markdown text of one cell of the summary table.

    Parameters
    ----------
    row : dict
        Metrics row (string values).
    key : str
        Column key.
    fmt : str or None
        str.format template for numeric columns, or None to copy the value.

    Returns
    -------
    str
        For "fall_time": "no" or "yes (window cut)"; otherwise the value as it is (no format or empty), "n/a" for
        NaN, or fmt applied to the number.
    """


    # pseudo-code:
    # fall_time:  "no" if empty or NaN else "yes (window cut)"
    # no format or empty value:  str( value ) ;  else:  "n/a" if NaN else fmt( float( value ) )


    value = row.get( key, "" )
    if key == "fall_time":
        return "no" if value in ( "", "nan" ) else "yes (window cut)"
    if fmt is None or value in ( "", None ):
        return str( value )
    number = float( value )


    return "n/a" if math.isnan( number ) else fmt.format( number )


def run_summary( prefix : str, paths : list[ str ] ) -> None:
    """
    Collect per-run metrics CSVs into <prefix>.csv and a Markdown table <prefix>.md, and print the table.

    Parameters
    ----------
    prefix : str
        Output path prefix.
    paths : list[ str ]
        Per-run metrics CSV paths.
    """


    # pseudo-code:
    # rows = get_rows( paths ) ;  write them with the union of their keys to <prefix>.csv
    # table = header of COLUMNS labels + one line of get_cell values per row ;  write it to <prefix>.md and print it


    rows = get_rows( paths )
    keys = list( dict.fromkeys( k for row in rows for k in row ) )
    with open( prefix + ".csv", "w", newline = "" ) as f:
        writer = csv.DictWriter( f, fieldnames = keys )
        writer.writeheader()
        writer.writerows( rows )


    lines = [ "| " + " | ".join( label for _, label, _ in COLUMNS ) + " |",
              "|" + "---|" * len( COLUMNS ) ]
    for row in rows:
        lines.append( "| " + " | ".join( get_cell( row, key, fmt ) for key, _, fmt in COLUMNS ) + " |" )
    with open( prefix + ".md", "w" ) as f:
        f.write( "\n".join( lines ) + "\n" )

    print( "\n".join( lines ) )


if __name__ == "__main__":
    run_summary( sys.argv[ 1 ], sys.argv[ 2: ] )
