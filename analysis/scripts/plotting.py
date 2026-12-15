# Copied unchanged from eece5554 LAB4/analysis/plotting.py (2026-12-06): shared plotting helpers.
from typing import Any

import matplotlib.pyplot as plt
from matplotlib.axes import Axes
from matplotlib.figure import Figure
import numpy as np
from typing_extensions import deprecated


def get_plot_subplots(title : str, number_rows : int = 1, number_columns : int = 1,
                      figure_size : tuple[float, float] = (10.0, 6.0),
                      share_x_axis : bool = False, share_y_axis : bool = False) -> tuple[Figure, np.ndarray]:


    # pseudo-code:
    # Create an array of axes indexed by [row, column].


    figure, axes = plt.subplots( nrows = number_rows, ncols = number_columns,
                                figsize = figure_size, sharex = share_x_axis,
                                sharey = share_y_axis, squeeze = False,
                                constrained_layout = True )
    if axes.size == 1:
        axes[0, 0].set_title( f"{title}" )
    else:
        figure.suptitle( f"{title}" )


    return figure, axes


def plot_xy(x : np.ndarray, y : np.ndarray, title : str,
            x_axis_label : str, y_axis_label : str,
            x_axis_units : str, y_axis_units : str,
            legend_label : str | None = None, axes : Axes | None = None,
            equal_scale : bool = True, **plot_options : Any) -> tuple[Figure, Axes]:


    # pseudo-code:
    # Plot the coordinate pairs (x[k], y[k]).
    # Equal scale: one x unit and one y unit occupy the same displayed length.


    if axes is None:
        figure, subplot_axes = get_plot_subplots( title )
        axes                 = subplot_axes[0, 0]
    else:
        figure = axes.figure


    axes.plot( x, y, label = legend_label, **plot_options )
    axes.set_title( f"{title}" )
    axes.set_xlabel( f"{x_axis_label} ({x_axis_units})" )
    axes.set_ylabel( f"{y_axis_label} ({y_axis_units})" )
    axes.grid( True )


    if equal_scale:
        axes.set_aspect( 1.0 )
    if legend_label is not None:
        axes.legend()


    return figure, axes


def plot_time_series(t : np.ndarray, data : np.ndarray, title : str,
                     time_axis_label : str, y_axis_label : str,
                     time_axis_units : str, y_axis_units : str,
                     legend_label : str | None = None, axes : Axes | None = None,
                     **plot_options : Any) -> tuple[Figure, Axes]:


    # pseudo-code:
    # Plot the coordinate pairs (t[k], data[k]).


    figure, axes = plot_xy( t, data, title = title,
                            x_axis_label = time_axis_label, y_axis_label = y_axis_label,
                            x_axis_units = time_axis_units, y_axis_units = y_axis_units,
                            legend_label = legend_label, axes = axes,
                            equal_scale = False, **plot_options )


    return figure, axes


@deprecated( "Not wired in (code audit 2026-12-14): no caller. See CODE_REVIEW.md" )
def plot_magnetometer_calibration(t : np.ndarray, raw_magnetometer : np.ndarray,
                                  corrected_magnetometer : np.ndarray, title : str,
                                  subplot_titles : tuple[str, str, str, str],
                                  x_axis_label : str, y_axis_label : str,
                                  time_axis_label : str, magnetic_axis_label : str,
                                  magnetic_axis_units : str, time_axis_units : str,
                                  component_labels : tuple[str, str],
                                  figure_size : tuple[float, float] = (12.0, 8.0),
                                  centers : tuple[np.ndarray, np.ndarray] | None = None,
                                  curves : tuple[np.ndarray, np.ndarray] | None = None,
                                  geometry_labels : tuple[tuple[str, str], tuple[str, str]] | None = None,
                                  center_plot_options : dict[str, Any] | None = None,
                                  curve_plot_options : dict[str, Any] | None = None,
                                  **plot_options : Any) -> tuple[Figure, np.ndarray]:


    # pseudo-code:
    # Top row: (m_x[k], m_y[k]), before and after correction.
    # Bottom row: (t[k], m_x[k]) and (t[k], m_y[k]), before and after correction.


    raw_magnetometer       = np.asarray( raw_magnetometer, dtype = float )
    corrected_magnetometer = np.asarray( corrected_magnetometer, dtype = float )
    figure, axes           = get_plot_subplots( title, number_rows = 2, number_columns = 2,
                                                                   figure_size = figure_size )
    axes[0, 1].sharex( axes[0, 0] )
    axes[0, 1].sharey( axes[0, 0] )
    axes[1, 1].sharex( axes[1, 0] )
    axes[1, 1].sharey( axes[1, 0] )


    for column, data in enumerate( (raw_magnetometer, corrected_magnetometer) ):
        plot_xy( data[:, 0], data[:, 1], title = subplot_titles[column],
                 x_axis_label = x_axis_label, y_axis_label = y_axis_label,
                 x_axis_units = magnetic_axis_units, y_axis_units = magnetic_axis_units,
                 axes = axes[0, column], equal_scale = True, **plot_options )


        if centers is not None:
            center_options = {} if center_plot_options is None else center_plot_options
            plot_xy( centers[column][:1], centers[column][1:], title = subplot_titles[column],
                     x_axis_label = x_axis_label, y_axis_label = y_axis_label,
                     x_axis_units = magnetic_axis_units, y_axis_units = magnetic_axis_units,
                     legend_label = geometry_labels[column][0], axes = axes[0, column],
                     **center_options )
        if curves is not None:
            curve_options = {} if curve_plot_options is None else curve_plot_options
            plot_xy( curves[column][:, 0], curves[column][:, 1], title = subplot_titles[column],
                     x_axis_label = x_axis_label, y_axis_label = y_axis_label,
                     x_axis_units = magnetic_axis_units, y_axis_units = magnetic_axis_units,
                     legend_label = geometry_labels[column][1], axes = axes[0, column],
                     **curve_options )


        for component in range( 2 ):
            plot_time_series( t, data[:, component], title = subplot_titles[column + 2],
                              time_axis_label = time_axis_label, y_axis_label = magnetic_axis_label,
                              time_axis_units = time_axis_units, y_axis_units = magnetic_axis_units,
                              legend_label = component_labels[component],
                              axes = axes[1, column], **plot_options )


    return figure, axes


def plot_time_series_comparison(
    t : tuple[np.ndarray, ...],
    data : tuple[np.ndarray, ...],
    title : str,
    time_axis_label : str,
    y_axis_label : str,
    time_axis_units : str,
    y_axis_units : str,
    legend_labels : tuple[str, ...],
    axes : Axes | None = None,
    **plot_options : Any,
) -> tuple[Figure, Axes]:


    # pseudo-code:
    # Plot each record as (t_i[k], data_i[k]) on the same axes.


    for time, values, legend_label in zip( t, data, legend_labels ):
        figure, axes = plot_time_series( time, values, title = title,
                                        time_axis_label = time_axis_label, y_axis_label = y_axis_label,
                                        time_axis_units = time_axis_units, y_axis_units = y_axis_units,
                                        legend_label = legend_label, axes = axes, **plot_options )


    return figure, axes


@deprecated( "Not wired in (code audit 2026-12-14): no caller. See CODE_REVIEW.md" )
def plot_xy_comparison(
    x : tuple[np.ndarray, ...],
    y : tuple[np.ndarray, ...],
    title : str,
    x_axis_label : str,
    y_axis_label : str,
    x_axis_units : str,
    y_axis_units : str,
    legend_labels : tuple[str, ...],
    axes : Axes | None = None,
    **plot_options : Any,
) -> tuple[Figure, Axes]:


    # pseudo-code:
    # Plot each record as (x_i[k], y_i[k]) on equal-scale axes.


    for x_values, y_values, legend_label in zip( x, y, legend_labels ):
        figure, axes = plot_xy( x_values, y_values, title = title,
                               x_axis_label = x_axis_label, y_axis_label = y_axis_label,
                               x_axis_units = x_axis_units, y_axis_units = y_axis_units,
                               legend_label = legend_label, axes = axes, equal_scale = True,
                               **plot_options )


    return figure, axes


@deprecated( "Not wired in (code audit 2026-12-14): no caller. See CODE_REVIEW.md" )
def plot_time_intervals(axes : Axes, intervals : np.ndarray, legend_label : str, **plot_options : Any) -> Axes:


    # pseudo-code:
    # Shade start[j] <= t <= end[j] for each interval j.


    for index, (start, end) in enumerate( intervals ):
        label = legend_label if index == 0 else None
        axes.axvspan( start, end, label = label, **plot_options )
    axes.legend()


    return axes


