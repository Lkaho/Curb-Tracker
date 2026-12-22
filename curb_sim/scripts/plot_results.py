#!/usr/bin/env python3
"""
Draw the evaluation of curb_sim runs (the output of scripts/evaluate_run.py).

  ros2 run curb_sim plot_results.py results --out figures

results holds one directory per scenario with series.csv, detection.csv and
summary.yaml. Written to the output directory:
  <scenario>.png   the route with the driven path, and lateral error (distance
                   to the curb minus the 0.8 m the controller keeps), heading
                   error, speed and detection error along the curb
  summary.png      the scenarios side by side
  summary.md       the numbers as a Markdown table

Runs of one scenario against each other, for example the same scenario with
two parameter files of the detector:

  ros2 run curb_sim plot_results.py \
      --compare "largest cluster=results/off" "history matching=results/on" \
      --out comparison.png

draws, for every run, where the cluster that the detector kept in each frame
lies relative to the true curb, and the lateral error of the vehicle. The
first run gets the colour of the other figures; up to three runs.

Needs matplotlib and PyYAML.
"""

import argparse
import math
import os
import sys
import textwrap

import matplotlib
matplotlib.use('Agg')
from matplotlib.lines import Line2D  # noqa: E402
from matplotlib.patches import PathPatch, Polygon  # noqa: E402
from matplotlib.path import Path  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import yaml  # noqa: E402

from curb_sim_tools.metrics import DETOUR_MARGIN, on_detour, outcome, read_csv  # noqa: E402
from curb_sim_tools.scenario import find_scenario, TARGET_DISTANCE  # noqa: E402

# Colors: the first slot of a colorblind-checked categorical palette for the
# data, neutral inks for everything else.
BLUE = '#257de0'
#: The runs of a comparison, in this order.
SERIES = (BLUE, '#f47230', '#00b894')
INK, INK2, GRID, AXIS, SURFACE = '#191919', '#666666', '#e7e7e7', '#c2c2c2', '#ffffff'
MUTED = '#b9b9b9'          # data outside the evaluation window
ROAD, ROADSIDE, ARC = '#e9e9e9', '#f4f4f4', '#f3f3f3'
#: Metres of an open road behind the goal that the route map still shows.
RUN_OUT = 12.0
#: Longest line under the title of a scenario figure [characters].
SUBTITLE_WIDTH = 52


def setup_style():
    plt.rcParams.update({
        'font.family': ['DejaVu Sans'], 'font.size': 10,
        'axes.edgecolor': AXIS, 'axes.labelcolor': INK2, 'axes.titlecolor': INK,
        'xtick.color': INK2, 'ytick.color': INK2, 'text.color': INK,
        'axes.grid': True, 'grid.color': GRID, 'grid.linewidth': 0.8, 'axes.axisbelow': True,
        'axes.spines.top': False, 'axes.spines.right': False,
        'figure.facecolor': SURFACE, 'axes.facecolor': SURFACE, 'savefig.facecolor': SURFACE,
        'lines.linewidth': 2.0, 'lines.solid_capstyle': 'round', 'lines.solid_joinstyle': 'round',
        'legend.frameon': False,
    })


def load_results(directory, names=None):
    """{scenario name: (scenario, series, detection, summary)} of a results directory."""
    results = {}
    for name in sorted(names or os.listdir(directory)):
        path = os.path.join(directory, name)
        if not os.path.isfile(os.path.join(path, 'summary.yaml')):
            continue
        with open(os.path.join(path, 'summary.yaml'), encoding='utf-8') as stream:
            summary = yaml.safe_load(stream)
        results[name] = (find_scenario(summary['scenario']),
                         read_csv(os.path.join(path, 'series.csv')),
                         read_csv(os.path.join(path, 'detection.csv')), summary)
    return results


# --------------------------------------------------------------------------
# One scenario

def arc_spans(scenario, s_min, s_max):
    """(from, to, label) of the arcs of the route between two arc lengths."""
    route = scenario.route
    spans = []
    laps = range(0, int(s_max // route.length) + 1) if route.closed else (0,)
    for lap in laps:
        for a, b in zip(route.breakpoints, route.breakpoints[1:]):
            kappa = route.pose(0.5 * (a + b))[3]
            a, b = a + lap * route.length, b + lap * route.length
            if kappa != 0.0 and b > s_min and a < s_max:
                side = 'left' if kappa > 0 else 'right'
                spans.append((max(a, s_min), min(b, s_max), f'{side} R{1 / abs(kappa):g}'))
    return spans


def gap_spans(scenario, s_min, s_max):
    return [(a, b, 'gap') for a, b in scenario.gaps if b > s_min and a < s_max]


def detour_spans(scenario, s_min, s_max):
    return [(start - DETOUR_MARGIN, end + DETOUR_MARGIN, 'round the parked car, not evaluated')
            for start, end, _, _ in scenario.parked_cars()
            if end + DETOUR_MARGIN > s_min and start - DETOUR_MARGIN < s_max]


def draw_map(ax, scenario, series):
    """Top view: road, curb line, driven path, start and goal."""
    route, p = scenario.route, scenario.profile
    # An open road goes on behind the goal; only a short piece of that is drawn.
    s_end = route.length if route.closed else min(route.length, scenario.goal_s + RUN_OUT)
    knots = route.knots(0.0, s_end, arc_step=0.5, line_step=2.0)
    band = p['curb_width'] + p['sidewalk_width'] + p['verge_width']

    def edge(offset):
        return np.array([route.point(s, offset) for s in knots])

    for inner, outer, colour in ((0.0, band, ROADSIDE), (-p['road_width'], 0.0, ROAD),
                                 (-p['road_width'] - band, -p['road_width'], ROADSIDE)):
        ax.add_patch(Polygon(np.vstack((edge(inner), edge(outer)[::-1])), closed=True,
                             facecolor=colour, edgecolor='none', zorder=1))
    for a, b in scenario.gaps:
        ss = np.linspace(a, b, 4)
        ax.add_patch(Polygon([route.point(s, 0.0) for s in ss]
                             + [route.point(s, band) for s in ss[::-1]],
                             closed=True, facecolor=ROAD, edgecolor='none', zorder=2))
    # The curb line, interrupted at the gaps.
    pieces = [0.0] + [v for gap in scenario.gaps for v in gap] + [route.length]
    for a, b in zip(pieces[::2], pieces[1::2]):
        if a >= s_end:
            break
        line = np.array([route.point(s, 0.0)
                         for s in route.knots(a, min(b, s_end), arc_step=0.5)])
        ax.plot(line[:, 0], line[:, 1], color=INK, linewidth=1.6, zorder=3)
    for start, end, near, far in scenario.parked_cars():
        ax.add_patch(Polygon([route.point(s, d) for s, d in
                              ((start, near), (end, near), (end, far), (start, far))],
                             closed=True, facecolor=INK2, edgecolor='none', zorder=3.5))
    window = (series['in_window'] > 0.5) & ~on_detour(scenario, series['s'])
    shown = series['s'] <= s_end if not route.closed else np.ones(len(window), bool)
    ax.plot(series['x'][shown], series['y'][shown], color=MUTED, linewidth=2.0, zorder=4)
    xw, yw = np.where(window, series['x'], np.nan), np.where(window, series['y'], np.nan)
    ax.plot(xw, yw, color=BLUE, linewidth=2.0, zorder=5)
    ax.plot(series['x'][0], series['y'][0], 'o', color=BLUE, markersize=8,
            markeredgecolor=SURFACE, markeredgewidth=2, zorder=6)
    gx, gy = route.point(scenario.goal_s, -TARGET_DISTANCE)
    ax.plot(gx, gy, 's', color=INK, markersize=8, markeredgecolor=SURFACE,
            markeredgewidth=2, zorder=6)
    ax.set_aspect('equal')
    ax.autoscale_view()
    ax.margins(0.04)
    ax.grid(False)
    for spine in ax.spines.values():
        spine.set_visible(False)
    ax.set_xticks([])
    ax.set_yticks([])
    # A 10 m scale bar instead of axes.
    x0, x1 = ax.get_xlim()
    y0, y1 = ax.get_ylim()
    bx, by = x0 + 0.04 * (x1 - x0), y0 + 0.03 * (y1 - y0)
    ax.plot([bx, bx + 10.0], [by, by], color=INK2, linewidth=1.5, solid_capstyle='butt', zorder=7)
    ax.text(bx + 5.0, by + 0.012 * (y1 - y0), '10 m', color=INK2, ha='center', va='bottom',
            fontsize=9, zorder=7)
    ax.legend(handles=[
        Line2D([], [], color=INK, linewidth=1.6, label='curb line (ground truth)'),
        Line2D([], [], color=BLUE, linewidth=2.0, label='driven path, evaluated'),
        Line2D([], [], color=MUTED, linewidth=2.0, label='driven path, not evaluated'),
        Line2D([], [], color=BLUE, marker='o', linestyle='none', markersize=7, label='start'),
        Line2D([], [], color=INK, marker='s', linestyle='none', markersize=7, label='goal'),
    ], loc='upper center', bbox_to_anchor=(0.5, -0.01), ncol=2, fontsize=8.5,
        handlelength=1.6, columnspacing=1.2)


def draw_series(ax, s, values, window, label, reference=None, reference_label=None,
                colour=BLUE):
    """One quantity along the curb: muted outside the evaluation window."""
    ax.plot(s, values, color=MUTED, linewidth=1.5)
    ax.plot(s, np.where(window, values, np.nan), color=colour)
    if reference is not None:
        ax.axhline(reference, color=INK2, linewidth=1.5, linestyle=(0, (4, 2.7)), zorder=1.5)
        if reference_label:
            ax.annotate(reference_label, xy=(1.0, reference), xycoords=('axes fraction', 'data'),
                        xytext=(-2, 3), textcoords='offset points', ha='right', va='bottom',
                        color=INK2, fontsize=8.5)
    ax.set_ylabel(label)


def padded(ax, low, high, least):
    """Symmetric-looking limits with a minimum span."""
    span = max(high - low, least)
    centre = 0.5 * (high + low)
    ax.set_ylim(centre - 0.6 * span, centre + 0.6 * span)


def plot_scenario(scenario, series, detection, summary, path):
    fig = plt.figure(figsize=(13.0, 7.4), dpi=150, layout='constrained')
    grid = fig.add_gridspec(4, 2, width_ratios=(1.0, 1.55))
    ax_map = fig.add_subplot(grid[:, 0])
    axes = [fig.add_subplot(grid[0, 1])]
    axes += [fig.add_subplot(grid[i, 1], sharex=axes[0]) for i in (1, 2, 3)]

    s, inside = series['s'], series['in_window'] > 0.5
    window = inside & ~on_detour(scenario, s)
    draw_map(ax_map, scenario, series)
    # Under the title: how the run went. A long outcome is wrapped, because a
    # line wider than the column would make the layout shrink the map.
    evaluated = (f"{summary.get('window_distance', 0):.0f} m evaluated at "
                 f"{summary.get('speed_mean', 0):.2f} m/s")
    lines = [f'{outcome(summary)} · {evaluated}']
    if len(lines[0]) > SUBTITLE_WIDTH:
        lines = textwrap.wrap(outcome(summary), SUBTITLE_WIDTH) + [evaluated]
    ax_map.set_title(f'{scenario.title}', loc='left', fontsize=15, fontweight='bold',
                     pad=8 + 14 * len(lines))
    ax_map.text(0.0, 1.0, '\n'.join(lines), transform=ax_map.transAxes, ha='left',
                va='bottom', color=INK2, fontsize=10, linespacing=1.3)

    draw_series(axes[0], s, 100.0 * series['lateral_error'], window, 'lateral error [cm]', 0.0)
    draw_series(axes[1], s, np.degrees(series['heading_error']), window, 'heading error [deg]',
                0.0)
    draw_series(axes[2], s, series['speed'], window, 'speed [m/s]')
    axes[2].set_ylim(0.0, 1.25)
    seen = detection['points'] > 0
    in_window = (detection['s'] >= summary.get('window_start_s', -math.inf)) & (
        detection['s'] <= scenario.goal_s) & ~on_detour(scenario, detection['s'])
    axes[3].plot(detection['s'][seen & ~in_window], 100.0 * detection['bias'][seen & ~in_window],
                 'o', color=MUTED, markersize=4.5, markeredgecolor=SURFACE, markeredgewidth=0.8)
    axes[3].plot(detection['s'][seen & in_window], 100.0 * detection['bias'][seen & in_window],
                 'o', color=BLUE, markersize=4.5, markeredgecolor=SURFACE, markeredgewidth=0.8)
    axes[3].axhline(0.0, color=INK2, linewidth=1.5, linestyle=(0, (4, 2.7)), zorder=1.5)
    axes[3].set_ylabel('detected curb\noffset [cm]')
    axes[3].set_xlabel('distance along the curb [m]')

    # The way round a parked car is shown in full.
    low = np.nanmin(100.0 * series['lateral_error'][inside]) if inside.any() else -1.0
    high = np.nanmax(100.0 * series['lateral_error'][inside]) if inside.any() else 1.0
    padded(axes[0], min(low, 0.0), max(high, 0.0), 8.0)
    head = np.degrees(series['heading_error'][inside]) if inside.any() else np.zeros(1)
    padded(axes[1], min(head.min(), 0.0), max(head.max(), 0.0), 3.0)
    bias = 100.0 * detection['bias'][seen & in_window]
    if len(bias):
        padded(axes[3], min(bias.min(), 0.0), max(bias.max(), 0.0), 8.0)

    s_min, s_max = float(s.min()), float(s.max())
    spans = [span for find in (arc_spans, gap_spans, detour_spans)
             for span in find(scenario, s_min, s_max)]
    for ax in axes:
        for a, b, _ in spans:
            ax.axvspan(a, b, color=ARC, zorder=0, linewidth=0)
        ax.set_xlim(s_min, s_max)
    for ax in axes[:-1]:
        plt.setp(ax.get_xticklabels(), visible=False)
    for a, b, label in spans:
        if b - a >= 0.035 * (s_max - s_min) or label != 'gap':
            axes[0].annotate(label, xy=(0.5 * (a + b), 1.0), xycoords=('data', 'axes fraction'),
                             xytext=(0, 3), textcoords='offset points', ha='center',
                             va='bottom', color=INK2, fontsize=8.5)
    # The evaluation window, named once (in the speed chart, which has room).
    start = summary.get('window_start_s')
    if start is not None:
        marks = [(start, 'evaluation starts', 'left', 4)]
        if summary['completed']:
            marks.append((scenario.goal_s, 'goal', 'right', -4))
        for x, label, align, shift in marks:
            for ax in axes:
                ax.axvline(x, color=AXIS, linewidth=1.0, zorder=1)
            axes[2].annotate(label, xy=(x, 0.0), xycoords=('data', 'axes fraction'),
                             xytext=(shift, 5), textcoords='offset points', ha=align,
                             va='bottom', color=INK2, fontsize=8.5)
    fig.align_ylabels(axes)

    if 'lateral_error_rms' in summary:
        # As the figure title, so that the layout leaves room for it.
        fig.suptitle(
            f"lateral error: RMS {100 * summary['lateral_error_rms']:.1f} cm, "
            f"max {100 * summary['lateral_error_max_abs']:.1f} cm    "
            f"heading error: RMS {summary['heading_error_rms_deg']:.2f}°    "
            f"detection error: RMS {100 * summary['detection_rms']:.1f} cm    "
            f"path available in {100 * summary['path_availability']:.0f}% of the cycles",
            x=0.995, ha='right', color=INK2, fontsize=9)
    fig.savefig(path)
    plt.close(fig)


# --------------------------------------------------------------------------
# All scenarios

SUMMARY_PANELS = (
    ('lateral_error_rms', 100.0, 'Lateral error, RMS [cm]', '{:.1f}'),
    ('lateral_error_max_abs', 100.0, 'Lateral error, maximum [cm]', '{:.1f}'),
    ('heading_error_rms_deg', 1.0, 'Heading error, RMS [deg]', '{:.2f}'),
    ('detection_rms', 100.0, 'Detection error, RMS [cm]', '{:.1f}'),
)


def rounded_bar(ax, y, value, thickness_px, radius_px=4.0, colour=BLUE):
    """
    Horizontal bar from 0 to value, square at the baseline and rounded at its
    end. The layout of the figure must be final (drawn once) before the call.
    """
    to_px = ax.transData.transform
    (x0, yc), (x1, _) = to_px((0.0, y)), to_px((value, y))
    h, r = 0.5 * thickness_px, min(radius_px, 0.5 * thickness_px, max(x1 - x0, 0.0))
    k = 0.5523 * r  # control point distance of a quarter circle
    vertices = [(x0, yc - h), (x1 - r, yc - h), (x1 - r + k, yc - h), (x1, yc - h + r - k),
                (x1, yc - h + r), (x1, yc + h - r), (x1, yc + h - r + k), (x1 - r + k, yc + h),
                (x1 - r, yc + h), (x0, yc + h), (x0, yc - h)]
    codes = [Path.MOVETO, Path.LINETO, Path.CURVE4, Path.CURVE4, Path.CURVE4, Path.LINETO,
             Path.CURVE4, Path.CURVE4, Path.CURVE4, Path.LINETO, Path.CLOSEPOLY]
    path = Path(ax.transData.inverted().transform(vertices), codes)
    ax.add_patch(PathPatch(path, facecolor=colour, edgecolor='none', zorder=3))


def plot_summary(results, path):
    names = list(results)
    titles = [results[n][0].title for n in names]
    rows = len(names)
    fig, axes = plt.subplots(1, len(SUMMARY_PANELS), figsize=(13.0, 1.3 + 0.42 * rows), dpi=150,
                             sharey=True, layout='constrained')
    positions = np.arange(rows)[::-1]
    values = {}
    for ax, (key, scale, title, _) in zip(axes, SUMMARY_PANELS):
        values[key] = [scale * results[n][3].get(key, float('nan')) for n in names]
        ax.set_xlim(0.0, 1.28 * np.nanmax(values[key]))
        ax.set_ylim(-0.6, rows - 0.4)
        ax.set_yticks(positions, titles)
        ax.tick_params(axis='y', length=0, labelcolor=INK)
        ax.set_title(title, loc='left', fontsize=10.5, color=INK)
        ax.grid(axis='y', visible=False)
        ax.spines['left'].set_color(AXIS)
        ax.xaxis.set_major_locator(matplotlib.ticker.MaxNLocator(4))
    fig.canvas.draw()  # final layout, for the bar geometry in pixels
    for ax, (key, _, _, fmt) in zip(axes, SUMMARY_PANELS):
        for y, value in zip(positions, values[key]):
            if not math.isfinite(value):
                continue
            rounded_bar(ax, y, value, thickness_px=0.36 * fig.dpi * 0.42 * 0.62)
            ax.annotate(fmt.format(value), xy=(value, y), xytext=(5, 0),
                        textcoords='offset points', va='center', ha='left', color=INK,
                        fontsize=9.5)
    fig.savefig(path)
    plt.close(fig)


def summary_table(results):
    """The numbers of the summaries as a Markdown table."""
    head = ('| Scenario | Evaluated | Speed | Lateral error RMS / max | Heading error RMS / max '
            '| Detection error RMS / max | Path available | Min. clearance | Outcome |')
    lines = [head, '|' + '---|' * head.count('|', 1)]
    for scenario, _, _, m in results.values():
        if 'lateral_error_rms' not in m:
            lines.append(f"| {scenario.title} | – | – | – | – | – | – | – | {outcome(m)} |")
            continue
        lines.append(
            f"| {scenario.title} | {m['window_distance']:.0f} m | {m['speed_mean']:.2f} m/s "
            f"| {100 * m['lateral_error_rms']:.1f} / {100 * m['lateral_error_max_abs']:.1f} cm "
            f"| {m['heading_error_rms_deg']:.2f} / {m['heading_error_max_abs_deg']:.2f}° "
            f"| {100 * m['detection_rms']:.1f} / {100 * m['detection_max_abs']:.1f} cm "
            f"| {100 * m['path_availability']:.0f}% | {m['clearance_min']:.2f} m "
            f"| {outcome(m)} |")
    return '\n'.join(lines) + '\n'


# --------------------------------------------------------------------------
# Runs of one scenario against each other

def load_run(path):
    """(scenario, series, selection, summary) of one evaluated run."""
    with open(os.path.join(path, 'summary.yaml'), encoding='utf-8') as stream:
        summary = yaml.safe_load(stream)
    return (find_scenario(summary['scenario']), read_csv(os.path.join(path, 'series.csv')),
            read_csv(os.path.join(path, 'selection.csv')), summary)


def plot_comparison(runs, path):
    """
    runs: [(label, scenario, series, selection, summary)] of one scenario.
    Top: mean offset of the selected cluster from the true curb, one dot per
    frame of the detector. Bottom: lateral error of the vehicle.
    """
    scenario = runs[0][1]
    if any(run[1].name != scenario.name for run in runs):
        raise ValueError('the runs of a comparison must be of the same scenario')
    if len(runs) > len(SERIES):
        raise ValueError(f'a comparison takes at most {len(SERIES)} runs')
    fig, (ax_sel, ax_err) = plt.subplots(2, 1, figsize=(13.0, 6.4), dpi=150, sharex=True,
                                         layout='constrained')
    s_min = min(float(run[2]['s'].min()) for run in runs)
    s_max = max(float(run[2]['s'].max()) for run in runs)
    # Later runs are drawn first, so that the first one lies on top.
    for colour, (label, _, series, selection, _) in reversed(list(zip(SERIES, runs))):
        seen = selection['points'] > 0
        ax_sel.plot(selection['s'][seen], 100.0 * selection['offset_mean'][seen], 'o',
                    color=colour, markersize=5.0, markeredgecolor=SURFACE, markeredgewidth=0.8)
        ax_err.plot(series['s'], 100.0 * series['lateral_error'], color=colour)

    references = [(0.0, 'curb line')]
    if scenario.profile['pavement_drop'] > 0.0:
        references.append((100.0 * scenario.profile['curb_width'], 'far edge of the kerb'))
    for value, label in references:
        ax_sel.axhline(value, color=INK2, linewidth=1.5, linestyle=(0, (4, 2.7)), zorder=1.5)
        ax_sel.annotate(label, xy=(1.0, value), xycoords=('axes fraction', 'data'),
                        xytext=(-2, 3), textcoords='offset points', ha='right', va='bottom',
                        color=INK2, fontsize=8.5)
    ax_err.axhline(0.0, color=INK2, linewidth=1.5, linestyle=(0, (4, 2.7)), zorder=1.5)
    ax_sel.set_ylabel('selected cluster:\noffset from the curb line [cm]')
    ax_err.set_ylabel('lateral error\nof the vehicle [cm]')
    ax_err.set_xlabel('distance along the curb [m]')

    spans = arc_spans(scenario, s_min, s_max) + gap_spans(scenario, s_min, s_max)
    for ax in (ax_sel, ax_err):
        for a, b, _ in spans:
            ax.axvspan(a, b, color=ARC, zorder=0, linewidth=0)
        ax.set_xlim(s_min, s_max)
    for a, b, label in spans:
        if b - a >= 0.035 * (s_max - s_min) or label != 'gap':
            ax_sel.annotate(label, xy=(0.5 * (a + b), 1.0), xycoords=('data', 'axes fraction'),
                            xytext=(0, 3), textcoords='offset points', ha='center',
                            va='bottom', color=INK2, fontsize=8.5)
    start = runs[0][4].get('window_start_s')
    if start is not None:
        for x, label, align, shift in ((start, 'evaluation starts', 'left', 4),
                                       (scenario.goal_s, 'goal', 'right', -4)):
            for ax in (ax_sel, ax_err):
                ax.axvline(x, color=AXIS, linewidth=1.0, zorder=1)
            ax_err.annotate(label, xy=(x, 0.0), xycoords=('data', 'axes fraction'),
                            xytext=(shift, 5), textcoords='offset points', ha=align,
                            va='bottom', color=INK2, fontsize=8.5)
    fig.align_ylabels((ax_sel, ax_err))

    def numbers(summary):
        if 'lateral_error_rms' not in summary:
            return outcome(summary)
        return (f"lateral error RMS {100 * summary['lateral_error_rms']:.1f} cm, "
                f"max {100 * summary['lateral_error_max_abs']:.1f} cm · cluster beside the "
                f"curb in {summary['selection_off_curb']} of {summary['selection_frames']} "
                f"frames · {outcome(summary)}")

    handles = [Line2D([], [], color=colour, marker='o', markersize=6, linewidth=2.0,
                      label=f'{label}:  {numbers(summary)}')
               for colour, (label, _, _, _, summary) in zip(SERIES, runs)]
    # Above the arc labels of the upper chart, with the title above it.
    legend = ax_sel.legend(handles=handles, loc='lower left', bbox_to_anchor=(0.0, 1.09),
                           ncol=1, fontsize=9.5, handlelength=1.8, borderaxespad=0.0,
                           borderpad=0.0)
    ax_sel.annotate(scenario.title, xy=(0.0, 1.0), xycoords=legend, xytext=(0, 8),
                    textcoords='offset points', ha='left', va='bottom', color=INK,
                    fontsize=15, fontweight='bold')
    fig.savefig(path)
    plt.close(fig)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('results', nargs='?',
                        help='directory with one evaluated run per scenario')
    parser.add_argument('--out', default='figures',
                        help='output directory (default: figures); with --compare the '
                             'picture to write')
    parser.add_argument('--scenarios', nargs='*',
                        help='directories to draw, in this order (default: all, sorted)')
    parser.add_argument('--compare', nargs='+', metavar='LABEL=DIRECTORY',
                        help='draw these evaluated runs of one scenario against each other '
                             'instead')
    args = parser.parse_args(argv)

    setup_style()
    if args.compare:
        runs = []
        for item in args.compare:
            label, separator, directory = item.partition('=')
            if not separator or not os.path.isfile(os.path.join(directory, 'selection.csv')):
                sys.exit(f'--compare takes LABEL=DIRECTORY of an evaluated run, got {item!r}')
            runs.append((label, *load_run(directory)))
        path = args.out if args.out.endswith('.png') else os.path.join(args.out,
                                                                        'comparison.png')
        os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
        plot_comparison(runs, path)
        print(f'comparison of {len(runs)} runs in {path}')
        return
    if not args.results:
        parser.error('a results directory is needed (or --compare)')
    results = load_results(args.results, args.scenarios)
    if args.scenarios:
        results = {name: results[name] for name in args.scenarios if name in results}
    if not results:
        sys.exit(f'no evaluated run in {args.results}')
    os.makedirs(args.out, exist_ok=True)
    for name, (scenario, series, detection, summary) in results.items():
        plot_scenario(scenario, series, detection, summary,
                      os.path.join(args.out, f'{name}.png'))
    plot_summary(results, os.path.join(args.out, 'summary.png'))
    with open(os.path.join(args.out, 'summary.md'), 'w', encoding='utf-8') as out:
        out.write(summary_table(results))
    print(f'{len(results)} scenario figures, summary.png and summary.md in {args.out}')


if __name__ == '__main__':
    main()
