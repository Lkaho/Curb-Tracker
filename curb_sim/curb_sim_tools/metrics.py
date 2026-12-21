"""
Evaluation of a curb_sim run against the ground truth of its scenario.

The reference is the curb line of the scenario (the road-side edge of the left
curb) and the pose of the vehicle that Gazebo reports (/sim/ground_truth);
nothing here comes from the detector or the controller except the quantities
that are being judged.

Definitions (all in the world frame):
  distance          from the vehicle centre (base_link) to the curb line,
                    positive on the road side
  lateral error     distance - TARGET_DISTANCE (0.8 m, what mpc_controller
                    keeps): positive = too far from the curb
  heading error     vehicle yaw - direction of the curb line at the closest
                    point
  clearance         smallest distance of the vehicle outline to the raised
                    roadside: to the curb line, or to the ends of an opening
                    of the curb beside or inside it (negative: the outline is
                    over the curb)
  detection error   signed distance of the points of /tracking_path from the
                    curb line: positive = the detected curb lies behind the
                    true one (away from the road)

The numbers of the summary are taken over the evaluation window: from
SETTLE_DISTANCE after the start (the vehicle starts 0.15 m off its target
distance and with no detection yet) until the goal of the scenario is reached.
"""

import math

import numpy as np

from curb_sim_tools.bag import latest, odometry_origin
from curb_sim_tools.geometry import from_frame, unwrap_progress, wrap_angle
from curb_sim_tools.scenario import TARGET_DISTANCE

#: Outline of the vehicle in base_link [m]: x min, x max, y min, y max
#: (urdf/hunter2.urdf.xacro).
CHASSIS = (-0.444, 0.536, -0.373, 0.373)
#: Distance after the start that is not evaluated [m].
SETTLE_DISTANCE = 10.0
#: Detection period of config/curb_detection_sim.yaml [s].
DETECTION_PERIOD = 0.5
#: A lateral error beyond this counts as having lost the curb [m].
LOST_ERROR = 0.5

SERIES_COLUMNS = ('t', 's', 'x', 'y', 'yaw', 'distance', 'lateral_error', 'heading_error',
                  'clearance', 'speed', 'yaw_rate', 'cmd_speed', 'cmd_yaw_rate', 'curvature',
                  'in_window')
DETECTION_COLUMNS = ('t', 's', 'points', 'bias', 'rms', 'max_abs', 'lookahead')


def outline_points(n=5):
    """Points along the outline of the vehicle in base_link, (N, 2)."""
    x0, x1, y0, y1 = CHASSIS
    xs, ys = np.linspace(x0, x1, n), np.linspace(y0, y1, n)
    return np.array([(x, y) for x in xs for y in (y0, y1)] + [(x, y) for y in ys for x in (x0, x1)])


def curb_clearance(scenario, line, points):
    """
    Smallest distance of world points (N, 2) to the raised roadside on the left
    of the curb line of the scenario; negative if a point is over it.
    """
    best = math.inf
    for s, lateral, _ in line.project_many(points):
        wrapped = s % line.length if line.closed else s
        gap = next(((a, b) for a, b in scenario.gaps if a <= wrapped <= b), None)
        if gap is None:
            distance = -lateral
        else:
            to_end = min(wrapped - gap[0], gap[1] - wrapped)
            # Beside an opening the nearest curb is the corner at one of its
            # ends; inside the opening it is one of its side walls.
            distance = math.hypot(to_end, lateral) if lateral <= 0.0 else to_end
        best = min(best, distance)
    return best


def evaluate(run, scenario):
    """
    Evaluates a recording (bag.read_bag) of a scenario.

    Returns a dict with
      series     dict of arrays, one value per ground-truth sample
                 (SERIES_COLUMNS; t in seconds since the first sample)
      detection  dict of arrays, one value per /tracking_path message
                 (DETECTION_COLUMNS; bias, rms and max_abs of the detection
                 error of its points [m], lookahead = how far ahead of the
                 vehicle the path reaches along the curb [m])
      summary    dict of numbers, see the keys below
    """
    gt = run['gt']
    if len(gt) < 2:
        raise ValueError('the recording has no ground truth (/sim/ground_truth)')
    line = scenario.curb_line()
    route = scenario.route
    t0 = gt[0, 0]

    projection = line.project_many(gt[:, 1:3])
    progress = projection[:, 0]
    if route.closed:
        progress = unwrap_progress(progress, line.length)
        # A start just behind the seam of the loop projects to the end of the lap.
        if progress[0] - scenario.spawn_s > 0.5 * line.length:
            progress -= line.length
    distance = -projection[:, 1]
    heading = np.array([wrap_angle(yaw - line_yaw)
                        for yaw, line_yaw in zip(gt[:, 3], projection[:, 2])])
    outline = outline_points()
    clearance = np.array([curb_clearance(scenario, line, from_frame(outline, pose))
                          for pose in gt[:, 1:4]])
    curvature = np.array([route.pose(s)[3] for s in progress])

    cmd = run['cmd']
    cmd_rows = [latest(cmd, t) if len(cmd) else None for t in gt[:, 0]]
    cmd_speed = np.array([row[1] if row is not None else np.nan for row in cmd_rows])
    cmd_yaw_rate = np.array([row[2] if row is not None else np.nan for row in cmd_rows])

    reached = np.nonzero(progress >= scenario.goal_s)[0]
    end = reached[0] if len(reached) else len(gt) - 1
    window = (progress >= scenario.spawn_s + SETTLE_DISTANCE) & (np.arange(len(gt)) <= end)

    series = dict(zip(SERIES_COLUMNS, (
        gt[:, 0] - t0, progress, gt[:, 1], gt[:, 2], gt[:, 3], distance,
        distance - TARGET_DISTANCE, heading, clearance, gt[:, 4], gt[:, 5], cmd_speed,
        cmd_yaw_rate, curvature, window.astype(float))))

    detection = _detection(run, scenario, line, gt, progress, t0)

    summary = {'scenario': scenario.name, 'completed': bool(len(reached)),
               'goal_s': float(scenario.goal_s), 'final_s': float(progress[-1])}
    if window.any():
        tw = gt[window, 0]
        error, head = series['lateral_error'][window], heading[window]
        speed = gt[window, 4]
        in_det = (detection['t'] + t0 >= tw[0]) & (detection['t'] + t0 <= tw[-1])
        cycles = max(1, round((tw[-1] - tw[0]) / DETECTION_PERIOD))
        times = np.concatenate(([tw[0]], detection['t'][in_det] + t0, [tw[-1]]))
        points = detection['points'][in_det]
        weight = float(points.sum())
        summary.update({
            'window_start_s': float(progress[window][0]),
            'window_time': float(tw[-1] - tw[0]),
            'window_distance': float(progress[window][-1] - progress[window][0]),
            'speed_mean': float(speed.mean()),
            'speed_min': float(speed.min()),
            'speed_max': float(speed.max()),
            'yaw_rate_max_abs': float(np.abs(gt[window, 5]).max()),
            'lateral_error_mean': float(error.mean()),
            'lateral_error_rms': float(math.sqrt(np.mean(error ** 2))),
            'lateral_error_p95_abs': float(np.percentile(np.abs(error), 95)),
            'lateral_error_max_abs': float(np.abs(error).max()),
            'distance_mean': float(distance[window].mean()),
            'distance_min': float(distance[window].min()),
            'distance_max': float(distance[window].max()),
            'heading_error_rms_deg': float(math.degrees(math.sqrt(np.mean(head ** 2)))),
            'heading_error_max_abs_deg': float(math.degrees(np.abs(head).max())),
            'clearance_min': float(clearance[window].min()),
            'lost_curb': bool(np.abs(error).max() > LOST_ERROR or clearance[window].min() < 0.0),
            'paths': int(in_det.sum()),
            'path_availability': float(min(1.0, in_det.sum() / cycles)),
            'path_longest_gap': float(np.diff(times).max()),
            'detection_bias': (float((detection['bias'][in_det] * points).sum() / weight)
                               if weight else float('nan')),
            'detection_rms': (float(math.sqrt((detection['rms'][in_det] ** 2 * points).sum()
                                              / weight)) if weight else float('nan')),
            'detection_max_abs': (float(detection['max_abs'][in_det].max())
                                  if in_det.any() else float('nan')),
            'lookahead_mean': (float(np.nanmean(detection['lookahead'][in_det]))
                               if in_det.any() else float('nan')),
        })
        if len(reached):
            summary['finish_time'] = float(gt[end, 0] - t0)
    return {'series': series, 'detection': detection, 'summary': summary}


def _detection(run, scenario, line, gt, progress, t0):
    """Detection error of every /tracking_path message, see evaluate()."""
    rows = []
    origin = odometry_origin(gt, run['odom']) if run['path'] else None
    for t, _, frame, points in run['path']:
        if len(points) == 0 or t < gt[0, 0] or t > gt[-1, 0]:
            continue
        if frame != 'odom':
            raise ValueError(f'/tracking_path is in frame {frame!r}; expected the odometry '
                             "frame 'odom' of curb_sim")
        world = from_frame(points, origin)
        projected = line.project_many(world)
        s, lateral = projected[:, 0], projected[:, 1]
        # Points beyond the ends of an open route have no true curb beside them.
        keep = np.ones(len(s), dtype=bool) if line.closed else (
            (s > 1e-6) & (s < line.length - 1e-6))
        keep &= np.array([not scenario.in_gap(v) for v in s])
        i = int(np.clip(np.searchsorted(gt[:, 0], t), 0, len(gt) - 1))
        ahead = s - (progress[i] % line.length if line.closed else progress[i])
        if line.closed:
            ahead = (ahead + 0.5 * line.length) % line.length - 0.5 * line.length
        if keep.any():
            e = lateral[keep]
            rows.append((t - t0, progress[i], int(keep.sum()), float(e.mean()),
                         float(math.sqrt(np.mean(e ** 2))), float(np.abs(e).max()),
                         float(ahead[keep].max())))
        else:
            rows.append((t - t0, progress[i], 0, np.nan, np.nan, np.nan, np.nan))
    table = np.array(rows, dtype=float).reshape(-1, len(DETECTION_COLUMNS))
    detection = dict(zip(DETECTION_COLUMNS, table.T))
    # Messages without a point beside the true curb carry no error.
    for key in ('bias', 'rms', 'max_abs'):
        detection[key] = np.where(detection['points'] > 0, detection[key], 0.0)
    return detection


def write_csv(path, columns, table):
    """Writes a dict of equally long arrays as a CSV file with a header line."""
    with open(path, 'w', encoding='ascii') as out:
        out.write(','.join(columns) + '\n')
        for row in zip(*(table[c] for c in columns)):
            out.write(','.join(f'{v:.5f}' for v in row) + '\n')


def read_csv(path):
    """Reads a CSV file of write_csv as a dict of arrays."""
    with open(path, encoding='ascii') as stream:
        columns = stream.readline().strip().split(',')
        data = np.loadtxt(stream, delimiter=',', ndmin=2)
    return {c: data[:, i] for i, c in enumerate(columns)}
