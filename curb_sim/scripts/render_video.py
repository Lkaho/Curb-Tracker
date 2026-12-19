#!/usr/bin/env python3
"""
Render a top-down video of a curb_sim closed-loop run from a rosbag2 bag.

Record a bag with the launch file, then render it:
  ros2 launch curb_sim curb_following.launch.py record:=true bag:=run1
  ros2 run curb_sim render_video.py run1 run1.mp4

Main panel (odometry frame, following the vehicle): the elevation map, the
true curb boxes of the world file, the crop window of the detector, the curb
feature points before and after DBSCAN, /tracking_path, the MPC predicted
horizon (/predict_path) and the vehicle footprint and trail. Right column:
distance from the vehicle centre to the nearest curb box, speed and yaw rate
(ground truth and MPC command) over simulation time.

Topics read: /sim/ground_truth, /odom, /cmd_vel, /tracking_path,
/elevation_mapping/elevation_map_raw, /curb_before_filter,
/curb_after_DBSCAN, /predict_path (the record option of
curb_following.launch.py records them). /sim/ground_truth and /odom are
required. Record with "ros2 bag record --use-sim-time" (as the launch file
does): message times are then simulation times, which the video uses.

The video plays in real time of the simulation (one frame every 1/fps
seconds). Frame geometry assumes the frames of curb_sim: map_center is 2 m
ahead of base_link, the crop window and the chassis are those of
config/curb_detection_sim.yaml and urdf/hunter2.urdf.xacro.

Needs matplotlib and ffmpeg. Chinese labels need a CJK font (for example the
Ubuntu package fonts-wqy-microhei); without one the labels are in English.
"""

import argparse
import bisect
import math
import multiprocessing as mp
import os
import shutil
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET

import matplotlib
matplotlib.use('Agg')
from matplotlib import font_manager  # noqa: E402
from matplotlib.colors import LinearSegmentedColormap  # noqa: E402
from matplotlib.lines import Line2D  # noqa: E402
from matplotlib.patches import Patch, Polygon  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

# Colors: the first three categorical slots of a colorblind-checked palette
# (blue, orange, aqua) for the three colored layers, neutral inks for the rest.
BLUE, ORANGE, AQUA = '#257de0', '#f47230', '#00b894'
INK, INK2, GRID, AXIS, SURFACE = '#191919', '#666666', '#e7e7e7', '#c2c2c2', '#ffffff'
GOOD, WARNING = '#0aac23', '#fbb315'
ELEV_CMAP = LinearSegmentedColormap.from_list('elevation', ['#e4e4e4', '#3d3d3d'])
ELEV_CMAP.set_bad(SURFACE)
ELEV_RANGE = (-0.02, 0.17)  # odometry-frame heights [m]: road top 0.02, curb top 0.15

FEATURES, CLUSTERED = '/curb_before_filter', '/curb_after_DBSCAN'
MAP_CENTER_OFFSET = 2.0                    # base_link -> map_center [m]
CROP = (-2.0, 3.0, -1.5, 1.5)              # crop window in map_center: x0, x1, y0, y1 [m]
CHASSIS = (-0.444, 0.536, -0.373, 0.373)   # outline of the vehicle in base_link [m]
STALE = 0.75                               # detection period 0.5 s + margin [s]

CJK_FONTS = ('WenQuanYi Micro Hei', 'WenQuanYi Zen Hei', 'Noto Sans CJK SC', 'Noto Sans CJK JP',
             'Source Han Sans SC', 'Droid Sans Fallback')

TEXT = {
    'zh': {
        'title': 'curb_sim 闭环：curb_detection_ros + mpc_controller',
        'subtitle': '仿真时间 {t:5.1f} s    俯视图跟随车辆；检测 2 Hz，MPC 20 Hz，高程图 10 Hz',
        'xlabel': 'x [m]（odom 系，车辆前进方向）', 'ylabel': 'y [m]（车辆左侧为正）',
        'elevation': '高程图（深 = 高，白 = 无数据）', 'truth': '路沿真值（世界文件）',
        'crop': '检测裁剪窗口', 'features': '候选特征点（DBSCAN 前）',
        'clustered': 'DBSCAN 后的路沿点', 'path': '/tracking_path（跟踪后的路沿线）',
        'predict': 'MPC 预测轨迹（时域）', 'vehicle': '车辆（真值）及轨迹',
        'ok': '检测正常：/tracking_path 已更新', 'wait': '等待第一条 /tracking_path',
        'stale': '/tracking_path 已 {age:.1f} s 未更新',
        'distance': '到最近路沿的横向距离 [m]', 'speed': '速度 [m/s]',
        'yaw_rate': '横摆角速度 [rad/s]', 'centre': '车辆中心（真值）', 'actual': '实际（真值）',
        'command': 'MPC 指令', 'time': '仿真时间 [s]',
    },
    'en': {
        'title': 'curb_sim closed loop: curb_detection_ros + mpc_controller',
        'subtitle': 'sim time {t:5.1f} s    top view following the vehicle; '
                    'detection 2 Hz, MPC 20 Hz, elevation map 10 Hz',
        'xlabel': 'x [m] (odom, driving direction)', 'ylabel': 'y [m] (left of the vehicle +)',
        'elevation': 'elevation map (dark = high, white = no data)',
        'truth': 'true curb (world file)', 'crop': 'detection crop window',
        'features': 'feature points (before DBSCAN)', 'clustered': 'curb points after DBSCAN',
        'path': '/tracking_path (tracked curb line)', 'predict': 'MPC predicted horizon',
        'vehicle': 'vehicle (ground truth) and trail',
        'ok': 'detection OK: /tracking_path updated', 'wait': 'waiting for /tracking_path',
        'stale': '/tracking_path not updated for {age:.1f} s',
        'distance': 'distance to the nearest curb [m]', 'speed': 'speed [m/s]',
        'yaw_rate': 'yaw rate [rad/s]', 'centre': 'vehicle centre (ground truth)',
        'actual': 'ground truth', 'command': 'MPC command', 'time': 'sim time [s]',
    },
}


def setup_style(lang):
    """Matplotlib style; returns the label language ('zh' needs a CJK font)."""
    available = {f.name for f in font_manager.fontManager.ttflist}
    cjk = [name for name in CJK_FONTS if name in available]
    if lang == 'auto':
        lang = 'zh' if cjk else 'en'
        if not cjk:
            print('No CJK font found (e.g. sudo apt install fonts-wqy-microhei): '
                  'using English labels', file=sys.stderr)
    plt.rcParams.update({
        'font.family': cjk + ['DejaVu Sans'],
        'font.size': 10.5,
        'axes.edgecolor': AXIS, 'axes.labelcolor': INK2, 'xtick.color': INK2,
        'ytick.color': INK2, 'axes.grid': True, 'grid.color': GRID, 'grid.linewidth': 0.8,
        'axes.spines.top': False, 'axes.spines.right': False,
        'figure.facecolor': SURFACE, 'axes.facecolor': SURFACE,
    })
    return lang


# --------------------------------------------------------------------------
# Bag reading

def stamp_of(header):
    return header.stamp.sec + header.stamp.nanosec * 1e-9


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def decode_grid_map(msg, layer='elevation'):
    """
    Layer of a grid_map_msgs/GridMap as a (rows, cols) array with the default
    start index, and the map geometry (centre x, centre y, length x, length y).

    Cell (r, c) is centred at
    (x + lx/2 - (r + 0.5) res, y + ly/2 - (c + 0.5) res), as in grid_map.
    The data of a layer is the column-major matrix (dimension 0 "column_index"
    of size cols, dimension 1 "row_index" of size rows).
    """
    array = msg.data[msg.layers.index(layer)]
    cols, rows = array.layout.dim[0].size, array.layout.dim[1].size
    values = np.asarray(array.data, dtype=np.float32).reshape(cols, rows).T
    values = np.roll(values, (-msg.outer_start_index, -msg.inner_start_index), axis=(0, 1))
    info = msg.info
    return values, (info.pose.position.x, info.pose.position.y, info.length_x, info.length_y)


def points_of(marker):
    return np.array([[p.x, p.y] for p in marker.points], dtype=float).reshape(-1, 2)


def read_bag(path):
    """Messages of the bag, per topic, with their (simulation) receive time t."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    from sensor_msgs_py import point_cloud2

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=path, storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()}
    d = {'gt': [], 'odom': [], 'cmd': [], 'path': [], 'map': [], 'predict': [],
         FEATURES: [], CLUSTERED: []}
    while reader.has_next():
        topic, raw, t_ns = reader.read_next()
        t = t_ns * 1e-9
        if topic == '/sim/ground_truth':
            msg = deserialize_message(raw, types[topic])
            p = msg.pose.pose.position
            d['gt'].append((t, p.x, p.y, yaw_of(msg.pose.pose.orientation),
                            msg.twist.twist.linear.x, msg.twist.twist.angular.z))
        elif topic == '/odom':
            msg = deserialize_message(raw, types[topic])
            p = msg.pose.pose.position
            d['odom'].append((stamp_of(msg.header), p.x, p.y, yaw_of(msg.pose.pose.orientation)))
        elif topic == '/cmd_vel':
            msg = deserialize_message(raw, types[topic])
            d['cmd'].append((t, msg.linear.x, msg.angular.z))
        elif topic == '/tracking_path':
            msg = deserialize_message(raw, types[topic])
            pts = [[q[0], q[1]] for q in
                   point_cloud2.read_points(msg, field_names=('x', 'y'), skip_nans=True)]
            d['path'].append((t, np.array(pts, dtype=float).reshape(-1, 2)))
        elif topic == '/elevation_mapping/elevation_map_raw':
            values, geometry = decode_grid_map(deserialize_message(raw, types[topic]))
            d['map'].append((t, values, geometry))
        elif topic == '/predict_path':
            d['predict'].append((t, points_of(deserialize_message(raw, types[topic]))))
        elif topic in (FEATURES, CLUSTERED):
            msg = deserialize_message(raw, types[topic])
            d[topic].append((t, stamp_of(msg.header), points_of(msg)))
    d['gt'] = np.array(d['gt'], dtype=float).reshape(-1, 6)
    d['odom'] = np.array(d['odom'], dtype=float).reshape(-1, 4)
    d['odom'] = d['odom'][np.argsort(d['odom'][:, 0])]
    d['cmd'] = np.array(d['cmd'], dtype=float).reshape(-1, 3)
    return d


# --------------------------------------------------------------------------
# Geometry

def curb_boxes(world, origin):
    """
    Curb boxes of a world file: models whose name contains "curb" and that
    have a box collision. Returns (corners in the odometry frame (4x2),
    (x, y, yaw, size x, size y) in the world).

    origin: pose (x, y, yaw) of the odometry frame in the world (the first
    ground-truth pose, as in sim_vehicle).
    """
    x0, y0, yaw0 = origin
    c, s = math.cos(-yaw0), math.sin(-yaw0)
    boxes = []
    for model in ET.parse(world).getroot().find('world').findall('model'):
        size = model.find('.//collision/geometry/box/size')
        if 'curb' not in model.get('name', '') or size is None:
            continue
        sx, sy, _ = (float(v) for v in size.text.split())
        mx, my, _, _, _, myaw = (float(v) for v in model.findtext('pose').split())
        corners = []
        for ux, uy in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
            wx = mx + math.cos(myaw) * ux * sx / 2 - math.sin(myaw) * uy * sy / 2
            wy = my + math.sin(myaw) * ux * sx / 2 + math.cos(myaw) * uy * sy / 2
            corners.append((c * (wx - x0) - s * (wy - y0), s * (wx - x0) + c * (wy - y0)))
        boxes.append((np.array(corners), (mx, my, myaw, sx, sy)))
    return boxes


def distance_to_boxes(x, y, boxes):
    """Distance from the world point (x, y) to the nearest box (0 inside)."""
    best = math.inf
    for _, (mx, my, myaw, sx, sy) in boxes:
        c, s = math.cos(myaw), math.sin(myaw)
        lx, ly = c * (x - mx) + s * (y - my), -s * (x - mx) + c * (y - my)
        best = min(best, math.hypot(max(abs(lx) - sx / 2, 0.0), max(abs(ly) - sy / 2, 0.0)))
    return best


def latest(seq, t):
    """Last element of seq (sorted by element[0]) with element[0] <= t, or None."""
    if isinstance(seq, np.ndarray):
        i = int(np.searchsorted(seq[:, 0], t, side='right'))
    else:
        i = bisect.bisect_right([e[0] for e in seq], t)
    return seq[i - 1] if i > 0 else None


def odom_pose(odom, t):
    """Pose (x, y, yaw) of the odometry (rows: stamp, x, y, yaw) at t, interpolated."""
    ts = odom[:, 0]
    if len(ts) == 1:
        return tuple(odom[0, 1:])
    i = int(np.clip(np.searchsorted(ts, t), 1, len(ts) - 1))
    span = ts[i] - ts[i - 1]
    a = 0.0 if span <= 0 else float(np.clip((t - ts[i - 1]) / span, 0.0, 1.0))
    x = odom[i - 1, 1] + a * (odom[i, 1] - odom[i - 1, 1])
    y = odom[i - 1, 2] + a * (odom[i, 2] - odom[i - 1, 2])
    yaw = odom[i - 1, 3] + a * math.remainder(odom[i, 3] - odom[i - 1, 3], 2 * math.pi)
    return x, y, math.remainder(yaw, 2 * math.pi)


def transform(points, pose, offset_x=0.0):
    """Points of a frame at pose (x, y, yaw), shifted by offset_x along its x axis."""
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    px, py = points[:, 0] + offset_x, points[:, 1]
    return np.column_stack((x + c * px - s * py, y + s * px + c * py))


def rect(x0, x1, y0, y1):
    return np.array([[x0, y0], [x1, y0], [x1, y1], [x0, y1]], dtype=float)


# --------------------------------------------------------------------------
# Rendering

class Renderer:
    def __init__(self, d, world, t_start, t_end, lang):
        self.d = d
        self.text = TEXT[lang]
        gt = d['gt']
        origin = (gt[0, 1], gt[0, 2], gt[0, 3])
        self.boxes = curb_boxes(world, origin)
        self.t0 = gt[0, 0]
        self.span = (t_start - self.t0, t_end - self.t0)
        x0, y0, yaw0 = origin
        c, s = math.cos(-yaw0), math.sin(-yaw0)
        self.trail = np.column_stack((c * (gt[:, 1] - x0) - s * (gt[:, 2] - y0),
                                      s * (gt[:, 1] - x0) + c * (gt[:, 2] - y0)))
        self.distance = np.array([distance_to_boxes(r[1], r[2], self.boxes) for r in gt])

    def frame(self, t, out, dpi=100):
        d, tx = self.d, self.text
        fig = plt.figure(figsize=(12.8, 7.2), dpi=dpi)
        ax = fig.add_axes([0.055, 0.17, 0.56, 0.72])
        pose = odom_pose(d['odom'], t)
        xlim, ylim = (pose[0] - 2.5, pose[0] + 7.5), (pose[1] - 3.4, pose[1] + 4.1)

        m = latest(d['map'], t)
        if m is not None:
            values, (px, py, lx, ly) = m[1], m[2]
            # Rows of the layer run along -x, columns along -y.
            ax.imshow(values.T[:, ::-1], cmap=ELEV_CMAP, vmin=ELEV_RANGE[0], vmax=ELEV_RANGE[1],
                      extent=(px - lx / 2, px + lx / 2, py - ly / 2, py + ly / 2),
                      origin='upper', interpolation='nearest', zorder=0)
        for corners, _ in self.boxes:
            if (corners[:, 0].max() > xlim[0] - 1 and corners[:, 0].min() < xlim[1] + 1 and
                    corners[:, 1].max() > ylim[0] - 1 and corners[:, 1].min() < ylim[1] + 1):
                ax.add_patch(Polygon(corners, closed=True, fill=False, ec=INK2, lw=1.0, ls='--',
                                     zorder=1))
        ax.add_patch(Polygon(transform(rect(*CROP), pose, MAP_CENTER_OFFSET), closed=True,
                             fill=False, ec=INK, lw=1.0, ls=':', zorder=2))

        # Detection layers of the last cycle, hidden once older than one cycle.
        for topic in (FEATURES, CLUSTERED):
            e = latest(d[topic], t)
            if e is None or t - e[0] > STALE or not len(e[2]):
                continue
            pts = transform(e[2], odom_pose(d['odom'], e[1]), MAP_CENTER_OFFSET)
            if topic == FEATURES:
                ax.scatter(pts[:, 0], pts[:, 1], s=13, c=SURFACE, ec=INK, linewidths=0.6,
                           zorder=3)
            else:
                ax.scatter(pts[:, 0], pts[:, 1], s=22, c=ORANGE, ec=SURFACE, linewidths=0.6,
                           zorder=4)
        p = latest(d['path'], t)
        path_age = None if p is None else t - p[0]
        if p is not None and len(p[1]):
            fresh = path_age <= STALE
            ax.plot(p[1][:, 0], p[1][:, 1], color=AQUA, lw=2.2 if fresh else 1.6,
                    ls='-' if fresh else '--', alpha=1.0 if fresh else 0.6, zorder=5,
                    solid_capstyle='round')

        # Vehicle: trail, footprint and heading; the prediction is drawn on top.
        k = int(np.searchsorted(d['gt'][:, 0], t, side='right'))
        ax.plot(self.trail[:k, 0], self.trail[:k, 1], color=INK, lw=1.0, alpha=0.45, zorder=6)
        ax.add_patch(Polygon(transform(rect(*CHASSIS), pose), closed=True, fc=SURFACE, ec=INK,
                             lw=1.5, alpha=0.9, zorder=7))
        hx, hy = transform(np.array([[0.0, 0.0], [0.42, 0.0]]), pose).T
        ax.annotate('', xy=(hx[1], hy[1]), xytext=(hx[0], hy[0]), zorder=8,
                    arrowprops=dict(arrowstyle='-|>', color=INK, lw=1.4, mutation_scale=11))
        q = latest(d['predict'], t)
        if q is not None and len(q[1]):
            ax.plot(q[1][:, 0], q[1][:, 1], color=BLUE, lw=2.0, marker='o', ms=3.2,
                    mec=SURFACE, mew=0.5, zorder=9)

        ax.set_xlim(*xlim)
        ax.set_ylim(*ylim)
        ax.set_aspect('equal')
        ax.set_xlabel(tx['xlabel'])
        ax.set_ylabel(tx['ylabel'])
        ax.grid(False)
        for side in ('top', 'right'):
            ax.spines[side].set_visible(True)

        handles = [
            Patch(fc='#3d3d3d', ec='none', label=tx['elevation']),
            Patch(fc='none', ec=INK2, ls='--', label=tx['truth']),
            Patch(fc='none', ec=INK, ls=':', label=tx['crop']),
            Line2D([], [], color=SURFACE, mec=INK, mew=0.8, marker='o', ls='none', ms=4.5,
                   label=tx['features']),
            Line2D([], [], color=ORANGE, marker='o', ls='none', ms=6, label=tx['clustered']),
            Line2D([], [], color=AQUA, lw=2.2, label=tx['path']),
            Line2D([], [], color=BLUE, lw=2.0, marker='o', ms=4, label=tx['predict']),
            Patch(fc=SURFACE, ec=INK, label=tx['vehicle']),
        ]
        fig.legend(handles=handles, loc='lower left', bbox_to_anchor=(0.05, 0.0), ncol=4,
                   frameon=False, fontsize=9.5, handlelength=1.8, columnspacing=1.2,
                   labelcolor=INK)

        fig.text(0.055, 0.955, tx['title'], fontsize=15, color=INK, weight='bold')
        fig.text(0.055, 0.915, tx['subtitle'].format(t=t - self.t0), fontsize=10.5, color=INK2)
        if path_age is None:
            icon, color, status = '▲', WARNING, tx['wait']
        elif path_age <= STALE:
            icon, color, status = '●', GOOD, tx['ok']
        else:
            icon, color, status = '▲', WARNING, tx['stale'].format(age=path_age)
        fig.text(0.69, 0.955, icon, fontsize=13, color=color)
        fig.text(0.71, 0.957, status, fontsize=11.5, color=INK)

        self.series(fig, t)
        fig.savefig(out, dpi=dpi)
        plt.close(fig)

    def series(self, fig, t):
        d, tx = self.d, self.text
        gt, cmd = d['gt'], d['cmd']
        k = int(np.searchsorted(gt[:, 0], t, side='right'))
        kc = int(np.searchsorted(cmd[:, 0], t, side='right'))
        tg, tc = gt[:k, 0] - self.t0, cmd[:kc, 0] - self.t0
        panels = [
            (tx['distance'], [(tg, self.distance[:k], INK, '-', tx['centre'])], (0.0, 1.6), 0.8),
            (tx['speed'], [(tg, gt[:k, 4], INK, '-', tx['actual']),
                           (tc, cmd[:kc, 1], BLUE, '--', tx['command'])], (-0.1, 1.3), None),
            (tx['yaw_rate'], [(tg, gt[:k, 5], INK, '-', tx['actual']),
                              (tc, cmd[:kc, 2], BLUE, '--', tx['command'])], (-0.6, 0.6), None),
        ]
        for n, (title, lines, ylim, ref) in enumerate(panels):
            ax = fig.add_axes([0.69, 0.665 - n * 0.265, 0.29, 0.19])
            for x, y, color, ls, label in lines:
                ax.plot(x, y, color=color, ls=ls, lw=1.6, label=label)
            if ref is not None:
                ax.axhline(ref, color=INK2, lw=1.0, ls=':')
                ax.text(self.span[1], ref + 0.05, f'{ref} m', color=INK2, fontsize=9,
                        ha='right', va='bottom')
            ax.set_xlim(*self.span)
            ax.set_ylim(*ylim)
            ax.set_title(title, loc='left', fontsize=10.5, color=INK, pad=4)
            if n == 1:  # one legend for the speed and yaw-rate panels (same styles)
                ax.legend(loc='lower right', bbox_to_anchor=(1.0, 1.0), frameon=False,
                          fontsize=9, ncol=2, labelcolor=INK, borderaxespad=0.1,
                          handlelength=1.8)
            if n == len(panels) - 1:
                ax.set_xlabel(tx['time'])
            else:
                ax.tick_params(labelbottom=False)


def render_chunk(job):
    renderer, lang, times, first, folder = job
    setup_style(lang)
    for i, t in enumerate(times):
        renderer.frame(t, os.path.join(folder, f'frame_{first + i:05d}.png'))


def default_world():
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory('curb_sim'), 'worlds',
                        'simple_cross_curb.world')


def main(argv=None):
    parser = argparse.ArgumentParser(
        description='Render a top-down video of a curb_sim closed-loop bag.')
    parser.add_argument('bag', help='rosbag2 directory (sqlite3)')
    parser.add_argument('output', help='output video (.mp4, H.264)')
    parser.add_argument('--world', help='world file for the true curbs '
                        '(default: worlds/simple_cross_curb.world of curb_sim)')
    parser.add_argument('--fps', type=float, default=20.0, help='frames per simulated second')
    parser.add_argument('--start', type=float, default=0.0,
                        help='start, seconds after the first ground-truth message')
    parser.add_argument('--end', type=float, default=None,
                        help='end, seconds after the first ground-truth message')
    parser.add_argument('--lang', choices=('auto', 'zh', 'en'), default='auto',
                        help='label language (auto: zh when a CJK font is installed)')
    parser.add_argument('--snapshot', nargs=2, metavar=('TIME', 'PNG'),
                        help='also write one frame at TIME (seconds after the start of the '
                             'ground truth) at twice the resolution')
    parser.add_argument('--jobs', type=int, default=os.cpu_count() or 1,
                        help='parallel rendering processes')
    args = parser.parse_args(argv)

    if shutil.which('ffmpeg') is None:
        parser.error('ffmpeg not found (sudo apt install ffmpeg)')
    if not os.path.isdir(args.bag):
        parser.error(f'{args.bag}: not a rosbag2 directory')
    if not os.path.isfile(os.path.join(args.bag, 'metadata.yaml')):
        parser.error(f'{args.bag} has no metadata.yaml: the recording did not stop cleanly '
                     f'(stop it with Ctrl-C); rebuild the metadata with: ros2 bag reindex {args.bag}')
    lang = setup_style(args.lang)
    d = read_bag(args.bag)
    if len(d['gt']) == 0 or len(d['odom']) == 0:
        parser.error('the bag needs /sim/ground_truth and /odom')
    t0 = d['gt'][0, 0]
    t_end = d['gt'][-1, 0] if args.end is None else min(d['gt'][-1, 0], t0 + args.end)
    t_start = t0 + args.start
    if t_start >= t_end:
        parser.error(f'empty time range: the ground truth covers {d["gt"][-1, 0] - t0:.1f} s')
    renderer = Renderer(d, args.world or default_world(), t_start, t_end, lang)
    print(f'{len(d["gt"])} ground-truth poses, {len(d["map"])} maps, {len(d["path"])} paths, '
          f'{len(d["predict"])} predictions; rendering {t_end - t_start:.1f} s')

    if args.snapshot:
        renderer.frame(t0 + float(args.snapshot[0]), args.snapshot[1], dpi=200)
    times = np.arange(t_start, t_end, 1.0 / args.fps)
    folder = tempfile.mkdtemp(prefix='curb_sim_frames_')
    try:
        jobs = max(1, min(args.jobs, len(times)))
        chunks = [c for c in np.array_split(np.arange(len(times)), jobs) if len(c)]
        work = [(renderer, lang, times[c], int(c[0]), folder) for c in chunks]
        if jobs == 1:
            for job in work:
                render_chunk(job)
        else:
            with mp.Pool(jobs) as pool:
                pool.map(render_chunk, work)
        subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-framerate', str(args.fps),
                        '-i', os.path.join(folder, 'frame_%05d.png'), '-c:v', 'libx264',
                        '-pix_fmt', 'yuv420p', '-crf', '20', '-movflags', '+faststart',
                        args.output], check=True)
    finally:
        shutil.rmtree(folder, ignore_errors=True)
    print(f'wrote {args.output} ({len(times)} frames, {len(times) / args.fps:.1f} s)')


if __name__ == '__main__':
    main()
