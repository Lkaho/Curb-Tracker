#!/usr/bin/env python3
"""
Render the demo video of a recorded curb_sim run.

  ros2 launch curb_sim curb_following.launch.py scenario:=s_curve \\
      record:=true bag:=run camera:=true frames:=frames
  ros2 run curb_sim render_demo.py run frames --scenario s_curve --out s_curve.mp4

The video (1920 x 1080) shows
  - the pictures of the chase camera in Gazebo, with the detected curb and
    the target line of the controller drawn onto the scene,
  - a top view of what the detector works on: the elevation map around the
    vehicle, the curb cells, the tracked curb, the target line and the
    prediction of the controller, and the true curb of the scenario,
  - the route with the driven path,
  - lateral error, error of the detected curb and speed against the distance
    along the curb, and the current values.

It starts with the description of the scenario and ends, when the vehicle
reaches the goal, with the numbers of the evaluation. Errors are measured
against the true curb line of the scenario and the pose that Gazebo reports
(curb_sim_tools/metrics.py), not against anything the detector or the
controller estimate. The target line is the detected curb (/tracking_path)
moved 0.8 m to the right, which is what mpc_controller follows; the prediction
is /predict_path.

Options:
  --speed N              playback speed (default 2); the frame rate of the
                         video is the rate of the camera times N
  --start T              leave out the first T seconds of the run (simulation
                         time), in the plots as well; the elevation map needs
                         about 5 s until it is complete around the vehicle
  --note TEXT            a few words shown behind the title of the scenario,
                         for a run that differs from the usual one (such as
                         "largest cluster, no history matching")
  --still T FILE         write only the picture of T seconds after the start
                         (T = end: the closing picture with the numbers)
  --preview FILE         also write a short animation for a page that shows
                         pictures but plays no videos, such as a README: an
                         animated WebP or GIF (by the ending of FILE) of the
                         camera view, or of the whole picture with
                         --preview-full; see --preview-start, --preview-duration,
                         --preview-width and --preview-fps

Needs OpenCV, matplotlib, Pillow and ffmpeg.
"""

import argparse
import math
import os
import subprocess
import sys

import cv2
import matplotlib
matplotlib.use('Agg')
from matplotlib import font_manager  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from PIL import Image, ImageDraw, ImageFont  # noqa: E402

from curb_sim_tools.bag import latest, odometry_origin, pose_at, read_bag  # noqa: E402
from curb_sim_tools.camera import box_corners, Camera  # noqa: E402
from curb_sim_tools.geometry import (dash_pieces, from_frame, offset_polyline,  # noqa: E402
                                      to_frame)
from curb_sim_tools.metrics import (BASE_HEIGHT, CHASSIS, DETOUR_MARGIN, evaluate,  # noqa: E402
                                     MAP_CENTER_X, on_detour, outcome, SETTLE_DISTANCE)
from curb_sim_tools.scenario import find_scenario, TARGET_DISTANCE  # noqa: E402

WIDTH, HEIGHT = 1920, 1080

# Colours (RGB): a dark surface with the dark steps of the palette of
# scripts/plot_results.py. Orange is the detection, blue the vehicle and its
# controller, aqua the target line of the controller.
PAGE, SURFACE = (17, 17, 17), (25, 25, 25)
INK, INK2, GRID, AXIS = (239, 239, 239), (156, 156, 156), (48, 48, 48), (71, 71, 71)
BLUE, ORANGE, AQUA = (51, 140, 237), (231, 102, 36), (0, 168, 136)
ROAD, CASING = (44, 44, 44), (16, 16, 16)
# Elevation map: from the road (dark) to 0.3 m above it (light), one hue.
MAP_LOW, MAP_HIGH, MAP_TOP = (34, 40, 48), (150, 166, 184), 0.30

# Layout (x, y, width, height).
VIEW = (24, 72, 1280, 720)
TOP = (1328, 72, 568, 472)
ROUTE = (1328, 556, 568, 236)
PLOTS = (24, 804, 1280, 252)
READOUT = (1328, 804, 568, 252)

#: Crop window of the detector in base_link: x min, x max, y min, y max
#: (config/curb_detection_sim.yaml).
CROP = (0.0, 5.0, -1.5, 1.5)
#: Boxes around the vehicle in base_link (x0, x1, y0, y1, z0, z1): chassis with
#: the wheels, and the mast with the LiDAR. What they hide is not drawn on.
VEHICLE_BOXES = ((-0.47, 0.55, -0.385, 0.385, -BASE_HEIGHT, 0.045),
                 (0.15, 0.28, -0.065, 0.065, 0.0, 0.49))
#: How high the detected line is drawn on a road divider, whose foot is upright [m].
DIVIDER_FOOT = 0.15
TOP_SCALE = 64.0          # pixels per metre of the top view
TOP_BEHIND = 1.3          # metres of the top view behind base_link
INTRO, OUTRO = 4.0, 3.5   # seconds of video with the description and with the numbers


def font(size, bold=False):
    properties = font_manager.FontProperties(family='DejaVu Sans',
                                             weight='bold' if bold else 'normal')
    return ImageFont.truetype(font_manager.findfont(properties), size)


def hex_colour(rgb):
    return '#%02x%02x%02x' % tuple(rgb)


# --------------------------------------------------------------------------
# The run

def edge_height(scenario, s):
    """Height above the road of the edge at arc length s; of a road divider only its foot."""
    if scenario.in_gap(s):
        return 0.0
    return DIVIDER_FOOT if scenario.in_divider(s) else scenario.curb_height(s)


class Run:
    """A recording, its evaluation, and the state of everything at a time."""

    def __init__(self, bag, scenario):
        self.scenario = scenario
        self.data = read_bag(bag)
        self.gt, self.odom = self.data['gt'], self.data['odom']
        result = evaluate(self.data, scenario)
        self.series, self.detection, self.summary = (result['series'], result['detection'],
                                                     result['summary'])
        self.t0 = self.gt[0, 0]
        self.origin = odometry_origin(self.gt, self.odom)
        finish = self.summary.get('finish_time')
        #: Time after the start at which the video ends.
        self.end = (finish + 1.0) if finish is not None else float(self.series['t'][-1])
        window = (self.series['in_window'] > 0.5) & ~on_detour(scenario, self.series['s'])
        self._count = np.cumsum(window)
        self._squares = {key: np.cumsum(np.where(window, self.series[key] ** 2, 0.0))
                         for key in ('lateral_error', 'heading_error')}
        # The true curb line, for the top view.
        route = scenario.route
        self.curb_s = np.arange(0.0, route.length, 0.1)
        self.curb_points = np.array([route.point(s, 0.0) for s in self.curb_s])
        self.curb_open = np.array([scenario.in_gap(s) for s in self.curb_s])
        self.curb_line = scenario.curb_line()

    def value(self, key, rel):
        return float(np.interp(rel, self.series['t'], self.series[key]))

    def rms(self, key, rel):
        """RMS of a series over the evaluation window so far; None before it."""
        i = int(np.searchsorted(self.series['t'], rel, side='right')) - 1
        if i < 0 or self._count[i] == 0:
            return None
        return math.sqrt(self._squares[key][i] / self._count[i])

    def in_odom(self, name, t):
        """Latest message of an odometry-frame topic as points in base_link now."""
        message = latest(self.data[name], t)
        if message is None or len(message[3]) < 2:
            return None
        return to_frame(message[3], pose_at(self.odom, t))

    def edge_heights(self, points, t):
        """Height above the road up to which a line of base_link points is drawn on the curb."""
        world = from_frame(points, pose_at(self.gt, t))
        return np.array([edge_height(self.scenario, s)
                         for s in self.curb_line.project_many(world)[:, 0]])

    def markers(self, name, t):
        """Latest curb markers (map_center frame of their stamp) in base_link now."""
        message = latest(self.data[name], t)
        if message is None or len(message[3]) == 0:
            return np.zeros((0, 2))
        then = pose_at(self.odom, message[1])
        return to_frame(from_frame(message[3] + [MAP_CENTER_X, 0.0], then),
                        pose_at(self.odom, t))

    def true_curb(self, t, reach=14.0):
        """Pieces of the true curb line near the vehicle, in base_link now."""
        pose = pose_at(self.gt, t)
        s_now = self.value('s', t - self.t0)
        length = self.scenario.route.length
        ds = self.curb_s - (s_now % length if self.scenario.closed else s_now)
        if self.scenario.closed:
            ds = (ds + 0.5 * length) % length - 0.5 * length
        near = (np.abs(ds) <= reach) & ~self.curb_open
        order = np.argsort(ds)
        order = order[near[order]]
        if len(order) < 2:
            return []
        points = to_frame(self.curb_points[order], pose)
        breaks = np.nonzero(np.diff(ds[order]) > 0.35)[0] + 1
        return [piece for piece in np.split(points, breaks) if len(piece) > 1]


# --------------------------------------------------------------------------
# Drawing helpers

def paste(canvas, box, image):
    x, y, w, h = box
    canvas[y:y + h, x:x + w] = image


def shade(canvas, box, colour, alpha, radius=14):
    """Blends a rounded rectangle (x, y, width, height) of a colour into the canvas."""
    x, y, w, h = (int(round(v)) for v in box)
    mask = Image.new('L', (w, h), 0)
    ImageDraw.Draw(mask).rounded_rectangle((0, 0, w - 1, h - 1), radius, fill=255)
    weight = (np.asarray(mask, dtype=np.float32) / 255.0 * alpha)[:, :, None]
    region = canvas[y:y + h, x:x + w].astype(np.float32)
    canvas[y:y + h, x:x + w] = np.round(region * (1.0 - weight)
                                        + np.asarray(colour, np.float32) * weight)


def wrap(draw, text, text_font, width):
    """The words of a text in lines of at most width pixels."""
    lines, line = [], ''
    for word in text.split():
        longer = f'{line} {word}'.strip()
        if line and draw.textlength(longer, font=text_font) > width:
            lines.append(line)
            line = word
        else:
            line = longer
    return lines + [line] if line else lines


def polyline_px(points):
    return np.round(np.asarray(points, dtype=float)).astype(np.int32).reshape(-1, 1, 2)


class SceneDrawer:
    """Draws things given in base_link onto the pictures of the chase camera."""

    def __init__(self, camera):
        self.camera = camera
        self.z_road = -BASE_HEIGHT
        mask = np.zeros((camera.height, camera.width), np.uint8)
        for box in VEHICLE_BOXES:
            pixels, front = camera.project(box_corners(*box))
            if front.all():
                cv2.fillConvexPoly(mask, cv2.convexHull(polyline_px(pixels)), 255)
        self.vehicle = cv2.dilate(mask, np.ones((3, 3), np.uint8)) > 0

    def _polygon(self, first, second):
        """Pixel polygon between two polylines of base_link points (N, 3)."""
        a, front_a = self.camera.project(first)
        b, front_b = self.camera.project(second)
        if not (front_a.all() and front_b.all()):
            return None
        return polyline_px(np.vstack((a, b[::-1])))

    def band(self, image, points, z, half_width, colour, alpha=1.0):
        """A band of 2 * half_width metres lying on the ground along a polyline."""
        left, right = offset_polyline(points, half_width), offset_polyline(points, -half_width)
        polygon = self._polygon(np.column_stack((left, np.full(len(left), z))),
                                np.column_stack((right, np.full(len(right), z))))
        self._fill(image, polygon, colour, alpha)

    def wall(self, image, points, z0, z1, colour, alpha=1.0):
        """An upright band from height z0 to z1 (one, or one per point) along a polyline."""
        points = np.asarray(points, dtype=float)
        polygon = self._polygon(np.column_stack((points, np.full(len(points), z0))),
                                np.column_stack((points, np.full(len(points), z1))))
        self._fill(image, polygon, colour, alpha)

    @staticmethod
    def _fill(image, polygon, colour, alpha):
        if polygon is None:
            return
        if alpha >= 1.0:
            cv2.fillPoly(image, [polygon], colour, lineType=cv2.LINE_AA)
            return
        layer = image.copy()
        cv2.fillPoly(layer, [polygon], colour, lineType=cv2.LINE_AA)
        cv2.addWeighted(layer, alpha, image, 1.0 - alpha, 0.0, dst=image)

    def line(self, image, points, z, colour, thickness):
        points = np.asarray(points, dtype=float)
        pixels, front = self.camera.project(np.column_stack((points, np.full(len(points), z))))
        if front.all():
            cv2.polylines(image, [polyline_px(pixels)], False, CASING, thickness + 3,
                          cv2.LINE_AA)
            cv2.polylines(image, [polyline_px(pixels)], False, colour, thickness, cv2.LINE_AA)

    def draw(self, picture, state):
        """The picture with the detection and the target line drawn into the scene."""
        image = picture.copy()
        if state['target'] is not None:
            # Only ahead of the vehicle: what lies behind it is in the past.
            ahead = state['target'][state['target'][:, 0] >= 0.0]
            for piece in dash_pieces(ahead, 0.55, 0.25) if len(ahead) > 1 else []:
                self.band(image, piece, self.z_road + 0.01, 0.06, AQUA)
        if state['predict'] is not None:
            self.band(image, state['predict'], self.z_road + 0.012, 0.04, BLUE)
        if state['path'] is not None:
            top = self.z_road + state['path_height']
            self.wall(image, state['path'], self.z_road, top, ORANGE, 0.55)
            self.line(image, state['path'], top, ORANGE, 3)
        image[self.vehicle] = picture[self.vehicle]
        return image


class TopView:
    """Top view in the vehicle frame: forward is up, left is left."""

    def __init__(self, width, height):
        self.width, self.height = width, height
        self.u0 = 0.5 * width
        self.v0 = height - TOP_BEHIND * TOP_SCALE
        ramp = np.linspace(0.0, 1.0, 256)[:, None]
        self.lut = np.round(np.asarray(MAP_LOW) * (1 - ramp) + np.asarray(MAP_HIGH) * ramp)
        self.lut = self.lut.astype(np.uint8)

    def px(self, points):
        points = np.asarray(points, dtype=float).reshape(-1, 2)
        return np.column_stack((self.u0 - TOP_SCALE * points[:, 1],
                                self.v0 - TOP_SCALE * points[:, 0]))

    def _map(self, image, entry, pose):
        """Draws an elevation map (axis-aligned in the odometry frame)."""
        _, heights, (cx, cy, lx, ly) = entry
        rows, cols = heights.shape
        res = lx / rows
        known = ~np.isnan(heights)
        index = np.clip(np.nan_to_num(heights) / MAP_TOP, 0.0, 1.0)
        colours = self.lut[np.round(index * 255).astype(np.uint8)]
        colours[~known] = SURFACE
        # Source pixel (column c, row r) -> odometry frame -> base_link -> view.
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        to_odom = np.array([[0.0, -res, cx + 0.5 * lx - 0.5 * res],
                            [-res, 0.0, cy + 0.5 * ly - 0.5 * res],
                            [0.0, 0.0, 1.0]])
        to_base = np.array([[c, s, -(c * x + s * y)], [-s, c, s * x - c * y], [0.0, 0.0, 1.0]])
        to_view = np.array([[0.0, -TOP_SCALE, self.u0], [-TOP_SCALE, 0.0, self.v0],
                            [0.0, 0.0, 1.0]])
        matrix = (to_view @ to_base @ to_odom)[:2]
        cv2.warpAffine(colours, matrix, (self.width, self.height), dst=image,
                       flags=cv2.INTER_NEAREST, borderMode=cv2.BORDER_TRANSPARENT)

    def draw(self, state):
        image = np.full((self.height, self.width, 3), SURFACE, np.uint8)
        if state['map'] is not None:
            self._map(image, state['map'], state['odom_pose'])
        x0, x1, y0, y1 = CROP
        window = self.px([(x0, y0), (x1, y0), (x1, y1), (x0, y1)])
        cv2.polylines(image, [polyline_px(window)], True, INK2, 1, cv2.LINE_AA)
        for piece in state['true_curb']:
            for dash in dash_pieces(piece, 0.30, 0.22):
                cv2.polylines(image, [polyline_px(self.px(dash))], False, INK, 1, cv2.LINE_AA)
        for u, v in self.px(state['features']):
            cv2.circle(image, (int(round(u)), int(round(v))), 2, INK2, -1, cv2.LINE_AA)
        for u, v in self.px(state['clustered']):
            cv2.circle(image, (int(round(u)), int(round(v))), 3, ORANGE, -1, cv2.LINE_AA)
        if state['target'] is not None:
            for dash in dash_pieces(state['target'], 0.35, 0.25):
                cv2.polylines(image, [polyline_px(self.px(dash))], False, AQUA, 2, cv2.LINE_AA)
        if state['path'] is not None:
            pixels = polyline_px(self.px(state['path']))
            cv2.polylines(image, [pixels], False, SURFACE, 6, cv2.LINE_AA)
            cv2.polylines(image, [pixels], False, ORANGE, 3, cv2.LINE_AA)
        # The vehicle: its outline, and the prediction of the controller on it.
        x0, x1, y0, y1 = CHASSIS
        outline = polyline_px(self.px([(x0, y0), (x1, y0), (x1, y1), (x0, y1)]))
        cv2.fillPoly(image, [outline], (70, 70, 70), cv2.LINE_AA)
        cv2.polylines(image, [outline], True, INK, 2, cv2.LINE_AA)
        if state['predict'] is not None:
            pixels = self.px(state['predict'])
            cv2.polylines(image, [polyline_px(pixels)], False, SURFACE, 7, cv2.LINE_AA)
            cv2.polylines(image, [polyline_px(pixels)], False, BLUE, 4, cv2.LINE_AA)
            u, v = (int(round(c)) for c in pixels[-1])
            cv2.circle(image, (u, v), 7, SURFACE, -1, cv2.LINE_AA)
            cv2.circle(image, (u, v), 5, BLUE, -1, cv2.LINE_AA)
        return image


class RouteMap:
    """The route seen from above with the path driven so far."""

    def __init__(self, width, height, run):
        self.width, self.height = width, height
        scenario, series = run.scenario, run.series
        route = scenario.route
        shown = series['t'] <= run.end
        self.trail_world = np.column_stack((series['x'][shown], series['y'][shown]))
        self.trail_t = series['t'][shown]
        # An open road goes on behind the goal; only a short piece of that is drawn.
        s_end = route.length if scenario.closed else min(route.length, scenario.goal_s + 12.0)
        knots = route.knots(0.0, s_end, arc_step=0.5, line_step=2.0)
        road_width = scenario.profile['road_width']
        left = np.array([route.point(s, 0.0) for s in knots])
        right = np.array([route.point(s, -road_width) for s in knots])
        both = np.vstack((left, right, self.trail_world))
        low, high = both.min(axis=0), both.max(axis=0)
        pad_x, pad_top, pad_bottom = 26.0, 48.0, 22.0
        self.scale = min((width - 2 * pad_x) / max(high[0] - low[0], 1e-6),
                         (height - pad_top - pad_bottom) / max(high[1] - low[1], 1e-6))
        self.cx = 0.5 * width - self.scale * 0.5 * (low[0] + high[0])
        self.cy = (pad_top + 0.5 * (height - pad_top - pad_bottom)
                   + self.scale * 0.5 * (low[1] + high[1]))
        base = np.full((height, width, 3), SURFACE, np.uint8)
        cv2.fillPoly(base, [polyline_px(self.px(np.vstack((left, right[::-1]))))], ROAD,
                     cv2.LINE_AA)
        # The curb: a light line on the left of the road, open at the gaps.
        curb = [s for s in knots]
        pieces, current = [], []
        for s in curb:
            if scenario.in_gap(s):
                if len(current) > 1:
                    pieces.append(current)
                current = []
            else:
                current.append(route.point(s, 0.0))
        if len(current) > 1:
            pieces.append(current)
        for piece in pieces:
            cv2.polylines(base, [polyline_px(self.px(piece))], False, INK2, 2, cv2.LINE_AA)
        for start, end, near, far in scenario.parked_cars():
            corners = [(start, near), (end, near), (end, far), (start, far)]
            cv2.fillPoly(base, [polyline_px(self.px([route.point(s, d) for s, d in corners]))],
                         INK2, cv2.LINE_AA)
        goal = self.px([route.point(scenario.goal_s, -TARGET_DISTANCE)])[0]
        cv2.circle(base, (int(round(goal[0])), int(round(goal[1]))), 6, INK, 2, cv2.LINE_AA)
        self.base = base
        self.trail = self.px(self.trail_world)
        self.goal = goal

    def px(self, points):
        points = np.asarray(points, dtype=float).reshape(-1, 2)
        return np.column_stack((self.cx + self.scale * points[:, 0],
                                self.cy - self.scale * points[:, 1]))

    def draw(self, rel):
        image = self.base.copy()
        count = max(2, int(np.searchsorted(self.trail_t, rel)))
        cv2.polylines(image, [polyline_px(self.trail[:count])], False, BLUE, 3, cv2.LINE_AA)
        u, v = (int(round(c)) for c in self.trail[count - 1])
        cv2.circle(image, (u, v), 8, SURFACE, -1, cv2.LINE_AA)
        cv2.circle(image, (u, v), 6, BLUE, -1, cv2.LINE_AA)
        return image


class Plot:
    """
    A line that grows with the distance along the curb. The axes are drawn
    once with matplotlib; the line is added to every picture.
    """

    def __init__(self, width, height, title, x, y, colour, x_range, y_range, spans,
                 reference=None):
        self.colour = colour
        figure = plt.figure(figsize=(width / 100.0, height / 100.0), dpi=100)
        axes = figure.add_axes([64.0 / width, 44.0 / height, 1.0 - 84.0 / width,
                                1.0 - 92.0 / height])
        for a, b in spans:
            axes.axvspan(a, b, color=hex_colour(GRID), alpha=0.45, lw=0)
        if reference is not None:
            axes.axhline(reference, color=hex_colour(INK2), lw=1.5, ls=(0, (4, 3)))
        axes.set_xlim(*x_range)
        axes.set_ylim(*y_range)
        axes.set_xlabel('distance along the curb [m]', labelpad=2)
        figure.text(64.0 / width, 1.0 - 30.0 / height, title, color=hex_colour(INK),
                    fontsize=12.5, fontweight='bold')
        figure.canvas.draw()
        self.base = np.asarray(figure.canvas.buffer_rgba())[:, :, :3].copy()
        pixels = axes.transData.transform(np.column_stack((x, np.clip(y, *y_range))))
        self.x = np.asarray(x, dtype=float)
        self.pixels = np.column_stack((pixels[:, 0], height - pixels[:, 1]))
        # Unknown values (NaN) interrupt the line.
        known = np.concatenate(([0], np.isfinite(self.pixels).all(axis=1), [0])).astype(int)
        change = np.diff(known)
        self.pieces = list(zip(np.nonzero(change > 0)[0], np.nonzero(change < 0)[0]))
        plt.close(figure)

    def draw(self, x_now):
        image = self.base.copy()
        count = int(np.searchsorted(self.x, x_now, side='right'))
        for a, b in self.pieces:
            if count - a >= 2:
                cv2.polylines(image, [polyline_px(self.pixels[a:min(b, count)])], False,
                              self.colour, 2, cv2.LINE_AA)
        if count >= 1 and np.isfinite(self.pixels[count - 1]).all():
            u, v = (int(round(c)) for c in self.pixels[count - 1])
            cv2.circle(image, (u, v), 6, SURFACE, -1, cv2.LINE_AA)
            cv2.circle(image, (u, v), 4, self.colour, -1, cv2.LINE_AA)
        return image


def plot_style():
    plt.rcParams.update({
        'font.family': ['DejaVu Sans'], 'font.size': 11.5,
        'axes.edgecolor': hex_colour(AXIS), 'axes.labelcolor': hex_colour(INK2),
        'xtick.color': hex_colour(INK2), 'ytick.color': hex_colour(INK2),
        'text.color': hex_colour(INK),
        'axes.grid': True, 'grid.color': hex_colour(GRID), 'grid.linewidth': 0.8,
        'axes.axisbelow': True, 'axes.spines.top': False, 'axes.spines.right': False,
        'figure.facecolor': hex_colour(SURFACE), 'axes.facecolor': hex_colour(SURFACE),
    })


def padded_range(values, least, margin=0.18):
    """Range around the values and zero, at least +-least."""
    low, high = min(float(np.nanmin(values)), -least), max(float(np.nanmax(values)), least)
    pad = margin * (high - low)
    return low - pad, high + pad


def bend_spans(scenario, s0, s1):
    """(start, end) of the arcs of the route between s0 and s1, also on later laps."""
    route = scenario.route
    spans = []
    laps = int(s1 // route.length) + 1 if scenario.closed else 1
    for lap in range(laps):
        for a, b in zip(route.breakpoints, route.breakpoints[1:]):
            if route.pose(0.5 * (a + b))[3] != 0.0:
                a, b = a + lap * route.length, b + lap * route.length
                if b > s0 and a < s1:
                    spans.append((max(a, s0), min(b, s1)))
    return spans


def detours(scenario):
    """(start, end) of the ways round parked cars, whose lateral error does not count."""
    return [[start - DETOUR_MARGIN, end + DETOUR_MARGIN]
            for start, end, _, _ in scenario.parked_cars()]


# --------------------------------------------------------------------------
# The picture

class Demo:
    def __init__(self, run, frames_dir, speed, note='', start=0.0):
        self.run = run
        self.note = note
        scenario, series = run.scenario, run.series
        names = sorted(n for n in os.listdir(frames_dir) if n.endswith('.jpg'))
        if not names:
            raise SystemExit(f'{frames_dir}: no pictures')
        times = np.array([int(os.path.splitext(n)[0]) * 1e-9 for n in names])
        keep = (times - run.t0 >= start) & (times - run.t0 <= run.end)
        if not keep.any():
            raise SystemExit(f'no pictures between {start:g} s and the end, {run.end:.1f} s')
        self.frames = [os.path.join(frames_dir, n) for n, k in zip(names, keep) if k]
        self.times = times[keep]
        self.speed = speed
        self.rate = speed / float(np.median(np.diff(times)))
        camera = Camera.load(os.path.join(frames_dir, 'camera.yaml'))
        if (camera.width, camera.height) != VIEW[2:]:
            raise SystemExit(f'the pictures are {camera.width} x {camera.height}; this '
                             f'layout is made for {VIEW[2]} x {VIEW[3]}')
        self.scene = SceneDrawer(camera)
        self.top = TopView(TOP[2], TOP[3] - 40)
        self.route = RouteMap(ROUTE[2], ROUTE[3], run)

        plot_style()
        shown = (series['t'] >= start) & (series['t'] <= run.end)
        s = series['s'][shown]
        x_range = (float(s[0]), max(scenario.goal_s, float(s[-1])))
        spans = bend_spans(scenario, *x_range) + [
            (a, b) for a, b in scenario.gaps + detours(scenario)
            if b > x_range[0] and a < x_range[1]]
        width = PLOTS[2] // 3
        error = 100.0 * series['lateral_error'][shown]
        detected = (run.detection['t'] >= start) & (run.detection['t'] <= run.end)
        offset = np.where(run.detection['points'] > 0, 100.0 * run.detection['bias'],
                          np.nan)[detected]
        self.plots = [
            (Plot(width, PLOTS[3], 'Lateral error [cm]', s, error, BLUE, x_range,
                  padded_range(error, 5.0), spans, reference=0.0), 's'),
            (Plot(width, PLOTS[3], 'Detected curb offset [cm]', run.detection['s'][detected],
                  offset, ORANGE, x_range, padded_range(offset, 5.0), spans, reference=0.0),
             's'),
            (Plot(PLOTS[2] - 2 * width, PLOTS[3], 'Speed [m/s]', s, series['speed'][shown],
                  BLUE, x_range, (0.0, 1.25), spans), 's'),
        ]
        self.fonts = {'title': font(30, True), 'subtitle': font(26), 'label': font(17),
                      'small': font(15), 'value': font(40, True), 'unit': font(20),
                      'panel': font(17, True), 'card': font(21), 'card_bold': font(21, True),
                      'card_title': font(32, True)}
        self.template = self._template()
        self._readout = None

    # Static parts -----------------------------------------------------------

    def _template(self):
        canvas = np.full((HEIGHT, WIDTH, 3), PAGE, np.uint8)
        for box in (TOP, ROUTE, READOUT, PLOTS):
            x, y, w, h = box
            canvas[y:y + h, x:x + w] = SURFACE
        image = Image.fromarray(canvas)
        draw = ImageDraw.Draw(image)
        f = self.fonts
        draw.text((24, 16), 'Curb-Tracker', font=f['title'], fill=INK)
        x = 24 + draw.textlength('Curb-Tracker', font=f['title']) + 22
        title = self.run.scenario.title + (f'  \u00b7  {self.note}' if self.note else '')
        draw.text((x, 20), title, font=f['subtitle'], fill=INK2)
        # One legend for the camera picture and the top view.
        entries = (('swatch', ORANGE, 'detected curb'),
                   ('dash', AQUA, f'target line, {TARGET_DISTANCE:g} m beside it'),
                   ('swatch', BLUE, 'MPC prediction'), ('dash', INK, 'true curb'))
        x = WIDTH - 24
        for kind, colour, text in reversed(entries):
            x -= draw.textlength(text, font=f['label'])
            draw.text((x, 26), text, font=f['label'], fill=INK2)
            x -= 40
            if kind == 'swatch':
                draw.rounded_rectangle((x, 33, x + 30, 39), 3, fill=colour)
            else:
                for i in range(3):
                    draw.rectangle((x + 11 * i, 34, x + 11 * i + 7, 37), fill=colour)
            x -= 26
        return np.asarray(image).copy()

    # Per picture --------------------------------------------------------------

    def state(self, t):
        run = self.run
        rel = t - run.t0
        path = run.in_odom('path', t)
        return {
            'rel': rel,
            'odom_pose': pose_at(run.odom, t),
            'map': latest(run.data['map'], t),
            'path': path,
            'path_height': None if path is None else run.edge_heights(path, t),
            'target': None if path is None else offset_polyline(path, -TARGET_DISTANCE),
            'predict': run.in_odom('predict', t),
            'features': run.markers('features', t),
            'clustered': run.markers('clustered', t),
            'true_curb': run.true_curb(t),
            's': run.value('s', rel),
            'speed': run.value('speed', rel),
            'distance': run.value('distance', rel),
            'lateral_error': run.value('lateral_error', rel),
            'heading_error': run.value('heading_error', rel),
            'cmd_speed': run.value('cmd_speed', rel),
            'lateral_rms': run.rms('lateral_error', rel),
            'heading_rms': run.rms('heading_error', rel),
        }

    def picture(self, index):
        t = self.times[index]
        state = self.state(t)
        canvas = self.template.copy()
        frame = cv2.cvtColor(cv2.imread(self.frames[index]), cv2.COLOR_BGR2RGB)
        paste(canvas, VIEW, self.scene.draw(frame, state))
        paste(canvas, (TOP[0], TOP[1] + 40, TOP[2], TOP[3] - 40), self.top.draw(state))
        paste(canvas, ROUTE, self.route.draw(state['rel']))
        x = PLOTS[0]
        for plot, _ in self.plots:
            image = plot.draw(state['s'])
            paste(canvas, (x, PLOTS[1], image.shape[1], image.shape[0]), image)
            x += image.shape[1]
        # The numbers change ten times per second of video, so they can be read.
        held = index - index % max(1, round(self.rate / 10.0))
        if self._readout is None or self._readout[0] != held:
            self._readout = (held, state if held == index else self.state(self.times[held]))
        canvas = self._text(canvas, state, self._readout[1])
        if index < INTRO * self.rate and self.run.scenario.description:
            canvas = self._caption(canvas)
        return canvas

    def _caption(self, canvas):
        """The description of the scenario, at the bottom of the camera picture."""
        f = self.fonts
        probe = ImageDraw.Draw(Image.new('RGB', (8, 8)))
        lines = wrap(probe, self.run.scenario.description, f['card'], 900)
        width = max(probe.textlength(line, font=f['card']) for line in lines) + 44
        height = 30 * len(lines) + 34
        x, y = VIEW[0] + 20, VIEW[1] + VIEW[3] - 20 - height
        canvas = canvas.copy()
        shade(canvas, (x, y, width, height), PAGE, 0.86)
        image = Image.fromarray(canvas)
        draw = ImageDraw.Draw(image)
        for i, line in enumerate(lines):
            draw.text((x + 22, y + 18 + 30 * i), line, font=f['card'], fill=INK)
        return np.asarray(image)

    def closing(self):
        """The last picture with the numbers of the evaluation on it."""
        canvas = self.picture(len(self.frames) - 1).copy()
        summary, f = self.run.summary, self.fonts
        # "goal reached, but ..." is long: what went wrong gets a line of its own.
        title, _, problems = outcome(summary).partition(', but ')
        title = title[0].upper() + title[1:]
        extra = 34 if problems else 0
        rows = []
        if 'lateral_error_rms' in summary:
            rows = [('Lateral error',
                     f'RMS {100 * summary["lateral_error_rms"]:.1f} cm',
                     f'max {100 * summary["lateral_error_max_abs"]:.1f} cm'),
                    ('Heading error',
                     f'RMS {summary["heading_error_rms_deg"]:.2f}\u00b0',
                     f'max {summary["heading_error_max_abs_deg"]:.1f}\u00b0'),
                    ('Detected curb, from the true curb',
                     f'RMS {100 * summary["detection_rms"]:.1f} cm',
                     f'max {100 * summary["detection_max_abs"]:.1f} cm'),
                    ('Mean speed', f'{summary["speed_mean"]:.2f} m/s', '')]
            left_out = ('without the way round the car' if detours(self.run.scenario)
                        else f'after {SETTLE_DISTANCE:.0f} m to settle')
            note = (f'Over {summary["window_distance"]:.0f} m of curb, {left_out}; errors against '
                    'the ground truth')
        else:
            note = 'The vehicle did not get past the first metres that are not evaluated'
        width, height = 880, 150 + extra + 40 * len(rows)
        x = VIEW[0] + (VIEW[2] - width) // 2
        y = VIEW[1] + (VIEW[3] - height) // 2
        shade(canvas, (x, y, width, height), PAGE, 0.90, 18)
        image = Image.fromarray(canvas)
        draw = ImageDraw.Draw(image)
        draw.text((x + 36, y + 28), title, font=f['card_title'], fill=INK)
        if problems:
            draw.text((x + 36, y + 74), 'but ' + problems, font=f['card'], fill=INK)
        draw.text((x + 36, y + 76 + extra), note, font=f['label'], fill=INK2)
        for i, (label, first, second) in enumerate(rows):
            line = y + 122 + extra + 40 * i
            draw.text((x + 36, line), label, font=f['card'], fill=INK2)
            draw.text((x + 500, line), first, font=f['card_bold'], fill=INK)
            draw.text((x + 690, line), second, font=f['card'], fill=INK)
        return np.asarray(image)

    def _text(self, canvas, state, shown):
        image = Image.fromarray(canvas)
        draw = ImageDraw.Draw(image)
        f = self.fonts
        scenario = self.run.scenario
        for box, text in ((TOP, 'Elevation map and detection (vehicle frame)'),
                          (ROUTE, 'Route')):
            draw.text((box[0] + 16, box[1] + 11), text, font=f['panel'], fill=INK)
        # Camera picture: what it is, playback speed and simulation time.
        speed = f'{self.speed:g}\u00d7 speed' if self.speed != 1 else 'real time'
        text = f'Gazebo  \u00b7  {speed}  \u00b7  t = {max(state["rel"], 0.0):.1f} s'
        right, top = VIEW[0] + VIEW[2] - 12, VIEW[1] + 12
        width = draw.textlength(f'Gazebo  \u00b7  {speed}  \u00b7  t = 000.0 s', font=f['label'])
        draw.rounded_rectangle((right - width - 28, top, right, top + 34), 8, fill=PAGE)
        draw.text((right - width - 14, top + 17), text, font=f['label'], fill=INK, anchor='lm')
        # Route panel: progress.
        done = max(0.0, min(state['s'], scenario.goal_s) - scenario.spawn_s)
        total = scenario.goal_s - scenario.spawn_s
        draw.text((ROUTE[0] + ROUTE[2] - 16, ROUTE[1] + 12), f'{done:.1f} / {total:.0f} m',
                  font=f['label'], fill=INK2, anchor='ra')
        # Top view: scale bar and the name of the window.
        x, y = TOP[0] + 18, TOP[1] + TOP[3] - 22
        draw.line((x, y, x + TOP_SCALE, y), fill=INK2, width=2)
        draw.text((x + TOP_SCALE + 8, y), '1 m', font=f['small'], fill=INK2, anchor='lm')
        corner = self.top.px([(CROP[1], CROP[2])])[0]
        draw.text((TOP[0] + corner[0], TOP[1] + 40 + corner[1] - 6), 'detection window',
                  font=f['small'], fill=INK2, anchor='rd')

        # Current values.
        def signed(value, digits=1):
            return f'{value:+.{digits}f}'.replace('-', '\u2212')

        def rms(value, scale, unit):
            return 'RMS so far  \u2013' if value is None else f'RMS so far  {scale * value:.1f} {unit}'

        tiles = (('Speed', f'{shown["speed"]:.2f}', 'm/s',
                  f'command  {shown["cmd_speed"]:.2f} m/s'),
                 ('Distance to the curb', f'{shown["distance"]:.2f}', 'm',
                  f'target  {TARGET_DISTANCE:.2f} m'),
                 ('Lateral error', signed(100.0 * shown['lateral_error']), 'cm',
                  rms(shown['lateral_rms'], 100.0, 'cm')),
                 ('Heading error', signed(math.degrees(shown['heading_error'])), '\u00b0',
                  rms(shown['heading_rms'], math.degrees(1.0), '\u00b0')))
        for i, (label, value, unit, note) in enumerate(tiles):
            x = READOUT[0] + 26 + (i % 2) * (READOUT[2] // 2)
            y = READOUT[1] + 16 + (i // 2) * (READOUT[3] // 2 - 2)
            draw.text((x, y), label, font=f['label'], fill=INK2)
            draw.text((x, y + 24), value, font=f['value'], fill=INK)
            draw.text((x + draw.textlength(value, font=f['value']) + 8, y + 44), unit,
                      font=f['unit'], fill=INK2)
            draw.text((x, y + 76), note, font=f['small'], fill=INK2)
        return np.asarray(image)


# --------------------------------------------------------------------------
# Output

def encode(demo, path, crf):
    command = ['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24',
               '-s', f'{WIDTH}x{HEIGHT}', '-r', f'{demo.rate:.6g}', '-i', '-',
               '-c:v', 'libx264', '-preset', 'slow', '-crf', str(crf), '-pix_fmt', 'yuv420p',
               '-movflags', '+faststart', path]
    encoder = subprocess.Popen(command, stdin=subprocess.PIPE)
    for index in range(len(demo.frames)):
        encoder.stdin.write(demo.picture(index).tobytes())
        if index % 100 == 0:
            print(f'  picture {index} of {len(demo.frames)}', flush=True)
    closing = demo.closing().tobytes()
    for _ in range(int(round(OUTRO * demo.rate))):
        encoder.stdin.write(closing)
    encoder.stdin.close()
    if encoder.wait() != 0:
        raise SystemExit('ffmpeg failed')


def write_preview(video, path, start, duration, width, fps, full):
    """Cuts an animated WebP or GIF (by the ending of path) out of the video."""
    crop = '' if full else 'crop={2}:{3}:{0}:{1},'.format(*VIEW)
    filters = f'{crop}fps={fps:g},scale={width}:-1:flags=lanczos'
    command = ['ffmpeg', '-y', '-loglevel', 'error', '-ss', str(start), '-t', str(duration),
               '-i', video]
    if path.lower().endswith('.webp'):
        command += ['-vf', filters, '-c:v', 'libwebp_anim', '-lossless', '0', '-q:v', '55',
                    '-compression_level', '5', '-loop', '0', '-an', path]
    elif path.lower().endswith('.gif'):
        # A palette of its own, and only what changes between pictures is written.
        command += ['-filter_complex',
                    f'{filters},split[a][b];[a]palettegen=max_colors=160:stats_mode=diff[p];'
                    '[b][p]paletteuse=dither=bayer:bayer_scale=4:diff_mode=rectangle', path]
    else:
        raise SystemExit(f'{path}: a preview is a .webp or a .gif file')
    if subprocess.run(command).returncode != 0:
        raise SystemExit('ffmpeg failed')


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('bag', help='rosbag2 directory of the run')
    parser.add_argument('frames', help='directory of the pictures of the chase camera')
    parser.add_argument('--scenario', required=True, help='scenario of the run')
    parser.add_argument('--out', help='video file to write (.mp4)')
    parser.add_argument('--speed', type=float, default=2.0, help='playback speed (default 2)')
    parser.add_argument('--start', type=float, default=0.0,
                        help='simulation time at which the video starts (default 0)')
    parser.add_argument('--note', default='',
                        help='a few words shown behind the title of the scenario')
    parser.add_argument('--crf', type=int, default=28,
                        help='quality of the video for libx264 (lower is better, default 28)')
    parser.add_argument('--still', nargs=2, metavar=('T', 'FILE'), action='append', default=[],
                        help='write the picture of T seconds after the start to FILE '
                             '(T = end: the closing picture)')
    parser.add_argument('--preview', metavar='FILE',
                        help='also write a short animated .webp or .gif (needs --out)')
    parser.add_argument('--preview-start', type=float, default=0.0,
                        help='start of the preview in the video [s]')
    parser.add_argument('--preview-duration', type=float, default=8.0, help='its length [s]')
    parser.add_argument('--preview-width', type=int, default=480, help='its width [pixels]')
    parser.add_argument('--preview-fps', type=float, default=12.0, help='its frame rate')
    parser.add_argument('--preview-full', action='store_true',
                        help='the whole picture instead of the camera view')
    args = parser.parse_args(argv)
    if not (args.out or args.still):
        parser.error('nothing to do: give --out or --still')
    if args.preview and not args.out:
        parser.error('--preview is cut out of the video: give --out as well')
    if args.preview and not args.preview.lower().endswith(('.webp', '.gif')):
        parser.error('--preview: a .webp or a .gif file')

    scenario = find_scenario(args.scenario)
    demo = Demo(Run(args.bag, scenario), args.frames, args.speed, args.note, args.start)
    print(f'{len(demo.frames)} pictures, {demo.rate:.4g} per second of video, '
          f'{len(demo.frames) / demo.rate + OUTRO:.1f} s')
    for seconds, path in args.still:
        if seconds == 'end':
            picture = demo.closing()
        else:
            picture = demo.picture(
                int(np.argmin(np.abs(demo.times - demo.run.t0 - float(seconds)))))
        cv2.imwrite(path, cv2.cvtColor(picture, cv2.COLOR_RGB2BGR))
        print(f'wrote {path}')
    if args.out:
        encode(demo, args.out, args.crf)
        print(f'wrote {args.out}')
        if args.preview:
            write_preview(args.out, args.preview, args.preview_start, args.preview_duration,
                          args.preview_width, args.preview_fps, args.preview_full)
            print(f'wrote {args.preview}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
