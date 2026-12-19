"""Tests of scripts/render_video.py: grid map decoding, geometry and one frame."""

import importlib.util
import math
import os

import numpy as np
import pytest
from grid_map_msgs.msg import GridMap
from std_msgs.msg import Float32MultiArray, MultiArrayDimension

SCRIPT = os.path.join(os.path.dirname(__file__), '..', 'scripts', 'render_video.py')
spec = importlib.util.spec_from_file_location('render_video', SCRIPT)
rv = importlib.util.module_from_spec(spec)
spec.loader.exec_module(rv)

WORLD = """<?xml version="1.0"?>
<sdf version="1.7"><world name="w">
  <model name="curb_south"><pose>-17 -4.15 0.075 0 0 0</pose>
    <link name="l"><collision name="c"><geometry><box><size>26 0.3 0.15</size></box></geometry>
    </collision></link></model>
  <model name="road"><pose>0 0 0.01 0 0 0</pose>
    <link name="l"><collision name="c"><geometry><box><size>60 8 0.02</size></box></geometry>
    </collision></link></model>
</world></sdf>
"""


def grid_map_message(storage, outer_start=0, inner_start=0):
    """GridMap message as GridMapRosConverter writes it: column-major layer data."""
    rows, cols = storage.shape
    msg = GridMap()
    msg.info.resolution = 0.1
    msg.info.length_x = rows * 0.1
    msg.info.length_y = cols * 0.1
    msg.info.pose.position.x = 1.0
    msg.info.pose.position.y = 2.0
    msg.layers = ['elevation']
    array = Float32MultiArray()
    array.layout.dim = [MultiArrayDimension(label='column_index', size=cols, stride=rows * cols),
                        MultiArrayDimension(label='row_index', size=rows, stride=rows)]
    array.data = storage.flatten(order='F').astype(np.float32).tolist()
    msg.data = [array]
    msg.outer_start_index = outer_start
    msg.inner_start_index = inner_start
    return msg


def test_grid_map_layer_is_decoded_column_major():
    storage = np.arange(6, dtype=np.float32).reshape(3, 2)
    values, geometry = rv.decode_grid_map(grid_map_message(storage))
    np.testing.assert_array_equal(values, storage)
    assert geometry == pytest.approx((1.0, 2.0, 0.3, 0.2))


def test_grid_map_start_index_is_unwrapped():
    # Logical row 0 (the +x edge) is storage row outer_start.
    storage = np.arange(6, dtype=np.float32).reshape(3, 2)
    values, _ = rv.decode_grid_map(grid_map_message(storage, outer_start=1, inner_start=1))
    assert values[0, 0] == storage[1, 1]
    assert values[2, 1] == storage[0, 0]


def test_curb_boxes_in_the_odometry_frame(tmp_path):
    world = tmp_path / 'w.world'
    world.write_text(WORLD)
    # Odometry frame of the default spawn pose: (-6, -3.35), heading west.
    boxes = rv.curb_boxes(str(world), (-6.0, -3.35, math.pi))
    assert len(boxes) == 1  # the road is not a curb
    corners = boxes[0][0]
    assert corners[:, 0].min() == pytest.approx(-2.0)
    assert corners[:, 0].max() == pytest.approx(24.0)
    assert corners[:, 1].min() == pytest.approx(0.65)
    assert corners[:, 1].max() == pytest.approx(0.95)
    assert rv.distance_to_boxes(-10.0, -3.35, boxes) == pytest.approx(0.65)
    assert rv.distance_to_boxes(-10.0, -4.15, boxes) == 0.0


def test_odometry_pose_is_interpolated_across_the_yaw_wrap():
    odom = np.array([[0.0, 0.0, 0.0, 3.1], [1.0, 1.0, 2.0, -3.1]])
    x, y, yaw = rv.odom_pose(odom, 0.5)
    assert (x, y) == pytest.approx((0.5, 1.0))
    expected = 3.1 + 0.5 * (2 * math.pi - 6.2)
    assert math.cos(yaw) == pytest.approx(math.cos(expected))
    assert math.sin(yaw) == pytest.approx(math.sin(expected))
    assert rv.odom_pose(odom, -1.0)[:2] == pytest.approx((0.0, 0.0))
    assert rv.odom_pose(odom, 5.0)[:2] == pytest.approx((1.0, 2.0))


def test_transform_with_offset():
    points = rv.transform(np.array([[1.0, 0.0]]), (1.0, 2.0, math.pi / 2), offset_x=2.0)
    assert points[0] == pytest.approx((1.0, 5.0))


def test_latest():
    seq = [(1.0, 'a'), (2.0, 'b')]
    assert rv.latest(seq, 0.5) is None
    assert rv.latest(seq, 1.5)[1] == 'a'
    assert rv.latest(seq, 2.0)[1] == 'b'
    assert rv.latest(np.array([[1.0, 10.0], [2.0, 20.0]]), 1.9)[1] == 10.0


def test_one_frame_is_rendered(tmp_path):
    world = tmp_path / 'w.world'
    world.write_text(WORLD)
    t = np.linspace(0.0, 2.0, 21)
    gt = np.column_stack((t, -6.0 - t, np.full_like(t, -3.35), np.full_like(t, math.pi),
                          np.ones_like(t), np.zeros_like(t)))
    odom = np.column_stack((t, t, np.zeros_like(t), np.zeros_like(t)))
    elevation = np.zeros((100, 100), dtype=np.float32)
    elevation[45:50, :] = 0.15
    d = {
        'gt': gt, 'odom': odom, 'cmd': np.column_stack((t, np.ones_like(t), np.zeros_like(t))),
        'path': [(1.0, np.array([[1.0, 0.8], [4.0, 0.8]]))],
        'map': [(1.0, elevation, (2.5, 0.0, 10.0, 10.0))],
        'predict': [(1.0, np.array([[1.0, 0.0], [2.0, 0.0]]))],
        rv.FEATURES: [(1.0, 1.0, np.array([[0.0, 0.8], [0.5, 0.8]]))],
        rv.CLUSTERED: [(1.0, 1.0, np.array([[0.0, 0.8]]))],
    }
    lang = rv.setup_style('en')
    renderer = rv.Renderer(d, str(world), 0.0, 2.0, lang)
    out = tmp_path / 'frame.png'
    renderer.frame(1.2, str(out))
    assert out.stat().st_size > 10000
