"""
Reading the rosbag2 recording of a curb_sim run (the record option of
launch/curb_following.launch.py) into plain arrays.

Times are simulation times in seconds: the recording is made with
"ros2 bag record --use-sim-time", so the receive times of the bag are
simulation times too.
"""

import bisect
import math

import numpy as np

#: Marker topics read as point lists, by short name.
MARKERS = {
    'features': '/curb_before_filter',      # map_center frame
    'clustered': '/curb_after_DBSCAN',      # map_center frame
    'predict': '/predict_path',             # odometry frame
    'reference': '/reference',              # odometry frame
}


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


def read_bag(path, with_maps=True):
    """
    Messages of a recording, per topic:

      gt         (N, 6) ground truth of Gazebo, world frame: stamp, x, y, yaw, v, yaw rate
      odom       (N, 4) /odom, odometry frame: stamp, x, y, yaw
      cmd        (N, 3) /cmd_vel: receive time, v, yaw rate
      path       list of (receive time, stamp, frame, (n, 2) points) of /tracking_path
      features, clustered, predict, reference
                 lists of (receive time, stamp, frame, (n, 2) points) of the
                 markers MARKERS
      map        list of (receive time, (rows, cols) heights, geometry) of the
                 elevation map (empty with with_maps=False: the maps are most
                 of the bag)
    """
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    from sensor_msgs_py import point_cloud2

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=path, storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()}
    markers = {topic: name for name, topic in MARKERS.items()}
    d = {'gt': [], 'odom': [], 'cmd': [], 'path': [], 'map': [], **{n: [] for n in MARKERS}}
    while reader.has_next():
        topic, raw, t_ns = reader.read_next()
        t = t_ns * 1e-9
        if topic == '/sim/ground_truth':
            msg = deserialize_message(raw, types[topic])
            p = msg.pose.pose.position
            d['gt'].append((stamp_of(msg.header), p.x, p.y, yaw_of(msg.pose.pose.orientation),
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
            points = [[q[0], q[1]] for q in
                      point_cloud2.read_points(msg, field_names=('x', 'y'), skip_nans=True)]
            d['path'].append((t, stamp_of(msg.header), msg.header.frame_id,
                              np.array(points, dtype=float).reshape(-1, 2)))
        elif topic == '/elevation_mapping/elevation_map_raw':
            if with_maps:
                values, geometry = decode_grid_map(deserialize_message(raw, types[topic]))
                d['map'].append((t, values, geometry))
        elif topic in markers:
            msg = deserialize_message(raw, types[topic])
            points = np.array([[p.x, p.y] for p in msg.points], dtype=float).reshape(-1, 2)
            d[markers[topic]].append((t, stamp_of(msg.header), msg.header.frame_id, points))
    for name, width in (('gt', 6), ('odom', 4), ('cmd', 3)):
        rows = np.array(d[name], dtype=float).reshape(-1, width)
        d[name] = rows[np.argsort(rows[:, 0], kind='stable')]
    return d


def latest(seq, t):
    """Last element of seq (sorted by element[0]) with element[0] <= t, or None."""
    if isinstance(seq, np.ndarray):
        i = int(np.searchsorted(seq[:, 0], t, side='right'))
    else:
        i = bisect.bisect_right([e[0] for e in seq], t)
    return seq[i - 1] if i > 0 else None


def pose_at(rows, t):
    """
    Pose (x, y, yaw) at time t of rows (time, x, y, yaw, ...) sorted by time,
    interpolated; the first or the last pose outside their range.
    """
    ts = rows[:, 0]
    if len(ts) == 1:
        return tuple(rows[0, 1:4])
    i = int(np.clip(np.searchsorted(ts, t), 1, len(ts) - 1))
    span = ts[i] - ts[i - 1]
    f = 0.0 if span <= 0 else float(np.clip((t - ts[i - 1]) / span, 0.0, 1.0))
    a, b = rows[i - 1], rows[i]
    yaw = a[3] + f * math.remainder(b[3] - a[3], 2.0 * math.pi)
    return (a[1] + f * (b[1] - a[1]), a[2] + f * (b[2] - a[2]), yaw)


def odometry_origin(gt, odom):
    """
    Pose (x, y, yaw) of the odometry frame in the world frame.

    sim_vehicle starts the odometry frame at its first ground-truth pose, so
    the frame is fixed; it is computed here from one ground-truth pose and the
    odometry pose of the same time (the first odometry message inside the
    ground-truth time range).
    """
    inside = odom[(odom[:, 0] >= gt[0, 0]) & (odom[:, 0] <= gt[-1, 0])]
    if len(inside) == 0:
        raise ValueError('no odometry message in the time range of the ground truth')
    t, ox, oy, oyaw = inside[0]
    wx, wy, wyaw = pose_at(gt, t)
    yaw = wyaw - oyaw
    c, s = math.cos(yaw), math.sin(yaw)
    return (wx - (c * ox - s * oy), wy - (s * ox + c * oy), math.remainder(yaw, 2.0 * math.pi))
