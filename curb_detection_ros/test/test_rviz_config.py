"""
Static checks of rviz/curb_detection.rviz, the rviz2 configuration (port plan H30).

rviz2 is not a dependency of the package, so the file is only parsed here,
not loaded into rviz2.
"""

import os

import yaml

RVIZ_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'rviz',
                         'curb_detection.rviz')

# The 8 marker topics of the curb_detection node (visualizer.cpp).
MARKER_TOPICS = [
    '/elevation_map_marker',
    '/filtered_elevation_map',
    '/crop_elevation_map',
    '/curb_before_filter',
    '/curb_after_DBSCAN',
    '/curb',
    '/associate_curb_candidate_points',
    '/fitted_fusion_curb',
]


def load_config():
    with open(RVIZ_FILE) as f:
        return yaml.safe_load(f)


def displays_of_class(config, class_name):
    return [d for d in config['Visualization Manager']['Displays'] if d['Class'] == class_name]


def all_classes(node):
    """Yield every value of a 'Class' key anywhere in the parsed YAML."""
    if isinstance(node, dict):
        for key, value in node.items():
            if key == 'Class':
                yield value
            yield from all_classes(value)
    elif isinstance(node, list):
        for item in node:
            yield from all_classes(item)


def test_fixed_frame_is_map():
    config = load_config()
    assert config['Visualization Manager']['Global Options']['Fixed Frame'] == 'map'


def test_marker_displays():
    markers = displays_of_class(load_config(), 'rviz_default_plugins/Marker')
    assert sorted(d['Topic']['Value'] for d in markers) == sorted(MARKER_TOPICS)
    assert len(markers) == 8


def test_tracking_path_display():
    clouds = displays_of_class(load_config(), 'rviz_default_plugins/PointCloud2')
    assert [d['Topic']['Value'] for d in clouds] == ['/tracking_path']


def test_grid_and_tf_displays():
    config = load_config()
    assert len(displays_of_class(config, 'rviz_default_plugins/Grid')) == 1
    assert len(displays_of_class(config, 'rviz_default_plugins/TF')) == 1


def test_only_rviz2_classes():
    # rviz1 classes ("rviz/Marker", ...) cannot be loaded by rviz2.
    classes = list(all_classes(load_config()))
    assert classes
    assert [c for c in classes if c.startswith('rviz/')] == []


def test_topic_qos_matches_publishers():
    # The node publishes the markers and /tracking_path reliable and volatile.
    config = load_config()
    displays = (displays_of_class(config, 'rviz_default_plugins/Marker')
                + displays_of_class(config, 'rviz_default_plugins/PointCloud2'))
    for display in displays:
        topic = display['Topic']
        assert topic['Reliability Policy'] == 'Reliable', topic['Value']
        assert topic['Durability Policy'] == 'Volatile', topic['Value']
