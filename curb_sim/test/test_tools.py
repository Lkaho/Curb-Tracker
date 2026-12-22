"""
Tests of curb_sim_tools: route geometry, scenarios, world generation,
evaluation metrics and camera projection. They need numpy and PyYAML only (no
ROS, no Gazebo).
"""

import math
import os
import sys
import xml.etree.ElementTree as ET

import numpy as np
import pytest

PACKAGE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, PACKAGE)

from curb_sim_tools import bag, geometry, metrics, world_builder  # noqa: E402
from curb_sim_tools.camera import box_corners, Camera, NEAR, on_ground  # noqa: E402
from curb_sim_tools.geometry import (CurbLine, dash_pieces, from_frame,  # noqa: E402
                                     offset_polyline, Route, to_frame, unwrap_progress,
                                     wrap_angle)
from curb_sim_tools.objects import build_objects  # noqa: E402
from curb_sim_tools.scenario import (CURB_SHAPES, DIVIDER_HEIGHT, load_scenario,  # noqa: E402
                                     Scenario, scenario_names, SPAWN_OFFSET, TARGET_DISTANCE)
from curb_sim_tools.textures import FACADE_WALLS, SIZE, TEXTURES  # noqa: E402

SCENARIOS = os.path.join(PACKAGE, 'scenarios')
NAMES = scenario_names(SCENARIOS)
OVAL = [('line', 20), ('arc', 10, 180), ('line', 20), ('arc', 10, 180)]


def scenario(name):
    return load_scenario(os.path.join(SCENARIOS, f'{name}.yaml'))


# --------------------------------------------------------------------------
# geometry

def test_route_line_and_arcs():
    left = Route([('line', 5), ('arc', 10, 90)])
    assert left.length == pytest.approx(5 + 5 * math.pi)
    assert left.end == pytest.approx((15.0, 10.0, math.pi / 2))
    right = Route([('arc', 10, -90)], start=(1.0, 2.0, 0.0))
    assert right.end == pytest.approx((11.0, -8.0, -math.pi / 2))
    # Curvature: left positive; at a joint that of the next segment.
    assert left.pose(2.0)[3] == 0.0
    assert left.pose(5.0)[3] == pytest.approx(0.1)
    assert right.pose(1.0)[3] == pytest.approx(-0.1)
    # Out of range arc lengths are clamped on an open route.
    assert left.pose(-3.0)[:3] == pytest.approx((0.0, 0.0, 0.0))
    assert left.pose(1e3)[:3] == pytest.approx(left.end)


def test_route_point_offsets_are_left_positive():
    route = Route([('line', 10)], start=(0.0, 0.0, math.pi / 2))  # driving +y
    assert route.point(4.0, 1.5) == pytest.approx((-1.5, 4.0))
    assert route.point(4.0, -0.8) == pytest.approx((0.8, 4.0))


def test_route_rejects_bad_input():
    with pytest.raises(ValueError):
        Route([])
    with pytest.raises(ValueError):
        Route([('line', 0)])
    with pytest.raises(ValueError):
        Route([('arc', -5, 90)])
    with pytest.raises(ValueError):
        Route([('spiral', 5)])
    with pytest.raises(ValueError, match='does not close'):
        Route([('line', 20), ('arc', 10, 180)], closed=True)


def test_closed_route_wraps():
    route = Route(OVAL, closed=True)
    assert route.length == pytest.approx(40 + 20 * math.pi)
    assert route.pose(route.length + 3.0)[:3] == pytest.approx(route.pose(3.0)[:3])


def test_knots_and_sample():
    route = Route([('line', 10), ('arc', 5, 90), ('line', 3)])
    knots = route.knots(arc_step=0.5)
    assert knots[0] == 0.0 and knots[-1] == pytest.approx(route.length)
    assert all(b > a for a, b in zip(knots, knots[1:]))
    for joint in route.breakpoints:
        assert min(abs(k - joint) for k in knots) < 1e-9
    # Lines are one piece, arcs at most arc_step long pieces.
    assert knots[1] == pytest.approx(10.0)
    on_arc = [k for k in knots if 10.0 <= k <= 10.0 + 2.5 * math.pi + 1e-9]
    assert max(np.diff(on_arc)) <= 0.5 + 1e-9
    part = route.knots(4.0, 12.0, arc_step=0.5)
    assert part[0] == 4.0 and part[-1] == 12.0 and 10.0 in part
    rows = route.sample(0.1)
    assert rows[0, 0] == 0.0 and rows[-1, 0] == pytest.approx(route.length)
    assert np.max(np.diff(rows[:, 0])) <= 0.1 + 1e-9
    assert rows[-1, 1:4] == pytest.approx(route.end)


def test_curb_line_projection():
    line = Route([('line', 10), ('arc', 10, 90)]).line(step=0.05)
    s, lateral, yaw = line.project(4.0, 0.7)
    assert (s, lateral, yaw) == pytest.approx((4.0, 0.7, 0.0))        # left of the line
    assert line.project(4.0, -0.8)[1] == pytest.approx(-0.8)          # right: the road side
    # On the arc (centre (10, 10)): 2 m inside it, a quarter of the way round.
    angle = math.radians(22.5)
    x, y = 10 + 8 * math.sin(angle), 10 - 8 * math.cos(angle)
    s, lateral, yaw = line.project(x, y)
    # Beside a bend the foot on a 5 cm chord is up to (2 m / 10 m) * 2.5 cm off.
    assert s == pytest.approx(10 + 10 * angle, abs=5e-3)
    assert lateral == pytest.approx(2.0, abs=1e-3)
    assert yaw == pytest.approx(angle, abs=0.01)
    assert line.point_at(10 + 10 * angle) == pytest.approx(
        (10 + 10 * math.sin(angle), 10 - 10 * math.cos(angle)), abs=1e-3)
    many = line.project_many([(4.0, 0.7), (4.0, -0.8)])
    assert many.shape == (2, 3) and many[:, 1] == pytest.approx([0.7, -0.8])
    assert line.project_many(np.zeros((0, 2))).shape == (0, 3)


@pytest.mark.parametrize('closed', [False, True])
def test_project_many_is_project_of_every_point(closed):
    line = Route(OVAL, closed=True).line(step=0.05) if closed else \
        Route([('line', 10), ('arc', 10, 90), ('arc', 6, -120)]).line(step=0.05)
    rng = np.random.default_rng(7)
    low, high = line.points.min(axis=0) - 3.0, line.points.max(axis=0) + 3.0
    # Spread over the whole area: more points than one block of project_many, on
    # both sides of the line, before its start and behind its end.
    spread = rng.uniform(low, high, size=(3 * geometry.PROJECT_BLOCK + 17, 2))
    # Close together, as the outline of a vehicle and a detected path are: then
    # project_many looks at the segments near the group only.
    groups = [centre + rng.uniform(-1.5, 1.5, size=(20, 2))
              for centre in rng.uniform(low, high, size=(40, 2))]
    # On the line, where two segments are equally close.
    on_line = line.points[::37]
    for points in [spread, np.concatenate(groups), on_line, on_line[:1]] + groups:
        one_by_one = np.array([line.project(x, y) for x, y in points])
        np.testing.assert_allclose(line.project_many(points), one_by_one, rtol=0.0, atol=1e-12)


def test_closed_line_and_unwrap():
    line = Route(OVAL, closed=True).line(step=0.05)
    assert line.closed and line.length == pytest.approx(40 + 20 * math.pi, rel=1e-4)
    # Just behind the seam (on the last bend, centre (0, 10)): the end of the
    # lap, not its start.
    assert line.project(-0.5, -0.8)[0] == pytest.approx(
        line.length - 10 * math.asin(0.5 / 10.8), abs=5e-3)
    progress = unwrap_progress([line.length - 1.0, line.length - 0.2, 0.6, 1.4], line.length)
    assert progress == pytest.approx(line.length + np.array([-1.0, -0.2, 0.6, 1.4]))
    assert len(unwrap_progress([], 10.0)) == 0


def test_frames_and_angles():
    pose = (2.0, -1.0, 0.7)
    points = np.array([[1.0, 2.0], [-3.0, 0.5]])
    assert to_frame(from_frame(points, pose), pose) == pytest.approx(points)
    assert from_frame([[1.0, 0.0]], (0.0, 0.0, math.pi / 2))[0] == pytest.approx((0.0, 1.0))
    assert wrap_angle(3 * math.pi + 0.1) == pytest.approx(-math.pi + 0.1)


def test_offset_polyline():
    line = np.column_stack((np.linspace(0.0, 5.0, 11), np.zeros(11)))
    assert offset_polyline(line, 0.8) == pytest.approx(line + [0.0, 0.8])
    assert offset_polyline(line, -0.8) == pytest.approx(line - [0.0, 0.8])
    # Right of a left bend of 10 m radius lies the circle of 10.8 m radius.
    angles = np.linspace(0.0, 1.0, 201)
    bend = 10.0 * np.column_stack((np.sin(angles), 1.0 - np.cos(angles)))
    right = offset_polyline(bend, -0.8)
    assert np.hypot(right[:, 0], right[:, 1] - 10.0) == pytest.approx(10.8, abs=1e-4)
    with pytest.raises(ValueError):
        offset_polyline([(0.0, 0.0)], 0.8)


def test_dash_pieces():
    # 3 m with a corner after 1 m; a dash starts every 0.75 m.
    corner = [(0.0, 0.0), (1.0, 0.0), (1.0, 2.0)]
    pieces = dash_pieces(corner, 0.5, 0.25)
    assert len(pieces) == 4
    assert pieces[0] == pytest.approx(np.array([(0.0, 0.0), (0.5, 0.0)]))
    assert pieces[1] == pytest.approx(np.array([(0.75, 0.0), (1.0, 0.0), (1.0, 0.25)]))
    assert pieces[3] == pytest.approx(np.array([(1.0, 1.25), (1.0, 1.75)]))
    # The last dash ends with the line.
    assert dash_pieces([(0.0, 0.0), (1.0, 0.0)], 0.5, 0.25)[-1] == pytest.approx(
        np.array([(0.75, 0.0), (1.0, 0.0)]))
    assert dash_pieces([(2.0, 1.0), (2.0, 1.0)], 0.5, 0.25) == []
    with pytest.raises(ValueError):
        dash_pieces(corner, 0.0, 0.25)


# --------------------------------------------------------------------------
# scenarios

def test_shipped_scenarios_exist():
    assert set(NAMES) == {
        'straight', 'left_curve', 'right_curve', 's_curve', 'oval', 'winding',
        'curb_gaps', 'far_edge', 'roadside_objects', 'road_divider', 'long_divider',
        'mixed_curbs', 'fading_curb', 'parked_car', 'uneven_square', 'grass_bend'}


@pytest.mark.parametrize('name', NAMES)
def test_scenario_start_and_goal(name):
    sc = scenario(name)
    line = sc.curb_line()
    x, y, yaw = sc.spawn_pose()
    s, lateral, line_yaw = line.project(x, y)
    # On the road, SPAWN_OFFSET to the right of the curb line, along it.
    assert s == pytest.approx(sc.spawn_s, abs=0.01)
    assert lateral == pytest.approx(-SPAWN_OFFSET, abs=1e-3)
    assert wrap_angle(yaw - line_yaw) == pytest.approx(0.0, abs=1e-3)
    # The first view of the detector is a straight curb without openings.
    assert sc.route.pose(sc.spawn_s + 5.0)[3] == 0.0 and not sc.in_gap(sc.spawn_s + 2.25)
    # Room to settle before the first bend or gap, and to reach the goal in time.
    first = min([b for b in sc.route.breakpoints[1:]] + [a for a, _ in sc.gaps])
    assert first >= sc.spawn_s + metrics.SETTLE_DISTANCE or len(sc.route.breakpoints) == 2
    assert sc.goal_s > sc.spawn_s + metrics.SETTLE_DISTANCE
    assert sc.duration >= (sc.goal_s - sc.spawn_s) / 1.0 + 3.0   # 1 m/s is the speed limit
    if not sc.closed:
        assert sc.goal_s <= sc.route.length - 5.0                # run-out behind the goal


def test_scenario_validation():
    def make(**changes):
        base = dict(name='t', title='T', description='', segments=[('line', 50)])
        return Scenario(**{**base, **changes})

    assert make().goal_s == 50.0
    assert make(profile={'road_width': 5.0}).profile['curb_height'] == 0.15
    assert make().curb_top == pytest.approx(0.17)
    # By default the pavement is level with the curb; a drop lowers it.
    assert make().pavement_top == pytest.approx(0.17)
    assert make(profile={'pavement_drop': 0.15}).pavement_top == pytest.approx(0.02)
    for bad in (dict(profile={'kerb': 1}), dict(spawn_s=60.0), dict(goal_s=80.0),
                dict(gaps=[[10, 5]]), dict(gaps=[[10, 20], [15, 30]]), dict(gaps=[[40, 55]]),
                dict(profile={'pavement_drop': 0.2}), dict(profile={'pavement_drop': -0.01})):
        with pytest.raises(ValueError):
            make(**bad)
    for bad in (dict(heights=[[5, 0.2], [5, 0.1]]), dict(heights=[[0, -0.01]]),
                dict(heights=[[0, 0.1]], profile={'pavement_drop': 0.12}),
                dict(shapes=[[0, 'oblique']]), dict(shapes=[[9, 'square'], [3, 'rounded']]),
                dict(dividers=[[5, 60]]), dict(dividers=[[5, 9], [8, 12]]),
                dict(dividers=[[5, 9]], gaps=[[8, 10]]), dict(objects=[['pond', 5, 1]]),
                dict(ground={'mud': 1}), dict(ground={'tile_size': 1.0, 'tile_relief': 0.02})):
        with pytest.raises(ValueError):
            make(**bad)
    gaps = make(gaps=[[10, 12]])
    assert gaps.in_gap(11.0) and not gaps.in_gap(13.0)
    lap = Scenario(name='o', title='O', description='', segments=OVAL, closed=True,
                   goal_s=150.0, gaps=[[5, 6]])
    assert lap.in_gap(lap.route.length + 5.5)


def test_curb_along_the_road():
    sc = Scenario(name='t', title='T', description='', segments=[('line', 50)],
                  heights=[[10, 0.2], [20, 0.1]], shapes=[[15, 'rounded'], [30, 'splayed']],
                  dividers=[[25, 28]], profile={'pavement_drop': 0.05})
    assert [sc.curb_height(s) for s in (0.0, 10.0, 15.0, 20.0, 40.0)] == \
        pytest.approx([0.2, 0.2, 0.15, 0.1, 0.1])
    assert [sc.curb_shape(s) for s in (0.0, 15.0, 29.0, 30.0)] == \
        ['square', 'rounded', 'rounded', 'splayed']
    assert sc.pavement_height(15.0) == pytest.approx(0.02 + 0.15 - 0.05)
    assert sc.in_divider(26.0) and not sc.in_divider(24.0)
    plain = Scenario(name='t', title='T', description='', segments=[('line', 50)])
    assert plain.curb_height(7.0) == 0.15 and plain.curb_shape(7.0) == 'square'
    assert plain.pavement_height(7.0) == plain.pavement_top


# --------------------------------------------------------------------------
# world generation

@pytest.mark.parametrize('name', NAMES)
def test_generated_files_are_current(name, tmp_path):
    """worlds/ and models/ of the source tree are what make_worlds.py writes."""
    written = world_builder.write_world(scenario(name), str(tmp_path))
    assert len(written) >= 6
    for path in written:
        relative = os.path.relpath(path, str(tmp_path))
        committed = os.path.join(PACKAGE, relative)
        assert os.path.isfile(committed), f'{relative} is missing: run scripts/make_worlds.py'
        with open(path, encoding='utf-8') as new, open(committed, encoding='utf-8') as old:
            assert new.read() == old.read(), f'{relative} is stale: run scripts/make_worlds.py'


@pytest.mark.parametrize('name', NAMES)
def test_world_file(name):
    sc = scenario(name)
    world = ET.parse(os.path.join(PACKAGE, 'worlds', f'{name}.world')).getroot().find('world')
    assert world.get('name') == name
    assert world.findtext('physics/max_step_size') == '0.005'
    names = [e.get('name') for e in world.iter() if e.tag in ('visual', 'collision')]
    assert len(names) == len(set(names))
    uris = [e.text for e in world.find("model[@name='road']").iter('uri')]
    meshes = {u for u in uris if u.endswith('.obj')}
    assert meshes
    # The walls of the buildings are meshes of the scenery, without collision.
    scenery = world.find("model[@name='scenery']")
    facades = {u for u in (e.text for e in scenery.iter('uri')) if u.endswith('.obj')}
    assert facades and not any('facade' in e.get('name') for e in scenery.iter('collision'))
    buildings = [e.get('name') for e in scenery.iter() if e.get('name', '').startswith('building')]
    assert buildings and all(b.endswith('_collision') for b in buildings)
    for uri in meshes | facades:
        assert uri.startswith(f'{world_builder.ASSETS}/meshes/{name}/')
        path = uri.replace(world_builder.ASSETS, os.path.join(PACKAGE, 'models',
                                                              'curb_sim_assets'))
        assert os.path.isfile(path)
    # The road markings are drawn but the LiDAR does not see them.
    collisions = [e.get('name') for e in world.iter('collision')]
    road = 'tiles_collision' if sc.ground['tile_size'] else 'road_collision'
    assert road in collisions and 'curb_collision' in collisions
    assert ('divider_collision' in collisions) == bool(sc.dividers)
    assert not any('marking' in c for c in collisions)
    assert ('driveway_collision' in collisions) == bool(sc.gaps)
    materials = {e.text for e in world.iter('name')}
    script = open(os.path.join(PACKAGE, 'models', 'curb_sim_assets', 'materials', 'scripts',
                               'curb_sim.material'), encoding='utf-8').read()
    for material in materials:
        assert f'material {material}\n' in script


@pytest.mark.parametrize('name', NAMES)
def test_meshes(name):
    sc = scenario(name)
    line = sc.curb_line()
    meshes = world_builder.RoadMesher(sc).build()
    top, road_top = sc.curb_top, sc.profile['road_top']
    for mesh_name, mesh in meshes.items():
        vertices = np.array(mesh.vertices)
        assert len(mesh.uvs) == len(vertices) and mesh.faces
        faces = np.array(mesh.faces)                       # (triangle, corner, (vertex, normal))
        a, b, c = (vertices[faces[:, i, 0]] for i in range(3))
        normals = np.cross(b - a, c - a)
        assert np.linalg.norm(normals, axis=1).min() > 1e-9, f'{mesh_name}: degenerate triangle'
        # Counter-clockwise seen from the side the stored normal points to.
        assert np.sum(normals * np.array(mesh.normals)[faces[:, 0, 1]], axis=1).min() > 0
    relief = sc.ground['tile_relief']
    road = np.array(meshes['tiles' if sc.ground['tile_size'] else 'road'].vertices)[:, 2]
    assert np.abs(road - road_top).max() <= relief + 1e-9 and road.min() > 0.0
    curb = np.array(meshes['curb'].vertices)
    top = max([top] + [road_top + h for _, h in sc.heights])
    assert curb[:, 2].max() == pytest.approx(top) and curb[:, 2].min() == pytest.approx(0.0)
    # The left curb: its top lies between the curb line and curb_width behind
    # it, and not in the gaps.
    projected = line.project_many(curb[:, :2])
    left = projected[:, 1] > -1.0
    assert projected[left, 1].min() == pytest.approx(0.0, abs=2e-3)
    assert projected[left, 1].max() == pytest.approx(sc.profile['curb_width'], abs=2e-3)
    for a, b in sc.gaps:
        inside = left & (projected[:, 0] > a + 1e-3) & (projected[:, 0] < b - 1e-3)
        assert not inside.any()
    assert ('driveway' in meshes) == bool(sc.gaps)
    if sc.ground['tile_size']:
        assert 'marking_white' not in meshes and 'marking_yellow' not in meshes
        return
    markings = np.vstack([meshes['marking_white'].vertices, meshes['marking_yellow'].vertices])
    assert markings[:, 2] == pytest.approx(road_top + world_builder.MARKING_LIFT)


def test_pavement_drop_gives_the_curb_a_back_face():
    def build(**profile):
        sc = Scenario(name='t', title='T', description='', segments=[('line', 30)],
                      profile={'curb_width': 0.5, **profile})
        return sc, world_builder.RoadMesher(sc).build()

    def back_faces(meshes):
        # Faces of the left curb that look away from the road: the route runs
        # along +x from the origin, so they lie at y = curb_width, facing +y.
        mesh = meshes['curb']
        vertices = np.array(mesh.vertices)
        return [[vertices[v] for v, _ in face] for face in mesh.faces
                if mesh.normals[face[0][1]] == pytest.approx((0.0, 1.0, 0.0))
                and all(vertices[v][1] == pytest.approx(0.5) for v, _ in face)]

    level, meshes = build()
    assert not back_faces(meshes)
    for name in ('curb', 'sidewalk', 'verge'):
        assert np.array(meshes[name].vertices)[:, 2].max() == pytest.approx(level.curb_top)

    kerb, meshes = build(pavement_drop=0.15)
    heights = np.array(back_faces(meshes))[:, :, 2]
    assert heights.min() == pytest.approx(kerb.pavement_top)
    assert heights.max() == pytest.approx(kerb.curb_top)
    assert np.array(meshes['curb'].vertices)[:, 2].max() == pytest.approx(kerb.curb_top)
    for name in ('sidewalk', 'verge'):
        assert np.array(meshes[name].vertices)[:, 2].max() == pytest.approx(kerb.pavement_top)
    # Trees and street lamps stand on the lowered pavement.
    trunks = [item for item in world_builder.build_scenery(kerb)
              if item['name'].startswith('trunk')]
    assert trunks
    for trunk in trunks:
        assert trunk['pose'][2] - 0.5 * trunk['size'][-1] == pytest.approx(kerb.pavement_top)


def surface_height(mesh, x, y):
    """Highest point of a mesh above (x, y), None beside it."""
    best = None
    vertices = np.array(mesh.vertices)
    for face in mesh.faces:
        a, b, c = (vertices[v] for v, _ in face)
        area = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
        if abs(area) < 1e-12:
            continue
        v = ((x - a[0]) * (c[1] - a[1]) - (y - a[1]) * (c[0] - a[0])) / area
        w = ((b[0] - a[0]) * (y - a[1]) - (b[1] - a[1]) * (x - a[0])) / area
        if min(v, w, 1.0 - v - w) >= -1e-9:
            z = float(a[2] + v * (b[2] - a[2]) + w * (c[2] - a[2]))
            best = z if best is None else max(best, z)
    return best


def test_shaped_curb_meshes():
    """The meshes have the heights, shapes and dividers of the scenario; the route is along +x."""
    sc = Scenario(name='t', title='T', description='', segments=[('line', 40)],
                  heights=[[10, 0.2], [20, 0.1]], shapes=[[25, 'splayed'], [30, 'battered']],
                  dividers=[[32, 36]], ground={'grass_relief': 0.03})
    meshes = world_builder.RoadMesher(sc).build()
    top = 0.02
    for s, height in ((5.0, 0.2), (15.0, 0.15), (22.0, 0.1)):
        assert surface_height(meshes['curb'], s, 0.15) == pytest.approx(top + height)
        assert surface_height(meshes['curb'], s, 0.01) == pytest.approx(top + height)
        # Rough grass in place of the pavement, then the level verge.
        assert surface_height(meshes['verge'], s, 1.0) == pytest.approx(top + height, abs=0.031)
        assert surface_height(meshes['verge'], s, 4.0) == pytest.approx(top + height)
    # Splayed: the cut is 0.6 of the height deep; battered: 1 in 4.
    assert surface_height(meshes['curb'], 27.0, 0.03) == pytest.approx(top + 0.04 + 0.03)
    assert surface_height(meshes['curb'], 31.0, 0.0125) == pytest.approx(top + 0.05)
    assert surface_height(meshes['divider'], 34.0, 0.3) == pytest.approx(
        top + DIVIDER_HEIGHT)
    assert surface_height(meshes['divider'], 34.0, 0.01) > top + 0.08
    assert surface_height(meshes['divider'], 31.0, 0.3) is None
    assert 'sidewalk' in meshes and not any(
        abs(n[2]) > 0.5 for n in meshes['sidewalk'].normals[:4])


def test_curb_sections():
    for shape in CURB_SHAPES:
        for height in (0.02, 0.15, 0.4):
            points = np.array(world_builder.curb_section(shape, height, 0.3))
            assert tuple(points[0]) == (0.0, 0.0) and tuple(points[-1]) == (0.3, height)
            assert np.all(np.diff(points, axis=0) >= -1e-12)
            # What the LiDAR sees of the curb starts at most a map cell behind its line.
            assert np.interp(0.099, points[:, 1], points[:, 0]) <= 0.05 or height < 0.1


def test_objects():
    sc = Scenario(name='t', title='T', description='', segments=[('line', 30), ('arc', 20, 90)],
                  objects=[['bench', 10, 0.7], ['car', 20, -0.95],
                           ['cone', 30 + 10 * math.pi, 0.3]])
    items = build_objects(sc)
    assert len({item['name'] for item in items}) == len(items)
    seats = [i for i in items if i['name'].startswith('bench')]
    assert min(i['pose'][2] - 0.5 * i['size'][2] for i in seats) == pytest.approx(sc.pavement_top)
    car = [i for i in items if i['name'].startswith('car') and i['shape'] == 'box']
    body = car[0]
    assert body['pose'][:2] == pytest.approx((20.0, -0.95)) and body['collide']
    # It stands on the road and does not touch the curb.
    assert body['pose'][1] + 0.5 * body['size'][1] < 0.0
    assert min(i['pose'][2] - 0.5 * i['size'][2] for i in car) > 0.02
    wheels = [i for i in items if i['name'].startswith('car') and i['roll']]
    assert len(wheels) == 4 and all(i['pose'][2] == pytest.approx(0.02 + i['size'][0])
                                    for i in wheels)
    # Behind the curb of the bend, turned with the road.
    x, y, _, yaw = [i for i in items if i['name'].startswith('cone')][0]['pose']
    assert math.hypot(x - 30.0, y - 20.0) == pytest.approx(20.0 - 0.3)
    assert yaw == pytest.approx(math.pi / 2)


def test_car_with_two_wheels_on_the_pavement():
    sc = Scenario(name='t', title='T', description='', segments=[('line', 40)],
                  objects=[['car', 20, 0.175]])
    items = build_objects(sc)
    wheels = [i for i in items if i['shape'] == 'cylinder']
    assert len(wheels) == 4
    tilt = wheels[0]['roll'] - 0.5 * math.pi
    assert 0.05 < tilt < 0.15
    for wheel in wheels:
        # The point of the wheel that touches the ground, below its axle.
        (_, y, z, _), radius = wheel['pose'], wheel['size'][0]
        y, z = y + radius * math.sin(tilt), z - radius * math.cos(tilt)
        assert z == pytest.approx(0.02 if y < 0.0 else sc.pavement_top, abs=1e-9)
    body = items[0]
    assert body['roll'] == pytest.approx(tilt)
    (_, _, near, far), = sc.parked_cars()
    assert near > 0.0 > far == pytest.approx(-0.7)
    # Turned about its wheels, the body stays near the side that parked_cars() gives.
    corners = [body['pose'][1] - sign * 0.5 * body['size'][2] * math.sin(tilt)
               - 0.5 * body['size'][1] * math.cos(tilt) for sign in (-1.0, 1.0)]
    assert corners == pytest.approx([far, far], abs=0.08)


def test_mesh_obj_file(tmp_path):
    mesh = world_builder.Mesh()
    mesh.quad([(0, 0, 0), (1, 0, 0), (1, 1, 0), (0, 1, 0)], [(0, 0), (1, 0), (1, 1), (0, 1)],
              np.array([0.0, 0.0, -1.0]))
    assert mesh.normals[0] == pytest.approx((0.0, 0.0, -1.0))   # flipped to face down
    path = tmp_path / 'quad.obj'
    mesh.write(str(path), 'test')
    lines = path.read_text().splitlines()
    assert lines[0] == '# test'
    assert [line.split()[0] for line in lines[1:]] == ['v'] * 4 + ['vt'] * 4 + ['vn'] + ['f'] * 2
    assert lines[-1] == 'f 1/1/1 3/3/1 4/4/1'


def test_roadside_must_fit_inside_bends():
    tight = Scenario(name='t', title='T', description='',
                     segments=[('line', 15), ('arc', 6, 90), ('line', 15)])
    with pytest.raises(ValueError, match='reduce the profile'):
        world_builder.RoadMesher(tight)
    narrow = Scenario(name='t', title='T', description='', segments=tight.segments,
                      profile={'sidewalk_width': 1.5, 'verge_width': 1.0})
    assert world_builder.RoadMesher(narrow).build()


@pytest.mark.parametrize('name', NAMES)
def test_scenery_keeps_off_the_road(name):
    sc = scenario(name)
    line = sc.curb_line(step=0.25)
    items = world_builder.build_scenery(sc)
    assert items == world_builder.build_scenery(sc)          # repeatable
    assert len({item['name'] for item in items}) == len(items)
    road = sc.profile['road_width']
    for item in items:
        x, y, z, _ = item['pose']
        shape, size = item['shape'], item['size']
        reach = 0.5 * math.hypot(*size[:2]) if shape == 'box' else size[0]
        below = {'box': 0.5 * size[-1], 'cylinder': 0.5 * size[-1], 'sphere': size[0]}[shape]
        lateral = line.project(x, y)[1]
        behind = lateral - reach >= 1.7 or lateral + reach <= -(road + 1.7)
        if item['collide']:
            # What the LiDAR sees stays at least 1.7 m behind a curb line.
            assert behind, item['name']
        else:
            # Crowns of trees and the arms of the street lamps may reach
            # further, well above the vehicle.
            assert behind or z - below > sc.curb_top + 1.4, item['name']
    trees = sc.scenery.get('trees', True) and sc.profile['verge_width'] >= 2.5
    assert any(item['name'].startswith('trunk') for item in items) == trees


def test_facade_meshes():
    sc = scenario('s_curve')
    scenery = world_builder.build_scenery(sc)
    buildings = [item for item in scenery if item['facade']]
    assert buildings and all(item['name'].startswith('building') for item in buildings)
    assert all(item['facade'] is None for item in scenery if item not in buildings)
    meshes = world_builder.facade_meshes(scenery)
    assert set(meshes) <= set(world_builder.FACADES)
    assert sum(len(mesh.faces) for mesh in meshes.values()) == 8 * len(buildings)   # 4 walls
    for name, mesh in meshes.items():
        mine = [item for item in buildings if item['facade'] == name]
        vertices, uvs = np.array(mesh.vertices), np.array(mesh.uvs)
        assert len(vertices) == 16 * len(mine)
        # Whole bays and storeys on every wall.
        assert uvs == pytest.approx(np.round(uvs)) and uvs.min() == 0.0 and uvs.max() >= 2.0
        for index, item in enumerate(mine):
            (width, depth, height), (x, y, z, yaw) = item['size'], item['pose']
            corners = vertices[16 * index:16 * index + 16]
            assert corners[:, 2].min() == pytest.approx(0.0)
            assert corners[:, 2].max() == pytest.approx(height) and z == pytest.approx(height / 2)
            local = to_frame(corners[:, :2], (x, y, yaw))
            assert np.abs(local[:, 0]).max() == pytest.approx(width / 2)
            assert np.abs(local[:, 1]).max() == pytest.approx(depth / 2)
            # The walls face away from the centre of the building.
            for wall in range(4):
                quad = corners[4 * wall:4 * wall + 4]
                normal = mesh.normals[4 * index + wall]
                assert np.dot(normal[:2], quad[:, :2].mean(axis=0) - (x, y)) > 0


def test_textures():
    script = open(os.path.join(PACKAGE, 'models', 'curb_sim_assets', 'materials', 'scripts',
                               'curb_sim.material'), encoding='utf-8').read()
    for name, make in TEXTURES.items():
        image = make(np.random.default_rng(3))
        rows = SIZE // 2 if 'facade' in name else SIZE
        assert image.shape == (rows, SIZE, 3) and image.dtype == np.uint8, name
        assert np.array_equal(image, make(np.random.default_rng(3)))
        assert os.path.isfile(os.path.join(PACKAGE, 'models', 'curb_sim_assets', 'materials',
                                           'textures', name))
        assert f'texture {name}\n' in script
    assert len(FACADE_WALLS) == len(world_builder.FACADES)
    # A facade may be mapped either way up and from either end of a wall.
    image = TEXTURES['curb_sim_facade_a.jpg'](np.random.default_rng(3))
    assert np.array_equal(image, image[::-1]) and np.array_equal(image, image[:, ::-1])


# --------------------------------------------------------------------------
# evaluation

def synthetic_run(sc, offset=TARGET_DISTANCE, detection_shift=0.0, laps_s=None, speed=1.0,
                  selection_shift=0.0):
    """
    A run that follows the curb line at a constant distance, with a path
    message every 0.5 s that lies detection_shift behind the true curb line,
    and with the cluster of the same frame selection_shift behind it.
    """
    route = sc.route
    end = laps_s if laps_s is not None else route.length - 0.5
    s = np.arange(sc.spawn_s, end, 0.02 * speed)
    t = 100.0 + (s - sc.spawn_s) / speed
    poses = np.array([(*route.point(v, -offset), route.pose(v)[2]) for v in s])
    gt = np.column_stack((t, poses, np.full(len(s), speed), np.zeros(len(s))))
    origin = tuple(poses[0])
    odom = np.column_stack((t, to_frame(poses[:, :2], origin), poses[:, 2] - origin[2]))
    paths, features, clustered = [], [], []
    for i in range(0, len(s), 25):
        ahead = np.arange(s[i], s[i] + 4.0, 0.05)
        ahead = ahead[ahead < route.length - 0.01] if not route.closed else ahead
        world = np.array([route.point(v, detection_shift) for v in ahead])
        paths.append((t[i], t[i], 'odom', to_frame(world, origin)))
        # The curb markers are in map_center, 2 m ahead of the vehicle.
        cluster = to_frame(np.array([route.point(v, selection_shift) for v in ahead[::2]]),
                           tuple(poses[i])) - (metrics.MAP_CENTER_X, 0.0)
        clustered.append((t[i], t[i], 'map_center', cluster))
        features.append((t[i], t[i], 'map_center', np.vstack((cluster, cluster[:3] + 1.0))))
    cmd = np.column_stack((t, np.full(len(s), speed), np.zeros(len(s))))
    return {'gt': gt, 'odom': odom, 'cmd': cmd, 'path': paths, 'features': features,
            'clustered': clustered}


def test_evaluate_perfect_run():
    sc = scenario('s_curve')
    result = metrics.evaluate(synthetic_run(sc), sc)
    m = result['summary']
    assert m['completed'] and not m['lost_curb']
    assert metrics.outcome(m) == 'goal reached'
    assert m['window_start_s'] == pytest.approx(sc.spawn_s + metrics.SETTLE_DISTANCE, abs=0.05)
    assert m['finish_time'] == pytest.approx(sc.goal_s - sc.spawn_s, abs=0.05)
    assert m['lateral_error_rms'] < 1e-3 and m['lateral_error_max_abs'] < 2e-3
    assert m['heading_error_max_abs_deg'] < 0.2
    assert m['distance_mean'] == pytest.approx(TARGET_DISTANCE, abs=1e-3)
    # Smallest in the right bend (curb radius 25 m), where the front left
    # corner of the outline swings towards the curb.
    assert m['clearance_min'] == pytest.approx(
        25.0 - math.hypot(25.0 - TARGET_DISTANCE + 0.373, 0.536), abs=2e-3)
    assert m['detection_rms'] < 1e-3 and m['path_availability'] == 1.0
    assert m['path_longest_gap'] == pytest.approx(0.5, abs=0.03)
    assert m['lookahead_mean'] == pytest.approx(3.95, abs=0.1)
    assert m['speed_mean'] == pytest.approx(1.0)
    series = result['series']
    assert set(series) == set(metrics.SERIES_COLUMNS)
    assert len({len(v) for v in series.values()}) == 1
    assert series['t'][0] == 0.0 and series['s'][0] == pytest.approx(sc.spawn_s, abs=1e-3)
    assert set(np.unique(series['curvature']).round(3)) == {-0.04, 0.0, 0.04}


def test_evaluate_offsets_have_the_documented_signs():
    sc = scenario('left_curve')
    far = metrics.evaluate(synthetic_run(sc, offset=0.9, detection_shift=0.05), sc)['summary']
    assert far['lateral_error_mean'] == pytest.approx(0.1, abs=2e-3)       # too far from the curb
    assert far['detection_bias'] == pytest.approx(0.05, abs=2e-3)          # detected behind it
    assert far['detection_rms'] == pytest.approx(0.05, abs=2e-3)
    near = metrics.evaluate(synthetic_run(sc, offset=0.3), sc)['summary']
    assert near['lateral_error_mean'] == pytest.approx(-0.5, abs=2e-3)
    assert near['clearance_min'] < 0.0 and near['lost_curb']               # over the curb


def test_evaluate_incomplete_and_lap():
    sc = scenario('straight')
    short = metrics.evaluate(synthetic_run(sc, laps_s=30.0), sc)['summary']
    assert not short['completed'] and 'finish_time' not in short
    assert short['final_s'] == pytest.approx(30.0, abs=0.05)
    oval = scenario('oval')
    lap = metrics.evaluate(synthetic_run(oval, laps_s=oval.goal_s + 2.0), oval)['summary']
    assert lap['completed'] and lap['final_s'] > oval.route.length
    assert lap['lateral_error_rms'] < 2e-3 and lap['detection_rms'] < 2e-3
    assert lap['window_distance'] == pytest.approx(oval.goal_s - oval.spawn_s
                                                   - metrics.SETTLE_DISTANCE, abs=0.1)


def test_evaluate_selected_clusters():
    sc = scenario('s_curve')
    run = synthetic_run(sc, selection_shift=0.5)
    result = metrics.evaluate(run, sc)
    selection, m = result['selection'], result['summary']
    assert set(selection) == set(metrics.SELECTION_COLUMNS)
    assert len(selection['t']) == len(run['clustered'])
    # Behind the true curb is positive, as for the detection error.
    assert selection['offset_mean'] == pytest.approx(0.5, abs=2e-3)
    assert selection['offset_min'] == pytest.approx(0.5, abs=5e-3)
    assert selection['offset_max'] == pytest.approx(0.5, abs=5e-3)
    assert np.array_equal(selection['candidates'], selection['points'] + 3)
    assert selection['s'][0] == pytest.approx(sc.spawn_s, abs=1e-3)
    assert m['selection_frames'] > 80 and m['selection_none'] == 0
    assert m['selection_off_curb'] == m['selection_frames']

    # On the curb, within a cell of it and on its other side: not beside it.
    for shift in (0.0, 0.1, -0.1):
        on = metrics.evaluate(synthetic_run(sc, selection_shift=shift), sc)['summary']
        assert on['selection_off_curb'] == 0 and on['selection_frames'] > 80

    # A frame without a selected cluster is counted and has no offset.
    middle = len(run['clustered']) // 2
    run['clustered'][middle] = run['clustered'][middle][:3] + (np.zeros((0, 2)),)
    result = metrics.evaluate(run, sc)
    assert result['summary']['selection_none'] == 1
    assert result['summary']['selection_off_curb'] == m['selection_frames'] - 1
    assert result['selection']['points'][middle] == 0
    assert math.isnan(result['selection']['offset_mean'][middle])

    # Clusters are expected in the frame of the crop window of curb_sim.
    run['clustered'][0] = run['clustered'][0][:2] + ('base_link',) + run['clustered'][0][3:]
    with pytest.raises(ValueError, match='map_center'):
        metrics.evaluate(run, sc)


def test_outcome_in_words():
    assert metrics.outcome({'completed': False}) == 'goal not reached'
    assert metrics.outcome({'completed': True}) == 'goal reached'
    fine = {'completed': True, 'lateral_error_max_abs': 0.07, 'clearance_min': 0.4}
    assert metrics.outcome(fine) == 'goal reached'
    assert metrics.outcome(dict(fine, lateral_error_max_abs=0.86)) == (
        'goal reached, but more than 0.5 m off the line on the way')
    assert metrics.outcome(dict(fine, lateral_error_max_abs=0.9, clearance_min=-0.1)) == (
        'goal reached, but more than 0.5 m off the line and over the curb on the way')
    # Without a goal nothing else is said.
    assert metrics.outcome(dict(fine, completed=False, clearance_min=-0.1)) == 'goal not reached'


def test_evaluate_without_paths():
    sc = scenario('straight')
    run = synthetic_run(sc)
    run['path'] = []
    run['features'], run['clustered'] = [], []
    result = metrics.evaluate(run, sc)
    m = result['summary']
    assert m['paths'] == 0 and m['path_availability'] == 0.0
    assert math.isnan(m['detection_rms'])
    assert m['selection_frames'] == 0 and m['selection_off_curb'] == 0
    assert all(len(result['selection'][c]) == 0 for c in metrics.SELECTION_COLUMNS)
    with pytest.raises(ValueError):
        metrics.evaluate({**run, 'gt': run['gt'][:1]}, sc)


def test_curb_clearance_at_openings():
    sc = Scenario(name='g', title='G', description='', segments=[('line', 40)],
                  gaps=[[10, 13]])
    line = sc.curb_line()
    assert metrics.curb_clearance(sc, line, [(5.0, -0.5)]) == pytest.approx(0.5)
    assert metrics.curb_clearance(sc, line, [(5.0, 0.1)]) == pytest.approx(-0.1)   # on the curb
    # Beside the opening: the corner of the curb at its nearer end.
    assert metrics.curb_clearance(sc, line, [(11.0, -0.5)]) == pytest.approx(math.hypot(1, 0.5))
    # Inside the opening: its nearer side wall.
    assert metrics.curb_clearance(sc, line, [(12.2, 0.6)]) == pytest.approx(0.8)
    assert metrics.curb_clearance(sc, line, [(5.0, -0.5), (12.2, 0.6), (20.0, -0.2)]) == \
        pytest.approx(0.2)


def test_parked_car():
    sc = Scenario(name='c', title='C', description='', segments=[('line', 60)],
                  objects=[['car', 30, -0.95]], goal_s=55.0)
    (start, end, near, far), = sc.parked_cars()
    assert (start, end) == pytest.approx((27.9, 32.1))
    assert (near, far) == pytest.approx((-0.075, -1.825))
    line = sc.curb_line()
    assert metrics.curb_clearance(sc, line, [(30.0, -2.4)]) == pytest.approx(0.575)
    assert metrics.curb_clearance(sc, line, [(27.5, -2.125)]) == pytest.approx(0.5)  # its corner
    assert metrics.curb_clearance(sc, line, [(28.0, -1.0)]) == pytest.approx(-0.1)   # inside it
    assert list(metrics.on_detour(sc, [21.8, 22.0, 30.0, 38.0, 38.2])) == \
        [False, True, True, True, False]
    # Driving straight on is no error of the line, but it goes through the car.
    m = metrics.evaluate(synthetic_run(sc), sc)['summary']
    assert m['lateral_error_max_abs'] < 2e-3 and m['clearance_min'] < 0.0 and m['lost_curb']
    # The way around it does not count as an error of the line.
    run = synthetic_run(sc)
    s = run['gt'][:, 1]
    run['gt'][:, 2] -= 1.9 * np.clip(np.minimum(s - 22.5, 37.5 - s) / 4.0, 0.0, 1.0)
    m = metrics.evaluate(run, sc)['summary']
    assert m['lateral_error_max_abs'] < 2e-3 and m['clearance_min'] > 0.4 and not m['lost_curb']
    assert m['window_distance'] == pytest.approx(55.0 - 13.0 - (38.1 - 21.9), abs=0.1)


def test_csv_round_trip(tmp_path):
    table = {'a': np.array([1.0, 2.5]), 'b': np.array([-0.125, 3.0])}
    path = str(tmp_path / 't.csv')
    metrics.write_csv(path, ('a', 'b'), table)
    back = metrics.read_csv(path)
    assert list(back) == ['a', 'b']
    assert back['a'] == pytest.approx(table['a']) and back['b'] == pytest.approx(table['b'])


def test_bag_helpers():
    rows = np.array([[0.0, 0.0, 0.0, 3.0], [1.0, 2.0, 0.0, -3.0], [2.0, 2.0, 4.0, -3.0]])
    assert bag.latest(rows, 1.5)[0] == 1.0 and bag.latest(rows, -1.0) is None
    assert bag.latest([(0.0, 'a'), (1.0, 'b')], 1.0)[1] == 'b'
    x, y, yaw = bag.pose_at(rows, 0.5)
    # The yaw goes the short way round, through pi.
    assert (x, y) == pytest.approx((1.0, 0.0)) and abs(yaw) == pytest.approx(math.pi, abs=0.15)
    assert bag.pose_at(rows, 9.0) == pytest.approx((2.0, 4.0, -3.0))
    # Odometry frame at the world pose (3, -1, 90 deg).
    origin = (3.0, -1.0, math.pi / 2)
    odom = np.array([[5.0, 0.0, 0.0, 0.0], [6.0, 1.0, 0.0, 0.0], [7.0, 2.0, 0.5, 0.1]])
    world = from_frame(odom[:, 1:3], origin)
    gt = np.column_stack((odom[:, 0], world, odom[:, 3] + origin[2], np.ones(3), np.zeros(3)))
    assert bag.odometry_origin(gt, odom) == pytest.approx(origin)
    with pytest.raises(ValueError):
        bag.odometry_origin(gt, odom + [100.0, 0, 0, 0])


# --------------------------------------------------------------------------
# camera

def camera(pitch=0.0, position=(-4.0, 0.0, 2.0)):
    half = 0.5 * pitch
    return Camera(1280, 720, 1000.0, 1000.0, 640.0, 360.0, position,
                  (0.0, math.sin(half), 0.0, math.cos(half)))


def test_camera_projection():
    cam = camera()
    pixels, front = cam.project([(6.0, 0.0, 2.0), (6.0, 1.0, 2.0), (6.0, 0.0, 3.0),
                                 (-10.0, 0.0, 2.0)])
    assert list(front) == [True, True, True, False]
    assert pixels[0] == pytest.approx((640.0, 360.0))         # on the optical axis
    assert pixels[1] == pytest.approx((540.0, 360.0))         # to the left: smaller u
    assert pixels[2] == pytest.approx((640.0, 260.0))         # above: smaller v
    # Looking down by 0.2 rad from 2 m: the axis meets the ground 2 / tan(0.2) ahead.
    down = camera(pitch=0.2)
    hit = on_ground([(-4.0 + 2.0 / math.tan(0.2), 0.0)], 0.0)
    assert down.project(hit)[0][0] == pytest.approx((640.0, 360.0))
    assert down.project(on_ground([(30.0, 0.0)], 0.0))[0][0, 1] < 360.0   # farther: higher up


def test_camera_polyline_is_cut_at_the_near_plane():
    cam = camera()
    line = on_ground([(-8.0, 1.0), (-2.0, 1.0), (4.0, 1.0)], 0.0)
    pieces = cam.project_polyline(line)
    assert len(pieces) == 1 and len(pieces[0]) == 3
    # The first point is where the line crosses the near plane.
    expected = cam.pixels([(NEAR, 1.0, -2.0)])[0]
    assert pieces[0][0] == pytest.approx(expected)
    assert cam.project_polyline(on_ground([(-9.0, 0.0), (-6.0, 0.0)], 0.0)) == []
    assert box_corners(0, 1, 0, 1, 0, 1).shape == (8, 3)
