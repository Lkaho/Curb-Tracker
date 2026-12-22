"""
Gazebo world of a scenario: meshes of the road and the roadsides, scenery and
the SDF file.

Cross-section, by lateral offset from the curb line of the scenario (left
positive), with the entries of scenario.PROFILE:

  [0, curb_width]                      left curb        top = road + curb_height
  [.., + sidewalk_width]               left pavement    curb top - pavement_drop
  [.., + verge_width]                  left verge       same height (raised grass)
  [-road_width, 0]                     road             top = road_top
  mirrored behind -road_width          right curb, pavement and verge

By default everything behind a curb is as high as the curb, so the only step
that the detector can find is the one between the road and the curb. With a
pavement_drop the curb is a kerbstone that stands above the pavement: its far
edge is a second step, parallel to the first, inside the crop window of the
detector. In the gaps of the left curb the roadside is replaced by a driveway
at road height.

A scenario can give the left curb another height or cross-section from place to
place (heights, shapes), stand road dividers on the curb line (dividers), pave
the road with uneven tiles and replace the left pavement by rough grass
(ground); shaped_roadside() and tiles() build these.

The meshes are Wavefront OBJ files with texture coordinates in metres divided
by the tile size of their material; they are used for the visuals and for the
collisions (the LiDAR of the vehicle is a ray sensor, which sees collisions).

The scenery (trees, street lamps, buildings) is made of boxes, cylinders and
spheres; the walls of the buildings are drawn by meshes with a facade texture.
"""

import math
import os
import random
import xml.etree.ElementTree as ET

import numpy as np

from curb_sim_tools.objects import build_objects
from curb_sim_tools.scenario import DIVIDER_HEIGHT

#: URI of the directory with the materials and meshes (models/curb_sim_assets of
#: the package; package.xml exports the models directory to Gazebo).
ASSETS = 'model://curb_sim_assets'

#: Mesh name -> (material, has a collision).
SURFACES = {
    'road': ('CurbSim/Asphalt', True),
    'tiles': ('CurbSim/Concrete', True),
    'driveway': ('CurbSim/Concrete', True),
    'curb': ('CurbSim/Curb', True),
    'divider': ('CurbSim/Divider', True),
    'sidewalk': ('CurbSim/Sidewalk', True),
    'verge': ('CurbSim/Grass', True),
    'marking_white': ('CurbSim/MarkingWhite', False),
    'marking_yellow': ('CurbSim/MarkingYellow', False),
}

#: Mesh name -> material of the walls of the buildings (visual only: the
#: collision of a building is a box).
FACADES = {
    'facade_a': 'CurbSim/FacadeA',
    'facade_b': 'CurbSim/FacadeB',
    'facade_c': 'CurbSim/FacadeC',
}
#: Width of a bay and height of a storey of a building [m]: one repeat of a
#: facade texture.
FACADE_BAY, FACADE_STOREY = 4.0, 3.0

#: Direction of the sunlight. The first metres of every route head along +x, so
#: the sun stands behind the chase camera on the left: the scene is lit from
#: the front and the shadows of the left roadside fall towards the road.
SUN_DIRECTION = (0.45, -0.35, -0.80)

#: Tile size [m] of the materials whose texture follows the world axes.
WORLD_TILE = 4.0
#: Height of the road markings above the road surface [m] (visual only).
MARKING_LIFT = 0.006
ARC_STEP = 0.25  # largest distance of mesh vertices along arcs [m]
GRASS_CELL = 0.2  # distance of the vertices of rough grass [m]


class Mesh:
    """Triangle mesh with texture coordinates and normals, written as OBJ."""

    def __init__(self):
        self.vertices, self.uvs, self.normals, self.faces = [], [], [], []

    def quad(self, corners, uvs, toward):
        """
        Quadrilateral of four corners (x, y, z) in order around it, with their
        texture coordinates. Its front side is the one facing along toward.
        """
        corners = [np.asarray(c, dtype=float) for c in corners]
        normal = np.cross(corners[1] - corners[0], corners[3] - corners[0])
        length = float(np.linalg.norm(normal))
        if length < 1e-12:
            raise ValueError('degenerate quadrilateral')
        normal /= length
        order = [0, 1, 2, 3]
        if float(np.dot(normal, toward)) < 0.0:
            order, normal = [0, 3, 2, 1], -normal
        base = len(self.vertices)
        self.vertices.extend(corners[i] for i in order)
        self.uvs.extend(uvs[i] for i in order)
        self.normals.append(normal)
        n = len(self.normals) - 1
        self.faces.append(((base, n), (base + 1, n), (base + 2, n)))
        self.faces.append(((base, n), (base + 2, n), (base + 3, n)))

    def patch(self, corners, uvs, toward):
        """
        quad() for four corners that need not lie in a plane: two triangles,
        without those that have no area.
        """
        corners = [np.asarray(c, dtype=float) for c in corners]
        for order in ((0, 1, 2), (0, 2, 3)):
            a, b, c = (corners[i] for i in order)
            normal = np.cross(b - a, c - a)
            length = float(np.linalg.norm(normal))
            if length < 1e-9:
                continue
            normal /= length
            if float(np.dot(normal, toward)) < 0.0:
                order, normal = order[::-1], -normal
            base, n = len(self.vertices), len(self.normals)
            self.vertices.extend(corners[i] for i in order)
            self.uvs.extend(uvs[i] for i in order)
            self.normals.append(normal)
            self.faces.append(((base, n), (base + 1, n), (base + 2, n)))

    def write(self, path, comment=''):
        with open(path, 'w', encoding='ascii') as out:
            if comment:
                out.write(f'# {comment}\n')
            out.writelines(f'v {v[0]:.4f} {v[1]:.4f} {v[2]:.4f}\n' for v in self.vertices)
            out.writelines(f'vt {uv[0]:.4f} {uv[1]:.4f}\n' for uv in self.uvs)
            out.writelines(f'vn {n[0]:.4f} {n[1]:.4f} {n[2]:.4f}\n' for n in self.normals)
            for face in self.faces:
                out.write('f ' + ' '.join(f'{v + 1}/{v + 1}/{n + 1}' for v, n in face) + '\n')


UP = np.array([0.0, 0.0, 1.0])


def curb_section(shape, height, width):
    """
    Cross-section of a curb: points (distance behind the curb line, height
    above the road) from the foot of its face to the back of its top.
    """
    if shape == 'battered':
        return [(0.0, 0.0), (0.25 * height, height), (width, height)]
    if shape == 'splayed':
        cut = min(0.075, 0.6 * height)
        return [(0.0, 0.0), (0.0, height - cut), (cut, height), (width, height)]
    if shape == 'rounded':
        r = min(0.06, 0.6 * height)
        arc = [math.radians(angle) for angle in (0.0, 22.5, 45.0, 67.5, 90.0)]
        return [(0.0, 0.0)] + [(r - r * math.cos(a), height - r + r * math.sin(a))
                               for a in arc] + [(width, height)]
    return [(0.0, 0.0), (0.0, height), (width, height)]


#: Cross-section of a road divider (the profile of a Jersey barrier).
DIVIDER_SECTION = [(0.0, 0.0), (0.0, 0.08), (0.17, 0.33), (0.22, DIVIDER_HEIGHT),
                   (0.38, DIVIDER_HEIGHT), (0.43, 0.33), (0.60, 0.08), (0.60, 0.0)]
#: Tile size [m] of the texture of the divider along the road and around its section.
DIVIDER_TILE = 2.0


class RoadMesher:
    """Adds the surfaces of a scenario to a set of meshes."""

    def __init__(self, scenario):
        self.scenario = scenario
        self.route = scenario.route
        self.meshes = {name: Mesh() for name in SURFACES}
        p = scenario.profile
        self.road_top = p['road_top']
        self.top = p['road_top'] + p['curb_height']
        self.back_top = self.top - p['pavement_drop']
        self.curb = p['curb_width']
        self.walk = self.curb + p['sidewalk_width']
        self.band = self.walk + p['verge_width']
        self.road_width = p['road_width']
        self._rng = _Random(scenario.scenery.get('seed', SCENERY['seed']))
        self._check_fold()

    def _check_fold(self):
        """A strip must not reach the centre of an arc it is on the inside of."""
        for s0, s1 in zip(self.route.breakpoints, self.route.breakpoints[1:]):
            kappa = self.route.pose(0.5 * (s0 + s1))[3]
            if kappa == 0.0:
                continue
            inside = self.band if kappa > 0 else self.road_width + self.band
            if inside > 1.0 / abs(kappa) - 0.5:
                raise ValueError(
                    f'{self.scenario.name}: the roadside is {inside:.1f} m wide on the inside '
                    f'of an arc of {1.0 / abs(kappa):.1f} m radius; reduce the profile')

    def _uv(self, mode, s, offset, x, y, z=None):
        if mode == 'world':
            return (x / WORLD_TILE, y / WORLD_TILE)
        # Along the route: u in metres of arc length, v in metres across (or up).
        return (s, offset if z is None else z)

    def strip(self, name, s0, s1, d0, d1, z, mode='world'):
        """Horizontal surface between the lateral offsets d0 < d1 from s0 to s1."""
        knots = self.route.knots(s0, s1, arc_step=ARC_STEP)
        for a, b in zip(knots, knots[1:]):
            corners, uvs = [], []
            for s, d in ((a, d0), (b, d0), (b, d1), (a, d1)):
                x, y = self.route.point(s, d)
                corners.append((x, y, z))
                uvs.append(self._uv(mode, s, d, x, y))
            self.meshes[name].quad(corners, uvs, UP)

    def wall(self, name, s0, s1, d, z0, z1, side, mode='world'):
        """Vertical surface along the route at offset d, facing left (+1) or right (-1)."""
        knots = self.route.knots(s0, s1, arc_step=ARC_STEP)
        for a, b in zip(knots, knots[1:]):
            corners, uvs = [], []
            for s, z in ((a, z0), (b, z0), (b, z1), (a, z1)):
                x, y = self.route.point(s, d)
                corners.append((x, y, z))
                uvs.append(self._uv(mode, s, d, x, y, z))
            yaw = self.route.pose(0.5 * (a + b))[2]
            self.meshes[name].quad(corners, uvs,
                                   side * np.array([-math.sin(yaw), math.cos(yaw), 0.0]))

    def cap(self, name, s, d0, d1, z0, z1, direction, mode='world'):
        """Vertical surface across the route at s, facing forwards (+1) or backwards (-1)."""
        yaw = self.route.pose(s)[2]
        corners, uvs = [], []
        for d, z in ((d0, z0), (d1, z0), (d1, z1), (d0, z1)):
            x, y = self.route.point(s, d)
            corners.append((x, y, z))
            uvs.append(self._uv(mode, d, d, x, y, z))
        self.meshes[name].quad(corners, uvs,
                               direction * np.array([math.cos(yaw), math.sin(yaw), 0.0]))

    def roadside(self, s0, s1, side, cap_start, cap_end):
        """
        Curb, pavement and verge from s0 to s1 on the left (side +1) or on the
        right (-1) of the road, with end walls where asked.
        """
        base = 0.0 if side > 0 else -self.road_width
        parts = (('curb', 0.0, self.curb, 'route', self.top),
                 ('sidewalk', self.curb, self.walk, 'route', self.back_top),
                 ('verge', self.walk, self.band, 'world', self.back_top))
        for name, inner, outer, mode, top in parts:
            d0, d1 = sorted((base + side * inner, base + side * outer))
            self.strip(name, s0, s1, d0, d1, top, mode)
            for wanted, s, direction in ((cap_start, s0, -1), (cap_end, s1, +1)):
                if wanted:
                    self.cap(name, s, d0, d1, 0.0, top, direction, mode)
        # The face of the curb towards the road, its back above a lower
        # pavement, and the outer edge of the verge.
        self.wall('curb', s0, s1, base, 0.0, self.top, -side, 'route')
        if self.back_top < self.top:
            self.wall('curb', s0, s1, base + side * self.curb, self.back_top, self.top, side,
                      'route')
        self.wall('verge', s0, s1, base + side * self.band, 0.0, self.back_top, side)

    @property
    def shaped(self):
        """True if the left roadside is not the same all along the road."""
        sc = self.scenario
        return bool(sc.heights or sc.shapes or sc.dividers or sc.ground['grass_relief'])

    def sweep(self, name, s0, s1, section, tile=1.0):
        """
        Surface of a cross-section that is moved along the route from s0 to s1.
        section(s) gives its points (lateral offset, height above the ground
        plane), always the same number of them, from the road to the left; the
        front side is on the left of the direction from point to point.
        """
        knots = self.route.knots(s0, s1, arc_step=ARC_STEP)
        for a, b in zip(knots, knots[1:]):
            start, end = section(a), section(b)
            yaw = self.route.pose(0.5 * (a + b))[2]
            left = np.array([-math.sin(yaw), math.cos(yaw), 0.0])
            run = 0.0
            for i in range(len(start) - 1):
                step = np.subtract(start[i + 1], start[i]) + np.subtract(end[i + 1], end[i])
                after = run + 0.5 * float(np.hypot(*step))
                corners = [(*self.route.point(s, d), z) for s, (d, z) in
                           ((a, start[i]), (b, end[i]), (b, end[i + 1]), (a, start[i + 1]))]
                uvs = [(a / tile, run / tile), (b / tile, run / tile), (b / tile, after / tile),
                       (a / tile, after / tile)]
                self.meshes[name].patch(corners, uvs, step[0] * UP - step[1] * left)
                run = after

    def end_wall(self, name, s, points, direction, tile=1.0):
        """Wall from the ground plane up to a cross-section, across the route at s."""
        yaw = self.route.pose(s)[2]
        toward = direction * np.array([math.cos(yaw), math.sin(yaw), 0.0])
        for (d0, z0), (d1, z1) in zip(points, points[1:]):
            corners = [(*self.route.point(s, d), z)
                       for d, z in ((d0, 0.0), (d1, 0.0), (d1, z1), (d0, z0))]
            self.meshes[name].patch(corners, [(d0 / tile, 0.0), (d1 / tile, 0.0),
                                              (d1 / tile, z1 / tile), (d0 / tile, z0 / tile)],
                                    toward)

    def shaped_roadside(self, s0, s1):
        """
        Left curb or divider, pavement and verge from s0 to s1 with the heights
        and shapes of the scenario, cut where one of them changes.
        """
        sc, drop = self.scenario, self.scenario.profile['pavement_drop']
        cuts = {s for s, _ in sc.heights + sc.shapes} | {s for pair in sc.dividers for s in pair}
        edges = [s0] + sorted(s for s in cuts if s0 < s < s1) + [s1]

        def back(s):
            return self.road_top + sc.curb_height(s) - drop

        for a, b in zip(edges, edges[1:]):
            middle = 0.5 * (a + b)
            shape = sc.curb_shape(middle)

            def curb(s, shape=shape):
                points = [(d, self.road_top + z) for d, z in
                          curb_section(shape, sc.curb_height(s), self.curb)]
                return [(0.0, 0.0)] + points + ([(self.curb, back(s))] if drop else [])

            self.sweep('curb', a, b, curb)
            for s, direction in ((a, -1), (b, +1)):
                self.end_wall('curb', s, curb(s), direction)
                self.end_wall('sidewalk', s, [(self.curb, back(s)), (self.walk, back(s))],
                              direction)
                self.end_wall('verge', s, [(self.walk, back(s)), (self.band, back(s))], direction)
            if sc.in_divider(middle):
                section = [(d, self.road_top + z) for d, z in DIVIDER_SECTION]
                self.sweep('divider', a, b, lambda s, points=section: points, DIVIDER_TILE)
                for s, direction in ((a, -1), (b, +1)):
                    self.end_wall('divider', s, section, direction, DIVIDER_TILE)
            if sc.ground['grass_relief']:
                self.grass(a, b, back)
            else:
                self.sweep('sidewalk', a, b, lambda s: [(self.curb, back(s)),
                                                        (self.walk, back(s))])
            self.sweep('verge', a, b, lambda s: [(self.walk, back(s)), (self.band, back(s)),
                                                 (self.band, 0.0)], WORLD_TILE)

    def grass(self, s0, s1, height):
        """Rough grass behind the curb up to the verge, level with height(s) at its edges."""
        relief = self.scenario.ground['grass_relief']
        rows = max(1, round((s1 - s0) / GRASS_CELL))
        columns = max(1, round((self.walk - self.curb) / GRASS_CELL))
        s_values = np.linspace(s0, s1, rows + 1)
        d_values = np.linspace(self.curb, self.walk, columns + 1)
        points = []
        for i, s in enumerate(s_values):
            row = []
            for j, d in enumerate(d_values):
                bump = 0.0 if j == columns else self._rng.uniform(-relief, relief)
                row.append(np.array((*self.route.point(s, d), height(s) + bump)))
            points.append(row)
        for i in range(rows):
            for j in range(columns):
                corners = [points[i][j], points[i + 1][j], points[i + 1][j + 1], points[i][j + 1]]
                self.meshes['verge'].patch(corners, [(c[0] / WORLD_TILE, c[1] / WORLD_TILE)
                                                     for c in corners], UP)

    def tiles(self):
        """Road of square tiles that lie at slightly different heights."""
        ground, length = self.scenario.ground, self.route.length
        rows = max(1, round(length / ground['tile_size']))
        columns = max(1, round(self.road_width / ground['tile_size']))
        s_edges = np.linspace(0.0, length, rows + 1)
        d_edges = np.linspace(-self.road_width, 0.0, columns + 1)
        relief = ground['tile_relief']
        z = np.array([[self.road_top + self._rng.uniform(-relief, relief)
                       for _ in range(columns)] for _ in range(rows)])
        for i in range(rows):
            for j in range(columns):
                s0, s1, d0, d1 = s_edges[i], s_edges[i + 1], d_edges[j], d_edges[j + 1]
                self.strip('tiles', s0, s1, d0, d1, z[i, j])
                # A wall down to each neighbour that lies lower.
                for di, direction, s in ((-1, -1, s0), (+1, +1, s1)):
                    k = (i + di) % rows if self.route.closed else i + di
                    if 0 <= k < rows and z[k, j] < z[i, j] - 1e-4:
                        self.cap('tiles', s, d0, d1, z[k, j], z[i, j], direction)
                for dj, side, d in ((-1, -1, d0), (+1, +1, d1)):
                    if 0 <= j + dj < columns and z[i, j + dj] < z[i, j] - 1e-4:
                        self.wall('tiles', s0, s1, d, z[i, j + dj], z[i, j], side)

    def left_intervals(self):
        """(s0, s1, wall at s0, wall at s1) of the pieces of the left roadside."""
        route, gaps = self.route, self.scenario.gaps
        edges = [0.0] + [v for gap in gaps for v in gap] + [route.length]
        pieces = [[edges[i], edges[i + 1], True, True] for i in range(0, len(edges), 2)]
        if route.closed:
            # No walls at the seam of the loop.
            pieces[0][2] = pieces[-1][3] = False
        return [tuple(piece) for piece in pieces]

    def markings(self):
        """Dashed white centre line and yellow lines along both curbs."""
        z = self.road_top + MARKING_LIFT
        length = self.route.length
        for offset in (-0.30, -self.road_width + 0.30):
            self.strip('marking_yellow', 0.0, length, offset - 0.05, offset + 0.05, z)
        dash, period = 2.0, 6.0
        count = max(1, round(length / period))
        period = length / count  # whole dashes, also around a loop
        centre = -0.5 * self.road_width
        for i in range(count):
            start = (i + 0.5) * period - 0.5 * dash
            self.strip('marking_white', start, start + dash, centre - 0.06, centre + 0.06, z)

    def island(self):
        """Raised ground inside a loop that turns left, behind the left verge."""
        route = self.route
        ring = [route.point(s, self.band) for s in route.knots(arc_step=ARC_STEP)[:-1]]
        cx, cy = (sum(v) / len(ring) for v in zip(*ring))
        mesh = self.meshes['verge']
        for (ax, ay), (bx, by) in zip(ring, ring[1:] + ring[:1]):
            # The loop runs anticlockwise, so its offset to the left runs
            # anticlockwise around the centre.
            if (ax - cx) * (by - cy) - (ay - cy) * (bx - cx) <= 0.0:
                raise ValueError(f'{self.scenario.name}: the inside of the loop is not '
                                 'star-shaped; it cannot be filled')
            corners = [(cx, cy, self.back_top), (ax, ay, self.back_top), (bx, by, self.back_top)]
            base = len(mesh.vertices)
            mesh.vertices.extend(np.array(c) for c in corners)
            mesh.uvs.extend((c[0] / WORLD_TILE, c[1] / WORLD_TILE) for c in corners)
            mesh.normals.append(UP)
            n = len(mesh.normals) - 1
            mesh.faces.append(((base, n), (base + 1, n), (base + 2, n)))

    def build(self):
        route = self.route
        tiled = self.scenario.ground['tile_size'] > 0.0
        if tiled:
            self.tiles()
        else:
            self.strip('road', 0.0, route.length, -self.road_width, 0.0, self.road_top)
        for s0, s1, cap_start, cap_end in self.left_intervals():
            if self.shaped:
                self.shaped_roadside(s0, s1)
            else:
                self.roadside(s0, s1, +1, cap_start, cap_end)
        for s0, s1 in self.scenario.gaps:
            self.strip('driveway', s0, s1, 0.0, self.band, self.road_top)
        self.roadside(0.0, route.length, -1, not route.closed, not route.closed)
        if not tiled:
            self.markings()
        if route.closed and self.turning() > 0:
            self.island()
        return {name: mesh for name, mesh in self.meshes.items() if mesh.faces}

    def turning(self):
        """Total change of heading along the route [rad], left positive."""
        return sum(self.route.pose(0.5 * (a + b))[3] * (b - a)
                   for a, b in zip(self.route.breakpoints, self.route.breakpoints[1:]))


# --------------------------------------------------------------------------
# Scenery

TREE_GREENS = ((0.20, 0.40, 0.17), (0.25, 0.46, 0.19), (0.17, 0.35, 0.15), (0.30, 0.47, 0.20))
TRUNK, ROOF, METAL, LAMP = ((0.36, 0.26, 0.17), (0.30, 0.30, 0.32), (0.22, 0.23, 0.25),
                            (0.95, 0.93, 0.80))

SCENERY = {
    'seed': 1,
    'trees': True,       # on both verges
    'lamps': True,       # street lamps on the left pavement
    'buildings': True,   # behind both verges
}


class _Random:
    """
    Repeatable random numbers built on random.Random.random() only, whose
    sequence for a seed is the same in every Python version.
    """

    def __init__(self, seed):
        self._random = random.Random(int(seed)).random

    def uniform(self, low, high):
        return low + (high - low) * self._random()

    def choice(self, items):
        return items[int(self._random() * len(items))]


def build_scenery(scenario):
    """
    Trees, street lamps and buildings along the road, as a list of primitives:
    dicts with name, shape ('box', 'cylinder' or 'sphere'), size, pose (x, y, z,
    yaw), colour (r, g, b), collide and facade (the name of the facade mesh
    that draws the walls of a building, None for everything else, which is
    drawn in its colour).

    Everything with a collision (what the LiDAR sees: trunks, poles,
    buildings) stands at least 1.7 m behind a curb line, outside the crop
    window of the detector; objects that would come closer to the road than
    intended (inside a bend, at a gap) are left out. The crowns of the trees
    and the arms of the street lamps have no collision and may reach further,
    above the vehicle. The placement is random but repeatable
    (scenery: {seed: N} of the scenario).
    """
    options = {**SCENERY, **scenario.scenery}
    unknown = set(options) - set(SCENERY)
    if unknown:
        raise ValueError(f'{scenario.name}: unknown scenery entries {sorted(unknown)}')
    rng = _Random(options['seed'])
    route, p = scenario.route, scenario.profile
    line = scenario.curb_line(step=0.25)
    curb, walk = p['curb_width'], p['curb_width'] + p['sidewalk_width']
    band = walk + p['verge_width']
    road = p['road_width']
    items = []

    def lateral_ok(x, y, side, least):
        """True if (x, y) is at least `least` behind the curb line of its side."""
        lateral = line.project(x, y)[1]
        return lateral >= least if side > 0 else lateral <= -(road + least)

    def place(s, side, behind):
        """World point at arc length s, `behind` metres behind the curb line of a side."""
        return route.point(s, behind if side > 0 else -(road + behind))

    def near_gap(s, margin):
        return any(a - margin <= s <= b + margin for a, b in scenario.gaps)

    def ground(s, side):
        """Height of the pavement and the verge of a side at arc length s."""
        return scenario.pavement_height(s) if side > 0 else scenario.pavement_top

    def add(kind, shape, size, x, y, z, yaw, colour, collide=True, facade=None):
        items.append({'name': f'{kind}_{len(items)}', 'shape': shape, 'size': size,
                      'pose': (x, y, z, yaw), 'colour': colour, 'collide': collide,
                      'facade': facade})

    if options['trees'] and p['verge_width'] >= 2.5:
        for side in (+1, -1):
            s = rng.uniform(3.0, 9.0)
            while s < route.length - 2.0:
                behind = walk + 0.5 * p['verge_width'] + rng.uniform(-0.3, 0.3)
                x, y = place(s, side, behind)
                top = ground(s, side)
                if lateral_ok(x, y, side, behind - 0.3) and not (side > 0 and near_gap(s, 2.5)):
                    height, radius = rng.uniform(2.0, 2.7), rng.uniform(1.25, 1.75)
                    add('trunk', 'cylinder', (rng.uniform(0.12, 0.17), height),
                        x, y, top + 0.5 * height, 0.0, TRUNK)
                    green = rng.choice(TREE_GREENS)
                    add('crown', 'sphere', (radius,), x, y, top + height + 0.55 * radius, 0.0,
                        green, collide=False)
                    angle = rng.uniform(0.0, 2.0 * math.pi)
                    for turn, scale, shade in ((0.0, 0.68, 0.92), (2.2, 0.58, 1.08)):
                        add('crown', 'sphere', (scale * radius,),
                            x + 0.7 * radius * math.cos(angle + turn),
                            y + 0.7 * radius * math.sin(angle + turn),
                            top + height + 0.55 * radius + rng.uniform(-0.2, 0.5) * radius,
                            0.0, tuple(shade * c for c in green), collide=False)
                s += rng.uniform(8.5, 13.0)

    if options['lamps'] and p['sidewalk_width'] >= 1.5:
        s, behind, height = rng.uniform(6.0, 12.0), walk - 0.25, 5.5
        while s < route.length - 2.0:
            x, y = place(s, +1, behind)
            top = ground(s, +1)
            if lateral_ok(x, y, +1, behind - 0.2) and not near_gap(s, 1.0):
                # Local +x of the arm points to the road, to the right of the route.
                yaw = route.pose(s)[2] - 0.5 * math.pi
                add('lamp_pole', 'cylinder', (0.06, height), x, y, top + 0.5 * height, 0.0, METAL)
                add('lamp_arm', 'box', (1.5, 0.07, 0.07), x + 0.7 * math.cos(yaw),
                    y + 0.7 * math.sin(yaw), top + height, yaw, METAL, collide=False)
                add('lamp_head', 'box', (0.55, 0.22, 0.09), x + 1.45 * math.cos(yaw),
                    y + 1.45 * math.sin(yaw), top + height - 0.03, yaw, LAMP, collide=False)
            s += rng.uniform(18.0, 24.0)

    if options['buildings']:
        for side in (+1, -1):
            s = rng.uniform(4.0, 14.0)
            while s < route.length - 4.0:
                # Whole bays and storeys, so that no window is cut at an edge.
                width = FACADE_BAY * rng.choice((2, 3, 3, 4))
                depth = FACADE_BAY * rng.choice((2, 2, 3))
                height = FACADE_STOREY * rng.choice((2, 2, 3, 3, 4))
                behind = band + rng.uniform(2.5, 5.0) + 0.5 * depth
                x, y = place(s, side, behind)
                yaw = route.pose(s)[2]
                corners = [(x + c * 0.5 * width * math.cos(yaw) - d * 0.5 * depth * math.sin(yaw),
                            y + c * 0.5 * width * math.sin(yaw) + d * 0.5 * depth * math.cos(yaw))
                           for c in (-1, 1) for d in (-1, 1)]
                if all(lateral_ok(cx, cy, side, band + 1.5) for cx, cy in corners + [(x, y)]):
                    add('building', 'box', (width, depth, height), x, y, 0.5 * height, yaw,
                        ROOF, facade=rng.choice(sorted(FACADES)))
                    add('roof', 'box', (width + 0.5, depth + 0.5, 0.25), x, y, height + 0.125,
                        yaw, ROOF, collide=False)
                s += width + rng.uniform(5.0, 16.0)
    return items


def facade_meshes(scenery):
    """Meshes of the walls of the buildings of a scenery, by facade name."""
    meshes = {}
    for item in scenery:
        if not item['facade']:
            continue
        mesh = meshes.setdefault(item['facade'], Mesh())
        (width, depth, height), (x, y, z, yaw) = item['size'], item['pose']
        ahead = np.array([math.cos(yaw), math.sin(yaw), 0.0])
        left = np.array([-math.sin(yaw), math.cos(yaw), 0.0])
        base = np.array([x, y, z - 0.5 * height])
        # Each wall: its outward normal, the direction along it and its length.
        for normal, along, length, out in ((left, ahead, width, 0.5 * depth),
                                           (-left, ahead, width, 0.5 * depth),
                                           (ahead, left, depth, 0.5 * width),
                                           (-ahead, left, depth, 0.5 * width)):
            start = base + out * normal - 0.5 * length * along
            end = start + length * along
            u, v = length / FACADE_BAY, height / FACADE_STOREY
            mesh.quad([start, end, end + height * UP, start + height * UP],
                      [(0.0, 0.0), (u, 0.0), (u, v), (0.0, v)], normal)
    return meshes


# --------------------------------------------------------------------------
# SDF

def _sub(parent, tag, text=None, **attributes):
    element = ET.SubElement(parent, tag, {k: str(v) for k, v in attributes.items()})
    if text is not None:
        element.text = text
    return element


def _numbers(*values):
    return ' '.join(f'{v:.4f}'.rstrip('0').rstrip('.') if isinstance(v, float) else str(v)
                    for v in values)


def _script_material(visual, name):
    script = _sub(_sub(visual, 'material'), 'script')
    _sub(script, 'uri', f'{ASSETS}/materials/scripts')
    _sub(script, 'uri', f'{ASSETS}/materials/textures')
    _sub(script, 'name', name)


def world_sdf(scenario, mesh_names, scenery):
    """
    SDF of the world of a scenario, as a string.

    mesh_names: names of the meshes written for it (keys of SURFACES and of
    FACADES).
    scenery: primitives of build_scenery and objects.build_objects.
    """
    sdf = ET.Element('sdf', version='1.6')
    sdf.append(ET.Comment(
        f' Generated by scripts/make_worlds.py of curb_sim from scenarios/{scenario.name}.yaml; '
        'edit the scenario and run the script again instead of editing this file. '))
    world = _sub(sdf, 'world', name=scenario.name)

    scene = _sub(world, 'scene')
    _sub(scene, 'grid', '0')
    _sub(scene, 'origin_visual', '0')
    _sub(scene, 'ambient', '0.62 0.62 0.62 1')
    _sub(scene, 'background', '0.72 0.80 0.90 1')
    _sub(_sub(_sub(scene, 'sky'), 'clouds'), 'speed', '4')
    _sub(scene, 'shadows', '1')

    # The physics of worlds/simple_cross_curb.world.
    physics = _sub(world, 'physics', type='ode')
    _sub(physics, 'max_step_size', '0.005')
    _sub(physics, 'real_time_update_rate', '200')
    _sub(physics, 'real_time_factor', '1')

    sun = _sub(world, 'light', name='sun', type='directional')
    _sub(sun, 'pose', '0 0 100 0 0 0')
    _sub(sun, 'cast_shadows', '1')
    _sub(sun, 'diffuse', '0.85 0.84 0.80 1')
    _sub(sun, 'specular', '0.15 0.15 0.15 1')
    _sub(sun, 'direction', _numbers(*SUN_DIRECTION))

    x0, y0, x1, y1 = scenario.bounds()
    ground = _sub(world, 'model', name='ground')
    _sub(ground, 'static', '1')
    _sub(ground, 'pose', _numbers(0.5 * (x0 + x1), 0.5 * (y0 + y1), 0.0, 0, 0, 0))
    link = _sub(ground, 'link', name='link')
    for kind in ('collision', 'visual'):
        element = _sub(link, kind, name=f'ground_{kind}')
        if kind == 'visual':
            _sub(element, 'cast_shadows', '0')
        plane = _sub(_sub(element, 'geometry'), 'plane')
        _sub(plane, 'normal', '0 0 1')
        _sub(plane, 'size', '600 600')
        if kind == 'visual':
            _script_material(element, 'CurbSim/GrassGround')

    road = _sub(world, 'model', name='road')
    _sub(road, 'static', '1')
    link = _sub(road, 'link', name='link')
    for name in (n for n in mesh_names if n in SURFACES):
        material, collide = SURFACES[name]
        for kind in ('collision', 'visual') if collide else ('visual',):
            element = _sub(link, kind, name=f'{name}_{kind}')
            if kind == 'visual':
                # Large flat surfaces show shadow acne when they cast shadows.
                _sub(element, 'cast_shadows', '0')
            _sub(_sub(_sub(element, 'geometry'), 'mesh'), 'uri',
                 f'{ASSETS}/meshes/{scenario.name}/{name}.obj')
            if kind == 'visual':
                _script_material(element, material)

    if scenery:
        model = _sub(world, 'model', name='scenery')
        _sub(model, 'static', '1')
        link = _sub(model, 'link', name='link')
        for item in scenery:
            x, y, z, yaw = item['pose']
            kinds = [kind for kind, wanted in (('collision', item['collide']),
                                               ('visual', not item['facade'])) if wanted]
            for kind in kinds:
                element = _sub(link, kind, name=f"{item['name']}_{kind}")
                _sub(element, 'pose', _numbers(x, y, z, item.get('roll', 0), 0, yaw))
                geometry = _sub(_sub(element, 'geometry'), item['shape'])
                if item['shape'] == 'box':
                    _sub(geometry, 'size', _numbers(*item['size']))
                elif item['shape'] == 'cylinder':
                    _sub(geometry, 'radius', _numbers(item['size'][0]))
                    _sub(geometry, 'length', _numbers(item['size'][1]))
                else:
                    _sub(geometry, 'radius', _numbers(item['size'][0]))
                if kind == 'visual':
                    colour = _numbers(*(float(c) for c in item['colour']), 1)
                    material = _sub(element, 'material')
                    _sub(material, 'ambient', colour)
                    _sub(material, 'diffuse', colour)
                    _sub(material, 'specular', '0.05 0.05 0.05 1')
        for name in (n for n in mesh_names if n in FACADES):
            element = _sub(link, 'visual', name=f'{name}_visual')
            _sub(_sub(_sub(element, 'geometry'), 'mesh'), 'uri',
                 f'{ASSETS}/meshes/{scenario.name}/{name}.obj')
            _script_material(element, FACADES[name])

    ET.indent(sdf, space='  ')
    return '<?xml version="1.0"?>\n' + ET.tostring(sdf, encoding='unicode') + '\n'


def write_world(scenario, package_dir):
    """
    Writes worlds/<name>.world and models/curb_sim_assets/meshes/<name>/*.obj
    of a scenario under package_dir. Returns the paths written.
    """
    scenery = build_scenery(scenario) + build_objects(scenario)
    meshes = {**RoadMesher(scenario).build(), **facade_meshes(scenery)}
    mesh_dir = os.path.join(package_dir, 'models', 'curb_sim_assets', 'meshes', scenario.name)
    os.makedirs(mesh_dir, exist_ok=True)
    for stale in os.listdir(mesh_dir):
        if stale.endswith('.obj'):
            os.remove(os.path.join(mesh_dir, stale))
    written = []
    for name, mesh in meshes.items():
        path = os.path.join(mesh_dir, f'{name}.obj')
        mesh.write(path, f'{name} of the curb_sim scenario {scenario.name} '
                         '(generated by scripts/make_worlds.py)')
        written.append(path)
    world_dir = os.path.join(package_dir, 'worlds')
    os.makedirs(world_dir, exist_ok=True)
    path = os.path.join(world_dir, f'{scenario.name}.world')
    with open(path, 'w', encoding='utf-8') as out:
        out.write(world_sdf(scenario, list(meshes), scenery))
    written.append(path)
    return written
