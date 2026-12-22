"""
Things that stand beside a curb: trees, lamps, benches, bins, cones, parked cars.

An object of a scenario is an entry [kind, s, behind] or [kind, s, behind, yaw]
of its list "objects": its centre is at arc length s, `behind` metres behind
the curb line (negative: on the road), turned by yaw degrees from the direction
of the road. Unlike the random scenery of world_builder, which keeps clear of
the crop window of the detector, objects are there to be seen by the LiDAR next
to the curb.

An object is made of primitives like those of world_builder.build_scenery.
"""

import math

WOOD, TRUNK, METAL = (0.52, 0.36, 0.21), (0.36, 0.26, 0.17), (0.22, 0.23, 0.25)
LEAVES, HEDGE = (0.22, 0.42, 0.18), (0.18, 0.34, 0.15)
LAMP, WHITE, ORANGE = (0.95, 0.93, 0.80), (0.92, 0.92, 0.90), (0.93, 0.40, 0.08)
BIN, LID, RUBBER = (0.09, 0.27, 0.19), (0.05, 0.12, 0.09), (0.06, 0.06, 0.07)
PAINT, GLASS, IRON = (0.68, 0.71, 0.74), (0.10, 0.13, 0.17), (0.30, 0.29, 0.28)

#: Length and width of a parked car [m].
CAR_LENGTH, CAR_WIDTH = 4.2, 1.75


class _Parts:
    """Primitives of an object in its own frame: x along its length, z = 0 on the ground."""

    def __init__(self):
        self.parts = []

    def box(self, size, x, y, bottom, colour, collide=True):
        self.parts.append(('box', size, x, y, bottom + 0.5 * size[2], 0.0, colour, collide))

    def cylinder(self, radius, height, x, y, bottom, colour, collide=True):
        self.parts.append(('cylinder', (radius, height), x, y, bottom + 0.5 * height, 0.0,
                           colour, collide))

    def wheel(self, radius, width, x, y, colour):
        """Upright wheel whose axle runs across the object."""
        self.parts.append(('cylinder', (radius, width), x, y, radius, 0.5 * math.pi, colour, True))

    def sphere(self, radius, x, y, z, colour, collide=True):
        self.parts.append(('sphere', (radius,), x, y, z, 0.0, colour, collide))


def _tree(p):
    p.cylinder(0.14, 2.3, 0.0, 0.0, 0.0, TRUNK)
    p.sphere(1.25, 0.0, 0.0, 2.95, LEAVES, collide=False)
    p.sphere(0.85, 0.75, 0.35, 2.75, tuple(1.1 * c for c in LEAVES), collide=False)
    p.sphere(0.80, -0.65, -0.35, 3.15, tuple(0.9 * c for c in LEAVES), collide=False)


def _lamp(p):
    p.cylinder(0.12, 0.35, 0.0, 0.0, 0.0, METAL)
    p.cylinder(0.06, 5.2, 0.0, 0.0, 0.35, METAL)
    p.box((0.07, 1.5, 0.07), 0.0, -0.7, 5.5, METAL, collide=False)
    p.box((0.22, 0.55, 0.09), 0.0, -1.45, 5.44, LAMP, collide=False)


def _bench(p):
    for x in (-0.65, 0.65):
        p.box((0.07, 0.42, 0.42), x, 0.0, 0.0, METAL)
    p.box((1.6, 0.44, 0.05), 0.0, 0.0, 0.42, WOOD)
    p.box((1.6, 0.05, 0.38), 0.0, 0.20, 0.50, WOOD)


def _bin(p):
    p.cylinder(0.25, 0.85, 0.0, 0.0, 0.0, BIN)
    p.cylinder(0.27, 0.08, 0.0, 0.0, 0.85, LID)


def _dumpster(p):
    p.box((1.7, 0.9, 1.0), 0.0, 0.0, 0.08, BIN)
    p.box((1.78, 0.98, 0.10), 0.0, 0.0, 1.08, LID)
    for x in (-0.65, 0.65):
        for y in (-0.32, 0.32):
            p.box((0.14, 0.08, 0.08), x, y, 0.0, RUBBER)


def _cone(p):
    p.box((0.36, 0.36, 0.04), 0.0, 0.0, 0.0, RUBBER)
    for i, colour in enumerate((ORANGE, ORANGE, WHITE, ORANGE, WHITE, ORANGE)):
        p.cylinder(0.135 - 0.019 * i, 0.105, 0.0, 0.0, 0.04 + 0.105 * i, colour)


def _barrier(p):
    """A single piece of a road divider of plastic."""
    p.box((1.3, 0.44, 0.25), 0.0, 0.0, 0.0, ORANGE)
    p.box((1.3, 0.26, 0.60), 0.0, 0.0, 0.25, ORANGE)
    p.box((1.31, 0.27, 0.12), 0.0, 0.0, 0.58, WHITE)


def _bush(p):
    p.sphere(0.38, 0.0, 0.0, 0.22, HEDGE)
    p.sphere(0.30, 0.38, 0.05, 0.18, LEAVES)
    p.sphere(0.31, -0.36, 0.06, 0.18, LEAVES)


def _manhole(p):
    p.cylinder(0.33, 0.015, 0.0, 0.0, 0.0, IRON)
    p.cylinder(0.27, 0.005, 0.0, 0.0, 0.015, tuple(0.8 * c for c in IRON))


def _grate(p):
    p.box((0.55, 0.36, 0.012), 0.0, 0.0, 0.0, IRON)
    for i in range(7):
        p.box((0.03, 0.30, 0.004), -0.21 + 0.07 * i, 0.0, 0.012, RUBBER, collide=False)


def _car(p):
    p.box((CAR_LENGTH, CAR_WIDTH, 0.52), 0.0, 0.0, 0.22, PAINT)
    p.box((2.30, CAR_WIDTH - 0.20, 0.46), -0.25, 0.0, 0.74, GLASS)
    p.box((1.90, CAR_WIDTH - 0.24, 0.06), -0.25, 0.0, 1.20, PAINT)
    p.box((0.05, CAR_WIDTH - 0.30, 0.12), 0.5 * CAR_LENGTH, 0.0, 0.50, LAMP, collide=False)
    p.box((0.05, CAR_WIDTH - 0.30, 0.10), -0.5 * CAR_LENGTH, 0.0, 0.52, (0.55, 0.06, 0.05),
          collide=False)
    for x in (-1.25, 1.30):
        for y in (-0.5 * CAR_WIDTH + 0.10, 0.5 * CAR_WIDTH - 0.10):
            p.wheel(0.31, 0.20, x, y, RUBBER)


KINDS = {'tree': _tree, 'lamp': _lamp, 'bench': _bench, 'bin': _bin, 'dumpster': _dumpster,
         'cone': _cone, 'barrier': _barrier, 'bush': _bush, 'manhole': _manhole, 'grate': _grate,
         'car': _car}


def _straddle(parts, behind, height):
    """
    The parts of a car whose left wheels stand on a curb of this height: turned
    about the line on which its right wheels touch the road.
    """
    half_track = 0.5 * CAR_WIDTH - 0.10
    if not -half_track < behind < half_track:
        return parts
    tilt = math.asin(min(height / (2.0 * half_track), 1.0))
    c, s = math.cos(tilt), math.sin(tilt)
    return [(shape, size, x, (y + half_track) * c - z * s - half_track,
             (y + half_track) * s + z * c, roll + tilt, colour, collide)
            for shape, size, x, y, z, roll, colour, collide in parts]


def build_objects(scenario):
    """The objects of a scenario as a list of primitives, see world_builder.build_scenery."""
    items = []
    for number, (kind, s, behind, yaw_deg) in enumerate(scenario.objects):
        parts = _Parts()
        KINDS[kind](parts)
        x0, y0 = scenario.route.point(s, behind)
        yaw = scenario.route.pose(s)[2] + math.radians(yaw_deg)
        road, pavement = scenario.profile['road_top'], scenario.pavement_height(s)
        ground = pavement if behind > 0.0 and not scenario.in_gap(s) else road
        parts = parts.parts
        if kind == 'car' and abs(behind) < 0.5 * CAR_WIDTH:
            ground = road
            parts = _straddle(parts, behind, pavement - road)
        for index, (shape, size, x, y, z, roll, colour, collide) in enumerate(parts):
            items.append({
                'name': f'{kind}_{number}_{index}', 'shape': shape, 'size': size,
                'pose': (x0 + x * math.cos(yaw) - y * math.sin(yaw),
                         y0 + x * math.sin(yaw) + y * math.cos(yaw), ground + z, yaw),
                'roll': roll, 'colour': colour, 'collide': collide, 'facade': None})
    return items
