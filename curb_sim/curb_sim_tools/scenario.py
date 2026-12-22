"""
Test scenarios of curb_sim: a road along a curb line, where the vehicle starts
and how far it has to follow the curb.

A scenario is a YAML file (scenarios/<name>.yaml of the package):

  title: S-curve                 # shown in videos and tables
  description: >                 # one or two sentences
    ...
  route:                         # road-side edge of the left curb, from (0, 0)
    - [line, 15]                 #   towards +x: [line, length m] and
    - [arc, 25, 45]              #   [arc, radius m, angle deg], left positive
  closed: false                  # the route is a loop
  gaps: [[20, 22]]               # openings of the left curb: [from, to] m
  spawn_s: 3.0                   # where the vehicle starts along the route [m]
  goal_s: 60.0                   # the run is complete at this arc length [m];
                                 #   more than one lap on a closed route
  duration: 75.0                 # simulated seconds to record
  profile: {road_width: 7.0}     # cross-section, see PROFILE
  scenery: {seed: 1}             # see world_builder.build_scenery
  heights: [[20, 0.15], [40, 0.30]]     # height of the left curb above the road:
                                 #   [s m, height m], linear in between and
                                 #   constant before the first and after the last
  shapes: [[0, square], [30, rounded]]  # cross-section of the left curb from s
                                 #   on, see world_builder.CURB_SHAPES
  dividers: [[50, 70]]           # road dividers on the curb line: [from, to] m
  objects: [[bench, 25, 0.5]]    # things beside the curb, see objects.py
  ground: {grass_relief: 0.05}   # uneven surfaces, see GROUND

The world file of a scenario is generated from it by scripts/make_worlds.py and
the evaluation takes the true curb line from it, so both always agree.
"""

from dataclasses import dataclass, field
import math
import os

from curb_sim_tools.geometry import Route
from curb_sim_tools.objects import CAR_LENGTH, CAR_WIDTH, KINDS

#: Distance of the vehicle centre from the curb line at the start [m]: 0.15 m
#: closer than the controller wants it, so that every run starts with an error.
SPAWN_OFFSET = 0.65

#: Distance from the curb line that mpc_controller keeps [m] (hard-coded there).
TARGET_DISTANCE = 0.8

#: Cross-section of the road [m]; "profile" of a scenario overrides entries.
PROFILE = {
    'road_top': 0.02,        # road surface above the ground plane; the vehicle spawns on it
    'road_width': 7.0,       # between the two curb lines
    'curb_height': 0.15,     # curb top above the road surface
    'curb_width': 0.30,
    'sidewalk_width': 2.0,
    'verge_width': 3.7,      # raised grass behind the pavement
    'pavement_drop': 0.0,    # pavement and verge below the curb top: with a drop
                             #   the curb is a kerbstone with a second edge behind it
}

#: Uneven ground; "ground" of a scenario overrides entries.
GROUND = {
    'tile_size': 0.0,        # the road is paved with square tiles of this size [m] ...
    'tile_relief': 0.0,      # ... that lie up to this much above or below road_top [m]
    'grass_relief': 0.0,     # grass instead of a pavement behind the left curb, up to
                             #   this much above or below it [m]
}

#: Cross-sections of the curb: square; battered (the face leans back 1:4);
#: splayed (the upper edge is cut at 45 deg); rounded (the upper edge is round).
CURB_SHAPES = ('square', 'battered', 'splayed', 'rounded')
#: Height of a road divider above the road [m].
DIVIDER_HEIGHT = 0.81


@dataclass
class Scenario:
    name: str
    title: str
    description: str
    segments: list
    closed: bool = False
    gaps: list = field(default_factory=list)
    spawn_s: float = 3.0
    goal_s: float = 0.0
    duration: float = 60.0
    profile: dict = field(default_factory=dict)
    scenery: dict = field(default_factory=dict)
    heights: list = field(default_factory=list)
    shapes: list = field(default_factory=list)
    dividers: list = field(default_factory=list)
    objects: list = field(default_factory=list)
    ground: dict = field(default_factory=dict)

    def __post_init__(self):
        self.segments = [tuple(segment) for segment in self.segments]
        self.gaps = [(float(a), float(b)) for a, b in self.gaps]
        unknown = set(self.profile) - set(PROFILE)
        if unknown:
            raise ValueError(f'{self.name}: unknown profile entries {sorted(unknown)}')
        self.profile = {**PROFILE, **self.profile}
        if not 0.0 <= self.profile['pavement_drop'] <= self.profile['curb_height']:
            raise ValueError(f'{self.name}: pavement_drop must be in [0, curb_height]')
        self.route = Route(self.segments, closed=self.closed)
        if not self.goal_s:
            self.goal_s = self.route.length
        if not 0.0 <= self.spawn_s < self.goal_s:
            raise ValueError(f'{self.name}: spawn_s must be in [0, goal_s)')
        if not self.closed and self.goal_s > self.route.length:
            raise ValueError(f'{self.name}: goal_s is beyond the end of the route')
        for a, b in self.gaps:
            if not 0.0 < a < b < self.route.length:
                raise ValueError(f'{self.name}: gap [{a}, {b}] is not inside the route')
        for (_, b), (a, _) in zip(self.gaps, self.gaps[1:]):
            if a <= b:
                raise ValueError(f'{self.name}: gaps must be sorted and must not overlap')
        self._check_curb()

    def _check_curb(self):
        """Checks and completes heights, shapes, dividers, objects and ground."""
        self.heights = [(float(s), float(h)) for s, h in self.heights]
        self.shapes = [(float(s), str(shape)) for s, shape in self.shapes]
        self.dividers = [(float(a), float(b)) for a, b in self.dividers]
        self.objects = [(str(o[0]), float(o[1]), float(o[2]), float(o[3]) if len(o) > 3 else 0.0)
                        for o in self.objects]
        for name in ('heights', 'shapes'):
            positions = [entry[0] for entry in getattr(self, name)]
            if any(b <= a for a, b in zip(positions, positions[1:])):
                raise ValueError(f'{self.name}: {name} must be sorted by arc length')
        if any(h < self.profile['pavement_drop'] for _, h in self.heights):
            raise ValueError(f'{self.name}: heights must not be below pavement_drop')
        unknown = {shape for _, shape in self.shapes} - set(CURB_SHAPES)
        if unknown:
            raise ValueError(f'{self.name}: unknown curb shapes {sorted(unknown)}')
        for (a, b), after in zip(self.dividers, self.dividers[1:] + [(math.inf, math.inf)]):
            if not 0.0 <= a < b <= self.route.length or after[0] <= b:
                raise ValueError(f'{self.name}: dividers must be sorted, must not overlap and '
                                 'must be inside the route')
            if any(gap[0] < b and a < gap[1] for gap in self.gaps):
                raise ValueError(f'{self.name}: a divider must not cross a gap')
        unknown = {entry[0] for entry in self.objects} - set(KINDS)
        if unknown:
            raise ValueError(f'{self.name}: unknown objects {sorted(unknown)}')
        unknown = set(self.ground) - set(GROUND)
        if unknown:
            raise ValueError(f'{self.name}: unknown ground entries {sorted(unknown)}')
        self.ground = {**GROUND, **self.ground}
        if not 0.0 <= self.ground['tile_relief'] < self.profile['road_top']:
            raise ValueError(f'{self.name}: tile_relief must be in [0, road_top)')

    @property
    def curb_top(self):
        """Height of the curb top above the ground plane [m]."""
        return self.profile['road_top'] + self.profile['curb_height']

    @property
    def pavement_top(self):
        """Height of the pavement and the verge above the ground plane [m]."""
        return self.curb_top - self.profile['pavement_drop']

    def curb_height(self, s):
        """Height of the left curb above the road at arc length s [m]."""
        if not self.heights:
            return self.profile['curb_height']
        for (s0, h0), (s1, h1) in zip(self.heights, self.heights[1:]):
            if s0 <= s <= s1:
                return h0 + (h1 - h0) * (s - s0) / (s1 - s0)
        return self.heights[0][1] if s < self.heights[0][0] else self.heights[-1][1]

    def curb_shape(self, s):
        """Cross-section of the left curb at arc length s, one of CURB_SHAPES."""
        return next((shape for start, shape in reversed(self.shapes) if s >= start), 'square')

    def pavement_height(self, s):
        """Height of the left pavement and verge above the ground plane at arc length s [m]."""
        return self.profile['road_top'] + self.curb_height(s) - self.profile['pavement_drop']

    def in_divider(self, s):
        """True if a road divider stands on the curb line at arc length s."""
        s = s % self.route.length if self.closed else s
        return any(a <= s <= b for a, b in self.dividers)

    def parked_cars(self):
        """
        Cars parked along the curb as (from, to, near, far): arc lengths of
        their ends and lateral offsets of their sides from the curb line [m]
        (negative: on the road). A car with two wheels on the pavement leans
        up to 0.08 m further over the road than that.
        """
        return [(s - 0.5 * CAR_LENGTH, s + 0.5 * CAR_LENGTH, behind + 0.5 * CAR_WIDTH,
                 behind - 0.5 * CAR_WIDTH)
                for kind, s, behind, _ in self.objects if kind == 'car']

    def spawn_pose(self):
        """World pose (x, y, yaw) of base_footprint at the start."""
        x, y = self.route.point(self.spawn_s, -SPAWN_OFFSET)
        return x, y, self.route.pose(self.spawn_s)[2]

    def curb_line(self, step=0.05):
        """True curb line (road-side edge of the left curb) as a CurbLine."""
        return self.route.line(0.0, step)

    def in_gap(self, s):
        """True if the left curb is open at arc length s."""
        s = s % self.route.length if self.closed else s
        return any(a <= s <= b for a, b in self.gaps)

    def bounds(self, margin=0.0):
        """(x min, y min, x max, y max) of the road and both roadsides."""
        left = (self.profile['curb_width'] + self.profile['sidewalk_width']
                + self.profile['verge_width'])
        right = -(self.profile['road_width'] + left)
        xs, ys = [], []
        for s in self.route.knots(arc_step=1.0, line_step=5.0):
            for offset in (left, right):
                x, y = self.route.point(s, offset)
                xs.append(x)
                ys.append(y)
        return (min(xs) - margin, min(ys) - margin, max(xs) + margin, max(ys) + margin)


def load_scenario(path):
    """Scenario of a YAML file; its name is the file name without extension."""
    import yaml

    with open(path, encoding='utf-8') as stream:
        data = yaml.safe_load(stream)
    name = os.path.splitext(os.path.basename(path))[0]
    try:
        return Scenario(name=name, title=data['title'],
                        description=' '.join(data.get('description', '').split()),
                        segments=data['route'],
                        **{key: data[key] for key in
                           ('closed', 'gaps', 'spawn_s', 'goal_s', 'duration', 'profile',
                            'scenery', 'heights', 'shapes', 'dividers', 'objects', 'ground')
                           if key in data})
    except KeyError as error:
        raise ValueError(f'{path}: missing entry {error}') from None


def scenario_names(directory):
    """Names of the scenario files of a directory, sorted."""
    return sorted(os.path.splitext(name)[0] for name in os.listdir(directory)
                  if name.endswith('.yaml'))


def find_scenario(name, directory=None):
    """
    Scenario by name or by path of its YAML file.

    directory: where to look for <name>.yaml; default: the scenarios directory
    of the installed package, or of the source tree this module is in.
    """
    if os.path.isfile(name):
        return load_scenario(name)
    for candidate in ([directory] if directory else scenario_directories()):
        path = os.path.join(candidate, f'{name}.yaml')
        if os.path.isfile(path):
            return load_scenario(path)
    raise FileNotFoundError(f'no scenario {name!r}')


def scenario_directories():
    """Existing scenarios directories: the source tree first, then the installed package."""
    found = []
    source = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                          'scenarios')
    if os.path.isdir(source):
        found.append(source)
    try:
        from ament_index_python.packages import get_package_share_directory
        installed = os.path.join(get_package_share_directory('curb_sim'), 'scenarios')
        if os.path.isdir(installed):
            found.append(installed)
    except Exception:  # not in a ROS environment, or the package is not installed
        pass
    return found


def yaw_degrees(yaw):
    """Heading in degrees in (-180, 180], for tables."""
    return math.degrees(math.remainder(yaw, 2.0 * math.pi))
