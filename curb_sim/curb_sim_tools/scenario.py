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

The world file of a scenario is generated from it by scripts/make_worlds.py and
the evaluation takes the true curb line from it, so both always agree.
"""

from dataclasses import dataclass, field
import math
import os

from curb_sim_tools.geometry import Route

#: Distance of the vehicle centre from the curb line at the start [m]. The curb
#: reference cell of config/curb_detection_sim.yaml is 0.85 m to the left of the
#: vehicle, so it is then 0.2 m behind the curb line, on the curb.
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

    @property
    def curb_top(self):
        """Height of the curb top above the ground plane [m]."""
        return self.profile['road_top'] + self.profile['curb_height']

    @property
    def pavement_top(self):
        """Height of the pavement and the verge above the ground plane [m]."""
        return self.curb_top - self.profile['pavement_drop']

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
                            'scenery') if key in data})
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
