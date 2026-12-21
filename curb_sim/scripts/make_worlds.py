#!/usr/bin/env python3
"""
Generate the Gazebo worlds of the curb_sim scenarios.

  python3 scripts/make_worlds.py                 # all scenarios of scenarios/
  python3 scripts/make_worlds.py s_curve oval    # some of them
  python3 scripts/make_worlds.py --textures      # also write the textures again

For every scenarios/<name>.yaml this writes worlds/<name>.world and the meshes
models/curb_sim_assets/meshes/<name>/*.obj of the source tree of the package.
The files are committed, so the script only has to be run after a scenario or
the generator (curb_sim_tools/world_builder.py) has changed; build the package
again afterwards. Needs numpy and PyYAML, and Pillow for the textures.
"""

import argparse
import os
import sys

PACKAGE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, PACKAGE)

from curb_sim_tools.scenario import load_scenario, scenario_names  # noqa: E402
from curb_sim_tools.textures import write_textures  # noqa: E402
from curb_sim_tools.world_builder import write_world  # noqa: E402


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('names', nargs='*', help='scenarios to generate (default: all)')
    parser.add_argument('--package', default=PACKAGE,
                        help='source directory of curb_sim (default: the one of this script)')
    parser.add_argument('--textures', action='store_true',
                        help='also write models/curb_sim_assets/materials/textures')
    args = parser.parse_args()

    directory = os.path.join(args.package, 'scenarios')
    for name in args.names or scenario_names(directory):
        scenario = load_scenario(os.path.join(directory, f'{name}.yaml'))
        written = write_world(scenario, args.package)
        x, y, yaw = scenario.spawn_pose()
        print(f'{name}: route {scenario.route.length:.1f} m, spawn ({x:.2f}, {y:.2f}, '
              f'{yaw:.3f} rad), {len(written) - 1} meshes')
    if args.textures:
        paths = write_textures(os.path.join(args.package, 'models', 'curb_sim_assets',
                                            'materials', 'textures'))
        print(f'{len(paths)} textures')


if __name__ == '__main__':
    main()
