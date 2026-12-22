#!/usr/bin/env python3
"""
Evaluate a recorded curb_sim run against the ground truth of its scenario.

  ros2 launch curb_sim curb_following.launch.py scenario:=s_curve record:=true bag:=run
  ros2 run curb_sim evaluate_run.py run --scenario s_curve --out results/s_curve

Writes into the output directory
  series.csv      one row per ground-truth sample: time, arc length along the
                  curb, pose, distance to the curb, lateral and heading error,
                  clearance, speed, yaw rate, commands
  detection.csv   one row per /tracking_path message: error of the detected
                  curb against the true one
  selection.csv   one row per frame of the detector: where the cluster that it
                  kept lies relative to the true curb
  summary.yaml    the numbers of the evaluation window
and prints the summary. curb_sim_tools/metrics.py defines every quantity.
scripts/plot_results.py draws the files.
"""

import argparse
import os
import sys

import yaml

from curb_sim_tools.bag import read_bag
from curb_sim_tools.metrics import (DETECTION_COLUMNS, evaluate, SELECTION_COLUMNS,
                                     SERIES_COLUMNS, write_csv)
from curb_sim_tools.scenario import find_scenario


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('bag', help='rosbag2 directory of the run')
    parser.add_argument('--scenario', required=True,
                        help='scenario of the run (name or YAML file)')
    parser.add_argument('--out', help='output directory (default: only print the summary)')
    args = parser.parse_args(argv)

    scenario = find_scenario(args.scenario)
    result = evaluate(read_bag(args.bag, with_maps=False), scenario)
    summary = result['summary']
    if args.out:
        os.makedirs(args.out, exist_ok=True)
        write_csv(os.path.join(args.out, 'series.csv'), SERIES_COLUMNS, result['series'])
        write_csv(os.path.join(args.out, 'detection.csv'), DETECTION_COLUMNS,
                  result['detection'])
        write_csv(os.path.join(args.out, 'selection.csv'), SELECTION_COLUMNS,
                  result['selection'])
        with open(os.path.join(args.out, 'summary.yaml'), 'w', encoding='utf-8') as out:
            yaml.safe_dump(summary, out, sort_keys=False)
    for key, value in summary.items():
        print(f'{key:28s} {value:.4f}' if isinstance(value, float) else f'{key:28s} {value}')
    return 0 if summary['completed'] and not summary.get('lost_curb', True) else 1


if __name__ == '__main__':
    sys.exit(main())
