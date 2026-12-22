# Curb-Tracker

[![Paper: IEEE T-RO 2025](https://img.shields.io/badge/Paper-IEEE%20T--RO%202025-00629B)](https://doi.org/10.1109/TRO.2025.3608695)
[![Video: real-world experiments](https://img.shields.io/badge/Video-real--world%20experiments-FF0000?logo=youtube&logoColor=white)](https://youtu.be/i42timTckgU)
![ROS 2 Humble](https://img.shields.io/badge/ROS%202-Humble-22314E?logo=ros&logoColor=white)

**Paper:** [Curb-Tracker: An Integrated Curb Following System for Autonomous Vehicles](https://doi.org/10.1109/TRO.2025.3608695)<br>
Jiahao Liang, Yuanzhe Wang, Guohao Peng, Zhenyu Wu and Danwei Wang, *IEEE Transactions on Robotics*, vol. 41, 2025

<p align="center">
  <a href="docs/media/winding.mp4"><img src="docs/media/hero.webp" width="100%" alt="Curb-Tracker following the curb of a winding road in Gazebo, with the detected curb, the elevation map and the tracking errors"></a><br>
  Closed loop in Gazebo on a winding road: detected curb (orange), target line of the controller (green), elevation map and errors
</p>

Curb-Tracker drives a vehicle along the curb of a road. It finds the curb in a LiDAR elevation map, tracks it over time and follows it at a fixed distance with model predictive contouring control. All it needs is a LiDAR and odometry: no prior map, no lane markings and no global route. This repository contains the detector, the controller and a Gazebo simulation for ROS 2 Humble: see the [demos](#demos), [run them yourself](#running-the-demos) or [use the system on your own vehicle](#using-it-on-your-own-vehicle). If you find this repository helpful in your work or research, please cite it using the [citation](#citation) below.

## Motivation

A road sweeper has to work right next to the curb. Most autonomous sweepers still need a person for that: an operator first drives the vehicle along the curb to record a map and waypoints, and the vehicle then repeats the route at a slow, constant speed. Every new or changed road means another recording. Curb-Tracker needs no such preparation: it finds the curb while driving and plans its motion from what it sees.

Two problems stand in the way:

- **Finding the curb reliably.** Curbs differ in height and shape, and grass, trees and poles stand right behind them. Hand-tuned thresholds break when the road changes, while learned detectors need large labelled datasets and a lot of onboard computing power. Curb-Tracker works on a 2.5D elevation map, which combines many sparse LiDAR scans. It measures the height of the curb when it starts instead of relying on a preset value, and uses the curb it has already tracked to tell the real one from other edges.
- **Driving accurately without being slow.** The vehicle must hold a small distance to the curb without touching it, and still finish the job quickly. Controllers that only minimize the tracking error tend to be slow, and computing a time-optimal trajectory first is too expensive in real time. Curb-Tracker optimizes both at once: the MPCC trades the distance error against the progress along the curb, within the limits of the vehicle.

Lane following does not solve this: it relies on clear, regular lane markings, whereas a curb is irregular and hitting it damages the vehicle.

## How it works

- **Elevation map.** LiDAR scans are fused into a 10 m × 10 m elevation map with 5 cm cells that moves with the vehicle.
- **Curb cells.** The map is split into high and low cells 10 cm below the top of the curb. High cells next to a low one are candidates for the curb.
- **Curb selection.** DBSCAN groups the candidates, and the cluster that agrees with the curb tracked so far is kept, judged by the chamfer distance between the two.
- **Curb tracking.** A robust polynomial fit turns the cluster into a line. Its points update Kalman-filtered tracks that are moved with the vehicle from frame to frame, and a second fit through all tracks gives one smooth curb line at 2 Hz.
- **Curb following.** A model predictive contouring controller (MPCC) follows that line at a distance of 0.8 m. At 20 Hz it plans the next 1.5 s over a kinematic bicycle model within the limits of steering, speed and acceleration, and outputs speed and yaw rate.

## Installation

Tested on Ubuntu 22.04 with ROS 2 Humble and Gazebo Classic 11. Install [ROS 2 Humble](https://docs.ros.org/en/humble/Installation.html), then colcon and rosdep:

```bash
sudo apt install python3-colcon-common-extensions python3-rosdep
```

Build the workspace; rosdep installs everything else, including the QP solver [OSQP](https://osqp.org) (if rosdep has never been used on the machine, run `sudo rosdep init` and `rosdep update` first):

```bash
source /opt/ros/humble/setup.bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone -b ros2 https://github.com/Lkaho/Curb-Tracker.git curb-tracker
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y --rosdistro humble
colcon build --packages-up-to curb_sim --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

[`curb_detection_ros/`](curb_detection_ros) holds the curb detector and tracker, [`mpc_controller/`](mpc_controller) the MPCC and [`curb_sim/`](curb_sim) the simulation with its evaluation and video tools. The parameters are explained in the configuration files: [`curb_detection.yaml`](curb_detection_ros/config/curb_detection.yaml) for the detector and [`config/example`](mpc_controller/config/example) (in Chinese) for the controller.

## Demos

### Real-world experiments

The experiments of the paper, with a Hunter 2.0 on the NTU and SDU campuses: [video](https://youtu.be/i42timTckgU).

### Simulation

A Hunter 2 with a 32-beam LiDAR follows the curb of six roads at 1 m/s, all with the same parameters. The clips run at 2× speed; click one for the full video with the elevation map, the route and the error curves.

<table>
  <tr>
    <td width="50%"><a href="docs/media/straight.mp4"><img src="docs/media/straight.webp" width="100%" alt="Hunter 2 in Gazebo following the curb of a straight road"></a></td>
    <td width="50%"><a href="docs/media/s_curve.mp4"><img src="docs/media/s_curve.webp" width="100%" alt="Hunter 2 in Gazebo following the curb through an S-curve"></a></td>
  </tr>
  <tr>
    <td align="center"><b>Straight road</b></td>
    <td align="center"><b>S-curve</b>: left into right, 25 m radius</td>
  </tr>
  <tr>
    <td width="50%"><a href="docs/media/left_curve.mp4"><img src="docs/media/left_curve.webp" width="100%" alt="Hunter 2 in Gazebo following the curb on the inside of a left curve"></a></td>
    <td width="50%"><a href="docs/media/right_curve.mp4"><img src="docs/media/right_curve.webp" width="100%" alt="Hunter 2 in Gazebo following the curb on the outside of a right curve"></a></td>
  </tr>
  <tr>
    <td align="center"><b>Left curve</b>: 90°, 20 m radius</td>
    <td align="center"><b>Right curve</b>: 90°, 15 m radius</td>
  </tr>
  <tr>
    <td width="50%"><a href="docs/media/winding.mp4"><img src="docs/media/winding.webp" width="100%" alt="Hunter 2 in Gazebo following the curb of a winding road with four bends"></a></td>
    <td width="50%"><a href="docs/media/oval.mp4"><img src="docs/media/oval.webp" width="100%" alt="Hunter 2 in Gazebo driving a full lap around an island"></a></td>
  </tr>
  <tr>
    <td align="center"><b>Winding road</b>: four bends, 9 m to 18 m radius</td>
    <td align="center"><b>Oval circuit</b>: a full lap, 10 m radius</td>
  </tr>
</table>

Errors of these runs against the simulator's ground truth, from 10 m after the start to the goal (one run per road). Lateral error: distance to the true curb minus 0.8 m. Detection error: distance of the detected curb line from the true curb.

| Road | Length<br>[m] | Lateral error<br>RMS / max [cm] | Heading error<br>RMS / max [°] | Detection error<br>RMS / max [cm] |
|---|---:|---:|---:|---:|
| Straight road | 49 | 2.1 / 2.3 | 0.05 / 0.1 | 2.2 / 3.1 |
| S-curve | 48 | 1.0 / 3.0 | 0.36 / 1.7 | 1.2 / 8.1 |
| Left curve | 45 | 1.2 / 3.0 | 0.31 / 1.5 | 1.5 / 7.1 |
| Right curve | 37 | 1.5 / 3.8 | 0.40 / 1.1 | 1.6 / 9.2 |
| Winding road | 96 | 1.1 / 4.6 | 0.48 / 2.5 | 1.3 / 8.5 |
| Oval circuit | 97 | 1.3 / 3.3 | 0.44 / 2.6 | 1.8 / 7.4 |

## Running the demos

Start a road with the Gazebo client and RViz (set the fixed frame of RViz to `odom`):

```bash
ros2 launch curb_sim curb_following.launch.py scenario:=winding gui:=true rviz:=true
```

`scenario` is one of `straight`, `left_curve`, `right_curve`, `s_curve`, `winding` and `oval`. A new road is a new YAML file in `curb_sim/scenarios` (a list of straights and arcs): generate its Gazebo world with `python3 curb_sim/scripts/make_worlds.py`, then build again.

### Recording and evaluation

Record a run; the launch ends by itself at the end of the road. The camera is only needed for the video and needs a display (`Xvfb` on a server):

```bash
ros2 launch curb_sim curb_following.launch.py scenario:=winding \
    record:=true bag:=runs/winding stop_after:=scenario \
    camera:=true camera_rate:=15 frames:=runs/winding_frames
```

Evaluate it against the ground truth, draw the figures and render the video:

```bash
ros2 run curb_sim evaluate_run.py runs/winding --scenario winding --out results/winding
```

```bash
ros2 run curb_sim plot_results.py results --out figures
```

```bash
ros2 run curb_sim render_demo.py runs/winding runs/winding_frames --scenario winding --out winding.mp4
```

The figures and the data of the runs above are in [`docs/results`](docs/results).

### Tests

```bash
env -u ROS_DOMAIN_ID colcon test --packages-select curb_detection_ros mpc_controller curb_sim
```

```bash
colcon test-result --verbose
```

## Using it on your own vehicle

The detector and the controller are two nodes with these interfaces:

| Topic | Type | Direction |
|---|---|---|
| `/elevation_mapping/elevation_map_raw` | `grid_map_msgs/msg/GridMap` with a layer `elevation` | into the detector |
| `/odom` (detector), `/odometry/filtered` (controller) | `nav_msgs/msg/Odometry` | into both |
| TF `map_frame_id` → `base_frame_id` | | into the detector |
| `/tracking_path` | `sensor_msgs/msg/PointCloud2`, the tracked curb line | detector → controller |
| `/cmd_vel` | `geometry_msgs/msg/Twist`: speed and yaw rate | out of the controller |

```bash
ros2 launch curb_detection_ros curb_detection.launch.py \
    config:=/path/to/curb_detection.yaml odom_topic:=/odometry/filtered
```

```bash
ros2 launch mpc_controller run_mpc.launch.py config_file:=/path/to/mpc/config.json
```

- **Elevation map.** Any node that publishes a `grid_map` with an `elevation` layer works, for example [elevation_mapping](https://github.com/ANYbotics/elevation_mapping). Use cells of 5 cm: the position of the curb is only as fine as the cells, and with coarser ones the vehicle visibly follows their steps.
- **Curb side.** The curb is on the left of the vehicle, and the controller keeps 0.8 m to it.
- **Frames.** Set `map_frame_id` of the detector to the frame of the odometry messages.
- **Detector parameters.** [`curb_detection.yaml`](curb_detection_ros/config/curb_detection.yaml): first of all the crop window around the vehicle and the map cell that lies on top of the curb at the start (`curb_reference_row`, `curb_reference_col`), from which the height threshold is taken.
- **Controller parameters.** Vehicle model, cost weights and bounds as JSON. [`curb_sim/config/mpc`](curb_sim/config/mpc) holds the set of the demos, [`mpc_controller/config/example`](mpc_controller/config/example) a template.

## Citation

If you find this work or code useful, please cite:

```bibtex
@article{liang2025curbtracker,
  author  = {Liang, Jiahao and Wang, Yuanzhe and Peng, Guohao and Wu, Zhenyu and Wang, Danwei},
  title   = {Curb-Tracker: An Integrated Curb Following System for Autonomous Vehicles},
  journal = {IEEE Transactions on Robotics},
  year    = {2025},
  volume  = {41},
  pages   = {5491--5510},
  doi     = {10.1109/TRO.2025.3608695}
}
```

## License

No license has been chosen for this repository yet. Third-party code keeps its original license:

- `mpc_controller/` is based on [MPCC](https://github.com/alexliniger/MPCC) by Alexander Liniger, [Apache-2.0](mpc_controller/LICENSE).
- `curb_detection_ros/thirdparty/kdtree/` is [kdtree](https://github.com/jtsiombikas/kdtree) by John Tsiombikas, BSD-3-Clause.
- The Hunter 2 meshes and the world `simple_cross_curb` in `curb_sim/` come from [hunter_sim](https://github.com/imhujinchengsin/hunter_sim); the vehicle parameters are those of AgileX [hunter_ros2](https://github.com/agilexrobotics/hunter_ros2).
