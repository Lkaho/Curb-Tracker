# Data behind the figures

One directory per run, written by `curb_sim/scripts/evaluate_run.py` from the recorded bag of the run and the scenario file. All runs use the shipped configuration.

The reference of every quantity is the curb line of the scenario file and the vehicle pose that Gazebo reports. Lengths are in metres, angles in radians unless the name says `_deg`, times in seconds of simulation time since the start of the run. `s` is the distance along the curb line.

| File | One row per | Columns |
|---|---|---|
| `series.csv` | ground-truth pose sample | `t`, `s`, `x`, `y`, `yaw`: pose of the vehicle centre in the world. `distance`: to the curb line. `lateral_error`: `distance` − 0.8 m, positive = too far from the curb. `heading_error`: yaw minus the direction of the curb line at the closest point. `clearance`: smallest distance of the vehicle outline to the raised roadside, negative = over the curb. `speed`, `yaw_rate`: of the vehicle, as the simulator reports them. `cmd_speed`, `cmd_yaw_rate`: latest command of the controller. `curvature`: of the curb line at `s`. `in_window`: 1 inside the evaluation window. |
| `detection.csv` | published curb line (`/tracking_path`, 2 Hz) | `points`: number of points of the line. `bias`, `rms`, `max_abs`: signed distance of the points from the true curb line (positive = behind the true curb, away from the road). `lookahead`: how far ahead of the vehicle the line reaches. |
| `selection.csv` | detection frame | `candidates`: curb cells of the frame. `points`: cells of the cluster that was kept. `offset_mean`, `offset_min`, `offset_max`: signed distance of those cells from the true curb line, before anything is fitted or tracked. |
| `summary.yaml` | run | The numbers of the tables, taken over the evaluation window: from 10 m after the start until the goal of the scenario. |

`curb_sim/curb_sim_tools/metrics.py` holds the exact definitions; the top-level README shows how to produce these files for a new run.
