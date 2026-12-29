# Passivity-based Error-L_2 String Stability Analysis for Vehicle Platoons under Various Information Flow Topologies

## Overview

This repository contains the hardware experiments that validate the error-L2 string stability
results of my master's thesis on a platoon of five 1/10-scale autonomous vehicles
(Traxxas chassis, Jetson Orin Nano, Hokuyo LiDAR, VESC), built on the ForzaETH race stack
(ROS 2 Humble). Each vehicle follows a common track with a pure pursuit steering controller,
while its speed is set by the distributed longitudinal controller of the thesis,
u_i = k Σ_{j∈P_i} (y_j − y_i), using the outputs of its predecessors received over wireless
communication; the first vehicle tracks a user-defined virtual leader. Two cases are tested:
passive vehicles with velocity output under predecessor-following (PF) and
multi-predecessor-following (mPF) topologies, and passivity-short vehicles with position output
under PF and two-predecessor-following (TPF) topologies. The time constant and passivity-shortage
index of each vehicle are identified from measured speed responses, the gains are chosen from the
conditions derived in the thesis, and string stability is evaluated by checking that the L2 norm
of the error e_i = y_{i−1} − y_i does not grow along the platoon.

## What this repository adds

The code is the ForzaETH race stack without the parts the platoon does not use (MPC, follow-the-gap,
overtaking, cameras), plus the following:

| Part | Location | Role |
|---|---|---|
| Platoon controller | [`controller/controller/pltn.py`](controller/controller/pltn.py) | Control law of the thesis for passive and passivity-short vehicles, reference of the virtual leader, run states. Plain Python without ROS, shared by the vehicles and the offline checks. |
| `PLTN` controller mode | [`controller/controller/controller_manager.py`](controller/controller/controller_manager.py) | Runs `pltn.py` at 40 Hz on each vehicle: pure pursuit steers, `pltn.py` sets the speed. Publishes the vehicle's output and subscribes to its predecessors. |
| Platoon bridge | [`utilities/nodes/car_to_car_sync/car_to_car_sync/platoon_bridge.py`](utilities/nodes/car_to_car_sync/car_to_car_sync/platoon_bridge.py) | Copies the `/platoon/*` topics between the ROS domains of the vehicles and the base station. |
| Router script | [`stack_master/scripts/run_zenoh.sh`](stack_master/scripts/run_zenoh.sh) | Starts the rmw_zenoh router of a machine and connects it to the other machines. |
| Experiment parameters | `stack_master/config/JETn/pltn_params.yaml` | Vehicle index, topology, gains, identified vehicle model, reference, safety limits. |
| Offline checks | [`platooning/`](platooning/) | Checks of the controller and of the gain conditions without the vehicles. |
| Run analysis | [`platooning/analyze_bag.py`](platooning/analyze_bag.py) | ‖e_i‖ of every vehicle, string stability check and figure of a run recorded on the base station. |

The five vehicles are called JET1–JET5 in the code. JETn is vehicle n of the thesis and uses the
configuration folder `stack_master/config/JETn`.

## Control

Vehicle i receives the outputs y_j of its m nearest predecessors and computes

```math
u_i = k \sum_{j \in P_i} (y_j - y_i), \qquad P_i = \{\max(0,\, i-m), \dots, i-1\}
```

with m = 1 for PF, m = 2 for TPF and general m for mPF. Vehicle 0 is the virtual leader: vehicle 1
generates its output y_0 from the reference in `pltn_params.yaml` and publishes it for the others.

The VESC runs the speed loop of each vehicle, modeled as a first-order lag from the speed command,
with the time constant τ and the DC gain g identified per vehicle:

```math
v_i = \frac{g}{\tau s + 1}\, v_{\mathrm{cmd},i}
```

`pltn.py` turns u_i into the speed command so that the map from u_i to y_i is the one analyzed in the
thesis:

| | `scheme: passive` (Chapter 3) | `scheme: passivity_short` (Chapter 4) |
|---|---|---|
| Output y_i | speed v_i | position p_i |
| Speed command | v_cmd = (α u_i + β ∫u_i) / g | v_cmd = ∫(u_i − k_v v_i) |
| u_i → y_i | (αs + β) / (s(τs + 1)) | g / (s(τs² + s + g k_v)) |
| Gain condition | α ≥ βτ (Lemma 3), any k > 0 | PF: k ≤ 1/ε (Theorem 3), TPF: k ≤ 1/(2ε) (Theorem 4), ε from eq. (35) |
| Topologies | PF (Theorem 1), mPF (Theorem 2) | PF, TPF |
| Reference y_0 | speed ramp from 0 to 2.5 m/s in 10 s, 3.0 m/s from 10 s to 20 s, then 2.5 m/s (Section 3.3.3, scaled by `ref_scale: 0.1`) | 2.0 m/s cruise with a sinusoidal position perturbation of 0.2 m at 3π/5 rad/s from 10 s to 20 s (Section 4.3.2, 1/10 of the thesis values) |

Under the gain condition, ‖e_i‖ does not grow along the platoon; for passive mPF it is even bounded
by ‖e_1‖/m. The controller checks the condition when it loads its parameters and logs a warning if it
is violated.

Each vehicle measures p_i as the distance traveled since the start, from its Frenet coordinate s along
the track, and v_i from its state estimate. The analysis assumes zero initial conditions, so every run
starts from standstill. A controller waits in `IDLE` until the start command. It then stands still in
`ARMED` for 0.5 s, until the distances that all vehicles have reset to zero have reached the others, and
drives in `RUN`. It switches to `STOP`

- on the stop command, or when the output of a predecessor is older than `predecessor_timeout`,
  decelerating at `stop_decel` to standstill;
- when the local waypoints are lost, or when the odometry of the EKF (`/state_estimation/odom`) is older
  than 0.3 s, with the speed command at zero at once, so that only the actuation manager limits the
  deceleration.

Only a new start command leaves `STOP`. The speed command is limited to [0, `v_cmd_max`], and the
controller warns when it saturates, because the run then leaves the linear model.

```mermaid
flowchart LR
    pred["Outputs of the predecessors<br/>/platoon/veh{j}/state"] --> cm
    est["State estimation<br/>Frenet s, speed"] --> cm
    plan["Local planner<br/>waypoints"] --> cm
    cm["controller_manager, PLTN mode, 40 Hz<br/>steering: pure pursuit<br/>speed: pltn.py"] -->|"/drive"| am["actuation_manager<br/>RB deadman, 2.5 m/s² limit"]
    am --> vesc["ackermann_to_vesc<br/>VESC speed loop"]
```

## Communication

All vehicles run the same stack with the same topic names (`/scan`, `/drive`, `/tf`, …), so every
machine has its own ROS domain and only the platoon topics cross between them.

| Machine | `ROS_DOMAIN_ID` | `RACECAR_VERSION` | Its zenoh router connects to |
|---|---|---|---|
| Base station | 40 | – | – |
| Vehicle 1 | 41 | `JET1` | base station |
| Vehicle 2 | 42 | `JET2` | base station, JET1 |
| Vehicle 3 | 43 | `JET3` | base station, JET1, JET2 |
| Vehicle 4 | 44 | `JET4` | base station, JET1–JET3 |
| Vehicle 5 | 45 | `JET5` | base station, JET1–JET4 |

With rmw_zenoh, each node connects to the zenoh router of its own machine, and the routers carry the
traffic between machines. The domain ID is part of every key, so connected routers keep the domains
apart. `platoon_bridge` runs on every machine, subscribes to the domains it needs through the routers
and republishes the messages in its own domain, so each message crosses exactly one bridge:

- vehicle i (`role:=car`): `/platoon/veh{j}/state` of every vehicle j < i from that vehicle's domain
  (`veh0` from vehicle 1), and `/platoon/start` from the base station;
- base station (`role:=base`): all `/platoon/veh{i}/…` topics, so that one bag holds the whole platoon
  on one clock.

```mermaid
flowchart LR
    base["Base station<br/>domain 40"]
    subgraph vehicles["Vehicle i runs in domain 40 + i"]
        v1["Vehicle 1"] -->|"y0, y1"| v2["Vehicle 2"]
        v1 -->|"y0, y1"| v3["Vehicle 3"]
        v2 -->|"y2"| v3
    end
    base -->|"/platoon/start"| vehicles
    vehicles -->|"/platoon/veh*"| base
```

Vehicles 4 and 5 receive the outputs of all vehicles ahead of them in the same way. Each controller
subscribes to all of them, so that `num_predecessors` can change without a restart, and uses the last m.

| Topic | Type | Publisher | Content |
|---|---|---|---|
| `/platoon/veh0/state` | `geometry_msgs/Vector3Stamped` | vehicle 1 | virtual leader: x = p_0 [m], y = v_0 [m/s] |
| `/platoon/veh{i}/state` | `geometry_msgs/Vector3Stamped` | vehicle i | x = p_i, distance traveled since the start [m]; y = v_i [m/s] |
| `/platoon/veh{i}/control` | `geometry_msgs/Vector3Stamped` | vehicle i | x = u_i; y = speed command [m/s]; z = e_i = y_{i−1} − y_i |
| `/platoon/veh{i}/e_l2` | `std_msgs/Float64` | vehicle i | ‖e_i‖ over [0, t] |
| `/platoon/start` | `std_msgs/Bool` | base station | true: start from standstill; false: stop |

The clocks of the vehicles are not synchronized: a vehicle stamps a received output with its own clock,
and `predecessor_timeout` counts from that stamp.

## Setup

Ubuntu 22.04 with ROS 2 Humble (`ros-humble-desktop` and `ros-dev-tools`), on the vehicles and on the
base station. The code expects this repository in `src/Error-L2-SS` of the workspace, so do not rename
the folder, and the scripts expect the workspace to be `~/ws`. Run the commands in this order:

```bash
mkdir -p ~/ws/src && cd ~/ws/src
git clone https://github.com/jeongxhj/Error-L2-SS.git
cd Error-L2-SS/.setup
xargs sudo apt-get install -y < requirement_linux.txt   # ROS packages (rmw_zenoh, Cartographer, ...) and tools
pip3 install -r requirement_python.txt                   # pinned Python dependencies
bash install_global_planner.sh                           # global trajectory optimization, used by the global planner
bash install_simulator.sh                                # f1tenth_gym, only for the simulator
source /opt/ros/humble/setup.bash
cd ~/ws && colcon build --symlink-install
```

`install_global_planner.sh` installs `trajectory-planning-helpers` without its dependencies, because it
asks for a version of `quadprog` that does not work with Python 3.10. Do not add it to
`requirement_python.txt`; that `pip check` reports the mismatch is expected.

`install_torch.sh` installs PyTorch, which only the on-track tire identification
(`system_identification/lateral/on_track_sysid`) needs.

On the vehicles, give the user access to the serial port of the VESC, then log out and in again:

```bash
sudo usermod -aG dialout $USER
```

Environment of every machine, for example in `~/.bashrc`:

```bash
source /opt/ros/humble/setup.bash
source ~/ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_zenoh_cpp
export RACECAR_VERSION=JET1   # JETn on vehicle n, not needed on the base station
export ROS_DOMAIN_ID=41       # 40 + n on vehicle n, 40 on the base station
```

`RACECAR_VERSION` selects the configuration folder. `vehicle_index` in its `pltn_params.yaml` must be n,
and `platoon_bridge` refuses to start when `ROS_DOMAIN_ID` is not 40 + `vehicle_index`.

## Running an experiment

### 1. Map and trajectory (once per track)

On one vehicle, start mapping and drive the track with the joystick (hold LB):

```bash
ros2 launch stack_master mapping_launch.xml map_name:=<map>
```

Press `y` in that terminal, or the button of the plot window, to save the map to
`stack_master/maps/<map>`. If that folder already exists, it is first moved to
`stack_master/maps/<map>_backup_<date>_<time>`. Then compute the global trajectory that pure pursuit
follows:

```bash
ros2 launch stack_master planner_launch.xml map_name:=<map>   # headless:=true without a display
```

With a display, two sector editors open, for the speed and for the overtaking sectors; close each with
its `Done` button. Overtaking is not used, but `base_system_launch.xml` needs both files. The launch
writes `global_waypoints.json` and the sector files into the map folder and rebuilds `stack_master`, but
without `--symlink-install`, so the installed configuration files become copies. Rebuild it in `~/ws`
afterwards, so that later edits of `pltn_params.yaml` take effect:

```bash
colcon build --symlink-install --packages-select stack_master
```

Copy the map folder to the other vehicles and rebuild `stack_master` there in the same way, because
maps are installed at build time.

### 2. Calibration of each vehicle

JET2–JET5 were copied from JET1. The values that depend on the individual vehicle are marked
`# JET1 value` in their configuration files (car model, sensor positions, servo offset and limits,
steering limits, IMU gyro bias, joystick scale). Calibrate them as described in
[`stack_master/config/JET1/README.md`](stack_master/config/JET1/README.md) (in Korean).

Then identify τ and g of each vehicle and enter them in its `pltn_params.yaml`: `analyze_bag.py` fits
them to every vehicle of a recorded run (see [5. Analysis](#5-analysis)). The files still hold the
simulation values of the thesis (τ = 0.2 s, g = 1).

### 3. Launch

On each vehicle, in four terminals, starting with the router. Give it the IPs of the machines listed for
this vehicle in the table under [Communication](#communication):

```bash
~/ws/src/Error-L2-SS/stack_master/scripts/run_zenoh.sh <base station IP> <JET1 IP> ...
ros2 launch stack_master base_system_launch.xml map_name:=<map>
ros2 launch stack_master time_trials_launch.xml ctrl_algo:=PLTN
ros2 launch car_to_car_sync platoon_bridge_launch.xml
```

`base_system_launch.xml` starts the drivers, localization and the global trajectory;
`time_trials_launch.xml` (the ForzaETH name) starts the controller, the state machine and the local
planner.

On the base station:

```bash
~/ws/src/Error-L2-SS/stack_master/scripts/run_zenoh.sh
ros2 launch car_to_car_sync platoon_bridge_launch.xml role:=base
ros2 bag record -e '/platoon/.*' -o ~/ws/src/Error-L2-SS/bags/<run>
```

The routers keep retrying until the other machines are up, so the machines can be started in any order.
Before a run, check the logs:

- `controller_manager`: `PLTN vehicle n, <scheme>, m = …, k = …, listens to vehicle(s) […]`, followed by
  the gain condition;
- `platoon_bridge`: `receiving /platoon/veh{j}/state from domain …` for every vehicle ahead.
  `nothing received yet on …` means that the controller of that vehicle is not running or its router is
  not connected;
- `state_machine`: no `LOW BATTERY` warning. It appears when the battery voltage stays below
  `volt_threshold` (11 V, `stack_master/config/state_machine_params.yaml`) for 3 s. The vehicle keeps
  driving.

### 4. Run

1. Place the vehicles in order at standstill, vehicle 1 in front.
2. Each operator holds RB on the joystick of their vehicle. Autonomous commands reach the motor only
   while RB is held.
3. Start all vehicles from the base station. `-w 6` waits until the five vehicle bridges and the
   recorder have subscribed (`-w 5` without recording):
   ```bash
   ros2 topic pub -1 -w 6 /platoon/start std_msgs/msg/Bool "{data: true}"
   ```
4. Stop all vehicles, then stop the recording with Ctrl+C:
   ```bash
   ros2 topic pub -t 5 -r 10 /platoon/start std_msgs/msg/Bool "{data: false}"
   ```

Each controller reads its `pltn_params.yaml` again at every start, so parameters can be changed between
runs without restarting the nodes (in a `--symlink-install` build). `scheme`, `num_predecessors` and `k`
must be the same on all vehicles. To debug a single vehicle, `bags/record_bag.sh <name>` records all its
topics together with the map in use.

### 5. Analysis

On the base station, in `~/ws/src/Error-L2-SS` with ROS 2 sourced (use `/usr/bin/python3` if conda or a
venv comes first in `PATH`):

```bash
python3 platooning/analyze_bag.py bags/<run> --m <num_predecessors>
```

prints ‖e_i‖ of every vehicle as its controller computed it (`/platoon/veh{i}/e_l2`) and checks the
ratios as `pltn_sim_check.py` does: ‖e_i‖/‖e_{i−1}‖ ≤ 1 for PF, ‖e_i‖/‖e_1‖ ≤ 1/m for m ≥ 2. It saves
the speeds, the errors and the ratios in `bags/<run>.png`; git ignores `bags/`. It also reports what
makes the numbers unreliable: a vehicle that stopped before the others, and messages missing in the
bag. The scheme is read off vehicle 1; `--run` selects one of several runs recorded in one bag.

For every vehicle it also fits τ and g of v = g/(τs + 1) v_cmd to the recorded speed command and
speed, for `tau` and `dc_gain` in that vehicle's `pltn_params.yaml`. The delays of the actuation and of
the speed estimate end up in τ.

### Safety

- If the operator releases RB, or the joystick or the controller is silent for 0.2 s, the actuation
  manager sets the speed command of that vehicle to zero at once. The other vehicles keep driving, so
  if any operator releases RB, stop the run from the base station and start again from standstill. Do
  not press RB again during a run: the controller kept running while the wheels were disabled, so its
  speed command may have risen up to `v_cmd_max`.
- Vehicle 1 tracks a virtual leader that it generates itself, so it keeps driving when communication
  fails, including the stop command; its operator must be ready to release RB. The followers stop by
  themselves when the output of a predecessor is older than `predecessor_timeout` (0.3 s).
- The actuation manager limits acceleration and deceleration to 2.5 m/s² (`vesc.yaml`).
- End a run with the stop command, not with Ctrl+C. When `base_system_launch.xml` is stopped, the VESC
  driver commands zero speed at once, without the deceleration limit, so a moving vehicle can brake hard.

## Offline checks

```bash
python3 platooning/pltn_sim_check.py
```

runs `pltn.py`, the same code as on the vehicles, on five simulated vehicles with a first-order speed
loop and 40 Hz control, with and without a communication delay of one control cycle. It covers PF, TPF
and mPF, with gains inside and outside the bounds of Theorems 3 and 4, and compares the ratios of ‖e_i‖
with Theorems 1–4. It needs only Python.

The other scripts in `platooning/`:

| Script | Needs | Content |
|---|---|---|
| `passive_mpf/platoon_mpf.py` | numpy | Passive mPF design: passivity condition, effect of a delay, LTI and simulator platoons |
| `passive_mpf/delay_cause_check.py` | numpy | Which effect makes the simulated platoon exceed γ ≤ 1/m for m ≥ 3 |
| `passivity_short_pf_tpf/platoon_design.py` | numpy | Formula of ε versus its frequency-domain value, gain design, effect of a delay |
| `lti_passivity.py` | sourced workspace | LTI models of JET1 in f1tenth_gym versus the nonlinear model, passivity indices |
| `dissipation_check.py` | sourced workspace | Dissipation inequality of the f1tenth_gym speed loop |

The scripts in `passive_mpf/` and `passivity_short_pf_tpf/` were written for the related papers and use
their equation and theorem numbers, which differ from those of the thesis.

## Repository layout

```
.setup/                  dependencies and installation scripts
controller/              controller_manager (MAP, PP, PLTN) and the platoon controller pltn.py
platooning/              offline checks of the controller and of the gain conditions,
                         analysis of recorded runs
stack_master/            launch files, configurations per vehicle (config/JETn), maps, run_zenoh.sh
utilities/               platoon_bridge (car_to_car_sync), messages, configuration loaders, Frenet conversion,
                         sector tuner, lap analyzer
planner/                 mapping, global trajectory optimization, local planner
state_estimation/        localization (Cartographer) and odometry (EKF)
state_machine/           ForzaETH state machine, used in time-trial mode, and the low battery warning
base_system/             vehicle bringup (LiDAR, joystick, actuation manager), f1tenth_gym simulator
sensors/vesc/            VESC driver
system_identification/   steering and tire identification
bags/record_bag.sh       records all topics of a vehicle together with its map
```

## Troubleshooting

- `colcon build` does not find `ament_cmake`: run `source /opt/ros/humble/setup.bash` in that terminal
  first.
- `colcon build` fails for a package with `can't copy …`: one of its launch files was removed after a
  `--symlink-install` build. Remove `~/ws/build/<package>` and `~/ws/install/<package>` and build again.
- `vesc_driver_node` ends with `Failed to connect to the VESC`: check `port` in `vesc.yaml` against
  `ls /dev/ttyACM*`, and that the user is in the group `dialout`.
- `global_planner` ends with `Global trajectory optimization failed`: the track is too narrow for the
  vehicle with the `safety_margin` in `stack_master/config/global_planner/global_planner_params.yaml`.
- `platoon_bridge` reports `nothing received yet on …`: the controller of that vehicle is not running in
  `PLTN` mode, or the routers are not connected. Check the IPs given to `run_zenoh.sh` and that TCP
  port 7447 is reachable.
- `platoon_bridge` exits with `ROS_DOMAIN_ID is …, but vehicle n runs in …`: set `ROS_DOMAIN_ID` to
  40 + n.

## License

MIT, see [LICENSE](LICENSE), which keeps the copyright notice of the ForzaETH race stack. Bundled
third-party code keeps its own licenses: f1tenth_gym and f1tenth_system (MIT) with teleop_tools (BSD and
Apache-2.0), `sensors/vesc` (BSD), global_racetrajectory_optimization (LGPL-3.0, modified here) and
`parameter_event_handler.py` in `stack_master` (Apache-2.0).

## Citing ForzaETH Race Stack

This repository builds on the ForzaETH race stack. If it helps your research, please cite:
```
@article{baumann2024forzaeth,
  title={ForzaETH Race Stack—Scaled Autonomous Head-to-Head Racing on Fully Commercial Off-the-Shelf Hardware},
  author={Baumann, Nicolas and Ghignone, Edoardo and K{\"u}hne, Jonas and Bastuck, Niklas and Becker, Jonathan and Imholz, Nadine and Kr{\"a}nzlin, Tobias and Lim, Tian Yi and L{\"o}tscher, Michael and Schwarzenbach, Luca and others},
  journal={Journal of Field Robotics},
  year={2024},
  publisher={Wiley Online Library}
}
```
