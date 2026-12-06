# CLAUDE.md

## What this is

PUTN (IROS 2022): Plane-fitting based Uneven Terrain Navigation for UGVs. ROS 1 (upstream targets
Melodic / Ubuntu 18.04). Three modules:

- **Global planning: PF-RRT\*** (`src/putn/putn_planning`, package `putn`): RRT\* whose nodes are
  projected onto the terrain surface of a voxel map and scored by local plane fitting
  (flatness, slope, sparsity). Node `global_planning_node` (map from `/laser_cloud_map`, start from
  TF `world->base_link`, goal from `/waypoint_generator/waypoints`); publishes
  `~global_path` (interpolated, Float32MultiArray), `~tree_tra`, and visualization markers.
  `local_obs_node` extracts nearby obstacles from `/velodyne_points` into `/obs`.
- **GPR** (`putn_gpr`, package `gpr`): Gaussian-process regression of traversability along the
  path from tree samples; publishes `/surf_predict_pub`. Hyperparameters in `config/hyperparam.txt`.
- **Local planning: NMPC** (`putn_mpc`, package `local_planner`, Python 2 + CasADi):
  `local_planner.py` solves the MPC (`MPC.py`) on `/surf_predict_pub` + `/curr_state` + `/obs` and
  publishes `/local_plan`; `controller.py` is a keyboard teleop (needs a tty) which in autonomous mode
  (key `i`) forwards `/local_plan` to `/cmd_vel` and publishes `/curr_state` from TF.

Support packages: `putn_waypoint_generator` (rviz goal -> waypoints), `putn_map` (Gazebo worlds
map1/map2 with uneven-terrain meshes), `putn_launch` (`simulation.launch`, `bringup.launch`),
`putn_rviz_plugins`, `scout_simulator` (AgileX Scout 2.0 Gazebo model with HDL-32 lidar).
Localization/mapping comes from external **A-LOAM** (`aloam_velodyne`, not in this repo).

## Build (native)

Melodic workspace with this repo + A-LOAM in `src/`, deps: ompl, rviz_visual_tools, velodyne
simulator, gazebo_ros_control, controllers, Ceres, `pip install casadi` (Py2: 3.5.5);
`catkin_make`; `chmod +x src/putn/src/putn/putn_mpc/scripts/*`.

## Run

`roslaunch putn_launch simulation.launch scene:=map1|map2` (Gazebo GUI, rviz, gnome-terminals).
Drive the robot a bit with the keyboard until the PF-RRT* tree appears, set a "3D Goal" in rviz,
press `i` in the controller terminal.

## Docker (replication)

- `Dockerfile` (root): `osrf/ros:melodic-desktop-full-bionic` + deps + A-LOAM (pinned
  e51f88c) + casadi 3.5.5; builds the catkin workspace in `/putn_ws`.
- `docker/launch/demo.launch`: headless copy of `simulation.launch` (gzserver only, no rviz,
  no gnome-terminal; controller started separately).
- `docker/demo/run_demo.sh` (default CMD) starts the launch file on master port from
  `ROS_MASTER_URI` and runs `docker/demo/run_demo.py`, which feeds the upstream `controller.py`
  through a pty: teleop until the tree exists, sends a goal on `/goal`, presses `i`, and monitors
  the robot pose. Ends with `[demo] RESULT: PASS|FAIL`. Env: `SCENE`, `GOAL_X`, `GOAL_Y`,
  `TIMEOUT`, `GOAL_TOL`. Mount `-v dir:/out` to get `roslaunch.log`/`controller.log`.

```
docker build --progress=plain -t osrr/jianzhuozhuthu__putn:demo .
docker run --rm --name osrr_putn -e ROS_MASTER_URI=http://localhost:11359 osrr/jianzhuozhuthu__putn:demo
```

CPU only (the HDL-32 Gazebo plugin runs with `gpu=false`); no GPU needed.

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/jianzhuozhuthu__putn:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/jianzhuozhuthu__putn:demo osrr/jianzhuozhuthu__putn:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
