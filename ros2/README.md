# ROS 2 package: `proyecto6gdl`

ROS 2 description and simulation of the 6-DOF arm **Robot_6GDL V13**: URDF/xacro built from the modified D-H table, RViz2 visualization, MoveIt 2 motion planning and `ros2_control` with mock hardware.

## Status

Tested on Ubuntu 24.04 with ROS 2 Jazzy and MoveIt 2.12.4. **Simulation only.**

| Feature | Status |
|---|---|
| RViz2 visualization with control of the 6 joints | working |
| Motion planning and execution with MoveIt 2 + `ros2_control` (mock hardware) | working, simulation only |
| URDF kinematics checked against the analytical model | verified on 500 random poses (max error 5.6e-16) |
| Gazebo Harmonic simulation | planned |
| Real hardware interface | in progress |

| RViz2: the 6 joints | MoveIt 2 + `ros2_control` (mock hardware) |
|:---:|:---:|
| ![The 6 joints moving in RViz2](images/rviz_joints.gif) | ![Planning and executing motions with MoveIt 2](images/moveit_demo.gif) |

## Requirements

- Ubuntu 24.04
- ROS 2 Jazzy
- ROS packages: `xacro`, `robot_state_publisher`, `joint_state_publisher(_gui)`, `rviz2`, `moveit` (`moveit_configs_utils`, `moveit_ros_move_group`, `moveit_kinematics`, `moveit_planners_ompl`, `moveit_simple_controller_manager`, `moveit_ros_visualization`, `moveit_ros_planning_interface`), `ros2_control`, `ros2_controllers` (`controller_manager`, `joint_state_broadcaster`, `joint_trajectory_controller`), `tf2_ros`
- `python3-numpy` (for the kinematics check)

Install the dependencies from your workspace root with:

```bash
rosdep install --from-paths src --ignore-src -r -y
```

## Build

Copy or symlink this folder into the `src/` directory of a ROS 2 workspace, then:

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select proyecto6gdl
source install/setup.bash
```

## Run

Each command is independent; run them in separate terminals.

| What | Command |
|---|---|
| Model in RViz2 with joint sliders | `ros2 launch proyecto6gdl display.launch.py` |
| Same, without the slider GUI | `ros2 launch proyecto6gdl display.launch.py use_gui:=false` |
| MoveIt 2 + `ros2_control` (mock hardware) + RViz2 | `ros2 launch proyecto6gdl demo.launch.py` |
| Same, without RViz2 | `ros2 launch proyecto6gdl demo.launch.py use_rviz:=false` |
| Check that the URDF matches the D-H table | `ros2 run proyecto6gdl verificar_cinematica.py` |

A graphical session is needed for RViz2.

### Regenerate the GIFs

`scripts/gif_joint_sweep.py` and `scripts/gif_moveit_demo.py` drive the motions shown above, and `scripts/grabar_gifs.sh` records them on a virtual screen. It needs `xvfb` and `ffmpeg`:

```bash
sudo apt install xvfb ffmpeg
scripts/grabar_gifs.sh rviz_joints images   # or: moveit_demo
```

## Check the kinematics

`scripts/verificar_cinematica.py` computes the forward kinematics from the modified D-H table (Craig) and from the URDF joints, and compares both on the three poses of the V13 kinematics report and on 500 random poses. It prints `RESULTADO: OK` when they match.

## Layout

```
proyecto6gdl/
  urdf/      xacro description and ros2_control macros
  meshes/    visual and collision STL files
  config/    MoveIt 2 and ros2_control configuration
  launch/    display.launch.py, demo.launch.py
  rviz/      RViz2 configuration (display.rviz, recording.rviz)
  scripts/   verificar_cinematica.py, GIF recording scripts
images/      GIFs used in this README
```
