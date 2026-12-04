# hero_chassis_controller

## Overview

This is controller for the assignment (see Chinese [requirement](doc/requirement.md) and
[requirement2](doc/requirement2.md)) which assess DynamicX reserve member. It supports both Gazebo
simulation and the real robot through `rm_hw`, using M3508/C620 motors and a mecanum wheel chassis.

**Keywords:** RoboMaster, ROS, ros_control, mecanum wheel, CAN, rm_hw, PID

### License

The source code is released under a [BSD 3-Clause license](LICENSE).

**Author: Pengjie Xiao<br />
Affiliation: [GDUT DynamicX]()<br />
Maintainer: Pengjie Xiao, 2658167252@qq.com**

The hero_chassis_controller package has been tested under [ROS] Noetic on respective 20.04. This is
research code, expect that it changes often and any fitness for a particular purpose is disclaimed.

## Installation

### Building from Source

#### Dependencies

- [Robot Operating System (ROS)](http://wiki.ros.org) (middleware for robotics),
- [rm_description_for_task](https://github.com/Bluefairy-ljy/rm_description_for_task.git)
- [rm_hw](https://github.com/rm-controls/rm_control/tree/master/rm_hw)
- controller_interface
- hardware_interface
- pluginlib
- control_toolbox
- realtime_tools
- nav_msgs
- tf2, tf2_ros, tf2_geometry_msgs
- joint_state_controller, controller_manager
- rviz, plotjuggler, rqt_plot

#### Building

To build from source, clone the latest version from this repository into your catkin workspace and compile the package
using

	cd catkin_workspace/src
	git clone git@github.com:xpj2007/hero_chassis_controller.git
    # git clone https://github.com/xpj2007/hero_chassis_controller.git
	cd ../
	rosdep install --from-paths . --ignore-src
	catkin build

## Usage

Run the simulation and controller with:

	roslaunch hero_chassis_controller run.launch sim:=true

Then unpause the simulation :

	rosservice call /gazebo/unpause_physics

Run the controller on the real robot with:

	roslaunch hero_chassis_controller run.launch sim:=false

Run the keyboard teleop in another terminal (publishes to `/cmd_vel`) :

	rosrun hero_chassis_controller key

Tune the PID controllers with PlotJuggler and rqt in another terminal :

	roslaunch hero_chassis_controller tune.launch

## Config files

Config file config

* **controllers_sim.yaml**  Params of hero_chassis_controller and joint_state_controller in simulation.
* **controllers_real.yaml**  Params of hero_chassis_controller and joint_state_controller on the real robot.
* **hero_hw.yaml**  Params of rm_hw CAN bus, motor ids and control loop.
* **rviz.rviz**  RViz layout for the hero chassis model.

## Launch files

* **run.launch:** Start the simulation or the real robot according to the `sim` argument.
    - **`sim`** Select the target: `true` for Gazebo simulation, `false` for the real robot. Default: `true`.
    - **`spawn`** Start the controller spawner. Set to `false` if the controllers are spawned manually. Default: `true`.
    - **`keyboard`** Start the keyboard teleop node (`key`) that publishes to `/cmd_vel`. Default: `true`.
    - **`rviz`** Start `robot_state_publisher` and RViz. Default: `true`.
    - **`lin_speed`** Keyboard linear speed in m/s. Default: `0.5`.
    - **`ang_speed`** Keyboard angular speed in rad/s. Default: `1.0`.

* **run_sim.launch:** Hero chassis only simulation, load controllers_sim.yaml and start hero_chassis_controller.

* **run_real.launch:** Load hero_hw.yaml, controllers_real.yaml and rm_hw, then start hero_chassis_controller.

* **tune.launch:** Throttle the PID topics and start PlotJuggler, rqt_plot and rqt_reconfigure.

## Bugs & Feature Requests

Please report bugs and request features using
the [Issue Tracker](https://github.com/xpj2007/hero_chassis_controller/issues)
.

[ROS]: http://www.ros.org
