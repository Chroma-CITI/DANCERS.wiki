This tutorial builds upon the Tutorial 2 but modifies the physics simulation side to a more realistic robotics simulator: Gazebo.

To push the realism of the simulation even more, and slowly close the sim-to-real gap, we will also use a "real" quad-rotor Autopilot: the PX4 Autopilot.

This tutorial was tested with **Gazebo Garden**, **ROS2 Humble** and the **PX4 Autopilot v1.16**. 

## Task description
The task is the same as in the Tutorial 2 and will not be repeated here. The changes of this tutorial are only on the "physics side" of the simulation, meaning the code of the network simulation (basic_wifi_adhoc.cpp) will remain exactly the same.

What will change is the simulator (and hence, the associated Connector. We'll use Gazebo), the UAV model (included in the PX4 Autopilot Software-in-the-Loop (SITL)) and the UAV control code (we'll use ROS2).

## Architecture
Using Gazebo and the PX4 Autopilot brings a bit of complexity in the simulation. Before launching the tutorial for the first time, take a look at the following diagram to understand which modules are involved and how they interact:

![Gazebo & PX4 architecture](images/Tutorial_3_architecture.drawio.png)

## First launch
### Prerequisites
To run this tutorial, it is necessary to have **Gazebo** installed. To check your current installation of Gazebo, you can run the following line and compare the versions of the different Gazebo modules to see if they correspond to a "release" of Gazebo:
```sh
apt list --installed | grep '^gz-'
```
To understand how Gazebo releases work, see [their releases documentation](https://gazebosim.org/docs/latest/releases/).

Second, you should have the **PX4 Autopilot** somewhere on your system and **QGroundControl** installed.  To download and install the PX4 Autopilot, I suggest following [their tutorial](https://docs.px4.io/main/en/dev_setup/building_px4).

Finally, you should have installed the Micro XRCE-DDS Agent on your computer, by following [the instructions given here](https://docs.px4.io/main/en/ros2/user_guide#setup-micro-xrce-dds-agent-client).

At the end of the PX4 installation tutorial, you should be able to launch a PX4 SITL instance, see the Gazebo window open, command the UAV to takeoff with `commander takeoff` in the PX4 console, and give it waypoints to follow from the QGroundControl GUI. If all of that is working, you're ready to go!

### Launching the tutorial
Again, a *launcher* has been prepared for this tutorial:
```sh
cd dancers_ws
python3 src/launch/tutorials/launch_tutorial_3.py
```
This will launch all the necessary modules for the tutorial:
- The Coordinator
- The ns-3 connector (with a basic ad-hoc Wi-Fi setup)
- The Gazebo connector
- One ROS2 "control" node for each UAV
- The MicroXRCEAgent bridge
- The Gazebo UI
- The QGroundControl UI

After a bit of window rearranging, you should look at something like the following:

![](images/tutorial_3_desktop.png)

With the UAVs following random waypoints in formation, exactly as in Tutorial 2.