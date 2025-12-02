In this tutorial, we will implement a flocking algorithm, which is a decentralized multi-robot control technique. 

This tutorial does not focus on the flocking model and its principles, but on how network-based robotic control can be implemented in DANCERS.

The goals of this tutorial are the following:
> 1. See how complex control algorithms can be used as modules using ROS2 Services
> 2. Discover how obstacles are handled in DANCERS
> 3. Learn about advanced ns-3 propagation models that take into account obstacles
> 4. Get a better understanding of ns-3 applications for realistic robotic control

# Task description
This time, the task can be described as follows:

**A fleet of cooperative UAVs, interconnected through an ad-hoc Wi-Fi network, must go from a starting point to a target area, going through a set of randomly generated obstacles using a flocking algorithm**

Each UAV can access its own **position** and **velocity**. To compute its flocking command, each UAV must know the position and velocity of its neighbors. In this task, we focus on *networked flocking*, where each UAV regularly broadcasts its position and velocity using an ad-hoc Wi-Fi network. The broadcasted messages are called **heartbeat messages**, sent with a frequency called the **Heartbeat Interval** (HBI, Hz).

For this simulation, we will use **ns-3** to simulate the network, and **mini-dancers** to simulate the physics of the UAVs.

# First launch

You should be able to launch this tutorial using the following commands:

```sh
cd dancers_ws
python3 src/launch/tutorials/launch_tutorial_4.py
```

The Rviz2 window should open, showing 6 UAVs interconnected by blue lines, flying through multiple cuboids that represent obstacles.

![tutorial_4_rviz2_screenshot](images/tutorial_4_rviz2.png)

# Understanding the code

We build on previous tutorials, so we will focus on explaining the architecture of the code, the flocking module, the obstacles, and the changes in the network simulation.

## Code architecture

When working with complex control algorithms, it is convenient to keep the control code separated from the rest of the simulation. For example here, we write a ROS2 node that computes the flocking velocities of all the agents in the simulation, and the software architecture thus looks like the following: 

![tutorial_4_code_architecture](images/Tutorial_4_architecture.drawio.png)

