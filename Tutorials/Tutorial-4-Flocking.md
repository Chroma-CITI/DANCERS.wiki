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

