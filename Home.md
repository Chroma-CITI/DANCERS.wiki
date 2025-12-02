# DANCERS (Distributed, Autonomous, Networked and CooperativE Robots Simulator)

Welcome to the DANCERS' wiki ! 

DANCERS is a tool for realistic simulation of communicating multi-robot systems. DANCERS leverages the co-simulation paradigm to model both the robotics aspect (physics, actuators, sensors, etc.) and the networking aspect (protocols, radio wave propagation, routing, etc.) of multi-robot systems, enabling them to be studied jointly. 

DANCERS is thought as a framework that can interconnect **any** physics simulator with **any** network simulator, but in particular we provide the following connectors:
- Physics simulation: 
  - Gazebo ([website](https://gazebosim.org/home)) 
  - Mini-Dancers (Based on [CTU's multi-rotor dynamics models](https://github.com/ctu-mrs/mrs_uav_system)) 
- Network simulation:
  - ns-3 ([website](https://www.nsnam.org/))

DANCERS is also a ROS2 project, in the sense that all the nodes are to be compiled with the `colcon` building tool, and that all nodes can be easily interfaced with other ROS2 nodes.

DANCERS can handle any type of robots, but all the examples concern Unmanned Aerial Vehicles (UAVs). Similarly, DANCERS can handle any type of network, but only Wi-Fi is included in the examples.

<!-- Docker container [here](https://github.com/Chroma-CITI/DANCERS-docker) or can be compiled from source. We recommend using ROS2 `colcon` build tool to do so.  -->

---

This documentation is organized as follows:
- [Architectural overview](Overview)
- Tutorials
  - [Installation](Installation)
  - [Tutorial 1 (hello world)](Tutorial-1-Hello-world)
  - [Tutorial 2 (waypoint broadcast)](Tutorial-2-Random-waypoints)
  - [Tutorial 3 (Gazebo & PX4)](Tutorial-3-Gazebo-&-PX4)
  - [Tutorial 4: Flocking](Tutorial-4-Flocking)

<!-- ### Documentation methodology
This wiki aims at providing documentation for the DANCER co-simulator for any level of understanding. In order to be as useful as possible, we will try to follow the documentation system framework presented by [Divio](https://documentation.divio.com/), and hence break down the documentation in four categories: *tutorials*, *how-to guides*, *reference* and *explanation*.

- [Tutorials](Tutorials)
- [How-to Guides](how-to-main)
- [Reference](reference-main)
- [Explanation](https://github.com/Chroma-CITI/DANCERS/wiki#overview) -->

#### Credits and founding
This work has been mainly done by Théotime Balaguer, in the context of its Ph.D. thesis, started in 2023.
It has been founded (half/half) by the *"Institut National des Sciences Appliquées de Lyon"* and the *"Agence d'Innovation de Défense"*.
DANCER is also more broadly a part of the CONCERTO (ANR-20-ASTR-0003) project founded by the *"Agence Nationale de la Recherche"* and the *"Agence d'Innovation de Défense"*.

We took inspiration from the ROS-NetSim infrastructure presented in [this paper](https://ieeexplore.ieee.org/document/9345354) and whose original code is available on [this GitHub repository](https://github.com/alelab-upenn/ros-net-sim), and many other co-simulation projects.
