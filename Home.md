# DANCER (Drone And Network Co-simulator EnviRonment)

Welcome to the DANCER's wiki ! DANCER is a tool for realistic simulation of communicating multi-robot systems. Building upon two widely used simulators for Robotics and Networks, DANCER leverages co-simulation to model both the robotics aspect and the networking aspect of multi-robot systems. To do so, DANCER rely on [Gazebo](https://gazebosim.org/home) for robotics and physics simulation and [ns-3](https://www.nsnam.org/) for network and radio wave propagation.

To overcome the challenges of co-simulation, we took inspiration on the ROS-NetSim infrastructure presented in [this paper](https://ieeexplore.ieee.org/document/9345354) and whose original code is available on [this GitHub repository](https://github.com/alelab-upenn/ros-net-sim). ROS-NetSim was a good starting point but the architecture and overall functioning of DANCERS now largely differs from the one of ROS-NetSim.

This wiki aims at providing documentation for the DANCER co-simulator for any level of understanding. In order to be as useful as possible, we will try to follow the documentation system idea of [Divio](https://documentation.divio.com/), that states that a good documentation system should contain four categories that are *tutorials*, *how-to guides*, *reference* and *explanation*.

- [Tutorials](tutorials-main)
- [How-to Guides](how-to-main)
- [Reference](reference-main)
- [Explanation](explanation-main)

## Overview
DANCER is built around three main modules that are the Coordinator, Gazebo and ns-3. 
The **Coordinator** is the co-simulation heart. As an orchestra director, it controls the execution of the two simulators, ensuring time-synchronization and providing information exchange capabilities.
**Gazebo** is - at the time of writing - the most widely used robotic simulator. It complies with any type of robots, scales to multi-robot easily and provide a reasonably well developed API allowing easy integration with other bits of software.
**NS-3** is the most used network simulator in the world of academic research. It allows the precise simulation of network protocols and material, including radio wave propagation models.

DANCER has many advantages :
- Any type of robots
- Works for heterogeneous fleets
- Any type of communicating technologies (supported in ns-3), including Wi-Fi, cellular, Ultra-Wide Band, LPWAN, etc.
- Support for Software-in-the-Loop (SITL) for the PX4 Autopilot
- Handle real network packets
- Integrates in the ROS2 infrastructure
- Allows user-defined obstacles

These three bricks are open-source. In the same vein, DANCER is released as Open-Source, Copyleft licensing, under the GPLv3 license.

## Architecture
[[/images/DANCER_Architecture_v4-1.png]]

The architecture of DANCERS has two parts. The first part ("co-simulation") and is responsible for the synchronous and joint execution of Gazebo and ns-3. The second part ("network virtualization") is responsible to provide network-separated execution environments to enable Software-in-the-Loop simulation. 
In this schema we show the processes that run onboard the robot, such as the Autopilot (PX4 Autopilot) and the ROS2 Nodes.
 For these processes, we allow Software-in-the-Loop (the same code runs in simulation and in the real-world) by providing transparent interfaces towards simulators. For example : 
- The low-level motor commands that the Autopilot outputs are sent directly to Gazebo
- Network packets are routed by the OS kernel running on the companion computer, and sent to ns-3 for radio wave propagation and MAC-layer modelling.

The Coordinator, in the middle, manages a bidirectional communication bridge between the two simulator and ensures synchronicity with a scheme that we call "decoupled time-stepped with scheduler", explained hereafter.

## Synchronization
One of the great challenges of co-simulation is to keep the two simulators in sync. For more information on this challenge, see [Co-simulation](Explanation/Co-simulation).

To overcome this difficulty, we introduce decoupled time-stepped synchronization mechanism. It functions as follow :
1. A common `iteration duration` is decided (e.g. 10 milliseconds), independent `step duration` are decided for each simulator (e.g. 1ms for network simulator, 5ms for robotic simulator)
2. Using two threads, the Coordinator sends a BEGIN message to the two simulators, triggering the execution of a "step" (basically, "simulate the next `step duration` milliseconds")
4. Once a simulator has finished the necessary computations for `step_size` seconds, it answers the Coordinator with an END message. (basically, "I'm ready for next step").
5. When it receives an END message, the coordinator do two things:
* If it comes from the simulator with the smallest `step duration`: Update the global simulation clock `clock = clock + step_duration`
* If the simulator did not finish its number of `step` per `iteration`, send a new BEGIN message. Otherwise, set this simulator to "ready".
6. When both simulators are "ready", a new cycle begin (go back to step 2)

The following visual show an example of this mechanism and also illustrate that the synchro messages are also used to transmit information between simulators (piggybacking). The black box represent computation time for each simulator. Here, the robotic simulator needs more time to run a simulation window than the network simulator.

[[/images/DANCER_synchronization_decoupled_time_stepped.drawio-1.png]]

## Information exchange
The second challenge of co-simulation is passing information between simulators. Ultimately, information passing will always have an impact on the overall simulation performance. Any inter-process communication (IPC) methods can be used, with their respective pros and cons. In DANCERS, two IPC methods are implemented : 
- Unix Domain Sockets (UDS)
- TCP sockets

In the case of local computing (all the modules executing on the same computer), UDS should be used as they provide a better simulation speed, but TCP sockets are provided for distributed computing (e.g. running the Gazebo simulation on a remote server).

#### Credits and founding
This work has been mainly done by Théotime Balaguer, in the context of its Ph.D. thesis, started in 2023.
It has been founded (half/half) by the *"Institut National des Sciences Appliquées de Lyon"* and the *"Agence d'Innovation de Défense"*.
DANCER is also more broadly a part of the CONCERTO (ANR-20-ASTR-0003) project founded by the *"Agence Nationale de la Recherche"* and the *"Agence d'Innovation de Défense"*.