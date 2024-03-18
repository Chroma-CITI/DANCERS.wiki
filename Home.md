# DANCER (Drone And Network Co-simulator EnviRonment)

Welcome to the DANCER's wiki ! DANCER is a tool for realistic simulation of communicating multi-robot systems. Building upon two widely used simulators for Robotics and Networks, DANCER leverages co-simulation to model both the robotics aspect and the networking aspect of multi-robot systems. To do so, DANCER rely on [Gazebo](https://gazebosim.org/home) for robotics and physics simulation and [NS-3](https://www.nsnam.org/) for network and radio wave propagation.

To overcome the challenges of co-simulation, we rely on the ROS-NetSim infrastructure presented in [this paper](https://ieeexplore.ieee.org/document/9345354) and whose original code is available on [this GitHub repository](https://github.com/alelab-upenn/ros-net-sim).

This wiki aims at providing documentation for the DANCER co-simulator for any level of understanding. In order to be as useful as possible, we will try to follow the documentation system idea of [Divio](https://documentation.divio.com/), that states that a good documentation system should contain four categories that are *tutorials*, *how-to guides*, *reference* and *explanation*.

- [Tutorials](tutorials-main)
- [How-to Guides](how-to-main)
- [Reference](reference-main)
- [Explanation](explanation-main)

## Overview
DANCER is built upon three pillars that are ROS-NetSim, Gazebo and NS-3. 
**ROS-NetSim** is a framework for robotic and network co-simulation that was proposed by Calvo-Fullana et. al. in 2021. It allows the interconnection of any robotic and network simulator, providing synchronization and information exchange.
**Gazebo** is - at the time of writing - the most widely used robotic simulator. It complies with any type of robots, scales to multi-robot easily and provide a reasonably well developed API allowing easy integration with other bits of software.
**NS-3** is the most used network simulator in the world of academic research. It allows the precise simulation of network protocols and material, including radio wave propagation models.

DANCER has many advantages :
- Any type of robots
- Works for heterogeneous fleets
- Any type of communicating technologies (supported in NS-3), including Wi-Fi, cellular, Ultra-Wide Band, LPWAN, etc.
- Support for Software-in-the-Loop (SITL) and Hardware-in-the-Loop (HITL) for PX4 Autopilot
- Handle real network packets
- Integrates in the ROS2 infrastructure
- Allow for user-defined obstacles

These three bricks are open-source. In the same vein, we wish DANCER an Open-Source future.

## Architecture
![DANCER_sim_archi_simple2.drawio](uploads/704736ae2a24acafff7fb48d52ccabe8/DANCER_sim_archi_simple2.drawio.png)

In this simplified view of DANCER's software architecture, we can see the two parts of ROS-NetSim - the robotics and network coordinators - that we greatly changed from their original version in the [ROS-NetSim repository](https://github.com/alelab-upenn/ros-net-sim).
In this schema, we can clearly see the two different computers that are usually found onboard UAVs : the **Autopilot** and the **Companion computer**. For both of these modules, we allow Software-in-the-Loop (the same code runs in simulation and in the real-world) by providing transparent interfaces towards simulators : 
- The low-level motor commands that the Autopilot outputs are sent directly to Gazebo
- Network packets are routed by the OS kernel running on the companion computer, and sent to NS-3 for radio wave propagation and MAC-level modelling.

The two coordinators in the middle pay the role of "conductor" for both sides of the simulation. They initialize a bidirectional communication bridge between the two simulators (see information sharing) and ensure synchronicity by provide "GO" messages to both simulators when the other has finished its part of the computation (see synchronization)

## Synchronization
One of the great challenges of co-simulation is to keep the two simulators in sync. This is a very string requirement for the accuracy of the co-simulator : for example, the position of the robots have a strong impact on the wireless connectivity with its peer. If the robotic and network simulators de-sync, the pathloss values, for example, could be wrong. For more information on this challenge, see [Co-simulation](Explanation/Co-simulation).

To overcome this difficulty, we rely on the synchronization mechanism propose in ROS-NetSim. It functions as follow :
1. A common window size is decided (example, 10 milliseconds),
2. The Network coordinator and the Robotic coordinator initialize their respective simulators and, once ready, send a signal to the other coordinator,
3. Each coordinator sends a message to its simulator, saying "Run for `window_size` milliseconds"
4. Once a simulator has finished the necessary computations for `window_size` seconds, it notifies its coordinator, basically saying "ready for next window", 
5. Each coordinator wait until its associated simulator is "ready" and notify the other coordinator of it,
6. When both coordinator are "ready", a new cycle begin (go back to step 3)

The following visual show an example of this mechanism and also illustrate that the synchro messages are also used to transmit information between simulators (piggybacking). The black box represent computation time for each simulator. Here, the robotic simulator needs more time to run a simulation window than the network simulator.

![DANCER_synchro](uploads/0f32c523c6cc6b8bb38bcd334f72dc9d/DANCER_synchro.png)

#### Credits and founding
This work has been mainly done by Théotime Balaguer, in the context of its Ph.D. thesis, started in 2023.
It has been founded (half/half) by the *"Institut National des Sciences Appliquées de Lyon"* and the *"Agence d'Innovation de Défense"*.
DANCER is also more broadly a part of the CONCERTO (ANR-20-ASTR-0003) project founded by the *"Agence Nationale de la Recherche"* and the *"Agence d'Innovation de Défense"*.