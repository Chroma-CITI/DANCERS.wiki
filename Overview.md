# Architectural Overview
DANCERS enables the study of Networked Multi-Robot Systems (NMRS) by synchronizing a robotic simulator with a network simulator, using a concept called **co-simulation**.

Co-simulation is when you take two existing simulators and make them work together without modifications. The main idea is to "not reinvent the wheel" and benefit from the decades of development, refinement and collaboration that were invested in the development of each simulator. Also, simulation environments and tools gravitating around the simulators can be reused, which is extremely beneficial for researchers and industries that have already invested time and energy in one simulator.

This page describes how DANCERS solves the challenges of co-simulation. It is a good starting point to understand how it works.

The main idea is to have one **Coordinator** that ensures synchronization and information passing between two **Connectors**, that each interact with one simulator (in our case, the robotics simulator and the network simulator).

To be interfaced with DANCERS, a simulator must be accessible through an API, which is the case for most open-source simulators. For each different simulator, a connector must be written, because each simulator has its own "API language". 

The global architecture can be represented as follows: 

![](images/YA_dancers_architecture.png)

The **Coordinator**, in the middle, manages a bidirectional communication bridge between the two connectors and ensures synchronicity with a scheme that we call "decoupled time-stepped with scheduler", explained after.

The **Connectors**, on each side, manage the standalone simulators, handling input and output conversion when necessary, and the exchange of message with the Coordinator. One connector by simulator has to be developed, as it depends on the API of this specific simulator. For the user's convenience, only the simulator-specific code has to be modified, as the "core features" of a connector are bundled separately.

### Existing Connectors
We provide the connectors for two physics and one network simulator, quickly described hereafter:

- **Gazebo** is - at the time of writing - the most widely used robotic simulator. It complies with any type of robots, scales to multi-robot and provide a reasonably well developed API allowing easy integration with other bits of software. Its strength is its very active and helpful community, and a large library of already functional robots, sensors, actuators and worlds.

- \[DISCONTINUED\] ~~**Robotsim**~~ is a "hand-made" multi-agent simulator originally developed to study flocking algorithms. It a C-written monolithic application providing a visual interface and quadrotors dynamics. It is fast, can handle large groups of agents and can be used for learning approaches.

- **Mini-dancers** is our own multi-UAV simulator based on [a multi-rotor dynamic model](https://github.com/ctu-mrs/mrs_multirotor_simulator) developed by the multi-robot systems group at CTU, Prague. Is also leverages ROS2 and Rivz2 to provide visualization. It is faster than a full-blown Gazebo + PX4 simulation but does not enable collisions. We believe it is easier to use than Robotsim.

- **ns-3** is the most used network simulator in the world of academic research. It provides realistic simulation of the network stack, including protocols, radio wave propagation models and applications.

Example of GUI for Gazebo (left), Robotsim (center) and mini-dancers (rights):
![3_simulators](https://github.com/user-attachments/assets/0c534a40-3a17-48b5-8750-30c027aefea6)


DANCERS is built around a central module called the **Coordinator**. It is really the co-simulator's heart. As an orchestra director, it controls the execution of the two simulators, ensuring *time-synchronization* and providing *information exchange* capabilities.

DANCERS has many advantages :
- Any type of robots
- Works for heterogeneous fleets
- Any type of communicating technologies (supported in ns-3), including Wi-Fi, cellular, Ultra-Wide Band, LPWAN, etc.
- Support for Software-in-the-Loop (SITL) for the PX4 Autopilot
- Handle real network packets
- Integrates in the ROS2 infrastructure
- Allows user-defined obstacles

DANCERS is Open-Source, Copyleft licensing, under the GPLv3 license.

## Time synchronization
One of the great challenges of co-simulation is to keep the time reference of the two simulators synchronized. 
For more information on this challenge, see [Co-simulation](Explanation/Co-simulation).

To overcome this difficulty, we introduce decoupled time-stepped synchronization mechanism. It functions as follow :
1. A common `synchronization window` is decided (e.g. 10 milliseconds), independent `step duration` are decided for each simulator (e.g. 1ms for network simulator, 5ms for robotic simulator)
2. Using two threads, the Coordinator sends a BEGIN message to the two simulators, triggering the execution of a "step" (basically, "simulate the next `step duration` milliseconds")
3. Once a simulator has finished the necessary computations for `step_size` seconds, it answers the Coordinator with an END message. (basically, "I'm ready for next step").
4. When it receives an END message, the coordinator do two things:
   * If it comes from the simulator with the smallest `step duration`: Update the global simulation clock `clock = clock + step_duration`
   * If the simulator did not finish its number of `step` per `iteration`, send a new BEGIN message. Otherwise, set this simulator to "ready".
5. When both simulators are "ready", a new cycle begin (go back to step 2)

The following visual show an example of this mechanism for one simulation iteration. Here, `sync_window` = `phy_step_size` = 5*`net_step_size` and the network simulators is slower to compute one simulation interaction, so the physics simulator holds until the network simulator is finished.

![](images/DANCER_synchro_v2.png)

## Information exchange
The second challenge of co-simulation is passing information between simulators. Ultimately, information passing will always have an impact on the overall simulation performance (this is called **co-simulation overhead**). Any inter-process communication (IPC) methods can be used, with their respective pros and cons. In DANCERS, we use **sockets**. Two types of sockets are implemented: 
- Unix Domain Sockets (UDS)
- TCP sockets

In the case of local computing (all the modules executing on the same computer), UDS should be used as they provide a better simulation speed, but TCP sockets are provided for distributed computing (e.g. running the Gazebo simulation on a remote server).

We use Google's [Protobuf](https://protobuf.dev/) messages, which makes it easy to configure new messages.

The information exchange happens at each synchronization window, and generates computation time overhead. For this reason, user should try to always minimize the size of the information exchanged between the two simulators. 