> **/!\\ WORK IN PROGRESS /!\\**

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

The flocking module exposes a ROS2 service (`/get_agents_velocities`). The request format is a ROS2 message containing the necessary information to compute all the flocking commands of the agents in the simulation (even if the information about all the agents is regrouped here, the flocking algorithm remains decentralized, it is just regrouped as a single message to optimize the simulation speed). The request message (defined in `src/dancers_msgs/srv/GetAgentVelocities.srv`) is a list of `AgentStructs` that contains the current knowledge of an agent at a point in time, meaning it contains its own position and velocity, and the positions and velocities of its neighbors (known by that agent at this time).

Based on this list of agents, their neighborhood and the respective position and velocity of everyone, the flocking module computes one velocity vector for each UAV, and answer the vector of commands to the network simulator.

The network simulator then transmits this information to the physics simulator that applies it to the UAVs models.

> **Side note**: You may wonder why the flocking module, that seem to be more related to physical aspects of the simulation (the control of the UAVs), is connected with the network simulation (ns-3), and that would be legitimate. In this example, we implement network-based flocking, where the neighborhood of each UAV is defined by its ability to receive a message from a neighbor. It is thus a network aspect that drives the UAV (its received messages), and it makes sense that the "network" side of the simulation directly requests the flocking commands. Another option would be to request the flocking commands from the "physics" side of the simulation, but that would require sending the complete neighborhood of each agent from the network simulation to the physics simulation, which would slow down the entire co-simulation.

## Flocking module
The code for the VAT flocking algorithm is in the `flocking_control` package. For the sake of clarity, it is separated in the flocking controller itself (`vat_controller.cpp`), which is not ROS2-dependent and for a single robot, and a wrapper ROS2 node (`vat_controller_node.cpp`) that handles the ROS2 service and the interface with the simulation.

The flocking algorithm used here is a re-written version of the "Vasarhelyi with attraction" algorithm developed by Alexandre Bonnefond ([presented in this paper](https://ieeexplore.ieee.org/document/9635944/)), which is inspired of the flocking control of Vásárhelyi ([presented in this paper](https://www.science.org/doi/10.1126/scirobotics.aat3536)). 

Start by reading the file `vat_controller_node.cpp`. This file is a ROS2 node that acts as the interface between the DANCERS simulation and the core flocking code. The workflow is as follows:
1. The `vat_controller` ROS2 Node is created. It reads the global configuration file and initializes the obstacles, the targets and some global flocking options. After that, it creates a ROS2 service, `get_agents_velocities`, that waits for requests.
2. When a request arrives, the node reads the request message (that is, a list of `AgentStruct`), and creates a flocking controller for each agent in the list, if the controller was not already created for this specific agent.
3. For each agent in the request, it calls the `getVelocityHeading` public method of the controller associated with this agent, effectively launching the computation of the flocking command.
4. The results of the call are added to the service's response message, as a list of `VelocityHeading` objects. 

This ROS2 node is a multiplexer/demultiplexer of flocking commands. The initial request is centralized (the information of all the agents in the simulation are regrouped in one message). The node maintains one flocking controller by agent, all controllers are independent. The node aggregate the flocking commands in a single message. This process does not break the decentralized philosophy, but makes the simulation faster.

To understand how the flocking command is effectively computed, look at the `vat_controller.hpp` file. We first notice that the 19 parameters of the flocking algorithm are regrouped in a single struct, `VAT_params_t`: 

```c++
struct VAT_params_t
{
    float v_max;
    float p_tar;
    float r_0_tar;
    float a_frict;
    float p_frict;
    float r_0_frict;
    float C_frict;
    float v_frict;
    float p_att;
    float r_0_att;
    float p_rep;
    float r_0_rep;
    float a_shill;
    float p_shill;
    float r_0_shill;
    float v_shill;
    float p_los;
    float r_los_obst_inflation;
    float r_obstacle_perception;
};
```

This set of parameters is part of the "options" of the controller, `VATControllerOptions_t`, that include the agent's ID, flocking parameters and other options. The `VATController` controller class exposes two public methods: 
- `SetTarget`: Sets the current objective of the agent,
- `getVelocityHeading`: The most important method of the controller, computes the command (velocity+heading) based on agent's status (that includes the agent's knowledge of its neighbors).

And it has 6 important private methods, that compute the "flocking forces":
- `alignmentTerm`: Agent tries to align its velocity vector with the average velocity of its neighbors,
- `attractionTerm`: Agent is attracted towards neighbors which are at least `r_0_att` meters away,
- `repulsionTerm`: Agent is repulsed from neighbors closer than `r_0_rep`,
- `shillTerm`: Obstacle avoidance force, that pushes the agent away from obstacles. The name comes from a virtual agent projected on the nearest point on the surface of the obstacle, called the "shill agent",
- `targetAttraction`: Agent can be attracted towards a globally known objective (optional),
- `losConservationTerm`: A special flocking interaction that tries to keep the line-of-sight between two agents. Not used in this example, ignore it !!

Now, let's have a closer look to the `getVelocityHeading` method. The controller keeps track of the last non-empty neighbors list:

```c++
// Clear the agent's last known neighbors list only if it still has agents
if (!self_agent->neighbors.empty())
{
    this->last_known_neighbors_.clear();
}

// Prepare the list of current neighbors as a vector
std::vector<std::shared_ptr<const NeighborInfo>> current_neighbors;
for (const auto& [neigh_id, neigh] : self_agent->neighbors)
{
    std::shared_ptr<const NeighborInfo> neighbor_ptr = std::make_shared<const NeighborInfo>(neigh);
    current_neighbors.push_back(neighbor_ptr);
    this->last_known_neighbors_.push_back(neighbor_ptr);
}
```

Then, the controller computes the flocking forces, and limits its norm to `v_max`:
```c++
// Compute the resultant flocking force
summed_velocity +=  alignmentTerm(self_agent, current_neighbors, this->VAT_options_.VAT_params) + 
                    attractionTerm(self_agent, current_neighbors, this->VAT_options_.VAT_params) +
                    repulsionTerm(self_agent, current_neighbors, this->VAT_options_.VAT_params) +
                    shillTerm(self_agent, obstacles, this->VAT_options_.VAT_params);

// Add the target attraction if this agent has a defined target
if (this->VAT_options_.target_position.has_value())
{
    summed_velocity += targetAttraction(self_agent, this->VAT_options_.target_position.value(), this->VAT_options_.VAT_params);
}
// Limit speed if too high
if (summed_velocity.norm() > VAT_options_.VAT_params.v_max)
{
    summed_velocity = VAT_options_.VAT_params.v_max * summed_velocity.normalized();
}
```

The altitude is handled separately from the "x-y" plane because we handle three different modes:
- "desired altitude": 2D flocking at fixed altitude,
- "min altitude": 3D flocking above a certain altitude. All agents below the minimal altitude are pushed upwards,
- "unbiased flocking: pure 3D flocking.

```c++
// Altitude controller if defined.
if (this->VAT_options_.desired_fixed_altitude.has_value())
{
    // Proportional controller with deadband for fixed altitude
    const float altitude_error = this->VAT_options_.desired_fixed_altitude.value() - self_agent->position[2];

    if (altitude_error > this->altitude_deadband_ || altitude_error < -this->altitude_deadband_)
    {
        velocity_heading.velocity.z = 0.1 * altitude_error;
    }
    else
    {
        velocity_heading.velocity.z = 0.0;
    }
}
else if (this->VAT_options_.desired_min_altitude.has_value() && self_agent->position[2] < this->VAT_options_.desired_min_altitude.value())
{

    // Proportional controller for minimal altitude
    const float altitude_error = this->VAT_options_.desired_min_altitude.value() - self_agent->position[2];

    velocity_heading.velocity.z = std::max(0.5, 0.1 * altitude_error);
}
else
{
    // Otherwise, unbiased 3D flocking
    velocity_heading.velocity.z = summed_velocity[2];

}
```

