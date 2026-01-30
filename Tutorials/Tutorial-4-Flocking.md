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

## Obstacles in the simulation

Before diving in the details of the flocking module and the network module, we will explore how obstacles are simulated in DANCERS. 

Within DANCERS, obstacles are static and known before start. They are defined in the global configuration file, and hence known by each module of the simulation. This architecture is highly convenient in the way that there is no need to exchange information about obstacles between the modules: everyone gets the same obstacle definition, and obstacles never change.

With that in mind, you might deduce that obstacles are initialized three times: 
- In the physics simulator: obstacles are needed to generate collisions and be visualized,
- In the network simulator: obstacles may block the radio signal between two nodes,
- In the flocking module: obstacles must be known to compute obstacle-avoiding force.

### Network side
In ns-3, obstacles can be handled with [the Buildings module](https://www.nsnam.org/docs/release/3.46/models/html/buildings.html). In this module, obstacles are restricted to be extremely simple, a limitation that DANCERS inherit. Thus, in DANCERS obstacles must be axis-aligned bounding-boxes (AABBs) also known as cuboids.

In the file `basic_wifi_adhoc_with_controller.cpp`, you'll find how the obstacles are created in the simulation, under the form of a `ns3::Building` object, based on the obstacles defined in the configuration file: 
```c++
// Initialize the buildings in the environment
if (YAML::Node buildings = this->config_["obstacles"])
{
    for (const auto& building : buildings)
    {
        double x_min = building["x"].as<double>() - building["size_x"].as<double>() / 2;
        double y_min = building["y"].as<double>() - building["size_y"].as<double>() / 2;
        double z_min = 0.0;
        double x_max = building["x"].as<double>() + building["size_x"].as<double>() / 2;
        double y_max = building["y"].as<double>() + building["size_y"].as<double>() / 2;
        double z_max = building["size_z"].as<double>();
        Ptr<Building> ns3_building = CreateObject<Building>();
        ns3_building->SetBoundaries(Box(x_min, x_max, y_min, y_max, z_min, z_max));
        ns3_building->SetBuildingType(Building::Office);
        ns3_building->SetExtWallsType(Building::ConcreteWithWindows);
        ns3_building->SetNFloors(1);
        ns3_building->SetNRoomsX(1);
        ns3_building->SetNRoomsY(1);

        RCLCPP_DEBUG(this->get_logger(), "Created a building with boundaries (%f, %f, %f, %f) and height %f", x_min, y_min, x_max, y_max, z_max);
    }
}
```

Note that we define the type of building (here, `Office`), a type for the external walls of this building (`ConcreteWithWindows`), and the number of rooms/floors, that will in turn create internal walls for the building (here, there is no internal walls). All of these parameters change the propagation properties of the building.

### Physics side
This tutorial uses `mini_dancers`, that doesn't support collisions, so obstacles are only used for visualization in Rviz2. To visualize the obstacles in Rviz, the physics connector publishes on a ROS2 topic to which Rviz can subscribe. Here, the topic is `obstacles`, of type `MarkerArray`:
```c++
this->obstacles_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("obstacles", 10);
```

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

> Note that, to be able to compute the `shillTerm`, the flocking code must know the definition of the obstacles. Just like the network side and the physics side, the flocking module reads the obstacles from the configuration file and keeps track of them. A simple custom library has been written to manipulate obstacles, that can be found in `common/include/cuboid_obstacle_util.hpp`.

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

## Network simulation

Similar to tutorials 2 and 3, the UAVs in this tutorial are interconnected through an ad-hoc Wi-Fi network, so we will not discuss the unchanged code. So, what changed ? The file `network_connectors/ns3_connector/src/basic_wifi_adhoc_with_controller.cpp` is almost identical to the network simulations of tutorials 2 and 3, with two additions:
- The node regularly (and asynchronously) calls the ROS2 service `get_agents_velocities`,
- The agents are now equipped with a new network application named "FlockingApplication".

The first point allows to get the flocking command of each UAV based on its state and the state of its neighbors, this has already been explained.

The second point refers to how the agents in the fleet regularly exchange their position and velocity. The process is quite simple: each UAV regularly broadcasts a *heartbeat* message containing its position and velocity. On a different port, each UAV also listens to any incoming *heartbeat* message.
When an agent successfully decodes a *heartbeat* message, it registers the sending UAV as a neighbor, and saves its current position and velocity. When a neighbor has not been heard for more that a certain timeout threshold, the neighbor is erased from the neighbors' list.

Let's have a closer look at the file `network_connectors/ns3_connector/include/ns3_connector/applications/flocking-application.cpp`. It actually contains the definitions of two `ns3::Application` and one `ns3::Header` classes:
- `FlockingBroadcaster`: regularly broadcasts *heartbeat* messages (position and velocity)
- `FlockingReceiver`: opens a port and continuously listens for incoming *heartbeat* messages.
- `FlockingHeader`: the definition of a 49 bytes message containing two 3D vectors for position and velocity, each value encoded on 8 bytes. The last byte of the message, unused for now, contains the role of the agent.

The code of this "flocking" application is very close from the *waypoint_broadcast* application previously explained, so we will not explain the code in detail.

The neighborhood logic implemented by each agent is not contained in the ns-3 application, but directly in the network simulation file (`basic_wifi_adhoc_with_controller.cpp`). We use the "TraceCallback" mechanism of ns-3 to plug a callback method called every time a `FlockingReceiver` successfully receives a *heartbeat* message:

When we create the application on the ns-3 node corresponding to a robot, we bind the method `flocking_receiver_clbk` to the ns-3 "Trace" `Rx` of the application `FlockingReceiver`:
```c++
if (flocking_receiver->TraceConnect("Rx", std::to_string(agent_id.value()), MakeCallback(&BasicWifiAdhoc::flocking_receiver_clbk, this)))
{
    RCLCPP_DEBUG(this->get_logger(), "Connected receiver to node %d", agent_id.value());
}
```

In the file `flocking-application.cpp`, you can see how this ns-3 Trace is fired, when a heartbeat packet is received (line 285): 
```c++
// Report the event to the trace.
m_rxTrace(packet, peer_id);
```

Coming back to the method `flocking_receiver_clbk`, the logic is pretty clear:
- Get the content of the message, deserialize it.
- Deduce the sender's ID from its IP address.
- Create a neighbor instance for this agent if the ID was not seen before.
- Update this neighbor's position, velocity, ID and "last seen" time.

```c++
/**
 * @brief Callback for the reception of a flocking packet at the application layer
 */
void BasicWifiAdhoc::flocking_receiver_clbk(std::string context, Ptr<const Packet> packet, int peer_id)
{
    uint32_t agent_id = std::stoi(context);

    RCLCPP_DEBUG(this->get_logger(), "[%d] Flocking heartbeat received from %d.", agent_id, peer_id);

    // Read Header and update corresponding neighbor entry (the "NeighborInfo" represents the "freshest" information about a neighbor)
    FlockingHeader fl_hdr;
    packet->PeekHeader(fl_hdr);

    Vector neighbor_position = fl_hdr.GetPosition();
    Vector neighbor_velocity = fl_hdr.GetVelocity();

    // It might be the first time we see this agent, add it to the map
    std::unique_lock lock(this->agents_mutex_);
    if (this->agents_.at(agent_id)->neighbors.find(peer_id) == this->agents_.at(agent_id)->neighbors.end())
    {
        this->agents_.at(agent_id)->neighbors[peer_id] = NeighborInfo();
    }

    this->agents_.at(agent_id)->neighbors.at(peer_id).position = Eigen::Vector3d(neighbor_position.x, neighbor_position.y, neighbor_position.z);
    this->agents_.at(agent_id)->neighbors.at(peer_id).velocity = Eigen::Vector3d(neighbor_velocity.x, neighbor_velocity.y, neighbor_velocity.z);
    this->agents_.at(agent_id)->neighbors.at(peer_id).id = peer_id;
    this->agents_.at(agent_id)->neighbors.at(peer_id).last_seen = Simulator::Now().ToInteger(Time::US);
    // this->agents_.at(agent_id)->neighbors.at(peer_id).link_quality = rxPow;
    this->agents_.at(agent_id)->neighbors.at(peer_id).link_type = LinkType::FlockingLink;

    this->agents_.at(agent_id)->heartbeat_received++;

}
```