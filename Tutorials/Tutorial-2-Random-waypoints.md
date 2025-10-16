In this second tutorial, we build our first Networked Multi-Robot System (NMRS) simulation. 

The goals of this tutorial are the following:
> 1. Learn how to interface a network and a physics simulator with DANCERS
> 2. Familiarize with ns-3 and see how to create a standard ad-hoc Wi-Fi network
> 3. Understand ns-3's "application" module
> 4. See how UAV control can be implemented and visualized, using mini_dancers

Although it is still a toy project, this tutorial introduces many concepts and the codebase grows considerably compared to tutorial 1. I recommend taking small steps and regularly "playing" with tutorial's code to better understand it.

# Task description
In this tutorial, we will create a toy task scenario in which the network and the robot control influence each other. The task is as follows:

**A fleet of cooperative UAVs, interconnected through an ad-hoc Wi-Fi network, must navigate to random waypoints selected by a leader, while staying in formation.**

This task can thus be described as follows:
- A group of **N** UAVs start in a formation, each UAV saves its starting position
- Every **T<sub>RWP</sub>** seconds, a leader UAV (arbitrarily, agent 0) selects a new random waypoint **P**.
- The leader continuously broadcasts **P** using Wi-Fi
- The fleet must navigate to **P** while staying in formation
 

To simulate this task, we will use **ns-3** as the network simulator and **mini dancers** as the physics simulator. 

# First launch

As in tutorial 1, everything has been prepared and you can launch the second example straight away with the following command:
```
cd dancers_ws
python3 src/launch/tutorials/launch_tutorial_2.py
```

You should see an output similar to this:

![](images/tutorial_2_tmux_rviz.png)

On top of the `tmux` session that you already know, an `rviz2` window opens and showcases a group of UAVs flying in formation to random waypoints.

Open the `launch_tutorial_2.py` file and notice that we now launch "real" connectors:
```python
network_package_node = "ns3_connector basic_wifi_adhoc"
physics_package_node = "mini_dancers mini_dancers"
```
Let's dive in to understand how this application has been set up!

# Understanding the code

## Network simulation
The main network simulation code is in `src/network_connectors/ns3_connector/src/basic_wifi_adhoc.cpp`.

The first thing to notice is that **ns-3** is included as a library:
```c++
#include <ns3/core-module.h>
#include <ns3/mobility-module.h>
#include <ns3/wifi-module.h>
#include <ns3/internet-module.h>
#include <ns3/propagation-loss-model.h>
#include "ns3/buildings-module.h"
```
Also, the ns-3 objects being in the `ns3` namespace, we globally use it to avoid having to type `ns3::` a thousand times:
```c++
using namespace ns3;
```
Next, we see that this connector also inherits from the core connector functions defined in the `Connector` class:
```c++
class BasicWifiAdhoc : public Connector
```
In the constructor, we find the initial configuration of the network simulation: 
1. Read the configuration file,
2. Configure ns-3
3. Initialize the agents (and the network)
4. Install network applications on the agents (waypoint broadcaster / receiver)
5. Initialize waypoint generation to be random
6. Call the Loop() function to start simulation

### ns-3 configuration
In `ConfigureNs3()`, we use the parameters defined in the `YAML` configuration file to configure ns-3 globally. It starts by setting the random number generator's seed with the one defined in the configuration file:
```c++
SeedManager::SetRun(getYamlValue<int>(this->config_, "seed"));
```
> **Note**: The templated function `getYamlValue<T>()` is just a utility function that improves the runtime error message when a yaml key is not found, which I find super practical. It is defined in `src/common/include/yaml_util.hpp` if you want to take a look.

Next, we initialize an empty `NodeContainer`, notice how we keep it as a private attribute of the class, so that it can be accessed by all methods:
```c++
this->nodes = NodeContainer();
```
This tutorial is not about ns-3 and I will not detail how the network simulation works. ns-3 is extensively documented, you should look at their tutorials to understand the "ns-3 philosophy".

Next, we create the objects that allow us to create a Wi-Fi network. In DANCERS, robots can dynamically enter and leave the simulation (although not in this tutorial). To be able to initialize a new robot at any time, we define and save a node configuration, and apply it later to the nodes. The main ns-3 objects required to easily install Wi-Fi capabilities to a node are the following:
- `WifiHelper`: defines the Wi-Fi standard, the rate adaptation algorithm, etc.
- `WifiMacHelper`: defines the medium access control (MAC) layer
- `WifiPhyHelper`: defined the physical (PHY) layer

And we also initialize the objects responsible to install IP capabilities to the node: 
- `InternetStackHelper`

I will not dive more into the network configuration for this tutorial, as it is a very standard ad-hoc network configuration that you can find in ns-3's examples. Maybe just note that the line 
```c++
this->wifiMacHelper_->SetType("ns3::AdhocWifiMac");
```
Configures the Wi-Fi network to be 'ad-hoc', which means there is no central access-point but only peer-to-peer communication.

### Robots initialization
Now, it is time to initialize the agents, and here explanation is necessary. As mentioned above, in DANCERS, agents can be created dynamically during the simulation. This feature is not used in this tutorial, but it is better to directly understand the agent spawning procedure before moving on to more complex simulations. 

To respect the ROS2 philosophy, we spawn agents using a ROS2 message holding the necessary information to create the agent. For this reason, in `InitAgents()` we first create a ROS2 message `AgentStruct` and then pass it to the `SpawnUavClbk()` method that will effectively create the agent. Later, we will connect a ROS2 subscriber to this callback, that creates the agent dynamically.
```c++
void BasicWifiAdhoc::InitAgents()
{
    for (unsigned int i=0; i < getYamlValue<unsigned int>(this->config_, "robots_number"); i++)
    {
        dancers_msgs::msg::AgentStruct agent_ros_msg;

        // Agent's ID
        agent_ros_msg.agent_id = i;
        // Agent's initial position and velocity is arbitrarily defined for the first iteration. After that, it comes from the physics simulator
        agent_ros_msg.state.position.x = float(i);
        agent_ros_msg.state.position.y = 0.0;
        agent_ros_msg.state.position.z = 1.0;
        agent_ros_msg.state.velocity.x = 0.0;
        agent_ros_msg.state.velocity.y = 0.0;
        agent_ros_msg.state.velocity.z = 0.0;
        agent_ros_msg.state.heading = 0.0;

        this->SpawnUavClbk(agent_ros_msg);
    }
}
```
It is in `SpawnUavClbk()` that the real agent creation happens. In most multi-robot simulations, it is useful to hold a list of the existing robots, that represent the state they are in. In DANCERS, agents are identified by a global ID, and we hence store an `Agent` object in a map:
```c++
std::map<uint32_t, std::unique_ptr<Agent>> agents_;
```
The `Agent` struct is defined in `src/common/include/agent.hpp` if you want to take a look at it.

The robot creation procedure, on the network side, consists then to first check if an agent with this ID does not already exist, creating the associated ns-3 node and configuring the networking capabilities of this node.

In ns-3, a Wi-Fi node must be associated to a `MobilityModel`. Within DANCERS, the mobility of the robots will be handled by the physics simulator, but we still need a way to tell ns-3 where the robots are. For this reason, we use the `ConstantVelocityMobilityModel` object. At each simulation step, the position of the robots will be updated with information received from the physics side.

Finally, we create the `Agent` object and store it in the `agents_` map. Notice how the `Agent` struct holds a pointer to its associated `ns3::Node` object.

> **Note**: You may have notice that the `ns3` namespace is never used (because we globally use it), except for the `ns3::Node` object, for example in the line:
> ```c++
> Ptr<ns3::Node> new_node = CreateObject<ns3::Node>();
> ```
> This is because the ROS2 library, `rclcpp`, also defined a `rclcpp::Node` object (the ROS2 "Node" we keep talking about). During compilation, c++ can struggle to know which `Node` to use, so it's better to explicitly namespace it.

### Network applications
In ns-3, it is necessary to install an "application" on a node to make it send messages. Some basic applications are native in ns-3, but they are mostly designed to study the network, and not particularly suited for a specific purpose. However, ns-3 is easily extendable and we can thus create our own application without much burden.

The code for the custom application is in `src/network_connectors/ns3_connector/include/ns3_connector/applications/`.

We will define two applications:
- A **Waypoint Broadcaster**: every **T<sub>RWP</sub>**, send the current waypoint that must be followed, using UDP broadcast.
- A **Waypoint Received**: opens a port to receive a UDP packet holding a waypoint.

Every custom ns-3 application must inherit from `ns3::Application` and implement its virtual methods. There is nothing unusual about the two applications defined for this tutorial, so refer to the ns-3 manual and the code to understand how it is done.

In ns-3, to send "real" data inside a packet, you must add a `Header` to the packet. For our applications, we define a custom `WaypointHeader` (that inherits from `ns3::Header`, you know the drill) that just holds a position vector in 3D. Maybe two interesting methods to read are `WaypointHeader::Serialize` and `WaypointHeader::Deserialize`, where the reader can understand how we send floating-point values on the network.

In ns-3, the notion of **TraceSource** is central and must be understood. We use Trace to "hook" functions that will be called at particular moments in the application. For example, when a packet is received by a `WaypointReceiver` application, it calls its `Rx` trace. We then simply hook a function to this trace, and save the waypoint received by this node for later use:

In `BasicWifiAdhoc::AddWaypointReceiver()`:
```c++
...
// Connect trace callback
if (waypoint_receiver->TraceConnect("Rx", std::to_string(agent_id.value()), MakeCallback(&BasicWifiAdhoc::waypoint_receiver_clbk, this)))
{
    RCLCPP_DEBUG(this->get_logger(), "Connected trace to waypoint receiver on Agent %d.", agent_id.value());
}
...
```
and then:
```c++
void BasicWifiAdhoc::waypoint_receiver_clbk(std::string context, Ptr<const Packet> packet, int peer_id)
{
    uint32_t nodeId = std::stoi(context);

    WaypointHeader header;
    packet->PeekHeader(header);

    Vector waypoint = header.GetPosition();
    
    this->current_waypoints_[nodeId] = waypoint;
    
    RCLCPP_INFO(this->get_logger(), "Received a new waypoint from Agent %d: (%f, %f, %f)", peer_id, waypoint.x, waypoint.y, waypoint.z);
}
```

### Simulation loop
Now that the network is configured, the robots are spawned and the communication stack has been installed on them, we can start the simulation loop. Let's take a look at the `StepSimulation()` method, it is quite simple:
```c++
dancers_update_proto::DancersUpdate StepSimulation(dancers_update_proto::DancersUpdate update_msg) override
{
    this->UpdateAgentsPosition(update_msg);

    // Once all the events are scheduled, advance W time in the simulation and stop
    Simulator::Stop(Seconds(step_size));

    Simulator::Run();

    RCLCPP_DEBUG(this->get_logger(), "Finished iteration %ld", this->it);
    
    return this->GenerateResponseProtobuf();
}
```
The first action of the loop is to fetch the robots' positions received from the physics simulator, and to update the ns-3 nodes accordingly.

Next, we run ns-3 for `step_size` seconds. The procedure is to set a stopping point with `ns3::Simulator::Stop()` and then `Run()` the simulator until a stopping point is reached.

Finally, we generate the Protobuf message that will be sent to the physics simulator.

Here, we can take time to reflect on an important principle of co-simulation. When designing an experiment in co-simulation, it is extremely important to properly define the information exchanged between the two simulators, keeping in mind that the more information is exchanged, the bigger the *overhead* will be (the amount of time spent with both simulators idle). For our random waypoint application, we need two things:
1. The positions of the robots must flow from the physics simulator to the network simulator (to accurately simulate radio signal propagation)
2. The current waypoint followed by each robot must be transferred to the physics simulator

So, in the direction network $\rightarrow$ physics, we need to send a list of 3D vectors that represent the waypoints that each robot must follow:
```c++
dancers_update_proto::DancersUpdate GenerateResponseProtobuf()
{
    dancers_update_proto::DancersUpdate response_msg;
    response_msg.set_msg_type(dancers_update_proto::DancersUpdate::END);

    dancers_update_proto::PoseVector waypoints_vector;
    for (const auto& [agent_id, waypoint] : this->current_waypoints_)
    {
        std::shared_lock lock(this->agents_mutex_);
        dancers_update_proto::Pose* waypoint_msg = waypoints_vector.add_pose();
        waypoint_msg->set_x(waypoint.x + this->agents_.at(agent_id)->initial_position.x());
        waypoint_msg->set_y(waypoint.y + this->agents_.at(agent_id)->initial_position.y());
        waypoint_msg->set_z(waypoint.z + this->agents_.at(agent_id)->initial_position.z());
        waypoint_msg->set_agent_id(agent_id);
    }
    std::string waypoints_serialized;
    waypoints_vector.SerializeToString(&waypoints_serialized);

    response_msg.set_payload(gzip_compress(waypoints_serialized));

    return response_msg;
}
```
We use a custom Protobuf message `PoseVector` (it is defined in `src/protobuf_msgs/protobuf/pose_vector.proto`!) to which we add, for each agent, the currently followed waypoint (which is the sum of the waypoint received from the leader and the initial position, to keep the initial formation).

## Physics simulation
The main physics simulation code is in `src/physics_connectors/mini_dancers/src/mini_dancers.cpp`.

Mini-dancers is a multi-UAV simulator based on the [dynamic model of a multi-rotor from the Prague CTU MRS group](https://github.com/ctu-mrs/mrs_multirotor_simulator).

The global logic follows the one of the network simulation, with first the initialization of the robots, and then the simulation loop in which the simulation time is advanced step-by-step, and the update message (this time, containing the robots' positions') is prepared.

### Robots initialization
Similarly, we first create a ROS2 message `AgentStruct` and then call the callback that actually spawns the robots.

This time, the initial position of the robots matter. We spawn the robots in a grid centered around a point defined in the launcher. Once the ROS2 message is ready, we call `SpawnUavClbk()`. The physics connector also holds a map of the agents, with their ID as key and an `Agent` object as value. 

> **Note**: Each connector maintains its own `std::map<uint32_t, std::unique_ptr<Agent>> agents_`. Although similar, **these two lists are completely independent**, there is no shared memory between the two connectors!

Along with the creation of the `Agent` struct, `SpawnUavClbk()` creates the object that simulates the dynamics of a multirotor, `UavSystem`:
```c++
// Default ModelParams is the x500 configuration
MultirotorModel::ModelParams x500_params = MultirotorModel::ModelParams();
// Enable ground
x500_params.ground_enabled = true;

agent_ptr->uav_system = std::make_shared<UavSystem>(x500_params, agent_ptr->position, agent_ptr->heading);
```

Again, notice how the `Agent` object holds a pointer to the `UavSystem` object.

Once all agents have been spawned, we can start the simulation, which brings us to the simulation loop.

### Simulation loop 
In `StepSimulation()`, we first get the information from the network connector, *i.e.* the list of currently followed waypoints. In this tutorial, the robots are controlled in position (the highest possible level), but many other controllers are included in the CTU's `UavSystem`, including direct motor thrust control, velocity/yaw, etc.

Once the controller of each robot has been updated, we need to step the simulation. We multi-thread the computations for stepping each robot, as they are completely independent: 
```c++
// Multithread the step computations. Each thread is dedicated to a single agent, so we don't need to lock anything
std::vector<std::thread> workers;
for (auto& [id, agent] : this->agents_)
{
    workers.push_back(std::thread([&agent, this]() {
        agent->uav_system->makeStep(this->step_size);
    }));
}
for (auto& worker : workers)
{
    worker.join();
}
workers.clear();
```

Finally, the `DisplayRviz()` method is called. This is a function that, based on the information contained in the `agents_` map, publishes ROS2 messages that can then be used to visualize the simulation in `rviz2`. In this tutorial, we publish on two topics: 
- **agent_poses** (`geometry_msgs::msg::PoseArray`): The poses of the agents (including attitude)
- **id_markers** (`visualization_msgs::msg::MarkerArray`): The ID number of each agent, displayed slightly at the left of the pose

Finally, `StepSimulation()` generates the message for the network simulator, that is also a `dancers_update_proto::PoseVector` but this time, it contains the agent's position and velocity. 

## Playing with the tutorial
Now that we detailed how this tutorial works, you can play with it, by modifying the parameters of the task.

The initial configuration "works well", the agents navigate all together and keep a rigid formation, there is no waypoint transmission error. However, if you increase the inter-agent distance in the formation, for example `"initial_spacing": 15.0` you will start to notice **the limited range of Wi-Fi communication: only UAVs close to the UAV 0 receive the new waypoint**! 

With that, we finish this second tutorial. We have built our first NMRS simulation using the lightweight simulator mini_dancers. 