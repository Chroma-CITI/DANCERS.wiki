In this tutorial, we see how the core machinery of DANCERS works. We REALLY keep it simple and don't even introduce real simulators.

The goals of this tutorial are the following:
> 1. Understand the functioning of the **Coordinator** and **Core connector** modules
> 2. Familiarize with the launch procedure
> 3. Familiarize with the `tmux` interface

# First launch
We'll first launch the tutorial, and then explore the code base. To start, run the following commands:
```
cd dancers_ws
python3 src/launch/tutorials/launch_tutorial_1.py
```

You should see a `tmux` window with 3 "panels". In each panel, there is a terminal displaying the standard output of one module, as in the following picture:

![](images/tutorial_1_tmux.png)

If you don't know `tmux`, look at [this page](https://tmuxcheatsheet.com/) !
In particular to exit the session before the end of the simulation, the command is `Ctrl` + `b` `:` `kill-session`. :) 

Three ROS2 nodes were launched by the python file:
- the `coordinator` node (top left)
- the `empty_connector_net` node (top right)
- the `empty_connector_phy` node (bottom)

# Understanding the code

## Launch system
We'll first have a look at the launch system. The philosophy is to have a single python file for configuration and launch, called the `launcher`. Python is super-easy to edit and understand, and very versatile, which is just practical overall. The workflow is the following:

1. The user edits the configuration inside the `launcher` python file and runs it,
2. The `launcher` generates a directory structure for the experiment, in which it creates `YAML` configuration files,
3. The `launcher` opens a `tmux` session and runs the different modules of DANCERS in separate panels.

Let's take a look at the `main()` function where we find the necessary parameters for any DANCERS simulation:

```python
# --- User parameters ---
base_params = {
    "experiment_name": "tutorial_1",
    "simulation_length": 1,      # in s
    "sync_window": 100000,       # in us
    "phy_step_size": 100000,     # in us
    "net_step_size": 100000,     # in us
    
    "net_use_uds": True,
    "net_uds_server_address": "/tmp/net_server_socket",
    "net_ip_server_address": "127.0.0.1",
    "net_ip_server_port": 10000,

    "phy_use_uds": True,
    "phy_uds_server_address": "/tmp/phy_server_socket",
    "phy_ip_server_address": "127.0.0.1",
    "phy_ip_server_port": 10000,

    "save_compute_time": False
}

empty_connectors_params = {
    "net_sleep_time": 1000000,
    "phy_sleep_time": 1000000,
}

base_params.update(empty_connectors_params)
```
Let's dive into each parameter:
- `experiment_name`: Self-explanatory.
- `simulation_length`: A simulation always starts at 0.0 seconds and will exit after `simulation_length`, expressed in seconds.
- `sync_window`: This is the time between two synchronizations of the physics and network sides, expressed in microseconds.
- `phy_step_size`: The chunk of time that will be executed at once by the physics simulator.
- `net_step_size`: The chunk of time that will be executed at once by the network simulator.

Then, for each side:
- `net_use_uds`: Defines the socket type to use (True: UDS).
- `phy_uds_server_address`: The name of the UDS socket file.
- `phy_ip_server_address`: The IP address of the TCP endpoint in case TCP is used.
- `phy_ip_server_port`: The port for the TCP endpoint.
- `save_compute_time`: If True, compute time will be saved for each module.

In this simulation, we use a special type of connector that sleeps at each iteration, to model computation time. We define the sleeping time at each simulation step:
- `net_sleep_time`: For the network connector.
- `phy_sleep_time`: For the physics connector.

Next we call a function that prepares the directory structure for the files of this experiment:
```python
# --- Prepare clean experiment folder ---
prepare_experiment_folder(base_params["experiment_name"])
```
In DANCERS, a simulation is identified by its `experiment_name` and an `instance_id` (defined below). The launcher will create the following directory structure at the root of the workspace:
```
dancers_data
└── tutorial_1          <- experiment_name
    └── instance_1      <- instance_<instance_id>
        ├── config
        │   └── configuration.yaml
        └── results     <- (created later)
```
If you try to re-run the same `launcher`, it will warn you that this `experiment_name` already exists and only offer you two choices: erase everything and run the simulation again, or abort. This way, we are always certain that the results contained in the `experiment_name` folder correspond to `configuration.yaml`.

Next, we find the following lines:
```python
seeds = [42]

configs_paths = []
instance_id = 1
for cfg in configs:
    for seed in seeds:
        cfg_with_seed = cfg.copy()
        cfg_with_seed["seed"] = seed
        path = generate_config_file(cfg_with_seed, instance_id=instance_id)
        configs_paths.append(path)
        print(f"Saved config: {path}")
    instance_id += 1
```
Here, we can define multiple configurations to be tested in a single launch. For each configuration, a new folder `instance_<instance_id>` will be created but for now, we'll ignore this part, we only need one `YAML` configuration file. However, the `seeds` list enables the user to create multiple configuration files, each with a different seed.

The `seed` parameter is a very important for reproducibility. All the randomness of the simulation should always be seeded with this value, which means two runs of the same configuration file (including the seed) will give **exactly** the same results.

Finally, we find the following lines:
```python
network_package_node = "empty_connector empty_connector_net"
physics_package_node = "empty_connector empty_connector_phy"

launch_sim_components_in_tmux(configs_paths[0], network_package_node, physics_package_node, session_id=1, remain_on_exit=False)
```
Where we define which connector to use, as a *package* / *node* pair, which is standard in ROS2. For example here, we use the `empty_connector_phy` node from the `empty_connector` package.

Then, we call the function that launches the `tmux` session. It takes as input the path to the configuration file to use, the *package* / *node* pair for each connector, and a `session_id` (to be able to run multiple simulations at once, don't mix it with the `instance_id` !!).

## Coordinator
Now that we've seen how we launch the different nodes, we can deep dive on the modules themselves, and we will start with the **Coordinator**.

The Coordinator is a standard C++ ROS2 node that has two purposes:
1. Keep both sides of the simulation synchronized,
2. Update the global simulation time by publishing on `/clock`.

We will not comment the code itself, we only explain the procedure that the Coordinator follows.

The Coordinator runs two threads in parallel for communication with the connector (and another thread to limit the real-time-factor), and never exists its constructor, except at the end of the simulation*. 

> **\*** this means that the coordinator cannot actually "subscribe" to any ROS2 topic, because it doesn't start "spinning" if its constructor did not finish, but that's completely okay.

Each thread handles a message exchange procedure with its associated Connector. We use the Protobuf library for serialization / deserialization, and the synchronization messages (`DancersUpdate`) are defined in a separate ROS2 package (called `protobuf_msgs`). The `DancersUpdate` message is very simple, it has two fields: 
- `MsgType`: [BEGIN / END / CLOSE]
- `payload`: bytes

The procedure starts with the Coordinator sending a BEGIN message. When it has computed the next `step_size` microseconds, the Connector answers with an END message, and the operation is repeated until the end of the simulation. To signal that the simulation is over, the Coordinator sends a CLOSE message, and both the Coordinator and the Connector close their respective sockets.

The Coordinator does not need to know the format of the `payload` field. It simply passes the bytes content to the other Connector.

## Connectors
Now, we will see how a Connector is constructed. To facilitate the creation of connectors for new simulators, we've bundled the core functionalities of co-simulation in `connector_core` package. In this package, the class `Connector` is designed. It handles the message exchange procedure with the Coordinator, and some other co-simulation related features needed for all connectors.

All the connectors must inherit from the `Connector` class, and implement its two pure-virtual functions:
```c++
/* Pure virtual methods to be implemented by subclasses */
virtual void ReadConfigFile() = 0;
virtual dancers_update_proto::DancersUpdate StepSimulation(dancers_update_proto::DancersUpdate update_msg) = 0;
```

This package is built as a pure-header *INTERFACE* library.

Now, let's have a look at the `empty_connector_net.cpp` file in the `empty_connector` package:
```c++
#include <connector_core/connector.hpp>

class EmptyConnector : public Connector
{
public:
    EmptyConnector()
    : Connector("empty_connector_net")
    {
        RCLCPP_INFO(this->get_logger(), "EmptyConnector (NET) started");

        this->ReadConfigFile();

        // Start Loop() in a separate thread so constructor can finish
        loop_thread_ = std::thread(&EmptyConnector::Loop, this);
    }
    ...
}
```
Here, we see that the `EmptyConnector` class inherits from `Connector`. In its constructor, it first calls the constructor of the base class with the node name as argument. Then, it reads the configuration file, and finally it starts the `Loop()` function in a separate thread. We need to run the simulation loop in a thread because otherwise, the underlying ROS2 node would never "spin".

Finally, notice the `StepSimulation()` method. This is the method that every Connector must implement and that holds the simulation logic that is executed at each simulation step. Here, it doesn't do much: it only sleeps for the time specified in the launcher and prints the current iteration number and current time.

```c++
dancers_update_proto::DancersUpdate StepSimulation(dancers_update_proto::DancersUpdate) override
{
    // Sleep 1 sec
    std::this_thread::sleep_for(std::chrono::microseconds(this->sleep_time_));

    RCLCPP_INFO(this->get_logger(), "Finished iteration %ld (time = %f s)", this->it, this->it*this->step_size);
    
    return this->GenerateResponseProtobuf();
}
```

I encourage you to launch the tutorial again, and possibly play with the parameters in `launch_tutorial_1`. For example, you could modify `net_step_size` to `50000` to understand the behavior of the synchronization when the network and physics connector do not have the same step length.

In this first tutorial, we've seen how to launch a DANCERS simulation, the basic functioning of the modules and the logic of the synchronization. You can now move on to the next tutorial, where the real fun begins! 