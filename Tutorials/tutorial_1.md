# Tutorial 1 (hello world)

In this tutorial, we see how the core machinery of DANCERS works. We REALLY keep it simple and don't even introduce real simulators.

The goals of this tutorial are the following:
> 1. Understand the functioning of the **Coordinator** and **Core connector** modules
> 2. Familiarize with the launch procedure
> 3. Familiarize with the `tmux` interface

## First launch
We'll first launch the tutorial, and then explore the code base. To start, run the following commands:
```
cd dancers_ws
python3 src/launch/tutorials/launch_tutorial_1.py
```

You should see a `tmux` window with 3 "panels". In each panel, there is a terminal displaying the standard output of one module, as in the following picture:

![](/images/tutorial_1_tmux.png)

Three ROS2 nodes were launched by the python file:
- the `coordinator` node (top left)
- the `empty_connector_net` node (top right)
- the `empty_connector_phy` node (bottom)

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