# Installation


DANCERS can either be install in a Docker container or compiled from source. If you wish to use the virtualization variation, you must compile it from source.

## Run DANCERS in a Docker container
The easiest way to run DANCERS is to use Docker. A Dockerfile has been prepared to enable you to build your own *docker image*, but I do not provide the pre-built image as it weights multiple gigaoctets.

To build the docker image, run the following commands:
```sh
cd dancers_ws/docker
docker build tutorials_env -t tutorials_img
```
This step might take several minutes and downloads many software, so make sure to have a solid internet connection.

Once the image is built, you can run a *docker container* based on this image, and use DANCERS from this container. The following commands are meant for Linux Ubuntu with the X window management software:

```sh
xhost +local:docker
docker run --rm -it -e "TERM=xterm-256color" -e "DISPLAY=$DISPLAY" -v "/tmp/.X11-unix:/tmp/.X11-unix" -v "$HOME/.Xauthority:/root/.Xauthority:ro" --network host --name container_name image_name
```

It does the following:
- `--rm` Delete the container once shutdown
- `-it` interactive mode
- `-e "TERM=xterm-256color"` so that we have nice colors in the terminal, even inside the container
- `-e "DISPLAY=$DISPLAY"` use the display that is already used by the host (usually `:0` or `:1`)
- `-v "/tmp/.X11-unix:/tmp/.X11-unix"` and `-v "$HOME/.Xauthority:/root/.Xauthority:ro"` give the container access to the X server running on the host, with the right authority
- `--network host` bridges the network of the host to the container
- `--name container_name` give a name to the container
- `image_name` the name of the image

Once you have entered the container, you can try to run DANCERS by launching the first tutorial:
```sh
cd dancers_ws
python3 src/launch/tutorials/launch_tutorial_1.py
```

## Compile DANCERS from source

These instructions are basically the content of the Dockerfile, but with more explanations. They were tested on Ubuntu 22.04.

The easiest way to compile DANCERS is with the `colcon` tool from ROS2. 

1. [Install ROS2](https://docs.ros.org/en/humble/Installation.html) (DANCERS was developed and tested with ROS2 Humble)
2. Install dependencies
```sh
sudo apt update && apt install -y --no-install-recommends git cmake wget lsb-release gnupg libqt5gui5 ubuntu-gnome-desktop g++ python3 freeglut3-dev tmux nano gdb
```
3. Install ns-3 (DANCERS was developed and tested with ns-3.42)
```sh
wget https://www.nsnam.org/release/ns-allinone-3.42.tar.bz2 && tar -jxvf ns-allinone-3.42.tar.bz2

cd ns-allinone-3.42/ns-3.42 && ./ns3 configure --prefix=$HOME/ns3.42 && ./ns3 install

rm ns-allinone-3.42.tar.bz2
```
4. If you wish to use Gazebo, install it (DANCERS was developed and tested with Gazebo Garden and Harmonic)
```sh
sudo curl https://packages.osrfoundation.org/gazebo.gpg --output /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg 
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" | sudo tee /etc/apt/sources.list.d/gazebo-stable.list > /dev/null
sudo apt update && sudo apt install -y \
    gz-harmonic
```
5. If you wish to use the PX4 Autopilot, install it (DANCERS was developed and tested with PX4 1.14 and 1.16)
```sh
git clone https://github.com/PX4/PX4-Autopilot.git --recursive --branch release/1.16

# If you want to use Gazebo Harmonic with the PX4 Autopilot, you need this commit, but it is not needed for Gazebo Garden:
git fetch https://github.com/jmackay2/PX4-Autopilot.git fix_gazebo_harmonic:fix_gazebo_harmonic
git cherry-pick bf4408b772f2bc398a5398dabd4bfa67a96ec1b5

cd PX4-Autopilot 

./Tools/setup/ubuntu.sh

make px4_sitl_default

# Install MicroXRCE-DDS Agent
git clone https://github.com/eProsima/Micro-XRCE-DDS-Agent.git && \
    cd Micro-XRCE-DDS-Agent && \
    mkdir build && \
    cd build && \
    cmake .. && \
    make && \
    make install && \
    ldconfig /usr/local/lib/
```
6. Setup your `LD_LIBRARY_PATH`, `PATH` and source ROS2 in the `.bashrc`
```sh
echo "export LD_LIBRARY_PATH=$LD_LIBRARY_PATH:$HOME/ns3.42/lib" >> ~/.bashrc && \
    echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc && \
    echo "source /home/$USERNAME/sim_ws/install/setup.bash" >> ~/.bashrc && \
    echo "export PATH=\$PATH:$HOME/ns3.42/lib/cmake" >> ~/.bashrc
```
7. Build DANCERS
```sh
git clone -b v1.0 https://github.com/Chroma-CITI/DANCERS sim_ws --recursive
cd sim_ws
colcon build --cmake-args -DCMAKE_CXX_FLAGS='-w'
export GZ_SIM_RESOURCE_PATH=/home/$USERNAME/PX4-Autopilot/Tools/simulation/gz/models 
export ROS_WS=/home/$USERNAME/sim_ws
```
8. Finally, you can test if DANCERS was properly installed by running the tutorials:
```sh
cd sim_ws
python3 src/launch/tutorials/launch_tutorial_1.py
```