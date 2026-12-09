# ROS 2 Integration for Diana Robots

> **Migration notice:** `diana_ros2` was migrated from
> [`franka_ros2`](https://github.com/frankarobotics/franka_ros2) to support
> Diana arms that communicate through `libdiana`. The repository follows
> the upstream package structure, with robot descriptions, messages,
> hardware interfaces, controllers, MoveIt configuration, and Gazebo
> bringup adapted for Diana robots.
>
> **Note:** `diana_ros2` is not officially supported on Windows.

> **Diana model selection**
>
> A single build supports Diana3, Diana7, and Diana7G2. Select the model at
> launch time using `robot_type` or the robot configuration YAML, depending
> on the launch file. `libdiana` uses the selected model's rate limits and
> checks it against the model reported by the physical robot.
>
> Replace `<diana3/diana7/diana7g2>` in example commands with one supported
> model identifier, for example `robot_type:=diana3`.
>
> To switch to a different physical robot, update the model and IP address
> before launching again. The same build can be reused.

## Table of Contents

- [About](#about)
- [Packages](#packages)
- [Caution](#caution)
- [Setup](#setup)
  - [Prerequisites](#prerequisites)
  - [Local Machine Installation](#local-machine-installation)
  - [Docker Container Installation](#docker-container-installation)
  - [Diana arm types and rate limits](#diana-arm-types-and-rate-limits)
  - [Switch to a different real robot](#switch-to-a-different-real-robot)
- [Test the Setup](#test-the-setup)
  - [Run a sample ROS 2 application](#run-a-sample-ros-2-application)
  - [Run single-arm bringup](#run-single-arm-bringup)
  - [Run a ROS 2 example controller](#run-a-ros-2-example-controller)
  - [Run different controllers for different robots](#run-different-controllers-for-different-robots)
  - [Run multiple robots with namespaces](#run-multiple-robots-with-namespaces)
  - [Run Diana Duo](#run-diana-duo)
    - [Run Diana Duo with MoveIt](#run-diana-duo-with-moveit)
  - [Run Gazebo examples with ROS 2](#run-gazebo-examples-with-ros-2)
  - [Run MoveIt with Gazebo](#run-moveit-with-gazebo)
    - [Run Diana Duo with MoveIt and Gazebo](#run-diana-duo-with-moveit-and-gazebo)
- [Test the Build](#test-the-build)
- [Troubleshooting](#troubleshooting)
  - [UDP receive timeout](#udp-receive-timeout)
  - [Gazebo or visualization does not start](#gazebo-or-visualization-does-not-start)
- [Contributing](#contributing)
- [License](#license)
- [Contact](#contact)

## About

`diana_ros2` integrates Diana arms with ROS 2 through `libdiana` and
`ros2_control`. The `jazzy` branch targets **ROS 2 Jazzy on Ubuntu 24.04**.

| Robot type | Degrees of freedom | Payload |
|---|---:|---:|
| `diana3` | 7 | 3 kg |
| `diana7` | 7 | 7 kg |
| `diana7g2` | 7 | 7 kg |

The stack supports single-arm and dual-arm (Diana Duo) configurations, including
hardware bringup, example controllers, MoveIt 2, and Gazebo.

Diana Duo currently requires two identical arm types for hardware bringup,
fake hardware, MoveIt 2, and Gazebo. 

The examples below use the arm-only configurations. The repository provides a
`Dockerfile` and `docker-compose.yml` for a reproducible Jazzy environment.
Docker is recommended when the host runs a different Ubuntu release.

## Packages

| Package | Description |
|---|---|
| `diana_bringup` | Launch files and run-time configurations for using Diana robots with `ros2_control`. |
| `diana_description` | URDF/Xacro files, meshes, and RViz resources for the Diana robots. Imported through `dependency.repos`. |
| `diana_msgs` | Messages and actions specific to Diana robots. |
| `diana_hardware` | Hardware interface plugins for using Diana robots with `ros2_control`. |
| `diana_semantic_components` | Access to Diana robot state, model, and Cartesian interfaces. |
| `diana_robot_state_broadcaster` | Controller that broadcasts Diana robot states. |
| `diana_example_controllers` | Example controllers for controlling Diana robots with `ros2_control`. |
| `diana_moveit_config` |  MoveIt2 configuration files for the Diana robots. |
| `diana_gazebo` | Gazebo bringup (`diana_gazebo_bringup`) and Gazebo hardware interface (`diana_gazebo_hardware`). |
| `diana_selfcollision` | Self-collision monitor used by Diana Duo bringup. |
| `diana_ros2` | Meta package that pulls in the whole stack. |
| `libdiana` | Diana hardware communication library. Imported from [libfranka_for_diana](https://github.com/AgileRobots-APAC/libfranka_for_diana) at the version pinned in `dependency.repos`. One build supports all listed Diana arm models. |

## Caution

This package is in rapid development. Users should expect breaking changes and
are encouraged to report any bugs via the project issue tracker.

## Setup

### Prerequisites

This repository contains a `.repos` file (`dependency.repos`) that helps you
clone the required dependencies for diana_ros2.

_**diana_ros2**_ is built upon _**ROS 2 jazzy**_.

To set up your ROS 2 environment, follow the official _**jazzy**_ installation
instructions provided
[**here**](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html).
The guide discusses two main installation options: **Desktop** and **Bare Bones**.

#### Choose **one** of the following:

- **ROS 2 "Desktop Install"** (`ros-jazzy-desktop`)
  Includes a full ROS 2 installation with GUI tools and visualization packages
  (e.g., RViz and Gazebo).
  **Recommended** for users who need simulation or visualization capabilities.

- **"ROS-Base Install (Bare Bones)"** (`ros-jazzy-ros-base`)
  A minimal installation that includes only the core ROS 2 libraries.
  Suitable for resource-constrained environments or headless systems.

```bash
# replace <YOUR CHOICE> with either ros-jazzy-desktop or ros-jazzy-ros-base
sudo apt install <YOUR CHOICE>
```

---

Also install the **Development Tools** package:

```bash
sudo apt install ros-dev-tools
```

Source the **ROS 2** environment before building or running the workspace:

```bash
source /opt/ros/jazzy/setup.sh
```


### Local Machine Installation

1. **Create a ROS 2 Workspace:**
   ```bash
   mkdir -p ~/diana_ros2_ws/src
   cd ~/diana_ros2_ws  # not into src
   ```

2. **Clone the Repository:**
   ```bash
   git clone -b jazzy https://github.com/AgileRobots-APAC/diana_ros2.git src
   ```

3. **Install the dependencies:**
   ```bash
   vcs import src < src/dependency.repos --recursive --skip-existing
   ```
   This imports `libfranka_for_diana` (ROS package `libdiana`),
   `diana_description`, and the other dependencies listed in
   `dependency.repos`, using their specified versions.

4. **Detect and install project dependencies:**
   ```bash
   rosdep install --from-paths src --ignore-src --rosdistro jazzy -y
   ```

5. **Build:**
   ```bash
   # use the --symlinks option to reduce disk usage, and facilitate development.
   colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTS=OFF
   ```

   `BUILD_TESTS=OFF` disables the dependency library's own test suite.
   ROS package tests use the separate `BUILD_TESTING` option.
   
6. **Adjust Environment:**
   ```bash
   # Adjust environment to recognize packages and dependencies in your newly built ROS 2 workspace.
   source install/setup.sh
   ```


### Docker Container Installation

The **diana_ros2** package includes a `Dockerfile` and a `docker-compose.yml`,
which allows you to use `diana_ros2` packages without manually installing
**ROS 2**. Support for Dev Containers in Visual Studio Code is also provided.

For detailed instructions on preparing VS Code to use the `.devcontainer`, follow
the setup guide from
[VS Code devcontainer_setup](https://code.visualstudio.com/docs/devcontainers/tutorial).

1. **Clone the Repository:**
   ```bash
   git clone -b jazzy https://github.com/AgileRobots-APAC/diana_ros2.git
   cd diana_ros2
   ```

   We provide separate instructions for using Docker with Visual Studio Code or
   the command line. Choose one of the following options:

   Option A: Set up and use Docker from the command line (without Visual Studio Code).

   Option B: Set up and use Docker with Visual Studio Code's Docker support.

#### Option A: using Docker Compose

2. **Save the current user id and container name into a file:**
   ```bash
   echo -e "USER_UID=$(id -u $USER)\nUSER_GID=$(id -g $USER)\nCONTAINER_NAME=diana_ros2" > .env
   ```
   It is needed to mount the folder from inside the Docker container.

3. **Build the container:**
   ```bash
   docker compose build
   ```

4. **Run the container:**
   ```bash
   docker compose up -d
   ```

5. **Open a shell inside the container:**
   ```bash
   docker exec -it diana_ros2 /bin/bash
   ```
   The container entrypoint imports missing dependencies into `/ros2_ws/src`
   using the versions specified in `dependency.repos`. Existing checkouts
   are skipped.

7. **Build the workspace:**
   ```bash
   colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
   ```

8. **Source the built workspace:**
   ```bash
   source install/setup.bash
   ```

9. **When you are done, you can exit the shell and delete the container:**
   ```bash
   docker compose down -t 0
   ```

#### Option B: using Dev Containers in Visual Studio Code

2. **Open Visual Studio Code ...**

   Then, open the folder `diana_ros2`.

3. **Choose `Reopen in container` when prompted.**

   The container will be built automatically, as required.

4. **Build the workspace:**
   ```bash
   colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
   ```

5. **Source the built workspace environment:**
   ```bash
   source install/setup.bash
   ```

### Diana arm types and rate limits

`dependency.repos` imports
[libfranka_for_diana](https://github.com/AgileRobots-APAC/libfranka_for_diana)
at tag `v1.0.0` into `src/libfranka_for_diana`. Its ROS package name is
`libdiana`, and its CMake package name is `Diana`. The headers and the
`franka::` C++ namespace are retained.

The library provides model-specific joint, Cartesian, and elbow rate limits.
The hardware interface selects the arm type at runtime from `robot_type`,
supplied through launch arguments or the robot configuration YAML:

| Real robot | `robot_type` | libdiana arm type |
|---|---|---|
| Diana3 | `diana3` | `franka::ArmType::kDiana3` |
| Diana7 | `diana7` | `franka::ArmType::kDiana7` |
| Diana7G2 | `diana7g2` | `franka::ArmType::kDiana7G2` |

When the hardware interface connects to the robot:

- an unsupported `robot_type` stops it with an `Invalid 'robot_type' parameter`
  error;
- a `robot_type` that does not match the robot type reported by the connected
  robot stops it with an error as well, so the limits of the wrong arm are never
  applied.


A single workspace build supports all three models. No arm-selection
script or rebuild is required when switching models.

This runtime selection does not remove the current Diana Duo restriction:
Duo bringup, Duo MoveIt, and Duo Gazebo configurations still require two
identical arm types.

### Switch to a different real robot

1. Stop the current launch.
2. Set `robot_type` and `robot_ip` for the next robot in the launch arguments
   or the configuration YAML, depending on the launch file.
3. Start the launch again with `use_fake_hardware` set to `false`.

The existing build supports Diana3, Diana7, and Diana7G2.


## Test the Setup

### Run a sample ROS 2 application

To verify that your setup works correctly without a robot, you can run the
following command to use dummy hardware:

```bash
ros2 launch diana_moveit_config moveit.launch.py \
  robot_type:=<diana3/diana7/diana7g2> robot_ip:=dont-care use_fake_hardware:=true
```

Use `robot_type` to select one of `diana3`, `diana7`, or `diana7g2`. You can use
the argument `load_gripper` to activate or deactivate the end-effector and
`ee_id` to set which end-effector you want to use. By default, no gripper is
loaded.

To run this example in a **namespace**:

```bash
ros2 launch diana_moveit_config moveit.launch.py \
  robot_type:=<diana3/diana7/diana7g2> \
  robot_ip:=dont-care use_fake_hardware:=true \
  namespace:=ns_test
```

This launch automatically configures the RViz Move Group Namespace before
RViz starts. No manual modification of the source `.rviz` file is required.

### Run single-arm bringup

To bring up a Diana robot without starting a motion controller:

```bash
ros2 launch diana_bringup diana.launch.py \
  robot_type:=<diana3/diana7/diana7g2> use_fake_hardware:=true use_rviz:=true
```

To connect to a physical robot, set `use_fake_hardware:=false` and provide the
robot's IP address using `robot_ip`. 

The launch starts the hardware interface and the corresponding state broadcasters.
Motion controllers can be loaded separately.

To inspect the available controllers and hardware interfaces:

```bash
ros2 control list_controllers
ros2 control list_hardware_interfaces
```

### Run a ROS 2 example controller

This launch reads each robot's model, IP address, namespace, and hardware mode from `robot_config_file`.  Before launching, edit `diana_bringup/config/diana.config.yaml`. 
**Be careful to choose the correct `<robot_type>`.**

```bash
ROBOT1:
  robot_type: "diana3"  # Choose diana3, diana7, or diana7g2.
  robot_ip: "<ROBOT_IP>"
  use_fake_hardware: "true"
```

**For real robot:** replace `<ROBOT_IP>` with the robot's actual IP address
and set `use_fake_hardware: "false"`. 
**For fake hardware:** keep `use_fake_hardware: "true"`.

To run an example controller, configure your robot in
`diana_bringup/config/diana.config.yaml` and run:

```bash
ros2 launch diana_bringup diana.example_controllers.launch.py \
  robot_config_file:=diana.config.yaml \
  controller_names:=joint_impedance_example_controller
```

You can select one of the controllers from `controllers.yaml`.

To use custom robot and controller configuration files, provide their paths
using the `robot_config_file` and `controllers_yaml` arguments.

> Note: elbow and Cartesian examples require services and interfaces provided
> by the real `diana_hardware` interface. With fake hardware, use joint-level
> examples such as `gravity_compensation_example_controller` or
> `joint_impedance_example_controller`. Fake hardware is intended for interface
> and controller testing rather than dynamic simulation.

To run the joint impedance example with inverse kinematics, use its dedicated
launch file, which also starts the required MoveIt services:

```bash
ros2 launch diana_bringup \
  diana.joint_impedance_with_ik_example_controller.launch.py \
  robot_config_file:=diana.config.yaml
```

### Run different controllers for different robots

If you want to run a specific controller for each robot, you must specify the
controllers you want to run as follows (example for three robots):

```bash
ros2 launch diana_bringup diana.example_controllers.launch.py \
  robot_config_file:=diana.config.yaml \
  controller_names:="joint_position_example_controller,gravity_compensation_example_controller,joint_impedance_example_controller"
```

If the number of specified controllers does not match the number of robots,
the first controller is used for all robots.

### Run multiple robots with namespaces

To bring up more than one Diana robot, add an entry per robot in
`diana_bringup/config/diana.config.yaml`. Give each robot a unique namespace and its corresponding IP address.
Set `robot_type` explicitly in every enabled robot entry.


```bash
ros2 launch diana_bringup diana.example_controllers.launch.py \
  robot_config_file:=diana.config.yaml \
  controller_names:=joint_impedance_example_controller
```

Each robot's topics and services are namespaced, e.g. the controller manager can
be reached under `/NS_1/controller_manager`. You can inspect the result with:

```bash
ros2 topic list | grep joint_states
ros2 service list | grep controller_manager
```

### Run Diana Duo

Duo bringup, Duo MoveIt, and Duo MoveIt with Gazebo read the arm models from
the `DIANA_DUO.robot_types` field in `robot_config_file`.

The default `diana_bringup/config/diana_duo.config.yaml` pairs two Diana3 arms,
uses the `left` and `right` prefixes, and enables fake hardware.

To bring up Diana Duo without starting a motion controller:

```bash
ros2 launch diana_bringup diana_duo.launch.py use_rviz:=true
```

To run the dual-arm joint impedance example:

```bash
ros2 launch diana_bringup diana_duo.launch.py \
  controller_name:=diana_duo_joint_impedance_example_controller \
  use_rviz:=true
```

The Duo launch uses the singular `controller_name` argument and starts the
self-collision monitor. If no controller is specified, only the bringup and
state broadcasting components are started.

Configure the arm types, prefixes, IP addresses, and hardware mode in
`diana_duo.config.yaml`. A custom configuration file can be provided using
`robot_config_file`.

Diana Duo currently requires two identical arm types for hardware bringup,
fake hardware, MoveIt 2, and Gazebo.

#### Run Diana Duo with MoveIt

```bash
ros2 launch diana_moveit_config moveit_duo.launch.py
```

This launch uses the same `diana_duo.config.yaml` configuration file.
Duo MoveIt currently requires two identical arm types.

To use a custom configuration:

```bash
ros2 launch diana_moveit_config moveit_duo.launch.py \
  robot_config_file:=/path/to/diana_duo.config.yaml
```

### Run Gazebo examples with ROS 2

To visualize the Diana robot model:

```bash
ros2 launch diana_gazebo_bringup visualize_diana_robot.launch.py robot_type:=<diana3/diana7/diana7g2>
```

To run a Diana arm with an example controller inside Gazebo:

```bash
ros2 launch diana_gazebo_bringup gazebo_diana_arm_example_controller.launch.py \
  robot_type:=<diana3/diana7/diana7g2> controller:=gravity_compensation_example_controller
```

To run Diana Duo joint impedance example in Gazebo:

```bash
ros2 launch diana_gazebo_bringup \
  gazebo_diana_duo_example_controller.launch.py \
  robot_type:=<diana3/diana7/diana7g2>
```

<!-- Temporarily require identical arm types for Diana Duo.

To simulate two different Diana arm types:

```bash
ros2 launch diana_gazebo_bringup \
  gazebo_diana_duo_example_controller.launch.py \
  left_robot_type:=diana3 right_robot_type:=diana7
```

Use `robot_type` for identical arms, or specify `left_robot_type` and
`right_robot_type` individually for mixed configurations.

-->

Use `robot_type` to select the arm type for both arms. If `left_robot_type`
and `right_robot_type` are specified individually, they must currently be
identical.

Diana Duo Gazebo currently requires the root ROS namespace.

### Run MoveIt with Gazebo

To launch Gazebo and MoveIt together:

```bash
ros2 launch diana_moveit_config moveit_gazebo.launch.py robot_type:=<diana3/diana7/diana7g2>
```

Set `robot_type` to `diana3`, `diana7`, or `diana7g2`. Once RViz opens, select the corresponding planning group (e.g., `diana3_arm`), set a goal, and click **Plan & Execute** to move the robot in Gazebo.

#### Run Diana Duo with MoveIt and Gazebo

To launch Diana Duo with Gazebo and MoveIt:

```bash
ros2 launch diana_moveit_config moveit_duo_gazebo.launch.py
```

The launch reads the arm configuration from `diana_duo.config.yaml`.
To use a different configuration file:

```bash
ros2 launch diana_moveit_config moveit_duo_gazebo.launch.py \
  robot_config_file:=/path/to/diana_duo.config.yaml
```

Duo MoveIt with Gazebo currently requires:

- Two identical Diana arm types.
- `left` and `right` arm prefixes.
- An empty ROS namespace.

Once RViz opens, select the corresponding planning group, set a goal,
and click **Plan & Execute** to move the robot in Gazebo.

## Test the build

To run functional tests while excluding code formatting and linting checks,
use the following command. Sequential execution is recommended to avoid
interference between integration tests.

```bash
colcon test --executor sequential --ctest-args -j1 -LE linter
colcon test-result --verbose
```

> Remember, diana_ros2 is under development.
> Warnings can be expected.


## Troubleshooting

### UDP receive timeout

If you encounter a UDP receive timeout error while communicating with the robot,
avoid using Docker Desktop. It may not provide the necessary real-time
capabilities required for reliable communication with the robot. Instead, using
Docker Engine is sufficient for this purpose.

A real-time kernel is essential to ensure proper communication and to prevent
timeout issues. For guidance on setting up a real-time kernel, please refer to
the libfranka documentation.

### Gazebo or visualization does not start

Make sure both the ROS 2 environment and the built workspace are sourced:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
```

Then confirm the required packages are discoverable:

```bash
ros2 pkg list | grep diana
```

## Contributing

Contributions are welcome! Please see `CONTRIBUTING.md` for more details on how
to contribute to this project.

## License

All packages of diana_ros2 are licensed under the Apache 2.0 license.

## Contact

For questions or support, please open an issue on the project issue tracker.

See [libfranka_for_diana](https://github.com/AgileRobots-APAC/libfranka_for_diana)
for details about the Diana communication library.

