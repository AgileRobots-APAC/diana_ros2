# ROS 2 Integration for Diana Robots

> **Migration notice:** `diana_ros2` was migrated from
> [`franka_ros2`](https://github.com/frankarobotics/franka_ros2) to support
> Diana arms that communicate through `libfranka`. The repository follows
> the upstream package structure, with robot descriptions, messages,
> hardware interfaces, controllers, MoveIt configuration, and Gazebo
> bringup adapted for Diana robots.
>
> **Note:** `diana_ros2` is not officially supported on Windows.

> ### ⚠️ IMPORTANT: libfranka is built for ONE Diana arm type
>
> The joint, Cartesian, and elbow rate limits differ between Diana3, Diana7,
> and Diana7G2. The
> [Diana libfranka overlay](https://github.com/AgileRobots-APAC/diana_libfranka_overlay)
> selects those limits at compile time. The `robot_type` launch argument
> selects the robot model and configuration at runtime.
>
> - Before building for a **physical robot**, run
>   `bash src/scripts/select_diana_arm.sh <arm>` with `diana3`, `diana7`,
>   or `diana7g2`. Importing the overlay tag alone does not apply the patch.
> - **When switching to a different physical arm model, apply the matching
>   patch and rebuild `libfranka` and its dependent packages.**
> - Use the same model for the build and for every physical arm connected
>   through that build. Mixed-model real-hardware setups are outside the scope
>   of the static per-arm build.
> - Fake hardware and Gazebo examples can use any supported Diana arm type
>   without changing the arm patch. However, Diana Duo is temporarily
>   restricted to two identical arm types in all configurations until
>   libfranka supports dynamic robot type selection.
>
> **Robot model selection in this README**
>
> Diana3 is the reference model used in the configuration examples.
> Supported model identifiers are `diana3`, `diana7`, and `diana7g2`.
>
> In commands, `<diana3/diana7/diana7g2>` is a placeholder: replace the entire
> placeholder, including the angle brackets, with exactly one supported model.
> For example, use `robot_type:=diana3` for Diana3.
>
> For physical hardware, the connected robot model, the arm patch used to
> build libfranka, and the model selected by the launch argument or YAML
> configuration must all match. Changing a launch argument or YAML file does
> not change the limits compiled into libfranka.

## Table of Contents

- [About](#about)
- [Packages](#packages)
- [Caution](#caution)
- [Setup](#setup)
  - [Prerequisites](#prerequisites)
  - [Local Machine Installation](#local-machine-installation)
  - [Docker Container Installation](#docker-container-installation)
  - [Select the Diana arm for libfranka](#select-the-diana-arm-for-libfranka)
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
  - [libfranka UDP receive timeout](#libfranka-udp-receive-timeout)
  - [Gazebo or visualization does not start](#gazebo-or-visualization-does-not-start)
- [Contributing](#contributing)
- [License](#license)
- [Contact](#contact)

## About

`diana_ros2` integrates Diana arms with ROS 2 through `libfranka` and
`ros2_control`. The `jazzy` branch targets **ROS 2 Jazzy on Ubuntu 24.04**.

| Robot type | Degrees of freedom | Payload |
|---|---:|---:|
| `diana3` | 7 | 3 kg |
| `diana7` | 7 | 7 kg |
| `diana7g2` | 7 | 7 kg |

The stack supports single-arm and dual-arm (Diana Duo) configurations, including
hardware bringup, example controllers, MoveIt 2, and Gazebo.

Diana Duo currently requires two identical arm types for hardware bringup,
fake hardware, MoveIt 2, and Gazebo. Mixed arm types are temporarily
disabled due to the static robot type selection in libfranka.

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
| `libfranka` | Cloned as a dependency through [diana_libfranka_overlay](https://github.com/AgileRobots-APAC/diana_libfranka_overlay) (see `dependency.repos`): the versioned overlay tag, together with one per-arm Diana patch, selects the upstream libfranka version and builds it for a single arm type. |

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
   `--recursive` is required: it also clones the `libfranka` submodule of
   `diana_libfranka_overlay`.

4. **Select your Diana arm and patch libfranka (required for real robots):**
   ```bash
   # replace <ARM> with the arm of your real robot: diana3, diana7 or diana7g2
   src/scripts/select_diana_arm.sh <diana3/diana7/diana7g2>
   ```
   The script must run before the first build. Without it, libfranka is built
   unpatched, with the upstream Franka FR3 limits. See
   [Select the Diana arm for libfranka](#select-the-diana-arm-for-libfranka).

5. **Detect and install project dependencies:**
   ```bash
   rosdep install --from-paths src --ignore-src --rosdistro jazzy -y
   ```

6. **Build:**
   ```bash
   # use the --symlinks option to reduce disk usage, and facilitate development.
   colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTS=OFF
   ```

7. **Adjust Environment:**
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
   The container entrypoint already runs `vcs import` to clone the latest
   dependencies into `/ros2_ws/src`.

6. **Select your Diana arm and patch libfranka (required for real robots):**

   Inside the container, from `/ros2_ws`:
   ```bash
   # replace <ARM> with the arm of your real robot: diana3, diana7 or diana7g2
   src/scripts/select_diana_arm.sh <diana3/diana7/diana7g2>
   ```
   See [Select the Diana arm for libfranka](#select-the-diana-arm-for-libfranka).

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

4. **Select your Diana arm and patch libfranka (required for real robots):**

   Open a terminal in `/ros2_ws` and run:
   ```bash
   # replace <ARM> with the arm of your real robot: diana3, diana7 or diana7g2
   src/scripts/select_diana_arm.sh <diana3/diana7/diana7g2>
   ```
   See [Select the Diana arm for libfranka](#select-the-diana-arm-for-libfranka).

5. **Build the workspace:**
   ```bash
   colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
   ```

6. **Source the built workspace environment:**
   ```bash
   source install/setup.bash
   ```


### Select the Diana arm for libfranka

> ⚠️ **The arm type is fixed when libfranka is compiled.** Build for the arm you
> will actually connect to, and rebuild whenever you switch arms (see
> [Switch to a different real robot](#switch-to-a-different-real-robot)).

`dependency.repos` clones
[diana_libfranka_overlay](https://github.com/AgileRobots-APAC/diana_libfranka_overlay)
to `src/diana_libfranka_overlay` and pins it to a versioned tag. The tag encodes
both the overlay release and the upstream libfranka version, and ends with the
target arm. The script reads the exact tag from `dependency.repos` and replaces
only its arm suffix. Updating `dependency.repos` is therefore sufficient when
the overlay or libfranka version changes.

The overlay contains upstream libfranka as a git submodule
(`src/diana_libfranka_overlay/libfranka`, the package colcon builds) and one
patch per arm. The patch replaces `include/franka/rate_limiting.h` with the
limits for that arm.

For example, if `dependency.repos` pins
`v1.2.0-libfranka0.22.0-diana3`, selecting `diana7` checks out
`v1.2.0-libfranka0.22.0-diana7`.

| Real robot | `robot_type` / script argument | Overlay tag | Patch |
|---|---|---|---|
| Diana3 | `diana3` | `<release>-libfranka<libfranka-version>-diana3` | `patches/diana3.patch` |
| Diana7 | `diana7` | `<release>-libfranka<libfranka-version>-diana7` | `patches/diana7.patch` |
| Diana7G2 | `diana7g2` | `<release>-libfranka<libfranka-version>-diana7g2` | `patches/diana7g2.patch` |

Use `scripts/select_diana_arm.sh` to select the arm. Run it from the workspace
root (`~/diana_ros2_ws` locally, `/ros2_ws` in Docker):

```bash
src/scripts/select_diana_arm.sh diana3     # or diana7 / diana7g2
```

The script:

1. removes the previously applied arm patch from the libfranka submodule;
2. reads the overlay tag from `dependency.repos`, replaces its arm suffix with
   the requested arm, and checks out that tag and its pinned libfranka commit;
3. applies `patches/<arm>.patch`;
4. checks that `rate_limiting.h` now holds the limits for `<arm>`, and prints
   the rebuild command.

It does not delete your own work. If the libfranka submodule or the overlay
has changes that are not a Diana arm patch, it stops and lists them. Save them,
then re-run with `--force` to discard the libfranka changes.

Other useful options (see `src/scripts/select_diana_arm.sh --help`):

```bash
src/scripts/select_diana_arm.sh --status            # show which arm libfranka is patched for
src/scripts/select_diana_arm.sh diana7 --no-fetch   # skip 'git fetch' (offline)
```

After the script, the libfranka submodule shows as modified in `git status`.
This is expected. Continue with the build step of your installation method.

To check the arm that is actually **installed** after building:

```bash
grep -n "kMaxTranslationalJerk =" install/libfranka/include/franka/rate_limiting.h
```

| Value | Arm |
|---|---|
| `2500` | Diana3 |
| `3000.0` | Diana7 |
| `5000.0` | Diana7G2 |
| `4500.0` | **Not patched** (upstream Franka FR3 limits). Do not use with a Diana robot |

If an older checkout left a separate `src/libfranka` in your workspace, remove
it. Otherwise colcon finds two packages named `libfranka` and stops with a
duplicate-package error. The script warns about this.

<details>
<summary>Manual steps (what the script does)</summary>

Run from the workspace root, with `ARM` set to `diana3`, `diana7` or `diana7g2`.
The `reset`/`clean` commands delete **all** local changes and untracked files in
the libfranka submodule.

```bash
ARM=diana3
OVERLAY_TAG="$(
  awk '
    $1 == "diana_libfranka_overlay:" { in_overlay = 1; next }
    in_overlay && $1 == "version:" { print $2; exit }
    in_overlay && /^  [^ ]/ { exit }
  ' src/dependency.repos
)"
OVERLAY_TAG="${OVERLAY_TAG%-*}-${ARM}"
git -C src/diana_libfranka_overlay/libfranka reset --hard
git -C src/diana_libfranka_overlay/libfranka clean -fd
cd src/diana_libfranka_overlay
git fetch --tags
git switch --detach "${OVERLAY_TAG}"
git submodule update --init --recursive
git -C libfranka apply --check ../patches/${ARM}.patch
git -C libfranka apply ../patches/${ARM}.patch
cd ../..
```

The patch path is relative to the `libfranka` directory because of `-C`.

</details>


### Switch to a different real robot

> ⚠️ **You must recompile when you connect to a different Diana model.**
> Changing `robot_type` alone does **not** change the rate limits compiled into
> libfranka.

Run these commands from the workspace root:

1. **Select the new arm:**
   ```bash
   # replace <ARM> with the new arm: diana3, diana7 or diana7g2
   src/scripts/select_diana_arm.sh <diana3/diana7/diana7g2>
   ```

2. **Rebuild libfranka and every package that depends on it.** Packages such as
   `diana_hardware` compile the rate-limit constants from the libfranka headers
   into their own binaries, so rebuilding only libfranka is not enough:
   ```bash
   colcon build --symlink-install --packages-above libfranka --cmake-clean-first \
     --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTS=OFF
   ```
   If you are not sure the rebuild picked up the change, do a full clean build
   instead:
   ```bash
   rm -rf build install log
   colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTS=OFF
   ```

3. **Source the workspace again and launch with the matching `robot_type`:**
   ```bash
   source install/setup.bash
   ```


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

If you want to run this example with namespaces, use the `namespace` argument and
manually set your namespace in the corresponding `moveit_<robot_type>.rviz` file
under `Move Group Namespace`.

### Run single-arm bringup

To bring up a Diana robot without starting a motion controller:

```bash
ros2 launch diana_bringup diana.launch.py \
  robot_type:=<diana3/diana7/diana7g2> use_fake_hardware:=true use_rviz:=true
```

To connect to a physical robot, set `use_fake_hardware:=false` and provide the
robot's IP address using `robot_ip`. Make sure libfranka has been built for
the corresponding Diana arm type.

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
and set `use_fake_hardware: "false"`. The configured model must match the
connected robot and the libfranka build. 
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

For multiple physical robots using this static libfranka build, all robot
models must match the model used to build libfranka.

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
fake hardware, MoveIt 2, and Gazebo. Mixed arm types are temporarily
disabled due to the static robot type selection in libfranka.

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

### `libfranka: UDP receive: Timeout error`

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

See the [Franka Control Interface (FCI) documentation](https://frankarobotics.github.io/docs)
for more information about libfranka.

