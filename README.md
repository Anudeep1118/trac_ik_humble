# TRAC-IK for ROS 2 Humble

Community source port of [TRACLabs TRAC-IK](https://github.com/traclabs/trac_ik) for Ubuntu 22.04, ROS 2 Humble and MoveIt 2. TRAC-IK runs a joint-limit-aware KDL search alongside a nonlinear optimizer to find joint angles for a requested end-effector pose.

This snapshot uses package version 2.0.2. It includes MoveIt header compatibility for Humble, ament builds for the examples and Python bindings, and a logging fix for construction without a ROS node. See [background and historical benchmarks](BACKGROUND.md). Check the Actions tab for build results.

## Build from source

Start in a clean Bash terminal with ROS 2 Humble installed. Use the system Python. If rosdep has never been initialized, run `sudo rosdep init` once after installing it.

```bash
source /opt/ros/humble/setup.bash
sudo apt update
sudo apt install -y git python3-colcon-common-extensions python3-rosdep \
  libnlopt-dev libnlopt-cxx-dev swig python3-dev ros-humble-moveit-core \
  ros-humble-kdl-parser ros-humble-generate-parameter-library ros-humble-xacro
rosdep update
mkdir -p ~/trac_ik_ws/src
cd ~/trac_ik_ws
git clone https://github.com/Anudeep1118/trac_ik_humble.git src/trac_ik_humble
rosdep install --from-paths src --ignore-src --rosdistro humble -y
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

If using the ZIP, extract the repository under src instead of running git clone. For MoveIt alone, add `--packages-up-to trac_ik_kinematics_plugin` immediately after `colcon build`.

## Verify the installation

```bash
ros2 pkg prefix trac_ik_lib
ros2 pkg prefix trac_ik_kinematics_plugin
python3 -c 'from trac_ik_python.trac_ik import IK; print(IK)'
sudo apt install -y ros-humble-moveit-resources-panda-description
ros2 launch trac_ik_examples ik_tests.launch.py
```

The last command compares KDL and TRAC-IK on a Panda model without hardware. The Python and benchmark checks require the full build. The benchmark tests the solver independently of MoveIt.

## Configure MoveIt 2

In your MoveIt configuration package, edit config/kinematics.yaml. Replace arm with the exact planning group name from your SRDF.

```yaml
arm:
  kinematics_solver: trac_ik_kinematics_plugin/TRAC_IKKinematicsPlugin
  kinematics_solver_timeout: 0.01
```

Rebuild your MoveIt configuration package if its installed YAML is a copy. In a new terminal, source Humble, then ~/trac_ik_ws/install/setup.bash, then your robot workspace. Restart move_group and check the loaded parameter, substituting your group and node names.

```bash
ros2 param get /move_group robot_description_kinematics.arm.kinematics_solver
```

Expect the class name above. Confirm that move_group loads the plugin without errors and successfully plans to a reachable pose in simulation. If the class is missing, check that the package prefix points to this workspace and compare the spelling with the [plugin declaration](trac_ik_kinematics_plugin/trac_ik_kinematics_description.xml).

## Credits and license

Original solver by TRACLabs and contributors. This is an unofficial community port. See [BSD 3-Clause license](LICENSE.txt) and individual source notices. When reporting issues, include the ROS distribution, MoveIt version, build command and first error.
