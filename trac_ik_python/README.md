# trac_ik_python

Python wrapper for the TRAC-IK library, generated with SWIG (ROS 2 / ament
version). It does not need a running ROS graph: give it the URDF as a string.

## Example usage (UR arm)

```python
#!/usr/bin/env python3
from trac_ik_python.trac_ik import IK

urdf_str = open("ur7e.urdf").read()   # e.g. `xacro ur.urdf.xacro ur_type:=ur7e name:=ur > ur7e.urdf`

ik_solver = IK("base_link", "tool0", urdf_string=urdf_str,
               timeout=0.005, epsilon=1e-5, solve_type="Distance")

seed_state = [0.0] * ik_solver.number_of_joints

ik_solver.get_ik(seed_state,
                 0.4, 0.2, 0.4,         # X, Y, Z (in base_link)
                 1.0, 0.0, 0.0, 0.0)    # QX, QY, QZ, QW
# -> (0.1609, 0.102, -1.9191, 0.2462, -1.5706, -1.4098)   or None if no solution
```

Optional bounds (tolerances) on the pose are the last six arguments:

```python
ik_solver.get_ik(seed_state, 0.4, 0.2, 0.4, 1.0, 0.0, 0.0, 0.0,
                 0.01, 0.01, 0.01,   # X, Y, Z bounds
                 0.1, 0.1, 0.1)      # rotation X, Y, Z bounds
```

## Getting the URDF from a running system

ROS 2 has no global parameter server. `robot_state_publisher` latches the URDF
on the `/robot_description` topic, and a helper reads it for you:

```python
import rclpy
from trac_ik_python.trac_ik import IK, get_robot_description

rclpy.init()
node = rclpy.create_node("my_ik_node")
urdf_str = get_robot_description(node)          # waits up to 5 s
ik_solver = IK("base_link", "tool0", urdf_string=urdf_str)
```

## Inspecting the chain and limits

```python
ik_solver.base_link      # 'base_link'
ik_solver.tip_link       # 'tool0'
ik_solver.joint_names    # ('shoulder_pan_joint', ..., 'wrist_3_joint')
ik_solver.link_names

lower_bound, upper_bound = ik_solver.get_joint_limits()
ik_solver.set_joint_limits([0.0] * ik_solver.number_of_joints, upper_bound)
```

A wrong base/tip link or an unparsable URDF raises `RuntimeError`.

## Test scripts

```bash
ros2 run trac_ik_python test_pkg.py     <robot.urdf> [base_link] [tip_link]
ros2 run trac_ik_python test_wrapper.py <robot.urdf> [base_link] [tip_link]
```

The defaults are the Panda links (`panda_link0` to `panda_link8`).

# Extra notes
Given that the Python wrapper is made using [SWIG](http://www.swig.org/) it could be extended to other languages.
Original author of the wrapper: Sam Pfeiffer.
