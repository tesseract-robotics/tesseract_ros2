# Tesseract ROS 2

## Build

- Install a ROS2 distro (Kilted, for example)

- Create a `colcon` workspace and clone this repository into its `src` directory

    ```bash
    cd <colcon_ws/src>
    git clone git@github.com:tesseract-robotics/tesseract_ros2.git
    ```

- Clone `tesseract_ros2` dependencies. On `master`, import `dependencies_unstable.repos`; on a release tag, import `dependencies.repos`
    ```bash
    cd <colcon_ws>
    vcs import src < src/tesseract_ros2/dependencies_unstable.repos
    rosdep install --from-paths src -iry
    ```

- Build
    ```bash
    source /opt/ros/kilted/setup.bash
    colcon build --symlink-install --packages-up-to tesseract_ros_examples \
    --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo -DBUILD_RENDERING=OFF
    ```

## Run an Example

```bash
cd <colcon_ws>
source install/setup.bash
ros2 launch tesseract_ros_examples basic_cartesian_example.launch.xml
```

## CI Status

Platform             | CI Status
---------------------|:---------
Ubuntu               | [![Build Status](https://github.com/tesseract-robotics/tesseract_ros2/workflows/Ubuntu/badge.svg)](https://github.com/tesseract-robotics/tesseract_ros2/actions)
Lint  (Clang-Format) | [![Build Status](https://github.com/tesseract-robotics/tesseract_ros2/workflows/Clang-Format/badge.svg)](https://github.com/tesseract-robotics/tesseract_ros2/actions)
Code Quality         | [![Build Status](https://github.com/tesseract-robotics/tesseract_ros2/workflows/Code%20Quality/badge.svg)](https://github.com/tesseract-robotics/tesseract_ros2/actions)

### Supported ROS Distros
| Distro         | Support |
| :---           | :---:   |
| ROS 2 Humble   | &check; |
| ROS 2 Jazzy    | &check; |
| ROS 2 Kilted   | &check; |

[![Github Issues](https://img.shields.io/github/issues/tesseract-robotics/tesseract_ros2.svg)](https://github.com/tesseract-robotics/tesseract_ros2/issues)

[![license - apache 2.0](https://img.shields.io/:license-Apache%202.0-yellowgreen.svg)](https://opensource.org/licenses/Apache-2.0)
[![license - bsd 2 clause](https://img.shields.io/:license-BSD%202--Clause-blue.svg)](https://opensource.org/licenses/BSD-2-Clause)

[![support level: consortium](https://img.shields.io/badge/support%20level-consortium-brightgreen.png)](http://rosindustrial.org/news/2016/10/7/better-supporting-a-growing-ros-industrial-software-platform)

## Package Descriptions

### `tesseract_ros_examples`
This package contains ROS 2 examples using Tesseract for motion planning and collision checking.

### `tesseract_rosutils`
This package contains utilities for converting between ROS messages and native Tesseract types, and for forwarding
Tesseract structured log records to ROS 2 logging.

### `tesseract_msgs`
This package contains the ROS message types used by Tesseract ROS 2.

### `tesseract_rviz`
This package contains the RViz plugins to visualize Tesseract: an environment display and a workbench display.
All of the features have been composed in libraries to enable the ability to create custom displays quickly.

### `tesseract_monitoring`
This package contains different types of environment monitors.
It currently contains a contact monitor and environment monitor.
The contact monitor will monitor the active environment state and publish contact information.
This is useful if the robot is being controlled outside of ROS 2, but you want to make sure it does not collide with objects in the environment.
The second is the environment monitor, which is the main environment which facilitates requests to add, remove, disable and enable collision objects, while publishing its current state to keep other ROS 2 nodes updated with the latest environment.

### `tesseract_planning_server`
This package contains a planning server supporting asynchronous execution of multiple planning requests.
