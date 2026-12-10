# Tactigon Braccio ROS Packages

<img src="models/demo/IMG_4531.jpg" alt="Tactigon Braccio Demo" width="300">

---

This repository contains three ROS 2 packages for controlling an Arduino Braccio robotic arm via Bluetooth (BLE), with or without a Tactigon SKIN device:

- **tactigon_msgs**: Defines the custom ROS 2 messages used for communication between the nodes.
- **tactigon_ros**: Provides Tactigon SKIN data acquisition and gesture-processing nodes.
- **braccio_ros**: Provides the interface for communicating with and controlling the Braccio robotic arm.

---

## Table of Contents

- [Features](#features)
- [Prerequisites](#prerequisites)
- [Installation](#installation)
- [Usage](#usage)
  - [tactigon_ros: Tactigon + Braccio Integration](#tactigon_ros-usage)
  - [braccio_ros: Standalone Braccio Control](#braccio_ros-usage)
- [System Architecture Overview](#system-architecture-overview)
- [Topics & Messages](#topics--messages)
- [Message Definitions](#message-definitions)
- [Node Details](#node-details)
  - [tactigon_ros Nodes](#tactigon_ros-nodes)
  - [braccio_ros Nodes](#braccio_ros-nodes)
- [License](#license)

---

## Features

- **tactigon_ros**: Real-time Tactigon sensor publishing, gesture-driven commands, custom ROS 2 messages.
- **braccio_ros**: Direct BLE control of the Braccio arm from ROS 2 nodes, no Tactigon required.

---

## Prerequisites

- **Operating System**: Ubuntu 24.04 (with Bluetooth/BLE enabled)
- **ROS 2 Distribution**: Jazzy Jalisco
- **Python Version**: Python 3.12
- **Python packages**:
  - `tactigon-gear`
  - `tactigon-arduino-braccio`
  - `scikit-learn==1.3.1`

---

## Installation

```bash
# Clone the repository
git clone [https://github.com/TactigonTeam/Tactigon-Braccio-ROS.git](https://github.com/TactigonTeam/Tactigon-Braccio-ROS.git)

# Enter the repository directory
cd Tactigon-Braccio-ROS

# Create and activate the virtual environment
python3 -m venv --system-site-packages .venv
source .venv/bin/activate

# Install Python dependencies
python -m pip install -r requirements.txt
python -m pip install "scikit-learn==1.3.1"

# Source ROS 2
source /opt/ros/jazzy/setup.bash

# Make virtual environment packages available to ROS 2
export PYTHONPATH="$VIRTUAL_ENV/lib/python3.12/site-packages:$PYTHONPATH"

# Build the workspace
colcon build --symlink-install

# Source the workspace
source install/setup.bash

```

---

## Usage

### tactigon_ros: Tactigon + Braccio Integration

This mode allows you to control the Arduino Braccio robotic arm using gestures and sensor data from the Tactigon SKIN.

Start the following three nodes in separate terminals:

```bash
# Terminal A: Start the Tactigon data publisher
ros2 run tactigon_ros tactigon_data

# Terminal B: Start the gesture-to-command translator
ros2 run tactigon_ros braccio_control

# Terminal C: Start the Braccio hardware communication node
ros2 run braccio_ros braccio_communication

```

Alternatively, you can start the two Tactigon-related nodes together using the launch file:

```bash
# Terminal A: Start Tactigon nodes
ros2 launch tactigon_ros braccio_control.launch.py

# Terminal B: Start Braccio hardware communication
ros2 run braccio_ros braccio_communication

```

The `braccio_communication` node must be running to receive commands published on `/braccio_command` and execute the corresponding movements on the Arduino Braccio arm.

### braccio_ros: Standalone Braccio Control

This mode allows you to control the Arduino Braccio robotic arm directly from ROS 2, without requiring a Tactigon SKIN device.

Start the following nodes in separate terminals:

```bash
# Terminal A: Start the Braccio hardware communication node
ros2 run braccio_ros braccio_communication

# Terminal B: Start the manual control interface
ros2 run braccio_ros braccio_ui_publisher

```

The `braccio_ui_publisher` node provides a manual interface for sending movement commands to the robotic arm through the `/braccio_command` topic.

You can also implement your own ROS 2 publisher to send custom `BraccioCommand` messages to `/braccio_command`, allowing you to control the arm programmatically without using the Tactigon device or the provided UI.

---

## System Architecture Overview

This repository implements a modular ROS 2 architecture for controlling an Arduino Braccio robotic arm, either through Tactigon SKIN gestures or directly from ROS 2 nodes.

The system is organized into three packages:

- `tactigon_msgs`: Defines the custom ROS 2 messages exchanged between nodes.
- `tactigon_ros`: Handles Tactigon SKIN data acquisition and gesture processing.
- `braccio_ros`: Handles BLE communication with the Arduino Braccio arm and command execution.

### Node and Topic Flow

**Gesture-Based Control (Tactigon + Braccio)**

```text
       TACTIGON SKIN (BLE)
             |
             v
  +----------------------+
  |     tactigon_data    |
  +----------------------+
             |
      /tactigon_state
             |
             v
  +----------------------+
  |    braccio_control   |
  +----------------------+
             |
      /braccio_command
             |
             v
  +----------------------+
  | braccio_communication|
  +----------------------+
             |
      /braccio_move_result
             |
             v
    ARDUINO BRACCIO (BLE)

```

**Manual Control (Without Tactigon)**

```text
  +----------------------+
  | braccio_ui_publisher |
  +----------------------+
             |
      /braccio_command
             |
             v
  +----------------------+
  | braccio_communication|
  +----------------------+
             |
             v
    ARDUINO BRACCIO (BLE)

```

### Node Responsibilities

- **tactigon_data**: acquires data from Tactigon SKIN and publishes `TSkinState`.
- **tactigon_ros/braccio_control**: processes Tactigon data and generates Braccio commands.
- **braccio_communication**: receives Braccio commands and manages BLE communication with the robotic arm.
- **braccio_ui_publisher**: publishes manual Braccio commands.

---

## Topics & Messages

The ROS 2 nodes communicate through topics using custom message types defined in the `tactigon_msgs` package.

### Topic Overview

| Topic | Message Type | Publisher | Subscriber | Description |
| --- | --- | --- | --- | --- |
| `/tactigon_state` | `tactigon_msgs/TSkinState` | `tactigon_data` | `braccio_control` | Publishes the current Tactigon SKIN sensor and gesture data. |
| `/braccio_command` | `tactigon_msgs/BraccioCommand` | `braccio_control`, `braccio_ui_publisher` | `braccio_communication` | Sends movement commands to the Braccio robotic arm. |
| `/braccio_move_result` | `tactigon_msgs/BraccioResponse` | `braccio_communication` | Optional subscribers | Reports the execution result of each movement command. |

### Communication Flow

- `/tactigon_state`: Carries sensor, orientation, touchpad, and gesture information from the Tactigon SKIN.
- `/braccio_command`: Carries Cartesian coordinates and gripper and wrist configuration to the Braccio arm.
- `/braccio_move_result`: Reports whether a movement command was successfully executed, including its status and execution time.

All custom message definitions are provided by the `tactigon_msgs` package.

---

## Message Definitions

All custom ROS 2 messages are defined in the `tactigon_msgs` package and are used for communication between the different nodes.

### TSkinState.msg

This message contains the complete state of the Tactigon SKIN device.

```ros
bool     connected
float32  battery        # Battery percentage (0–100)
uint8    selector
bool     selector_valid
Touch    touchpad
bool     touchpad_valid
Angle    angle
bool     angle_valid
Gesture  gesture
bool     gesture_valid

# Selector constants
uint8 BLE_SELECTOR_NONE=0
uint8 BLE_SELECTOR_SENSORS=1
uint8 BLE_SELECTOR_AUDIO=2

```

### BraccioCommand.msg

This message defines a movement command for the Arduino Braccio robotic arm.

```ros
int16 x                 # Target X coordinate
int16 y                 # Target Y coordinate
int16 z                 # Target Z coordinate
string wrist_state      # "HORIZONTAL" or "VERTICAL"
string gripper_state    # "OPEN" or "CLOSE"

```

### BraccioResponse.msg

This message reports the result of a Braccio movement command.

```ros
bool     success
string   status
float32  move_time      # Execution time in seconds

```

### Field Description

- **x, y, z**: Target Cartesian coordinates for the Braccio arm.
- **wrist_state**: Specifies the wrist orientation (`HORIZONTAL` or `VERTICAL`).
- **gripper_state**: Specifies the gripper state (`OPEN` or `CLOSE`).
- **success**: Indicates whether the movement command was successfully executed.
- **status**: Provides information about the command execution result.
- **move_time**: Indicates the time required to execute the movement, in seconds.

The `BraccioCommand` message is published to `/braccio_command` by nodes such as `braccio_control` and `braccio_ui_publisher`. The `braccio_communication` node subscribes to this topic and forwards the commands to the Arduino Braccio arm.

---

## Node Details

This section describes the functionality of each ROS 2 node, including its executable name, published and subscribed topics, and main responsibilities.

### tactigon_ros Nodes

#### tactigon_data

- **Executable:** `tactigon_data`
- **Publishes:** `/tactigon_state` (`tactigon_msgs/TSkinState`)
- **Functionality:**
1. Establishes a Bluetooth (BLE) connection with the Tactigon SKIN device using `tactigon_gear.TSkin`.
2. Reads sensor and device information at 50 Hz, including battery level, selector, touchpad, IMU orientation, and gesture data.
3. Publishes the acquired information as a `TSkinState` message on `/tactigon_state`.



#### braccio_control

- **Executable:** `braccio_control`
- **Subscribes to:** `/tactigon_state` (`tactigon_msgs/TSkinState`)
- **Publishes:** `/braccio_command` (`tactigon_msgs/BraccioCommand`)
- **Functionality:**
1. Receives sensor and gesture information from the Tactigon SKIN.
2. Processes gesture and touchpad data to interpret user commands.
3. Translates the processed information into Braccio movement commands.
4. Publishes the generated commands on `/braccio_command`.



### braccio_ros Nodes

#### braccio_communication

- **Executable:** `braccio_communication`
- **Subscribes to:** `/braccio_command` (`tactigon_msgs/BraccioCommand`)
- **Publishes:** `/braccio_move_result` (`tactigon_msgs/BraccioResponse`)
- **Functionality:**
1. Establishes a Bluetooth (BLE) connection with the Arduino Braccio arm using `tactigon_arduino_braccio.Braccio`.
2. Receives movement commands from `/braccio_command`.
3. Sends the corresponding commands to the robotic arm.
4. Publishes the execution result on `/braccio_move_result`.



#### braccio_ui_publisher

- **Executable:** `braccio_ui_publisher`
- **Publishes:** `/braccio_command` (`tactigon_msgs/BraccioCommand`)
- **Purpose:**
- Provides an interface for manually controlling the Braccio robotic arm.
- Allows users to send movement commands without requiring a Tactigon SKIN device.
- Supports testing arm movements and adjusting poses through ROS 2.



---

## License

Made by the TactigonTeam

```
