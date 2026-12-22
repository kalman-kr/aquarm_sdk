# AQUARM SDK 1.2.0

An SDK for AQUARM: robot and gripper control over KCAN, IK, and trajectory generation.

> This is the gripper development branch (`feature/gripper`).

## Requirements

The bundled binaries (`lib/`, `python/`) are built for, and run only on:

- Ubuntu 22.04
- x86_64
- Python 3.10 (Ubuntu 22.04 default)

```bash
sudo apt install cmake g++ libeigen3-dev
```

## Robot Handling

- **Battery:** power the robot on at least once every 2 weeks to charge its battery.
- **Joint angles are kept while the power is off, full turns included.** 
- **Gripper homing:** if the gripper is open, it homes about 3–5 s after power-on and its fingers move. Keep hands and objects clear of the gripper when powering on.

## Build

```bash
cmake -S . -B build
cmake --build build -j
```

## Run

### C++

Build first, then run from the SDK root.

```bash
./build/joint_kcan
# or gripper (node 7): hold the target opening
./build/gripper_kcan
# or IK → quintic trajectory → send KCAN commands
./build/ik_kcan
```

### Python

The bundled modules are for Linux x86_64 / CPython 3.10.

```bash
python3 example/python/joint_kcan.py
# or gripper (node 7): hold the target opening
python3 example/python/gripper_kcan.py
# or IK → quintic trajectory → send KCAN commands
python3 example/python/ik_kcan.py
```

Depending on the KCAN device and network state, the examples can stop with `send_operational failed`. This is a connection problem, not a build or link problem.

### Tests

These run without the robot.

```bash
ctest --test-dir build --output-on-failure
python3 python/test_ik.py
```

### MuJoCo Simulator

```bash
pip install mujoco
python3 simulator/MuJoCo/simulate_aquarm.py
```

## Using in Your Project

Place the SDK folder inside your project and add the following to your `CMakeLists.txt`.

```cmake
add_subdirectory(aquarm_sdk-1.2.0 EXCLUDE_FROM_ALL)
target_link_libraries(my_app PRIVATE aquarm_sdk)
```

```cpp
#include "kalman_ik.hpp"
```

## Notes

- The minimum SYNC period is 2 ms.
- The gripper is node 7. Keep `joint_count` at 6 and call `send_operational(7, period)` before `send_gripper_command()`; with the arm, call it after `send_operational(0, period)`.
- Arm and gripper targets go out in one frame: `send_joint_command()` keeps the last gripper target, and `send_gripper_command()` keeps the last arm targets. Before its first command, each side holds its current position, so wait ~100 ms after `send_operational()` for the feedback to arrive.
- `send_stop()` turns off the motor output, so the motors stop holding their position: the arm can drop under gravity and the gripper lets go of what it holds. 
- Do not use `-mavx` or `-march=native`. They change Eigen's alignment and conflict with the prebuilt `libkalman_ik.so.<version>`.
