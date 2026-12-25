# Autonomous Drone Challenge: Rescue People

**Course ID / Project:** SJK001-7  
**Drone Source Code:** [`code_Drone`](./code_Drone/)

## Prerequisites and Setup

1. **Unibotics Account:** Created an account on [Unibotics](https://unibotics.org), the platform hosting the JdeRobot Robotics Academy simulation environment.
2. **Browser Permissions:** Configured Google Chrome to **allow insecure content** for `unibotics.org` so the web interface could display the Docker container console and simulation viewer.

### Running the Docker Backend

Pull the latest robotics backend image:

```bash
docker pull jderobot/robotics-backend:latest
```

Launch the container (CPU-only):

```bash
docker run --rm -it -p 6080-6090:6080-6090 -p 7163:7163 jderobot/robotics-backend:latest
```

Alternatively, launch with hardware graphics acceleration enabled:

```bash
docker run --rm -it --device /dev/dri \
  -p 6080-6090:6080-6090 -p 7163:7163 jderobot/robotics-backend:latest
```

---

## Problem Overview

The goal of this practice is to implement the autonomous navigation and perception logic that allows a quadrotor to take off from a safety boat, search for floating survivors at sea, detect their faces, record their deduplicated coordinates, and return safely to land on the boat deck.

![Virtual Simulation Environment](./assets/environment.png)

*Figure 1: Virtual simulation environment in JdeRobot Robotics Academy showing the dual WebGUI camera panels (top) and the Gazebo Sim marine scenario with the floating survivors (bottom).*

### Operational Context & Requirements

- **Reference Coordinates:** The safety boat is located at `40°16'48.2" N, 3°49'03.5" W`, and the survivors are located around `40°16'47.23" N, 3°49'01.78" W`.
- **Execution Feedback:** The program must print clear status messages in the terminal throughout the mission (takeoff, transit, spiral search, victim detection, return, and landing).
- **Final Output:** Once the search finishes, the system must display a clean, deduplicated list of the detected victims' locations in understandable coordinates (GPS and local metric ENU).

---

## Solution & Development Progression

To solve the mission, the system combines four stages: **GPS-to-local ENU conversion**, an **outward Archimedean spiral search**, **multi-angle OpenCV Haar Cascade face detection**, and **water-surface projection with deduplication**.

Development progressed iteratively across five versions—first using JdeRobot's `HAL` abstraction to solve perception, deduplication, and flight speed, and then migrating directly to native **ROS 2 (`rclpy`) + Aerostack2** to remove wrapper overhead:

| Stage | Architecture & Script | Detected | Sim Time | Wall-Clock Time | Key Process Milestone |
| :--- | :--- | :---: | :---: | :---: | :--- |
| **HAL `v1`** | [`code_ver_repeatedFaces.py`](./code_Drone/code_ver_repeatedFaces/code_ver_repeatedFaces.py) | ≥ 5/6 *(duplicates)* | — | — | Baseline position control; logged drone center (`2.5 m`), causing duplicate face counts. |
| **HAL `v2`** | [`HAL_implementation_slow_speed.py`](./code_Drone/HAL_implementation_slow_speed/HAL_implementation_slow_speed.py) | **6 / 6** | `~8.9 min` | `~27 min` | Added pixel-to-water projection, 84% frame filter, and tighter `2.2 m` spiral; eliminated duplicates. |
| **HAL `v3`** | [`HAL_implementation_high_speed.py`](./code_Drone/HAL_implementation_high_speed/HAL_implementation_high_speed.py) | **6 / 6** | `~3.3 min` | `~10 min` | Switched to hybrid velocity control (`set_cmd_vel`), lookahead spiral, and `ALIGN_BOAT` landing (~2.7× faster). |
| **ROS 2 `v1`** | [`Ro2_implementation.py`](./code_Drone/Ro2_implementation/Ro2_implementation.py) | **6 / 6** | `05:12.28` | `14:44.30` | First direct ROS 2 + Aerostack2 prototype (`TF2`-only localization); landed in the water several meters away from the boat. |
| **ROS 2 `v2`** | [`Ro2_implementation_v2.py`](./code_Drone/Ro2_implementation_v2/Ro2_implementation_v2.py) | **6 / 6** | **`02:35.44`** | **`07:40.51`** | Added `/drone/self_localization/pose` + `TF2` fallback, full yaw quaternion alignment, and unified logging; fastest run and centered deck landing. |

### Documentation Structure

Both communication architectures are documented in detail separately:

- [**HAL-Based Implementation**](./hal_implementation.md): Step-by-step progression across `v1`, `v2`, and `v3` built on JdeRobot's `HAL` and `WebGUI` APIs, including screenshots and execution videos.
- [**ROS 2-Direct Implementation**](./Ro2_implementation.md): Step-by-step migration and refinement across `v1` and `v2` communicating directly with Aerostack2 via native ROS 2 topics, services, and `rclpy`.
