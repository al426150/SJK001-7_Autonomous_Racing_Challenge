# Direct ROS 2 Implementation (Aerostack2): Rescue People

After stabilizing the navigation, spiral search, and vision pipeline in HAL (`v3`), I re-implemented the solution directly in **native ROS 2 (`rclpy`)** communicating with the **Aerostack2** simulation stack under the `/drone` namespace, following the [JdeRobot Robotics Academy Rescue People ROS 2 guidelines](https://jderobot.github.io/RoboticsAcademy/exercises/Drones/rescue_people).

Both versions below reuse the same GPS-to-ENU conversion, `2.8 m` lookahead Archimedean spiral, 8-angle Haar Cascade detector, and pixel-to-water projection (`CAMERA_FOV_SCALE = 1.65`, `DUPLICATE_RADIUS = 3.2 m`) developed in [hal_implementation.md](./hal_implementation.md), focusing this document on the **ROS 2 migration and the iterative refinement from `v1` to `v2`**:

- [1. Moving from HAL to Direct ROS 2 / Aerostack2](#1-moving-from-hal-to-direct-ros-2--aerostack2)
- [2. Iterative Development Process (`v1` → `v2`)](#2-iterative-development-process-v1--v2)
  - [2.1 `v1` — Compact ROS 2 Prototype (`Ro2_implementation.py`)](#21-v1--compact-ros-2-prototype-ro2_implementationpy)
  - [2.2 `v2` — Dual Localization & Precision Landing (`Ro2_implementation_v2.py`)](#22-v2--dual-localization--precision-landing-ro2_implementation_v2py)
- [3. Simulation Results & Comparison](#3-simulation-results--comparison)

---

## 1. Moving from HAL to Direct ROS 2 / Aerostack2

Instead of calling high-level `HAL` wrappers, the entire mission runs inside a single ROS 2 node (`RescuePeopleDirectNode`) driven by a 30 Hz timer (`control_loop`), while importing `WebGUI` initializes `rclpy` internally and bridges the debug image topics to the browser panels.

### ROS 2 / Aerostack2 Interfaces Used

| Task | ROS 2 / Aerostack2 Interface | Message / Service Type | Role in Mission |
| :--- | :--- | :--- | :--- |
| **Read Drone Position** | `/drone/self_localization/pose` & `/tf` fallback | `geometry_msgs/msg/PoseStamped` / `tf2_ros` | Reads local ENU coordinates `(cx, cy, cz)` and heading `yaw` at 30 Hz. |
| **Monitor Velocity** | `/drone/self_localization/twist` | `geometry_msgs/msg/TwistStamped` | Subscribes to vertical velocity telemetry (`vz_meas`) from the state estimator (`v2`). |
| **Arm & Takeoff / Land** | `/drone/set_arming_state`, `/drone/set_offboard_mode`, `/drone/platform/state_machine_event` | `std_srvs/srv/SetBool` / `as2_msgs/srv/SetPlatformStateMachineEvent` | Arms motors, enables offboard mode, and triggers `ARM`, `TAKE_OFF`, `TOOK_OFF`, `LAND`, and `LANDED`. |
| **Switch Control Mode** | `/drone/controller/set_control_mode` | `as2_msgs/srv/SetControlMode` | Toggles Aerostack2 between `POSITION` mode (takeoff & landing) and `SPEED` mode (transit & spiral). |
| **Move by Position** | `/drone/motion_reference/pose` | `geometry_msgs/msg/PoseStamped` | Holds target coordinates during takeoff, boat alignment, and final touchdown. |
| **Move by Velocity** | `/drone/motion_reference/twist` | `geometry_msgs/msg/TwistStamped` | Commands smooth ENU velocities during transit (`5.5 m/s`), spiral (`2.8 m/s`), and return (`2.8 m/s`). |
| **Platform Status** | `/drone/platform/info` | `as2_msgs/msg/PlatformInfo` | Verifies arming, offboard state, active control mode, and flight state. |
| **Ventral Camera** | `/drone/ventral_cam/image_raw` | `sensor_msgs/msg/Image` | Converts downward camera frames to OpenCV BGR images via `CvBridge`. |
| **WebGUI Panels** | `/webgui/image_debug_right` & `/webgui/image_debug_left` | `sensor_msgs/msg/Image` | Streams annotated RGB detections (right) and processed grayscale frames (left). |

### 8-State Mission Flow

1. **`WAIT_CONNECTION`:** Waits for `/drone/platform/info` and valid localization, records the boat deck origin `(start_x, start_y, start_z)`, and computes `(center_x, center_y)`.
2. **`TAKEOFF`:** Arms the drone, enables offboard mode, and triggers `ARM` → `TAKE_OFF` → `TOOK_OFF` while climbing 4.0 m above the deck.
3. **`GO_TO_ZONE`:** Switches to `SPEED` mode (`LOCAL_ENU_FRAME`) and transits at `5.5 m/s`, braking smoothly within `TRANSIT_TOLERANCE = 0.7 m`.
4. **`SPIRAL`:** Sweeps the outward `2.8 m` Archimedean spiral (`15°` steps starting at `180°`, lookahead `1.15 m`) at `2.8 m/s` while scanning frames across 8 rotations.
5. **`RETURN`:** After finding 6 survivors (or exceeding `20.0 m` radius), flies back to `(start_x, start_y)` at `2.8 m/s` with early deceleration.
6. **`ALIGN_BOAT`:** Within `3.0 m` (`ALIGN_HANDOFF_DIST`), switches back to `POSITION` mode and holds `(start_x, start_y)` within `0.65 m` (`LAND_TOLERANCE`) for 20 ticks (~0.67 s).
7. **`LANDING`:** Triggers `LAND`, commands vertical descent (`start_z - 0.10 m`), and on touchdown (`cz <= start_z + 0.20 m`) sends `LANDED` and disarms.
8. **`FINISHED`:** Prints the final rescue report with GPS and local ENU coordinates for all 6 survivors.

---

## 2. Iterative Development Process (`v1` → `v2`)

### 2.1 `v1` — Compact ROS 2 Prototype (`Ro2_implementation.py`)

**Code:** [`Ro2_implementation.py`](./code_Drone/Ro2_implementation/Ro2_implementation.py)

The first native ROS 2 prototype ported the `HAL v3` mission logic onto Aerostack2 topics and services in a compact script using:
- **TF2-only localization** (`_update_tf_pose`) polling three hardcoded frame pairs.
- Compact inline helpers and raw integer codes (`2, 1, 1` and `3, 2, 1`) for controller mode service calls.
- Fixed `orientation.w = 1.0` when publishing `PoseStamped` targets.

**Outcome & Issues Observed:**
`v1` successfully located all **6/6 unique survivors** with zero duplicates in `05 min 12.28 s` simulated time (`14 min 44.30 s` wall-clock time at `31.85%` RTF). However, two clear weaknesses appeared:
1. Relying solely on `TF2` lookups introduced higher localization latency and slower convergence during transit and alignment.
2. Hardcoding `orientation.w = 1.0` in `publish_pose()` caused hover drift during `ALIGN_BOAT`, leading the drone to touch down in the water several meters away from the safety boat instead of on the green deck.

![ROS 2 v1 Execution](./assets/Ro2_v1.png)

*Figure 1: `v1` (`Ro2_implementation.py`) mission completion locating all 6/6 survivors in `05:12.28` simulated time (`14:44.30` real time at `31.85%` RTF), touching down in the water several meters away from the safety boat.*

---

### 2.2 `v2` — Dual Localization & Precision Landing (`Ro2_implementation_v2.py`)

**Code:** [`Ro2_implementation_v2.py`](./code_Drone/Ro2_implementation_v2/Ro2_implementation_v2.py)

To eliminate the touchdown offset and cut mission time, I refactored `v1` into `v2` with four targeted improvements:

1. **Dual Localization Pipeline (`/drone/self_localization/pose` + `TF2` Fallback):** Subscribed directly to `/drone/self_localization/pose` and `/drone/self_localization/twist` as the primary low-latency pose source, while keeping a continuous four-pair `TF2` lookup (`read_tf_pose`) as an automatic fallback if the pose topic stops updating.
2. **Exact Quaternion Yaw Alignment in `publish_pose()`:** Replaced hardcoded `orientation.w = 1.0` with exact quaternion components (`qz = sin(yaw / 2)`, `qw = cos(yaw / 2)`) alongside yaw extraction from incoming pose quaternions. Combined with lower-latency pose updates, this stopped hover oscillation during `ALIGN_BOAT` and cut total flight time nearly in half.
3. **Modular Helpers & Explicit Aerostack2 Constants:** Replaced inline one-liners and magic numbers (`2, 1, 1` / `3, 2, 1`) with dedicated helper functions (`quaternion_to_yaw`, `rotate_img`, `dist_2d`, `compute_enu_twist`), clean service wrappers (`call_set_bool`, `call_sm_event`, `set_controller_mode`), and explicit `ControlMode` attributes.
4. **Synchronized Console + ROS 2 Logging & Safeguards:** Added a unified `log()` method printing simultaneously to `stdout` (Unibotics web console) and `/rosout` across all mission milestones (`[INIT]`, `[NAV]`, `[SEARCH]`, `[DETECTION]`, `[RETURN]`, `[ALIGN]`, `[LAND]`) with 1.5 s periodic position updates, a `try/except` image conversion guard on incoming ventral frames, and a `TOOK_OFF` transition safeguard in `GO_TO_ZONE`.

> **Note on Code Length (~540 lines):** Although `Ro2_implementation_v2.py` is roughly twice as long as `v1` (258 lines) and `HAL v3` (263 lines), the underlying search and vision logic is the same. The extra length comes from managing all Aerostack2 topics, async services, `TF2`, and `CvBridge` directly without `HAL` inside a single self-contained Unibotics script, while prioritizing readability and maintainability through dedicated helper functions, dual-localization fallback, explicit constants, and structured logging.

**Outcome:** `v2` located all **6/6 unique survivors** in **`02 min 35.44 s` simulated time** (**`07 min 40.51 s` wall-clock time** at `31.31%` RTF) and landed squarely on the center of the safety boat's green landing pad.

![ROS 2 v2 Face Detection in Flight](./assets/Ro2_v2_detection.jpg)

*Figure 2: `v2` (`Ro2_implementation_v2.py`) during the spiral search (`SPIRAL (ROS2) | Found: 2/6` at `00:21.18` sim time), showing the green face detection box, grayscale inspection panel, and synchronized `[DETECTION]` console logs.*

![ROS 2 v2 Centered Deck Landing](./assets/Ro2_v2.png)

*Figure 3: `v2` mission completion (`FINISHED (ROS2) | Found: 6/6`), finishing in `02:35.44` simulated time (`07:40.51` real time at `31.31%` RTF) with a centered touchdown on the safety boat's green deck.*

- **Full Execution Video (Best Overall Time — ROS 2 `v2`):** [Watch Mission Recording on Google Drive](https://drive.google.com/file/d/14fDceg9GdwtGD1c1nAIPiJrwfNy9VBzK/view?usp=sharing)

---

## 3. Simulation Results & Comparison

| Metric | `v1`: `Ro2_implementation.py` | `v2`: `Ro2_implementation_v2.py` |
| :--- | :--- | :--- |
| **Survivors Detected** | `6 / 6` (zero duplicates) | `6 / 6` (zero duplicates) |
| **Simulated Flight Time** | `05 min 12.28 s` (`78,070` iterations) | **`02 min 35.44 s`** (`38,859` iterations) |
| **Wall-Clock Time** | `14 min 44.30 s` (@ `31.85%` RTF) | **`07 min 40.51 s`** (@ `31.31%` RTF) |
| **Touchdown Precision** | Lands in water several meters away from the boat | Lands centered on the boat's green deck |

> **Comparison with HAL Implementation:** Compared against the fastest HAL solution (`HAL_implementation_high_speed.py`, ~10 min wall-clock / ~3.3 min simulated time at 32–34% RTF), communicating directly with Aerostack2 in ROS 2 `v2` reduced execution time further to **7 min 40.51 s wall-clock (2 min 35.44 s simulated time)** even at a slightly lower RTF (`31.31%`), eliminating wrapper overhead while maintaining centered deck landings.
