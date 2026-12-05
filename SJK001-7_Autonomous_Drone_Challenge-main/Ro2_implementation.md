# Direct ROS 2 Implementation (Aerostack2): Rescue People

This document describes the direct **ROS 2 (`rclpy`)** solution for the **Rescue People** autonomous drone mission across two iterative versions:

1. **`Ro2_implementation.py` (`v1` — Compact Prototype):** Initial native ROS 2 prototype relying solely on `TF2` lookups and compact inline helpers.
2. **`Ro2_implementation_v2.py` (`v2` — Final Implementation):** Refined, modular ROS 2 node with dual localization (`/drone/self_localization/pose` + `TF2` fallback), full quaternion heading support, and synchronized console/ROS 2 logging.

Rather than relying on JdeRobot's `HAL` abstraction wrapper, both implementations communicate directly with the **Aerostack2** simulation interfaces under the `/drone` namespace, following the official ROS 2 guidelines from the [JdeRobot Robotics Academy Rescue People documentation](https://jderobot.github.io/RoboticsAcademy/exercises/Drones/rescue_people).

---

## 1. How the Code Works (Simple Overview)

To keep the architecture straightforward and reliable, the entire mission runs inside a single ROS 2 node (`RescuePeopleDirectNode`) driven by a 30 Hz timer (`control_loop`). As noted in the official documentation, importing `WebGUI` initializes `rclpy` internally and bridges the debug image topics to the browser panels.

Instead of high-level `HAL` calls, the node interacts directly with standard ROS 2 topics, services, and `TF2` transforms:

| Task | ROS 2 / Aerostack2 Interface | Message / Service Type | Purpose |
| :--- | :--- | :--- | :--- |
| **Read Drone Position** | `/drone/self_localization/pose` & `/tf` fallback | `PoseStamped` / `tf2_ros` | Reads local ENU coordinates `(cx, cy, cz)` and heading `yaw` at 30 Hz. |
| **Monitor Velocity** | `/drone/self_localization/twist` | `geometry_msgs/msg/TwistStamped` | Monitors vertical velocity telemetry from the state estimator (`v2`). |
| **Arm & Takeoff / Land** | `/drone/set_arming_state`, `/drone/set_offboard_mode`, `/drone/platform/state_machine_event` | `SetBool` / `SetPlatformStateMachineEvent` | Arms motors, enables offboard mode, and triggers `ARM`, `TAKE_OFF`, `TOOK_OFF`, `LAND`, and `LANDED`. |
| **Switch Control Mode** | `/drone/controller/set_control_mode` | `SetControlMode` | Toggles Aerostack2 between `POSITION` mode (takeoff & landing) and `SPEED` mode (transit & spiral). |
| **Move by Position** | `/drone/motion_reference/pose` | `geometry_msgs/msg/PoseStamped` | Holds a fixed target coordinate during takeoff, boat alignment, and final touchdown. |
| **Move by Velocity** | `/drone/motion_reference/twist` | `geometry_msgs/msg/TwistStamped` | Commands smooth ENU velocities during transit and the outward spiral search. |
| **Platform Status** | `/drone/platform/info` | `as2_msgs/msg/PlatformInfo` | Verifies arming, offboard status, active control mode, and flight state. |
| **Ventral Camera** | `/drone/ventral_cam/image_raw` | `sensor_msgs/msg/Image` | Converts downward camera frames to OpenCV BGR images via `CvBridge`. |
| **WebGUI Panels** | `/webgui/image_debug_right` & `/webgui/image_debug_left` | `sensor_msgs/msg/Image` | Streams the annotated color feed (right) and processed grayscale feed (left) to the browser. |

---

## 2. Evolution from `Ro2_implementation.py` (`v1`) to `Ro2_implementation_v2.py` (`v2`)

The final solution (`v2`) was built by evolving the initial compact prototype (`v1`) into a cleaner, faster, and more resilient implementation:

- **Dual Localization Pipeline (`/drone/self_localization/pose` + `TF2` Fallback):** `Ro2_implementation.py` (`v1`) relied solely on `TF2` lookups (`_update_tf_pose`) across three hardcoded frame pairs. `Ro2_implementation_v2.py` (`v2`) subscribes directly to `/drone/self_localization/pose` and `/drone/self_localization/twist` as primary localization sources, while keeping a continuous four-pair `TF2` lookup (`read_tf_pose`) as an automatic fallback whenever the pose topic is inactive.
- **Modular Helper Functions & Explicit Constants:** Inline one-liners, chained ternary operators, and hardcoded magic numbers (such as `2, 1, 1` and `3, 2, 1` for controller modes in `v1`) were replaced in `v2` with dedicated helper functions (`quaternion_to_yaw`, `rotate_img`, `dist_2d`, `compute_enu_twist`), clean service wrappers (`call_set_bool`, `call_sm_event`, `set_controller_mode`), and explicit `ControlMode` attributes.
- **Generalized Yaw Quaternion Computation in `publish_pose()`:** Unlike `v1`—which hardcoded `orientation.w = 1.0`—`publish_pose()` in `v2` computes the exact quaternion components (`qz = sin(yaw / 2)`, `qw = cos(yaw / 2)`) for any target heading. Combined with lower-latency pose updates from `/drone/self_localization/pose`, this prevents hover oscillation during `ALIGN_BOAT` and cuts overall mission time nearly in half.
- **Synchronized Console & ROS 2 Logging (`log()`) & Error Guards:** `v2` adds a unified `log()` method that outputs status messages simultaneously to `stdout` (visible in the Unibotics web console) and `/rosout`, reporting every mission milestone (`[INIT]`, `[NAV]`, `[SEARCH]`, `[DETECTION]`, `[RETURN]`, `[ALIGN]`, `[LAND]`) alongside periodic 1.5 s position updates, `try/except` image conversion protection, and a `TOOK_OFF` transition safeguard in `GO_TO_ZONE`.

---

## 3. Step-by-Step Mission Flow

Inside the 30 Hz control loop (`control_loop`), the drone updates its localization, processes the latest ventral image, and progresses through an **8-state machine**:

1. **`WAIT_CONNECTION`:** Waits for `/drone/platform/info` and pose localization (`pose` topic or `TF2`), records the boat deck starting position `(start_x, start_y, start_z)`, and computes the search zone center `(center_x, center_y)`.
2. **`TAKEOFF`:** Arms the drone, enables offboard mode, and sends `ARM` → `TAKE_OFF` → `TOOK_OFF` events while climbing to 4.0 m above the boat deck.
3. **`GO_TO_ZONE`:** Switches to velocity control (`SPEED` in `LOCAL_ENU_FRAME`) and flies toward the search center at 5.5 m/s, braking smoothly on arrival (`TRANSIT_TOLERANCE = 0.7 m`).
4. **`SPIRAL`:** Sweeps the water along an outward **Archimedean Spiral** (2.8 m loop spacing, starting at 180°, 15° angular step, lookahead `SPIRAL_TOLERANCE = 1.15 m`) at a steady 2.8 m/s. Each frame is evaluated with OpenCV's Haar Cascade across 8 angles (`0°, 90°, 180°, 270°, 45°, 135°, 225°, 315°`).
5. **`RETURN`:** Once all 6 survivors are found (or radius exceeds 20.0 m), flies back toward `(start_x, start_y)` at 2.8 m/s, decelerating early to prevent overshooting the boat.
6. **`ALIGN_BOAT`:** Within 3.0 m of the boat (`ALIGN_HANDOFF_DIST`), switches back to `POSITION` control and holds `(start_x, start_y)` until centered within 0.65 m (`LAND_TOLERANCE`) for ~0.67 s (20 ticks).
7. **`LANDING`:** Sends the `LAND` event while commanding a vertical descent onto the deck (`start_z - 0.10 m`). Upon touchdown (`cz <= start_z + 0.20 m`), sends `LANDED` and disarms the motors.
8. **`FINISHED`:** Prints the final rescue report with the GPS and local ENU coordinates of all 6 survivors.

---

## 4. Coordinate Conversions & Camera Projection

### GPS to Local ENU Coordinates

Using local flat-earth scale factors at the safety boat's latitude (`M_PER_LAT = 111132.9 m/deg` and `M_PER_LON = 111319.5 * cos(BOAT_LAT) m/deg`), the survivors' GPS target is converted into local meters relative to the boat:

$$
X_{\text{center}} = X_{\text{start}} + (\text{lon}_{\text{surv}} - \text{lon}_{\text{boat}}) \cdot M_{\text{lon}}, \quad Y_{\text{center}} = Y_{\text{start}} + (\text{lat}_{\text{surv}} - \text{lat}_{\text{boat}}) \cdot M_{\text{lat}}
$$

### Orientation & Survivor Ground Projection

The drone's yaw angle is extracted from its orientation quaternion `(qx, qy, qz, qw)`:

$$
\psi = \text{atan2}\big(2(q_w q_z + q_x q_y),\; 1 - 2(q_y^2 + q_z^2)\big)
$$

When a face is detected within the central 84% of the ventral frame, its unrotated pixel offset from the image center is projected onto the water surface using the calibrated field-of-view scale (`CAMERA_FOV_SCALE = 1.65`):

$$
s_{\text{px}} = \frac{\max(Z_c, 1.0) \cdot s_{\text{FOV}}}{W_{\text{img}}}
$$

$$
X_{\text{face}} = X_c - \Delta v \cdot s_{\text{px}}, \quad Y_{\text{face}} = Y_c - \Delta u \cdot s_{\text{px}}
$$

Detections separated by at least `DUPLICATE_RADIUS = 3.2 m` from previously recorded victims are stored and converted back to GPS coordinates.

---

## 5. Simulation Results & Visual Comparison

Both versions locate **6/6 unique survivors** with consistent GPS/ENU coordinates, while `v2` cuts mission duration nearly in half and achieves a dead-center touchdown on the safety boat's deck:

| Metric | `v1`: `Ro2_implementation.py` | `v2`: `Ro2_implementation_v2.py` |
| :--- | :--- | :--- |
| **Survivors Detected** | `6 / 6` (zero duplicates) | `6 / 6` (zero duplicates) |
| **Simulated Flight Time** | `05 min 12.28 s` (`78,070` iterations) | `02 min 35.44 s` (`38,859` iterations) |
| **Wall-Clock Time** | `14 min 44.30 s` (@ `31.85%` RTF) | `07 min 40.51 s` (@ `31.31%` RTF) |
| **Touchdown Precision** | Lands slightly beside the boat hull | Lands centered on the boat's green deck |

> **Comparison with HAL Implementation:** Compared against the fastest HAL-based solution (`HAL_implementation_high_speed.py`, which completed the mission in ~10 min wall-clock / ~3.3 min simulated time at 32–34% RTF), communicating directly with Aerostack2 in ROS 2 `v2` reduced execution time further to **7 min 40.51 s wall-clock (2 min 35.44 s simulated time)** even at a slightly lower RTF (`31.31%`), eliminating wrapper overhead while maintaining centered deck landings.

### Version 1 (`Ro2_implementation.py` Execution)

In `v1`, the drone locates all 6 survivors in 5 min 12 s of simulated time (14 min 44 s real time at 31.85% RTF), touching down in the water just next to the safety boat:

![ROS 2 v1 Execution](./assets/Ro2_v1.png)

*Figure 1: Mission completion using `Ro2_implementation.py` (`v1`), locating all 6/6 survivors in 05:12.28 of simulated time (`31.85%` RTF) with a slight lateral offset on touchdown.*

### Version 2 (`Ro2_implementation_v2.py` Execution)

In `v2`, the improved localization and quaternion-aligned `ALIGN_BOAT` handoff complete the entire mission in **2 min 35 s of simulated time** (7 min 40 s real time at 31.31% RTF) and land the drone squarely on the center of the boat's landing pad:

- **Full Execution Video (Best Time - ROS 2 `v2`):** [Watch Mission Recording on Google Drive](https://drive.google.com/file/d/14fDceg9GdwtGD1c1nAIPiJrwfNy9VBzK/view?usp=sharing)

![ROS 2 v2 Execution](./assets/Ro2_v2.png)

*Figure 2: Mission completion using `Ro2_implementation_v2.py` (`v2`), locating all 6/6 survivors in 02:35.44 of simulated time (`31.31%` RTF) and landing centered on the safety boat's green deck.*
