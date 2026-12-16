# HAL-Based Implementation: Rescue People

This document explains the development process behind the **Rescue People** autonomous drone solution built on JdeRobot's **Hardware Abstraction Layer (`HAL`)** and **`WebGUI`** APIs. Rather than jumping straight to the final code, the solution evolved through three versions—each created to fix a concrete issue observed in simulation:

- [1. Shared Mission Architecture (Brief Overview)](#1-shared-mission-architecture-brief-overview)
- [2. Iterative Development Process (`v1` → `v2` → `v3`)](#2-iterative-development-process-v1--v2--v3)
  - [2.1 `v1` — Baseline Position Control (`code_ver_repeatedFaces.py`)](#21-v1--baseline-position-control-code_ver_repeatedfacespy)
  - [2.2 `v2` — Calibrated Water-Surface Projection (`HAL_implementation_slow_speed.py`)](#22-v2--calibrated-water-surface-projection-hal_implementation_slow_speedpy)
  - [2.3 `v3` — Hybrid Velocity + Position Control (`HAL_implementation_high_speed.py`)](#23-v3--hybrid-velocity--position-control-hal_implementation_high_speedpy)
- [3. Parameters & Experimental Comparison](#3-parameters--experimental-comparison)

---

## 1. Shared Mission Architecture (Brief Overview)

All three HAL versions share the same core structure inside the `Frequency.tick()` control loop:

- **Finite State Machine (FSM):** Organizes the mission into clear sequential states with terminal logging: `TAKEOFF` (climb to `start_z + 4.0 m`) → `GO_TO_ZONE` (fly to the estimated survivors' midpoint at `yaw = 0.0 rad`) → `SPIRAL` (sweep the search area while scanning the ventral camera) → `RETURN` (triggered as soon as 6 victims are found or `MAX_RADIUS` is reached) → `ALIGN_BOAT` *(added in `v3`)* → `LANDING` (`HAL.land()` until `cz <= start_z + 0.25 m`) → `FINISHED` (print final GPS and ENU report).
- **GPS ↔ Local ENU Conversion:** Because `HAL.set_cmd_pos(x, y, z, az)` operates in local metric ENU coordinates (`+X` East, `+Y` North, `+Z` Up), the boat origin (`40° 16' 48.2" N, 3° 49' 03.5" W`) and estimated survivors' midpoint (`40° 16' 47.23" N, 3° 49' 01.78" W`) are converted using local tangent-plane scale factors (`M_lat = 111132.9 m/deg`, `M_lon = 111319.5 * cos(lat_boat) m/deg`), yielding a displacement of `ΔX ≈ +40.63 m` (East) and `ΔY ≈ -29.93 m` (South). The inverse conversion recovers each victim's GPS coordinates for the final report.
- **Outward Archimedean Spiral:** Once at `(center_x, center_y)`, waypoints expand outward linearly with angle (`r(θ) = SPIRAL_SPACING · θ / 2π`, projected as `X = center_x + r cos(θ)`, `Y = center_y + r sin(θ)`) to guarantee systematic visual coverage without gaps.
- **Multi-Angle Face Detection & Dual WebGUI:** Ventral frames (`HAL.get_ventral_image()`) are evaluated with OpenCV's Haar Cascade (`haarcascade_frontalface_default.xml`) across 8 discrete rotations (`0°, 90°, 180°, 270°, 45°, 135°, 225°, 315°`) because floating survivors lie at arbitrary angles while the drone maintains `yaw = 0.0 rad`. The search short-circuits on the first hit to preserve frame rate, streaming the annotated RGB image (state, `Found: X/6`, green bounding boxes) to the right WebGUI panel and the grayscale inspection frame to the left panel.

---

## 2. Iterative Development Process (`v1` → `v2` → `v3`)

### 2.1 `v1` — Baseline Position Control (`code_ver_repeatedFaces.py`)

**Code:** [`code_ver_repeatedFaces.py`](./code_Drone/code_ver_repeatedFaces/code_ver_repeatedFaces.py)

The first working prototype focused on getting the full FSM, GPS-to-ENU navigation, Archimedean spiral, and Haar Cascade detection running end to end using position commands (`HAL.set_cmd_pos()`), `SPIRAL_SPACING = 3.5 m`, `THETA_STEP = 20°`, `TOLERANCE = 1.0 m`, and `MAX_RADIUS = 25.0 m`.

**Problems discovered during testing:**
1. **Wave & Sun-Glint False Positives:** An initial attempt using global histogram equalization (`cv2.equalizeHist`) amplified contrast on ocean wave crests and triggered false detections. Switching directly to raw grayscale with `scaleFactor=1.1`, `minNeighbors=5`, and `minSize=(22, 22)` eliminated wave reflections while keeping good recall on faces.
2. **Duplicate Victim Detections:** Whenever a face was detected, `v1` stored the **drone's own center position** `(cx, cy)` and checked deduplication with `DUPLICATE_RADIUS = 2.5 m`. Because a survivor enters near one edge of the ventral camera frame and exits near the opposite edge (~2.6 m of drone travel), the exact same person could be registered twice—inflating the `Found: X/6` counter and risking an early return before finding all 6 distinct survivors.

![HAL v1 Duplicate Face Detection](./assets/HAL_v1_repeated_faces.jpg)

*Figure 1: `v1` (`code_ver_repeatedFaces.py`) logging an already-seen survivor near the frame edge as `DETECTION 5/6` (`Local ENU: (34.03, -36.11) m`, the drone's own position rather than the projected face position).*

---

### 2.2 `v2` — Calibrated Water-Surface Projection (`HAL_implementation_slow_speed.py`)

**Code:** [`HAL_implementation_slow_speed.py`](./code_Drone/HAL_implementation_slow_speed/HAL_implementation_slow_speed.py)

To eliminate the duplicate counts observed in `v1` and tighten visual coverage, I made three targeted changes:

1. **Central Frame Filtering & Pixel-to-Water Projection:** Detections near the image border were discarded by keeping only faces within the central 84% of the frame (`[0.08, 0.92]` of width and height). Each detected face's pixel offset in the rotated image was inverse-rotated back to the original camera frame and projected onto the water surface using a calibrated scale (`CAMERA_FOV_SCALE = 1.65` for ~80° FOV):
   $$
   s_{\text{px}} = \frac{\max(Z_c, 1.0) \cdot s_{\text{FOV}}}{W_{\text{img}}}, \qquad X_{\text{face}} = X_c - \Delta v \cdot s_{\text{px}}, \quad Y_{\text{face}} = Y_c - \Delta u \cdot s_{\text{px}}
   $$
   Repeated sightings of the same survivor now mapped to within ~0.3 m of the same physical point on the water.
2. **Stricter Deduplication Threshold:** Raised `DUPLICATE_RADIUS` to `3.2 m` over the projected water coordinates, cleanly rejecting repeat sightings while still separating all 6 survivors.
3. **Tighter Spiral Coverage:** Reduced `SPIRAL_SPACING` from `3.5 m` to `2.2 m`, `THETA_STEP` from `20°` to `15°`, `TOLERANCE` to `0.7 m`, and `MAX_RADIUS` to `20.0 m`.

**Outcome:** `v2` reliably located **6/6 unique survivors** with zero duplicates and landed accurately back on the boat deck. However, because `HAL.set_cmd_pos()` decelerated at every tight spiral waypoint, a full mission took **`~27 min` wall-clock time** (`~8.9 min` simulated time at 32–34% RTF).

![HAL v2 Slow Face Detection](./assets/HAL_v2_slow_detection.jpg)

*Figure 2: `v2` (`HAL_implementation_slow_speed.py`) detecting Survivor 3/6 during the tight `2.2 m` spiral (`Found: 3/6`) and logging the projected `Survivor ENU: (36.28, -36.03) m`.*

![HAL v2 Successful Execution and Landing](./assets/example_HAL_version.png)

*Figure 3: `v2` mission completion (`FINISHED | Found: 6/6`), showing the quadrotor safely landed back on the safety boat deck and the final deduplicated rescue report in the console.*

- **Video (`v2` — ~27 min real time @ 32–34% RTF):** [Watch on Google Drive (All 6/6 Faces Detected & Safe Return)](https://drive.google.com/file/d/1Sq_tSTiu0yIX2BIe87TQG6aR855z4k1N/view?usp=drive_link)

---

### 2.3 `v3` — Hybrid Velocity + Position Control (`HAL_implementation_high_speed.py`)

**Code:** [`HAL_implementation_high_speed.py`](./code_Drone/HAL_implementation_high_speed/HAL_implementation_high_speed.py)

With perception and deduplication solved in `v2`, the next bottleneck was mission duration (~27 min). To speed up flight without sacrificing detection recall or landing precision, I migrated transit, search, and return to velocity control:

1. **ENU-to-Body Velocity Control (`HAL.set_cmd_vel()`):** Unlike `set_cmd_pos()` (which uses world ENU), `HAL.set_cmd_vel(vx, vy, vz, az)` expects velocities in the drone's **body frame**. I computed proportional-braking world ENU speeds (`5.5 m/s` outbound transit, `2.8 m/s` spiral and return) and rotated them into the body frame using `yaw = HAL.get_yaw()`, while stabilizing altitude (`vz`) and heading (`az`) with clamped proportional feedback.
2. **Continuous Lookahead Spiral:** Calibrated `SPIRAL_SPACING` to `2.8 m`, started the spiral at `180°`, and increased `SPIRAL_TOLERANCE` to `1.15 m` so the drone smoothly chained consecutive waypoints at `2.8 m/s` without braking at every vertex.
3. **Damped Deck Landing (`ALIGN_BOAT`):** Returning under velocity control carried residual horizontal momentum over the safety boat. To prevent overshooting the deck, I added an intermediate `ALIGN_BOAT` state: once within `ALIGN_HANDOFF_DIST = 3.0 m` of `(start_x, start_y)`, the controller switches back to position hold (`HAL.set_cmd_pos()`) and waits until centered within `LAND_TOLERANCE = 0.55 m` for `STABILIZE_TICKS = 25` (~0.8 s) before calling `HAL.land()`.

**Outcome:** `v3` located all **6/6 unique survivors** and landed cleanly on the boat deck in **`~10 min` wall-clock time** (`~3.3 min` simulated time at 32–34% RTF)—roughly **2.7× faster (~63% reduction)** than `v2`.

![HAL v3 High-Speed Face Detection](./assets/HAL_v3_high_speed_detection.jpg)

*Figure 4: `v3` (`HAL_implementation_high_speed.py`) detecting Survivor 1/6 (`SPIRAL (VEL) | Found: 1/6`) on an angled rotation frame, showing both the rotated grayscale inspection panel and green bounding box.*

![HAL v3 High-Speed Landing and Final Report](./assets/HAL_v3_high_speed_landing.jpg)

*Figure 5: `v3` mission completion (`FINISHED (VEL) | Found: 6/6`), showing the `[ALIGN_BOAT]` handoff, centered touchdown on the boat's green deck, and the final 6-survivor rescue report.*

- **Video (`v3` — ~10 min real time @ 32–34% RTF):** [Watch on Google Drive (High-Speed Hybrid Control & Precision Landing)](https://drive.google.com/file/d/1ZBq2oVky0jB_mEQdThTTyRZeGty1f7HD/view?usp=sharing)

---

## 3. Parameters & Experimental Comparison

### Flight & Perception Parameters Across Versions

| Parameter | `v1`: `code_ver_repeatedFaces.py` | `v2`: `HAL_implementation_slow_speed.py` | `v3`: `HAL_implementation_high_speed.py` | Purpose & Impact |
| :--- | :---: | :---: | :---: | :--- |
| **Motion API** | `HAL.set_cmd_pos()` | `HAL.set_cmd_pos()` | `HAL.set_cmd_vel()` + `HAL.set_cmd_pos()` | Hybrid velocity cruise + position landing in `v3`. |
| `ALTITUDE` | 4.0 m | 4.0 m | 4.0 m | Search height above the boat deck. |
| `SPIRAL_SPACING` | 3.5 m | 2.2 m | 2.8 m | Radial spacing between consecutive spiral loops. |
| `THETA_STEP` | 20° (start: 20°) | 15° (start: 15°) | 15° (start: 180°) | Angular increment per spiral waypoint. |
| `TOLERANCE` | 1.0 m | 0.7 m | `0.7 m` (transit) / `1.15 m` (spiral) | Lookahead radius in `v3` avoids braking between spiral points. |
| `MAX_RADIUS` | 25.0 m | 20.0 m | 20.0 m | Maximum spiral search radius before returning. |
| `DUPLICATE_RADIUS` | 2.5 m (drone center) | 3.2 m (projected face) | 3.2 m (projected face) | Minimum separation between distinct survivors. |
| `CAMERA_FOV_SCALE` | Not used | 1.65 | 1.65 | Ground-width-to-altitude scale for pixel projection. |
| **Cruise / Spiral Speeds** | Fixed internal controller | Fixed internal controller | `5.5 m/s` out / `2.8 m/s` spiral & return | Fast transit with controlled search and return speeds. |
| **Landing Alignment** | Direct `HAL.land()` | Direct `HAL.land()` | `ALIGN_BOAT` (< 0.55 m for 25 ticks) | Damps horizontal inertia before descending onto the boat. |

### Experimental Results Summary

| Evaluation Metric | `v1`: Baseline (`repeatedFaces`) | `v2`: Calibrated (`slow_speed`) | `v3`: Hybrid Fast (`high_speed`) |
| :--- | :--- | :--- | :--- |
| **Position Reference** | Drone center `(cx, cy)` | Projected water coordinates `(face_x, face_y)` | Projected water coordinates `(face_x, face_y)` |
| **Duplicate Detections** | Possible when crossing frame edges | Eliminated | Eliminated |
| **Detected Survivors** | ≥ 5/6 (risk of early stop on duplicate) | **6/6 unique survivors** | **6/6 unique survivors** |
| **Recorded Wall-Clock Time** | Not timed (early stop risk) | `~27 min` (@ `32–34%` RTF) | **`~10 min`** (@ `32–34%` RTF) |
| **Approx. Simulated Time** | — | `~8.9 min` | **`~3.3 min`** (~2.7× faster / ~63% reduction) |
| **Touchdown Behavior** | Direct descent | Accurate landing | Stabilized deck touchdown via `ALIGN_BOAT` |

> **Note on RTF:** During recorded CPU executions, Gazebo ran at a **Real-Time Factor (RTF) between 32% and 34%**, meaning wall-clock duration was roughly 3× longer than simulated flight time.
