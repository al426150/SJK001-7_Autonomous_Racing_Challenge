# Autonomous Racing Challenge: Visual Follow Line
**Course ID / Project:** SJK001-7  
**Controller Source Code:** [`code_Controllers`](./code_Controllers/)

## Quick Navigation & Results Progression

- [Prerequisites and Setup](#prerequisites-and-setup)
- [Development Process & Vision Pipeline](#development-process--vision-pipeline)
- [1. Proportional (P) Controller](#1-proportional-p-controller)
- [2. Proportional-Derivative (PD) Controller](#2-proportional-derivative-pd-controller)
- [3. Proportional-Integral-Derivative (PID) Controller](#3-proportional-integral-derivative-pid-controller)
- [4. Video Demonstrations](#4-video-demonstrations)

| Stage | Source File | Best Recorded Lap | Key Process Milestone |
| :--- | :--- | :---: | :--- |
| **P (CPU)** | [`code_P_Controller.py`](./code_Controllers/code_P_Controller/code_P_Controller.py) | `122.41 s` (`125.78 s` pre-opt) | Baseline line tracking up to `5.7 m/s`; fails at `6.0 m/s` due to zig-zag and corner overshoot. |
| **PD (CPU)** | [`code_PD_Controller.py`](./code_Controllers/code_PD_Controller/code_PD_Controller.py) | `86.10 s` (`92 s` pre-opt) | Added derivative damping, dynamic speed (`5.5–11.0 m/s`), `speed_factor` steering scaling, and line-loss fallback. |
| **PID (CPU)** | [`code_PID__Controller.py`](./code_Controllers/code_PID__Controller/code_PID__Controller.py) | `76.38 s` (`86 s` pre-opt avg) | Added bounded integral term (`Ki = 0.00001`), pushing CPU speed to `5.5–12.0 m/s`, plus loop optimization. |
| **PID (GPU Lab)** | [`code_PID__Controller.py`](./code_Controllers/code_PID__Controller/code_PID__Controller.py) | **`48.58 s`** | Higher RTF and frame rate enabled `8.0–17.0 m/s` dynamic speed (94% reduction from the initial `816 s` run). |

---

## Prerequisites and Setup

1. **Unibotics Account:** Created an account on [Unibotics](https://unibotics.org) to run the JdeRobot Robotics Academy simulation environment.
2. **Browser Permissions:** Configured Google Chrome to **allow insecure content** for `unibotics.org` so the web interface could display the Docker container console and simulation viewer.

### Running the Docker Backend

Development and initial benchmarking were carried out on a personal computer using the CPU-only Docker container. Later, the final controller was also tested on laboratory computers with GPU acceleration to measure performance at higher frame rates and Real-Time Factors (RTF).

```bash
docker pull jderobot/robotics-backend:latest
```

CPU-only backend:
```bash
docker run --rm -it -p 6080-6090:6080-6090 -p 7163:7163 jderobot/robotics-backend:latest
```

With hardware graphics acceleration:
```bash
docker run --rm -it --device /dev/dri \
  -p 6080-6090:6080-6090 -p 7163:7163 jderobot/robotics-backend:latest
```

---

## Development Process & Vision Pipeline

The solution was built incrementally—starting from a basic line-tracking script and iterating on real simulation failures (oscillations, sharp-turn derailments, and CPU frame-rate latency) across **P**, **PD**, and **PID** controllers.

### Shared Vision Pipeline

All three controllers share the same OpenCV perception pipeline inside the main `while True` loop:

1. **Frame Capture:** Reads the camera image with `HAL.getImage()`.
2. **Red-Line Segmentation (HSV):** Converts the frame from BGR to HSV and filters the red track line via `cv2.inRange(hsv, (0, 125, 125), (30, 255, 255))`. During tuning, `WebGUI.showImage(red_mask)` was toggled on to visually verify the binary mask before switching back to the RGB stream.
3. **Centroid Calculation:** Computes geometric moments directly over the full binary mask (`cv2.moments(red_mask)`) to obtain the horizontal center of mass `cX` (and `cY`), printing both coordinates each iteration for debugging. If the line leaves the frame (`M["m00"] == 0`), `cX` and `cY` fall back to `0`.
   - *CPU Loop Optimization:* Early runs kept an unused `cv2.findContours(red_mask, ...)` call from the starter template inside the tight `while True` loop. Removing it freed CPU cycles for both the Python control loop (raising loop frequency by ~13–21%) and Gazebo, consistently improving all three CPU lap times (`P`: `125.78 s` → `122.41 s`, `PD`: `92 s` → `86.10 s`, `PID`: `80.91 s` → `76.38 s`).
4. **Error Signal:** Steering error is computed against the horizontal center of the 640 px camera image: `err = 320 - cX`.

> **Note on Simulation Timing & RTF:** All lap times below were measured with the live stopwatch in the simulator. On CPU (~30% RTF on average, with run-to-run RTF fluctuations), wall-clock lap times run roughly 3× slower than simulated time and lower camera frame rates add control latency. Moving to GPU acceleration in the lab increased both RTF and sampling rate, enabling much higher safe speeds.

---

## 1. Proportional (P) Controller

**Code:** [`code_P_Controller.py`](./code_Controllers/code_P_Controller/code_P_Controller.py)

A **Proportional (P) controller** adjusts the vehicle's steering angular velocity directly in proportion to the current horizontal tracking error (`w = Kp * err`). It provides a straightforward baseline to keep the car centered on the red line, reacting solely to the instantaneous offset without anticipating how fast the error is changing.

### Process Followed

1. **Baseline Validation (`1.0 m/s`):** Starting from the virtual classroom reference code, I first validated the HSV red mask and centroid calculation at a constant `setV = 1.0 m/s` with `setW = 0.010 * err`. The car completed the circuit reliably in `816 s`, confirming that line detection worked end to end.
2. **Increasing Speed and Tuning `Kp` (`2.0–4.0 m/s`):** I progressively raised linear speed to `2.0 m/s` (cutting time to `329 s`, then `321 s` after raising `Kp` to `0.015`) and then `4.0 m/s` (`172 s`). However, pushing `Kp` further to `0.020` at `4.0 m/s` actually slowed the lap down to `175 s` because aggressive corrections caused noticeable side-to-side zig-zagging on straight sections.
3. **Finding the P-Controller Ceiling (`5.7 m/s` vs `6.0 m/s`):** Keeping `Kp = 0.015`, I pushed constant speed up to `5.7 m/s`, reaching the best P lap time of **`125.78 s`** (reproduced on both personal and lab computers). Trying `6.0 m/s` (`Kp = 0.020`) failed: without derivative damping and with CPU camera delay, the car overshot sharp turns and lost sight of the red line.

![P Controller Baseline Simulation](assets/p_controller_simulation.png)
*Figure 1: Initial Proportional controller validation showing the RGB camera view, Gazebo simulation, and live `(cX, cY)` console telemetry.*

![P Controller Binary Mask and Oscillations](assets/p_controller_simulation_zigZag.png)
*Figure 2: Mid-development run (`setV = 2.0 m/s`, `Kp = 0.015`) displaying the binary HSV `red_mask` in WebGUI to verify segmentation while tuning steering gain.*

![P Controller Best Configuration Result](assets/p_controller_best_result.jpg)
*Figure 3: Final Proportional configuration (`setV = 5.7 m/s`, `Kp = 0.015`) completing the circuit in `122.41 s` after removing the unused `cv2.findContours` call (`125.78 s` prior to loop optimization).*

### Experimental Results: P Controller (CPU, ~30% RTF)

| `setV` (m/s) | `setW` (rad/s) | Lap Time | Observed Behavior |
| :---: | :---: | :---: | :--- |
| 1.0 | `0.010 * err` | 816 s | Completed lap. Very stable, but slow. |
| 2.0 | `0.010 * err` | 329 s | Faster lap without changing steering gain. |
| 2.0 | `0.015 * err` | 321 s | Improved cornering response at `2.0 m/s`. |
| 4.0 | `0.015 * err` | 172 s | Good speed, but visible oscillation on straightaways. |
| 4.0 | `0.020 * err` | 175 s | Faster turn-in, but stronger zig-zagging wasted distance and slowed the lap. |
| 5.7 | `0.015 * err` | **125.78 s** | Best P lap time before loop optimization (consistent on personal and lab machines). |
| 5.7 *(no `findContours`)* | `0.015 * err` | **122.41 s** | **Best P lap time** after removing unused `cv2.findContours` from the loop (see Figure 3). |
| 6.0 | `0.020 * err` | Failed | Overshot sharp curves and lost the red line. |

**Takeaway & Next Step:** Pure proportional control hit a hard limit below `6.0 m/s` because any gain high enough for tight corners caused zig-zagging on straights. To go faster without losing the line, I needed derivative damping and speed adaptation in corners.

---

## 2. Proportional-Derivative (PD) Controller

**Code:** [`code_PD_Controller.py`](./code_Controllers/code_PD_Controller/code_PD_Controller.py)

A **Proportional-Derivative (PD) controller** extends the P controller with a derivative term (`Kd * d_err`) that measures how quickly the tracking error changes between consecutive frames. This acts as damping against abrupt steering movements, smoothing out oscillations and allowing higher speeds into turns.

### Process Followed

1. **Adding Derivative Damping (`4.0–5.0 m/s` Constant Speed):** I introduced `d_err = err - prev_err` into the steering command (`setW = kp * err + kd * d_err`) and tested at `4.0 m/s`. Lowering `Kp` from `0.015` to `0.012` while raising `Kd` from `0.008` to `0.020` eliminated straight-line zig-zagging and improved the lap from `178 s` down to `166 s`. Raising constant speed to `5.0 m/s` (`Kp = 0.015`, `Kd = 0.018`) dropped the time further to `139 s`.
2. **Switching to Dynamic Speed & `speed_factor` Scaling:** Because sharp corners capped constant speed, I replaced fixed `setV` with an error-dependent speed law ($`v = \max(V_{\min}, V_{\max} - 0.015 \cdot |e(t)|)`$) so the car accelerates when centered on straights and brakes automatically when entering turns. At higher speeds, sharp steering destabilized the car, so I scaled angular velocity inversely with speed (`speed_factor = 5.0 / setV`) and added a safety fallback (`HAL.setV(3.0)`) whenever `cX == 0` so the car slows down to recover the track if the line briefly disappears.
3. **Iterative Speed Ramp-Up (`6.8` → `11.0 m/s`):** I raised the dynamic speed envelope in four steps: `5.0–6.8 m/s` (`131 s`, very smooth) → `5.5–7.8 m/s` (`126 s`) → `5.5–8.7 m/s` (`120.2 s` with `Kd = 0.035`) → `5.5–11.0 m/s` (`Kp = 0.011`, `Kd = 0.035`), achieving the best PD time of **`92 s`** (`92.14 s` on the recorded finish capture), though oscillations began to reappear at `11.0 m/s`.

![PD Controller Mid-Lap Execution](assets/pd_controller_simulation.jpg)
*Figure 4: PD controller (`kp = 0.011`, `kd = 0.035`, dynamic `5.5–11.0 m/s`) tracking the red line smoothly at `21.94 s` (29% lap progress).*

![PD Controller Final Lap Result](assets/pd_controller_result.jpg)
*Figure 5: PD controller completing the circuit in `86.10 s` with the final tuned CPU configuration (`kp = 0.011`, `kd = 0.035`, dynamic `5.5–11.0 m/s`) after removing unused `cv2.findContours` (`92 s` prior to optimization).*

### Experimental Results: PD Controller (CPU, ~30% RTF)

| `setV` (m/s) | `Kp` | `Kd` | Lap Time | Observed Behavior |
| :--- | :---: | :---: | :---: | :--- |
| 4.0 (Constant) | 0.015 | 0.008 | 178 s | Initial PD test; mild zig-zag still present. |
| 4.0 (Constant) | 0.012 | 0.015 | 168 s | Lower `Kp` and higher `Kd` removed straight-line zig-zag. |
| 4.0 (Constant) | 0.012 | 0.020 | 166 s | Smoother cornering trajectory; 2 s faster from lower lateral deviation. |
| 5.0 (Constant) | 0.015 | 0.018 | 139 s | Significant speedup; derivative damping held sharp turns with mild oscillation. |
| Dynamic (5.0 to 6.8) | 0.010 | 0.016 | 131 s | Very stable; slowed in curves and accelerated on straights. |
| Dynamic (5.5 to 7.8) | 0.012 | 0.018 | 126 s | Higher corner floor and straightaway peak saved 5 s with stable damping. |
| Dynamic (5.5 to 8.7) | 0.012 | 0.035 | 120.2 s | Raising `V_max` and `Kd` cut 5.8 s; mild oscillations returned at peak speed. |
| Dynamic (5.5 to 11.0) | 0.011 | 0.035 | **92 s** | Best PD lap time before loop optimization (verified on personal and lab CPUs). |
| Dynamic (5.5 to 11.0) *(no `findContours`)* | 0.011 | 0.035 | **86.10 s** | **Best PD lap time** after removing unused `cv2.findContours` (~21% higher loop rate; see Figure 5). |

**Takeaway & Next Step:** Dynamic speed, `speed_factor`, and derivative damping cut the lap time from `125.78 s` down to `92 s`. However, at `11.0 m/s` on CPU (~30% RTF), slight steady-state drift in long curves and residual oscillations limited further speed increases.

---

## 3. Proportional-Integral-Derivative (PID) Controller

**Code:** [`code_PID__Controller.py`](./code_Controllers/code_PID__Controller/code_PID__Controller.py)

A **Proportional-Integral-Derivative (PID) controller** adds an integral term (`Ki * integral`) that accumulates past tracking errors over time to correct persistent deviations, particularly during long curves. To avoid *integral windup* (oversteering when exiting prolonged turns), the accumulated error is clamped within `[-1000, 1000]`.

### Process Followed

1. **Adding a Bounded Integral Term (`Ki` Sweep):** Starting directly from the best PD configuration (`5.5–11.0 m/s`, `Kp = 0.011`, `Kd = 0.035`), I added an accumulated error term `integral += err` clamped to `[-1000, 1000]` to prevent integral windup and oversteer when exiting long curves, and raised the line-loss fallback speed to `4.0 m/s`. I then swept `Ki` across four values:
   - `Ki = 0.00001`: slightly steadier through long curves, improving the lap from `92 s` to `91 s`.
   - `Ki = 0.00002`, `0.00005`, `0.00010`: introduced slow side-to-side swaying and worsened times (`92–93 s`), confirming high sensitivity to `Ki`.
2. **Pushing CPU Top Speed (`5.5–12.0 m/s`):** With the improved cornering stability from `Ki = 0.00001`, I raised `V_max` to `12.0 m/s` on CPU. Initial validation runs clocked `85 s` and `87 s` (average **`86 s`**), a higher-RTF CPU run reached `80.91 s`, and removing the unused `cv2.findContours` call brought the best CPU lap down to **`76.38 s`**.
3. **Lab Benchmarking (CPU vs GPU Acceleration):** Running the same CPU controller (`5.5–11.0 m/s`) on a lab computer with software rendering dropped RTF and produced a `112 s` lap. Enabling **GPU acceleration** in the lab dramatically raised both RTF and camera refresh rate, removing the latency bottleneck and allowing a much more aggressive dynamic speed range ($v = \max(8.0, 17.0 - 0.025 \cdot |e(t)|)$, with `Kp = 0.015`, `Ki = 0.00001`, `Kd = 0.030`). This configuration set the overall record lap of **`48.58 s`**—a **94% reduction** compared to the initial `816 s` baseline.

![PID Controller CPU Execution](assets/pid_controller_cpu_result.jpg)
*Figure 6: PID controller running on CPU (`kp = 0.011`, `ki = 0.00001`, `kd = 0.035`, dynamic `5.5–12.0 m/s`) finishing in `76.38 s` after removing unused `cv2.findContours`.*

![PID Controller GPU Record](assets/PID_Controller_GPU_Result.png)
*Figure 7: GPU-accelerated PID execution in the lab (`kp = 0.015`, `ki = 0.00001`, `kd = 0.030`, dynamic `8.0–17.0 m/s`) achieving the `48.58 s` record lap.*

### Experimental Results: PID Controller (CPU @ ~30% RTF, unless indicated)

| Experiment | `setV` (m/s) | `Kp` | `Ki` | `Kd` | Lap Time | Observed Behavior |
| :--- | :--- | :---: | :---: | :---: | :---: | :--- |
| PD Baseline | Dynamic (5.5 to 11.0) | 0.011 | 0 | 0.035 | 92 s | Reference lap from the best PD configuration. |
| PID Test 1 | Dynamic (5.5 to 11.0) | 0.011 | 0.00001 | 0.035 | 91 s | Small integral action reduced curve drift and saved 1 s. |
| PID Test 2 | Dynamic (5.5 to 11.0) | 0.011 | 0.00002 | 0.035 | 92 s | Higher `Ki` gave no improvement over Test 1. |
| PID Test 3 | Dynamic (5.5 to 11.0) | 0.011 | 0.00005 | 0.035 | 93 s | Excessive integral action introduced swaying and slowed the lap. |
| PID Test 4 | Dynamic (5.5 to 11.0) | 0.011 | 0.00010 | 0.035 | 93 s | Confirmed degradation with larger `Ki`. |
| PID Test 5 (Run 1) | Dynamic (5.5 to 12.0) | 0.011 | 0.00001 | 0.035 | 85 s | Increased `V_max` to `12.0 m/s` using `Ki = 0.00001`. |
| PID Test 5 (Run 2) | Dynamic (5.5 to 12.0) | 0.011 | 0.00001 | 0.035 | 87 s | Second validation run confirming consistent improvement. |
| PID Test 5 (Avg) | Dynamic (5.5 to 12.0) | 0.011 | 0.00001 | 0.035 | **86 s** | Benchmark average on local CPU (`V_max = 12.0 m/s`). |
| PID Test 5 (Additional CPU Run) | Dynamic (5.5 to 12.0) | 0.011 | 0.00001 | 0.035 | 80.91 s | Higher-RTF CPU run before loop optimization. |
| PID Test 5 (No `findContours`) | Dynamic (5.5 to 12.0) | 0.011 | 0.00001 | 0.035 | **76.38 s** | **Best local CPU capture** after removing unused `cv2.findContours` (~17% higher loop rate; see Figure 6). |
| PID Lab Test (CPU) | Dynamic (5.5 to 11.0) | 0.011 | 0.00001 | 0.035 | 112 s | Lab PC with software CPU rendering (lower RTF slowed execution). |
| PID Lab Test (GPU) | Dynamic (8.0 to 17.0) | 0.015 | 0.00001 | 0.030 | **48.58 s** | **Best overall record.** Lab GPU acceleration raised RTF and camera sampling rate, supporting `17.0 m/s` straights and crisp cornering. |

---

## 4. Video Demonstrations

Recorded demonstrations of the best CPU configuration for each controller architecture on my personal laptop (~30% RTF):

- **Proportional (P) Controller (Best Lap CPU configuration):** [Watch Video Here]([https://drive.google.com/file/d/1gb6rf0lg5fscB20teDClB2RMUlYdOXaF/view?usp=sharing](https://drive.google.com/file/d/1AlUUDvM080v4gi-U0SVsVLhqMkj6jABR/view?usp=sharing))
- **Proportional-Derivative (PD) Controller (Best Lap CPU configuration):** [Watch Video Here]([https://drive.google.com/file/d/1qXxmF-Fxeka_33j-yTF0rdP9CEX1lF0W/view?usp=sharing](https://drive.google.com/file/d/1npCaqJqPar53ViuK1CNYDrIjiDN_NawP/view?usp=sharing))
- **Proportional-Integral-Derivative (PID) Controller (Best Lap CPU configuration):** [Watch Video Here]([https://drive.google.com/file/d/14sYH46qhBCYl0epYZtoR4DE6WoFyrpqF/view?usp=sharing](https://drive.google.com/file/d/1FkxirTCWsVGe75fIKPMzkMek2ua3UQAS/view?usp=sharing))

> **Note:** Because CPU execution runs around ~30% RTF, wall-clock lap durations are roughly 3× longer than simulated time, and runs captured on video can be slightly slower than benchmark runs due to the additional CPU overhead of screen recording.
