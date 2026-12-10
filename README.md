# Industry Guard AI
**Developer:Meghana Deshagoni** 
**Autonomous Industrial Inspection and Predictive Maintenance Robot**
Webots R2025a · e-puck · Python

An e-puck inspects six machines in a simulated factory, following the design in the project proposal:

* **A\* search** plans routes between the stations.
* **Proximity sensors** detect obstacles that are not on the map, and the robot then replans its route.
* **OpenCV** analyses a camera image of each machine.
* **Isolation Forest** looks for unusual temperature and vibration readings.
* Each machine gets one of three statuses (**Normal**, **Check Required** or **High Priority**), saved to a CSV file.

---

## 1. Project structure

```
Industry_Guard_AI/
├── worlds/industry_guard_factory.wbt       factory world: 6 machines, robot, obstacles, warning panels
├── controllers/industry_guard/
│   ├── industry_guard.py   robot controller: sense -> decide -> act, operating modes
│   ├── config.py           all settings and thresholds in one place
│   ├── navigation.py       occupancy grid, A*, path smoothing, reachability
│   ├── vision.py           OpenCV pipeline
│   ├── anomaly.py          per-machine Isolation Forest + healthy-range check
│   ├── decision.py         status rules
│   ├── factory.py          factory simulation (machine faults, obstacles, animation)
│   ├── display.py          live HUD and mission map
│   ├── reporting.py        CSV logs, summaries, test scoring
│   └── data/healthy_baseline.csv   healthy history used to train the Isolation Forests
├── tools/
│   ├── evaluate_offline.py         checks that run without Webots (anomaly detector, rules, A*, vision)
│   └── offline_evaluation.txt      its latest output
├── evidence/
│   ├── test_mode/          12 scored test runs: results, per-station results, maps, images, log
│   ├── patrol_mode/        5 patrol rounds with machine conditions changing between rounds
│   └── stop_start_check/   check of the S / G / R / E keys
├── README.md
```
No custom PROTO files are used. The standard R2025a PROTOs load through `EXTERNPROTO` links, so **the first time you open the world you need an internet connection**.

## 2. Requirements

* Webots **R2025a**
* Python 3.9 or newer

```
pip install numpy==2.0.2 opencv-python==5.1.0.95 scikit-learn==1.6.1
```

Tested with Python 3.9.14, numpy 2.0.2, opencv-python 5.1.0.95 and scikit-learn 1.6.1. If Webots cannot find Python, set it under **Tools → Preferences → Python command**.

The controller looks for Webots in the default Windows folders. On macOS or Linux, set the `WEBOTS_HOME` environment variable to your Webots folder before starting Webots.

## 3. How to run

1. Open Webots and choose **File → Open World…** → `worlds/industry_guard_factory.wbt`.
2. Press **Play ▶**. The console explains every step, and the HUD shows the map, the planned route and each station's status.
3. Results are saved in `controllers/industry_guard/output/`. This folder starts empty and is created on the first run. Saved example results are in `evidence/`.

### Modes

Select the robot **IndustryGuard** in the scene tree and edit its **customData** field:

```
mode=patrol; interval=60; rounds=0; runs=12
```

| Setting | Meaning | Default |
|---|---|---|
| `mode=single` | one inspection round, then stay docked | |
| `mode=patrol` | inspect all stations, dock, wait `interval` s, then inspect again. Machine conditions and obstacle positions change between rounds. | ✔ |
| `mode=test` | the scored test scenarios in section 6 | |
| `interval` | seconds between patrol rounds (minimum 5) | 60 |
| `rounds` | patrol rounds, `0` = until **E** is pressed | 0 |
| `runs` | test runs in test mode | 12 |
| `autostart=no` | wait for **G** before moving | yes |

Save the world (Ctrl+S) and press **Reset ⏮** after changing the settings.

### Keyboard (click inside the 3D view first)

| Key | Action |
|---|---|
| **S** | stop: the wheels stop at once and the mission freezes where it is |
| **G** | start again from exactly where it stopped |
| **SPACE** | toggle stop / start |
| **R** | re-check now: skip the waiting time before the next patrol round |
| **E** | end the patrol after the current round |

Time spent stopped is not counted in the mission time, and it also pauses the countdown to the next round.

### Offline checks (no Webots needed)

```
python tools/evaluate_offline.py --images evidence/test_mode
```

## 4. How it works

```
 proximity sensors   camera            temperature + vibration      GPS + IMU
       │               │                        │                       │
       ▼               ▼                        ▼                       ▼
 map update ──► A* replanning     OpenCV pipeline        5 readings → median     pose
       │                                │                        │
       │                     fault / ok / uncertain /   Isolation Forest (per machine)
       │                     unusable                   + healthy-range check
       │                          │      │                       │
       │      uncertain/unusable ─┘      └──────► decision rules ◄┘
       │      → robot re-aligns and looks again        │
       ▼                                                ▼
 wheel commands                     Normal / Check Required / High Priority
                                    + reason → CSV, images, beacon colour, HUD
```

### 4.1 Navigation: A* search and proximity sensors (`navigation.py`)

* **Map:** the 4 m × 4 m factory is a grid of 5 cm cells. Walls, machines and fixtures are widened by a 12 cm safety margin, so the robot can be treated as a point.
* **A\*:** searches in 8 directions using straight-line distance as its estimate. That estimate never overestimates the true distance, so the route found is the shortest on the grid. It never cuts diagonally past a corner, and a smoothing step then replaces the grid zig-zag with straight lines wherever they are clear.
* **Driving:** proportional steering with an acceleration limit. The robot slows down as it nears an inspection point and stops within 3 cm.
* **Unmapped obstacles:** the four front IR sensors stop the robot at about 6 cm. The obstacle is marked as a 20 cm circle in the direction of the sensor that saw it, the robot backs up and A* plans a new route. If an inspection point itself is blocked, that station is logged as *Not Inspected* and the robot moves on.

### 4.2 Computer vision: OpenCV (`vision.py`)

1. **Grayscale quality check:** frames that are too dark, over-exposed or blank (no contrast) are rejected and taken again.
2. **HSV threshold:** red sits at both ends of OpenCV's 0–180 hue range, so two ranges (0–10 and 170–180) are combined. HSV separates colour from brightness, so shading doesn't change the result.
3. **Morphology:** an opening removes specks, and a closing fills small gaps.
4. **Contour analysis:** only panel-shaped areas count. They must cover at least 0.5% of the image, fill at least 70% of their bounding box, and be wider than they are tall. This rejects scattered red pixels and odd shapes.
5. **Result and action:**
   * *fault*: a panel was found.
   * *ok*: no panel was found.
   * *uncertain*: red was seen but not in a panel shape.
   * *unusable*: the frame is bad.

   For *uncertain* or *unusable*, the robot backs up, drives back to the inspection point, faces the machine and looks again. If the view is still unclear, the station can't be declared Normal.

Every step is saved as an image (raw, grey, red mask, annotated) in `inspection_images/`, so every decision can be checked.

### 4.3 Anomaly detection: Isolation Forest (`anomaly.py`)

* **Readings:** at each station the robot takes 5 readings and uses the median, so one noisy sample can't trigger an alarm. Impossible values (NaN, out of physical range) are discarded. With fewer than 3 valid readings, the sensor counts as failed.
* **One model per machine:** "normal" depends on the machine. 45 °C is normal for the control panel, but the transformer normally runs at 60 °C. Each forest has 200 trees and is trained on that machine's 150 healthy readings in `data/healthy_baseline.csv`.
* **Why it works:** Isolation Forest isolates points with random splits. Unusual readings are separated after only a few splits, which gives them a negative score.
* **A weakness found in validation:** every split value lies inside the training range. So a reading far outside it lands in the same leaf as the most extreme healthy reading and gets the same score, however far away it is (*score saturation*). On new validation data, the forest alone detected only **31–41%** of the faults (table below).
* **The fix:** a second check flags readings outside each machine's healthy range, meaning its history min/max widened by 1 standard deviation. The forest still judges unusual *combinations* inside the range, and each alarm records which check fired.
* **Explaining alarms:** the robot says which reading is abnormal and by how much, for example *"temperature 81.8 C is +17.0 sd from normal 52.1 C"*.

**Validation on new data** (`tools/offline_evaluation.txt`: 200 visits × 6 machines per case, random seed separate from the training data):

| Case | Isolation Forest only | Forest + range check |
|---|---|---|
| Healthy (false alarms) | 0.2 % | 0.2 % |
| Overheating (+14 to +32 °C) | 32.7 % | 100.0 % |
| Vibration (×2 to ×4) | 40.3 % | 99.9 % |
| Mild overheating (+14 to +18 °C) | 31.5 % | 100.0 % |
| Mild vibration (×2.0 to ×2.4) | 41.4 % | 99.7 % |

### 4.4 Decision (`decision.py`)

| Vision | Sensors | Status |
|---|---|---|
| panel found | anomaly | **High Priority**: two independent signs agree |
| panel found | normal | **Check Required** |
| no panel | anomaly | **Check Required** |
| no panel | normal | **Normal** |
| unclear / failed | any | at least **Check Required**: a machine is never declared healthy without data |

Every status is saved with its reason, for example *"High Priority - vision: red warning panel detected (43.3% of view) | sensors: temperature 81.8 C is +17.0 sd from normal …"*.

### 4.5 Factory simulation (`factory.py`)

This module plays the role of the real factory, not the robot. Each machine has a hidden condition: warning panel, overheating and/or vibration. The Supervisor shows or hides the red panels in the 3D world, and the temperature/vibration readings come from that condition plus noise.

* **Patrol mode:** between rounds, machines can develop a fault or be repaired, and the three unmapped obstacles move to new positions. An obstacle is only placed where A* confirms every station and the dock can still be reached.
* **What the robot sees:** only camera frames, proximity values and sensor readings. The hidden condition is used only to score the robot in test mode.

## 5. Outputs

| File | Contents |
|---|---|
| `inspection_log.csv` | one row per station per round: vision result, red area, panels, brightness/contrast, valid samples, median temperature & vibration, change since last round, anomaly score, z-scores, which check fired, status, reason |
| `inspection_images/<round>/` | raw, grayscale, red mask and annotated frame for each station |
| `maps/<round>.png` | robot trail, discovered obstacles, station statuses |
| `mission_summary.txt` | time, distance, obstacles, replans, re-alignments and reasons per round |
| `test_results.csv`, `test_station_results.csv`, `test_summary.txt` | test mode scoring |

## 6. Test results (`evidence/test_mode`)

Twelve scored runs. **baseline** uses the original world. **random** runs use a random start, random obstacle positions and random machine faults. The last three runs inject a failure. The expected status is worked out from the hidden machine condition using the rules in 4.4.

| Run | Scenario | Start (x, y) | Hidden machine condition | Inspected | Correct | Docked | Time (s) | Obstacles | Replans | Result |
|---|---|---|---|---|---|---|---|---|---|---|
| 1 | baseline | (-1.5, -1.5) | S2 panel+hot+32C, S3 panel, S4 vib ×4.0 | 6/6 | 6/6 | yes | 168.2 | 3 | 4 | PASS |
| 2 | random | (0.0, -0.95) | S1 panel+vib ×3.4, S3 hot+24C, S5 hot+16C | 6/6 | 6/6 | yes | 158.5 | 2 | 2 | PASS |
| 3 | random | (0.97, 0.25) | S2 hot+15C, S3 panel, S4 hot+15C, S5 hot+18C+vib ×2.3, S6 hot+21C | 6/6 | 6/6 | yes | 157.0 | 2 | 2 | PASS |
| 4 | random | (-0.11, 0.12) | S2 panel, S3 hot+17C, S4 panel | 6/6 | 6/6 | yes | 146.6 | 1 | 1 | PASS |
| 5 | random | (0.38, 1.56) | S3 hot+20C, S4 panel, S5 panel | 6/6 | 6/6 | yes | 154.1 | 2 | 3 | PASS |
| 6 | random | (-1.45, -0.51) | S1 vib ×3.9, S2 hot+29C, S3 panel, S6 panel | 6/6 | 6/6 | yes | 150.6 | 2 | 2 | PASS |
| 7 | random | (0.8, -1.23) | S1, S3, S4, S6 panel | 6/6 | 6/6 | yes | 172.4 | 2 | 3 | PASS |
| 8 | random | (1.07, -0.18) | S1 panel, S2 vib ×2.2, S3 panel+hot+29C+vib ×2.4, S4 vib ×2.6, S6 vib ×3.4 | 6/6 | 6/6 | yes | 160.5 | 1 | 1 | PASS |
| 9 | random | (0.93, 0.78) | S1, S2, S5 panel, S6 vib ×2.3 | 6/6 | 6/6 | yes | 149.1 | 1 | 1 | PASS |
| 10 | blocked_station (S5) | (-0.76, -0.47) | S2 panel, S3 hot+22C, S4 panel, S5 panel | 5/6 | 6/6 | yes | 149.2 | 3 | 3 | PASS |
| 11 | camera_fault (S1) | (-0.89, 0.23) | S1 hot+31C, S2 vib ×2.4, S3 hot+26C | 6/6 | 6/6 | yes | 147.7 | 2 | 2 | PASS |
| 12 | sensor_fault (S6) | (1.4, 1.03) | S3 panel+hot+22C, S5 hot+25C, S6 panel | 6/6 | 6/6 | yes | 165.3 | 2 | 3 | PASS |

**Summary**

* 12/12 runs passed and 72/72 station statuses were correct. The robot returned to the dock 12/12 times.
* Mission time was 156.6 ± 8.2 s (range 146.6–172.4 s), and the mean distance was 10.51 m.
* The robot found 23 unmapped obstacles and made 27 replans and 1 camera re-alignment.
* **Vision (warning panel):** precision 1.00, recall 1.00 (TP 23, FP 0, FN 0, TN 47). Offline, all 71 saved frames were scored correctly (TP 23, TN 48). The offline check scores every saved frame, which is one more frame than the live test counted, so its TN is one higher.
* **Sensor anomaly:** precision 1.00, recall 1.00 (TP 24, FP 0, FN 0, TN 46). 16 alarms came from the range check only and 8 from both checks, which confirms the saturation problem seen in validation.
* **Status confusion matrix:** Normal 28/28, Check Required 39/39, High Priority 4/4, Not Inspected 1/1.

**Failure handling**

* **blocked_station:** an obstacle sits on S5's inspection point. The robot detects it, logs S5 as *Not Inspected*, finishes the other stations and docks.
* **camera_fault:** S1's frames are black. They are rejected, retried, the robot re-aligns and tries again, and S1 is then given *Check Required* with the note "visual check incomplete". S1 was also overheating, which the sensors still caught.
* **sensor_fault:** S6's sensor returns NaN. All 5 readings are rejected, read again, and S6 is given *Check Required* with the note "sensor reading failed". It is never declared Normal.

**Repeatability:** every run uses a fixed seed (101–112), so the same settings give the same results.

**Patrol** (`evidence/patrol_mode`, 5 rounds):

* Round 2: S4 was repaired, and the robot changed it from Check Required to Normal.
* Round 3: S2 and S3 were repaired, and all six machines were Normal.
* Round 4: S3 developed a warning panel, and the robot changed it to Check Required.

The obstacles moved every round, and the robot docked every time.

**Stop/start** (`evidence/stop_start_check`): this used a test copy of the controller that sends key presses at set times.

* After **S**, the robot stayed at (-1.402, -0.058) for 15 s.
* After **G**, it carried on and finished the round.
* **R** started round 2 straight away instead of waiting 300 s, and **E** ended the patrol after round 2.

The evidence was produced with Webots R2025a running headless in fast mode. All times are simulated seconds.

## 7. Limitations and possible improvements

* **The scores are perfect partly because the simulation is clean:** a bright red panel on a plain machine, and noise-free lighting. Real images (glare, dirt, different panel colours) would need more robust vision, for example a trained detector. Real sensors would add drift and calibration error.
* **Machine faults and readings are simulated.** The healthy baseline comes from the same model as the test readings, so the anomaly results are an upper bound. With real data, the baseline would be recorded from the machines themselves.
* **The anomaly detection has limits.** The range check needs a healthy history that covers normal variation (for example seasons and load). Gradual drift that stays inside the range would only be caught by watching trends over time. The log already records `temp_change_C` between rounds as a starting point.
* **Obstacles are mapped coarsely.** Their position is estimated from which IR sensor saw them, and the marked circle is deliberately large. This is safe, but it can block a narrow gap.
* **Position comes from ideal sensors.** GPS and IMU give perfect position and heading. A real robot would need localisation (for example odometry plus landmarks).
* **Possible next steps:** visit stations in order of risk (High Priority first), alert an operator straight away, and track trends over many rounds to predict failures before they happen.

## 8. Appendix A: AI Transparency Statement

**AITS Descriptor: Level 1 – No AI Use**

No Generative Artificial Intelligence (AI) tools were used at any stage in the preparation, development, or completion of this project proposal. The project idea, concept, research, technical approach, system architecture, design, descriptions, and workflow were independently developed and prepared by the student without the assistance of any AI tools.

All content presented in this proposal is the student's own original work.