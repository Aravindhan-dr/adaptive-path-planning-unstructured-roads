# Adaptive Path Planning and Collision Avoidance for Autonomous Vehicles on Unstructured Indian Roads

> **Problem Statement ID:** 26037  
> **Category:** Software (100% Simulation-Based)  
> **Theme:** Smart Vehicles / Autonomous Driving  
> **Simulation Stack:** CARLA Simulator (0.9.15) · Python · Multi-Sensor Fusion · Adaptive Local Path Planning

---

## Table of Contents

1. [Problem Statement](#problem-statement)
2. [Why Unstructured Roads Are Challenging](#why-unstructured-roads-are-challenging)
3. [Project Objectives](#project-objectives)
4. [System Architecture](#system-architecture)
5. [Core Methodology & Technical Approach](#core-methodology--technical-approach)
6. [Validation Scenarios](#validation-scenarios)
7. [Software Stack & Prerequisites](#software-stack--prerequisites)
8. [Datasets](#datasets)
9. [Repository Structure (Planned)](#repository-structure-planned)
10. [Installation & Setup](#installation--setup)
11. [Evaluation Metrics & Results Framework](#evaluation-metrics--results-framework)
12. [Implementation Roadmap](#implementation-roadmap)
13. [Final Deliverables](#final-deliverables)
14. [Future Enhancements](#future-enhancements)

---

## Problem Statement

Most autonomous driving systems are designed for structured road environments with clear lane markings, standardized signage, predictable traffic flow, and signal-controlled intersections. Unstructured Indian road conditions present fundamentally different challenges:

- Diverse road users sharing the same space: cars, buses, trucks, auto-rickshaws, two-wheelers, bicycles, pedestrians, pushcarts, and stray animals (cattle).
- Irregular and unpredictable behavior: unindicated direction changes, informal merging, wrong-side driving, and crossing at unmarked locations.
- Degraded infrastructure: missing or faded lane markings, unclear road edges, potholes, and limited lane discipline.

This project designs, implements, and validates a **real-time closed-loop adaptive path planning and collision avoidance pipeline** capable of perceiving heterogeneous road users, predicting non-lane-based motion, making safe tactical decisions, and generating smooth, collision-free trajectories in unstructured traffic scenarios.

---

## Why Unstructured Roads Are Challenging

| Structured Roads | Unstructured Indian Roads |
| :--- | :--- |
| Clear HD lane markings & road boundaries | Missing/faded lanes, unpaved shoulders, unclear edges |
| Homogeneous traffic following lane rules | Mixed traffic (two-wheelers, autos, pushcarts, cattle, pedestrians) |
| Predictable constant-velocity / lane-guided motion | Weaving, sudden cut-ins, hesitation, wrong-side movement |
| Smooth, defect-free road surfaces | Potholes, unmarked speed breakers, roadside encroachments |
| Signalized intersections | Uncontrolled intersections with implicit negotiation |

---

## Project Objectives

1. **Multi-Sensor Perception:** Simulate and fuse **Camera, LiDAR, and Radar** data to detect and localize diverse road users and static obstacles (including potholes and roadside obstructions).
2. **Non-Lane-Based Motion Prediction:** Forecast short-term (2–3 s) agent trajectories with **class-specific uncertainty cones** rather than rigid lane-following assumptions.
3. **Adaptive Decision Logic & Real-Time Replanning:** Implement a finite state machine (FSM) for tactical behavior (`Cruise`, `Yield/Slow`, `Overtake/Swerve`, `Emergency Brake`) paired with a real-time local path planner (< 100 ms replanning latency).
4. **Closed-Loop Vehicle Control:** Track the planned trajectory smoothly using a longitudinal and lateral controller feeding control commands directly back into the simulated ego-vehicle.
5. **Comprehensive Validation:** Test and benchmark the complete pipeline across **five realistic unstructured Indian road scenarios** with quantitative safety, latency, and smoothness metrics.

---

## System Architecture

```mermaid
flowchart LR
    A["CARLA 3D Environment\n(5 Indian Road Scenarios)"] --> B["Multi-Sensor Suite\n(RGB Camera, LiDAR, Radar)"]
    B --> C["Perception & Sensor Fusion\n(Object Detection + MOT)"]
    C --> D["Motion Prediction\n(Kalman Filter + Class Uncertainty)"]
    D --> E["Behavioral Decision Logic\n(FSM: Cruise / Yield / Overtake / E-Brake)"]
    E --> F["Adaptive Local Path Planner\n(Dynamic Occupancy Grid + Frenet / MPC)"]
    F --> G["Vehicle Controller\n(Pure Pursuit + PID)"]
    G -->|"Throttle / Brake / Steer"| A
```

---

## Core Methodology & Technical Approach

### 1. Free-Space & Drivable-Area Navigation
Instead of locking onto lane centerlines (which frequently do not exist), the planner builds a **2D Dynamic Occupancy Grid** around the ego-vehicle using fused LiDAR point clouds and camera drivable-area segmentation.

### 2. Heterogeneous Agent Risk Scoring
Different road users exhibit different uncertainty and agility profiles. The prediction layer applies **class-aware safety buffers**:
- **Cattle / Pedestrians:** Large dynamic uncertainty radius to handle sudden stops or crossings.
- **Two-Wheelers / Auto-Rickshaws:** Elevated lateral uncertainty to anticipate sudden weaving and cut-ins.
- **Pushcarts / Static Obstacles / Potholes:** Compact lateral clearance buffers triggering smooth local offsets.

### 3. Hybrid Path Planning & Control
- **Tactical Layer (FSM):** Selects the driving mode based on time-to-collision (TTC), obstacle clearance, and road width.
- **Local Planner:** Generates candidate collision-free trajectories (e.g., Frenet Optimal Trajectory / RRT* / Dynamic Window Approach) and selects the minimum-cost path balancing **safety, smoothness (jerk), and goal progress**.
- **Tracking Controller:** **Pure Pursuit / Stanley** lateral controller combined with a **PID** longitudinal controller for smooth steering, throttle, and braking.

---

## Validation Scenarios

All scenarios are scripted in Python and validated in closed-loop simulation using **CARLA**:

| # | Scenario | Key Challenges Tested |
| :---: | :--- | :--- |
| 1 | **Unmarked Village Road** | Narrow road width, unclear edges, potholes, roadside pedestrians |
| 2 | **Busy Unsignalized Urban Intersection** | Disabled traffic signals, cross-traffic conflict resolution, yielding |
| 3 | **Highway Merge with Slow Vehicles** | Informal merging of slow trucks/vehicles without signaling |
| 4 | **Dense Market Area** | High-density mixed traffic, parked obstacles, weaving pedestrians/cyclists |
| 5 | **Sudden Cattle-Crossing Event** | Unexpected dynamic obstacle entering the path, emergency replanning & braking |

---

## Software Stack & Prerequisites

### 100% Software — No Physical Hardware Required

| Component | Tool / Library | Purpose |
| :--- | :--- | :--- |
| **3D Simulator** | CARLA Simulator `0.9.15` | 3D scenes, traffic actors, Camera/LiDAR/Radar physics |
| **Language** | Python `3.8` / `3.10` | End-to-end closed-loop pipeline |
| **Perception** | PyTorch, OpenCV, YOLOv8 | Object detection & image processing |
| **Fusion & Tracking** | NumPy, SciPy, FilterPy | Multi-object tracking (Kalman Filter / SORT) |
| **Planning & Control** | Custom Python / NumPy / SciPy | Dynamic occupancy grid, Frenet/RRT* planner, Pure Pursuit & PID |
| **Metrics & Plots** | Matplotlib, Pandas | Latency, smoothness, and scenario benchmarking |
| **Version Control** | Git & GitHub | Source code management |

### Recommended System Requirements
- **OS:** Windows 10/11 (64-bit) or Ubuntu 20.04/22.04
- **GPU:** Dedicated NVIDIA GPU (6 GB+ VRAM recommended)
- **RAM:** 16 GB minimum (32 GB recommended)
- **Disk Space:** ~35–60 GB free (CARLA ~20 GB + Python libraries + dataset + logs/videos)

---

## Datasets

Public Indian road datasets are used for perception training, calibration, and validation:

- **Indian Driving Dataset (IDD):** [https://idd.insaan.iiit.ac.in/](https://idd.insaan.iiit.ac.in/)
  - `IDD Lite` (~27 MB) — rapid prototyping and pipeline validation
  - `IDD Detection` (~22.8 GB) — bounding boxes for heterogeneous Indian road classes
  - `IDD Segmentation (20k Part II)` (~5.5 GB) — drivable-area segmentation for unmarked roads

---

## Repository Structure (Planned)

```text
Adaptive-Path-Planning-Unstructured-Roads/
├── README.md
├── requirements.txt
├── configs/
│   ├── sensors.yaml             # Camera, LiDAR, Radar mounting & parameters
│   ├── planner.yaml             # Cost weights, safety buffers, TTC thresholds
│   └── scenarios.yaml           # Parameters for all 5 test scenarios
├── src/
│   ├── simulator/               # CARLA client wrapper, ego spawning, sensor callbacks
│   ├── perception/              # YOLOv8 detection, LiDAR clustering, sensor fusion
│   ├── prediction/              # Kalman tracker & class-aware trajectory prediction
│   ├── decision/                # Finite State Machine (Cruise/Yield/Overtake/E-Brake)
│   ├── planning/                # Dynamic occupancy grid & Frenet/RRT* local planner
│   ├── control/                 # Pure Pursuit / Stanley + PID longitudinal controller
│   └── metrics/                 # Replanning latency, smoothness & collision logging
├── scenarios/
│   ├── village_road.py
│   ├── unsignaled_intersection.py
│   ├── highway_merge.py
│   ├── dense_market.py
│   └── cattle_crossing.py
├── scripts/
│   ├── run_scenario.py          # Single-scenario closed-loop runner
│   └── benchmark_all.py         # Runs all 5 scenarios and exports summary CSV/plots
├── results/
│   ├── plots/                   # Generated trajectory, jerk & latency charts
│   ├── logs/                    # Raw CSV metrics per run
│   └── videos/                  # Recorded scenario demonstrations
└── docs/
    └── technical_report.md      # Architecture, design choices & evaluation report
```

---

## Installation & Setup

### 1. Download CARLA Simulator
1. Download **CARLA 0.9.15** from the official releases page: [https://github.com/carla-simulator/carla/releases](https://github.com/carla-simulator/carla/releases)
2. Extract the archive and launch the simulator:
   ```powershell
   .\CarlaUE4.exe
   ```

### 2. Clone Repository & Set Up Python Environment
```powershell
git clone https://github.com/<your-username>/<your-repo-name>.git
cd <your-repo-name>

python -m venv venv
.\venv\Scripts\activate
pip install --upgrade pip
pip install carla==0.9.15 numpy scipy opencv-python torch ultralytics filterpy matplotlib pandas pyyaml
```

### 3. Run a Scenario (Once Implemented)
```powershell
# Ensure CarlaUE4.exe is running in the background
python scripts/run_scenario.py --scenario cattle_crossing
```

---

## Evaluation Metrics & Results Framework

The pipeline logs and reports the following metrics across every test scenario:

| Metric | Definition | Target |
| :--- | :--- | :--- |
| **Collision-Free Rate (%)** | Percentage of runs completed with zero collisions | `100%` |
| **Scenario Completion Rate (%)** | Percentage of runs reaching the goal waypoint safely | `>= 95%` |
| **Replanning Latency (ms)** | Average & 95th-percentile time to compute an updated safe path | `< 100 ms` |
| **Path Smoothness (Jerk / Curvature)** | Mean squared lateral jerk and curvature continuity along path | Minimized (no oscillation) |
| **Minimum Clearance Distance (m)** | Closest distance maintained to dynamic/static obstacles | `>= Class Safety Buffer` |

### Results Summary *(To Be Updated After Simulation Runs)*

| Scenario | Completed | Collisions | Avg. Replanning Latency (ms) | Mean Lateral Jerk | Min Clearance (m) |
| :--- | :---: | :---: | :---: | :---: | :---: |
| 1. Unmarked Village Road | *TBD* | *TBD* | *TBD* | *TBD* | *TBD* |
| 2. Unsignalized Urban Intersection | *TBD* | *TBD* | *TBD* | *TBD* | *TBD* |
| 3. Highway Merge (Slow Vehicles) | *TBD* | *TBD* | *TBD* | *TBD* | *TBD* |
| 4. Dense Market Area | *TBD* | *TBD* | *TBD* | *TBD* | *TBD* |
| 5. Sudden Cattle Crossing | *TBD* | *TBD* | *TBD* | *TBD* | *TBD* |

---

## Implementation Roadmap

| Phase | Milestone | Estimated Duration |
| :---: | :--- | :---: |
| **Phase 1** | Environment setup (CARLA + Python + `IDD Lite` inspection) | Week 1 |
| **Phase 2** | Script all 5 Indian road scenarios & custom actor behaviors | Week 2 |
| **Phase 3** | Multi-sensor attachment, YOLOv8 perception & Kalman prediction | Week 3 |
| **Phase 4** | FSM decision logic & adaptive local path planner | Week 4 |
| **Phase 5** | Closed-loop control integration, tuning & edge-case testing | Week 5 |
| **Phase 6** | Metric benchmarking, demo videos & final technical report | Week 6 |

---

## Final Deliverables

- [ ] Closed-loop Python + CARLA simulation codebase
- [ ] All 5 scripted unstructured Indian road scenarios
- [ ] Quantitative performance logs & plots (latency, smoothness, completion rate, zero-collision rate)
- [ ] Short technical report explaining architecture, algorithms, and design trade-offs
- [ ] Demonstration video showcasing autonomous navigation across all 5 scenarios

---

## Future Enhancements

- Integration of custom Indian 3D asset meshes (auto-rickshaws, pushcarts, cattle) into Unreal Engine / CARLA scenes.
- Adverse weather validation (monsoon rain, fog, low-light night driving using `IDD-AW`).
- Deep reinforcement learning (DRL) or learning-based social trajectory prediction for ultra-dense market negotiation.
- ROS 2 bridge for modular hardware-in-the-loop (HIL) and embedded target deployment.
