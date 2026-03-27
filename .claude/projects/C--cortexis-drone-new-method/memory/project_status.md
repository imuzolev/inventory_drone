---
name: Project Current Status
description: Phase 0 MVP progress and what's complete
type: project
---

**Phase 0 MVP Goal:** Fly 18m aisle in Gazebo, read ≥80% barcodes (≥38/48), return to start.

**Completed Phases:**
- **Phase A (Infrastructure):** All tasks A.0–A.9 ✅ — WSL2, ROS2, Gazebo, PX4 SITL, workspace setup, drone model with LiDAR+camera
- **Phase B (Rack Follower):** All tasks B.1–B.5 ✅ — LiDAR preprocessor, launch file, PD tuning (RMS=0.033m), watchdog, twist_mux priorities
- **Phase C (Barcode Reading):** All tasks C.1–C.6 ✅ — PNG barcodes, SDF integration, ZXing, pipeline test, scan_policy FSM, read-rate test (≥10/24)

**Current Phase:**
- **Phase D (SLAM + Navigation):** In progress
  - **D.1** (THIS TASK): Configure FAST-LIO2 wrapper — fill launch, config, topic bridging
  - **D.2–D.5:** Nav2 transit, handover, KPI recorder, full cycle

**Tech Stack:**
- Simulator: Gazebo Harmonic
- Autopilot: PX4 SITL (airframe `gz_x500_warehouse`)
- Middleware: ROS 2 Humble + CycloneDDS
- SLAM: FAST-LIO2 (HKU-Mars) — not yet installed/configured
- Bringup: `src/bringup/drone_bringup/launch/loop2_barcode.launch.py` (4 nodes: lidar_preprocessor, rack_follower, twist_mux, px4_bridge)

**Project Paths:**
- WSL2: `/mnt/c/CORTEXIS/Drone_new_method`
- Windows: `c:\CORTEXIS\Drone_new_method`
