<div align="center">

# Semnan University Robotics Challenges — Team BI_ENERGY

**Autonomous control solutions for all 6 challenges of the 1st National Robot Controller Design Competition (Webots R2025a)**

[![Webots](https://img.shields.io/badge/Webots-R2025a-1E88E5?style=flat-square&logo=cyberbotics)](https://cyberbotics.com/)
[![Python](https://img.shields.io/badge/Python-3.9%2B-3776AB?style=flat-square&logo=python&logoColor=white)](https://www.python.org/)
[![OpenCV](https://img.shields.io/badge/OpenCV-4.7%2B-5C3EE8?style=flat-square&logo=opencv&logoColor=white)](https://opencv.org/)
[![Challenges](https://img.shields.io/badge/Challenges-6%2F6%20Completed-2EA44F?style=flat-square)](#challenges-overview)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg?style=flat-square)](./LICENSE)

*Co-created and co-led by **[Erfan Khalili](https://github.com/khalilierfan86-netizen)** & **[Antoush](https://github.com/0antuosh0-create)** — **Team BI_ENERGY (`بی انرژی`)***

</div>

---

## Overview

This repository contains the complete Webots R2025a simulation worlds, custom Python controllers, shared Stage 2 libraries, and assets developed by **Team BI_ENERGY** for all **6 challenges** (Stage 1: CH01–CH03, Stage 2: CH04–CH06) of the **1st National Robot Controller Design Competition** at **Semnan University**.

* **Equal Partnership:** Both members contributed equally across architecture, control design, simulation tuning, and testing.
* **Base Arenas:** Adapted from [`Proeagle2020/Semnan_University_Challenges`](https://github.com/Proeagle2020/Semnan_University_Challenges).
* **Lightweight Repo Policy:** Raw `.mp4` simulation recordings are excluded via `.gitignore`; only world-referenced textures live in `photo/`.

---

## Team

| Member | GitHub | Role | Scope |
| :--- | :--- | :--- | :--- |
| **Erfan Khalili** | [@khalilierfan86-netizen](https://github.com/khalilierfan86-netizen) | Co-Project Lead & Control Developer | CH01–CH06 |
| **Antoush** | [@0antuosh0-create](https://github.com/0antuosh0-create) | Co-Project Lead & Control Developer | CH01–CH06 |

---

## Challenges Overview

| Stage | Challenge | World | Platform & Controllers | Control Architecture |
| :---: | :--- | :--- | :--- | :--- |
| 1 | **CH01 — Autonomous Pick & Place** | `worlds/SUCH1.wbt` | KUKA youBot (`youbot_mission1_controller`) | Mecanum FK/IK + PI navigation, analytical arm FK/IK, Supervisor-verified lift & rear-cargo transfer between Box 1 and Box 2. |
| 1 | **CH02 — Quadrotor Waypoint Flight** | `worlds/SUCH2.wbt` | Bitcraze Crazyflie (`crazyflie_mission2_controller`) | Shared `stage2_common.crazyflie_pid` cascaded PID, 4 target visits with 3 s stabilized hovers, controlled landing on `Finish_Box`. |
| 1 | **CH03 — Humanoid Soccer Striker** | `worlds/SUCH3.wbt` | SoftBank NAO (`nao_soccer_player`) | Rear standoff navigation, goal heading alignment, body-frame fine positioning, and full-duration `Shoot.motion` strike. |
| 2 | **CH04 — Cooperative UAV + UGV Search** | `worlds/SUCH4.wbt` | DJI Mavic 2 PRO (`m4_uav_escort`) + Pioneer 3-AT (`m4_ugv_pioneer`) | Lawnmower aerial sweep, `cv2.aruco` (`DICT_4X4_50`, ID=0) detection, radio ch. 4 coordination with re-ACK, visual deck landing. |
| 2 | **CH05 — 4-Drone Coordinated Swarm** | `worlds/SUCH5.wbt` | 4× Crazyflie (`CCN1`–`CCN4`) | Radio consensus barriers (ch. 1), line formation (`0.35 m` spacing), 3D helical column maneuver, corridor traversal, `1.0 × 1.0 m` square & landing. |
| 2 | **CH06 — Forest Escort & Payload Landing** | `worlds/SUCH6.wbt` | Clearpath Moose (`m6_moose_scout`) + DJI Mavic 2 PRO (`m6_uav_alt_escort`) | `SickLms291` LiDAR obstacle avoidance across undulating terrain, radio ch. 6 pose streaming, visual landing on the 5 kg payload box. |

---

## Simulation Demos

> Add captured `.gif` or `.png` previews under `docs/media/` using the filenames below to display live previews in this table.

| CH01 — KUKA youBot | CH02 — Crazyflie Navigation | CH03 — NAO Soccer |
| :---: | :---: | :---: |
| *Placeholder: `docs/media/ch01_youbot.gif`* | *Placeholder: `docs/media/ch02_crazyflie.gif`* | *Placeholder: `docs/media/ch03_nao.gif`* |
| **CH04 — Mavic + Pioneer 3-AT** | **CH05 — 4-Crazyflie Swarm** | **CH06 — Moose + Mavic Forest** |
| *Placeholder: `docs/media/ch04_coop.gif`* | *Placeholder: `docs/media/ch05_swarm.gif`* | *Placeholder: `docs/media/ch06_forest.gif`* |

---

## Project Structure

```text
.
├── controllers/
│   ├── youbot_mission1_controller/        # CH01 — KUKA youBot FSM, Mecanum & arm control
│   ├── crazyflie_mission2_controller/     # CH02 — Crazyflie PID waypoint flight (reuses stage2_common)
│   ├── nao_soccer_player/                 # CH03 — NAO striker + motions/ directory
│   ├── m4_uav_escort/                     # CH04 — Mavic ArUco search, escort & deck landing
│   ├── m4_ugv_pioneer/                    # CH04 — Pioneer 3-AT odometry & sonar navigation
│   ├── CCN1/ ... CCN4/                    # CH05 — 4× Crazyflie swarm controller entrypoints
│   ├── m6_moose_scout/                    # CH06 — Clearpath Moose LiDAR terrain scout
│   ├── m6_uav_alt_escort/                 # CH06 — Mavic canopy escort & payload landing
│   └── stage2_common/                     # Shared radio, PID, math & swarm modules
├── worlds/
│   ├── SUCH1.wbt                          # CH01 Arena (Note: Youbot has supervisor TRUE)
│   ├── SUCH2.wbt                          # CH02 Arena
│   ├── SUCH3.wbt                          # CH03 Arena (local RobocupSoccerField.proto)
│   ├── SUCH4.wbt                          # CH04 Arena (radio channel 4)
│   ├── SUCH5.wbt                          # CH05 Arena (radio channel 1)
│   └── SUCH6.wbt                          # CH06 Arena (radio channel 6, basicTimeStep=4 ms)
├── protos/
│   └── protos/RobocupSoccerField.proto    # Local RoboCup field PROTO (Apache-2.0, Cyberbotics)
├── photo/                                 # Textures referenced directly by SUCH1–SUCH4
├── requirements.txt
├── .gitignore
└── LICENSE
```

---

## Prerequisites & Setup

### 1. Software Requirements
* **Cyberbotics Webots R2025a** (installed and on `PATH`)
* **Python 3.9+** (configured as the Python interpreter inside Webots Preferences)
* **Internet access on first launch** (standard `EXTERNPROTO` URLs fetch from `raw.githubusercontent.com/cyberbotics/webots/R2025a` into Webots' local cache)

### 2. Clone & Install Dependencies

```bash
git clone https://github.com/khalilierfan86-netizen/semnan-robotics-challenges-webots.git
cd semnan-robotics-challenges-webots
python -m pip install -r requirements.txt
```

> **Important:** Do **not** install `controller` from PyPI. Webots provides its own `controller` Python API automatically when launching worlds from Webots.

### 3. Running Any Challenge

**Windows (PowerShell):**
```powershell
webots.exe --mode=realtime "worlds\SUCH1.wbt"
webots.exe --mode=realtime "worlds\SUCH2.wbt"
webots.exe --mode=realtime "worlds\SUCH3.wbt"
webots.exe --mode=realtime "worlds\SUCH4.wbt"
webots.exe --mode=realtime "worlds\SUCH5.wbt"
webots.exe --mode=realtime "worlds\SUCH6.wbt"
```

**Linux / macOS:**
```bash
webots --mode=realtime worlds/SUCH1.wbt
```

### Troubleshooting
* **`ModuleNotFoundError: No module named 'cv2'` or `'numpy'`:** Make sure packages are installed into the exact Python interpreter selected in Webots (`Tools -> Preferences -> General -> Python command`).
* **CH01 optional file logging:** Set the `YOUBOT_LOG_FILE` environment variable to tee CH01 logs to disk; otherwise logs go strictly to stdout/stderr.
* **CH01 `Supervisor.getSelf() is unavailable`:** `youbot_mission1_controller` requires `supervisor TRUE` and `DEF TARGET_OBJECT` as provided in `worlds/SUCH1.wbt`.
* **CH06 `ElevationGrid` warning:** `worlds/SUCH6.wbt` is adapted from the competition arena where one tile defines `xDimension 65, yDimension 70` with `4225` heights; terrain geometry is intentionally kept unmodified to preserve competition parity.

---

## Attribution & License

* **Team BI_ENERGY (`بی انرژی`):** [Erfan Khalili](https://github.com/khalilierfan86-netizen) & [Antoush](https://github.com/0antuosh0-create)
* **Base Worlds:** [`Proeagle2020/Semnan_University_Challenges`](https://github.com/Proeagle2020/Semnan_University_Challenges)
* **Third-Party PROTO:** `protos/protos/RobocupSoccerField.proto` is © Cyberbotics Ltd. under the **Apache License 2.0**.
* **Project License:** Controller source code and documentation are released under the [MIT License](./LICENSE).
