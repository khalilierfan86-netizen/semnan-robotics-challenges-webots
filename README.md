<div align="center">

<img src="photo/Robotics_Competition_Banner_4096x1024.png" alt="1st National Robot Controller Design Competition — Semnan University" width="100%" />

# Team BI_ENERGY — Semnan Robotics Challenges

**Autonomous control systems for all 6 challenges of the 1st National Robot Controller Design Competition at Semnan University**

<p>
  <a href="https://cyberbotics.com/"><img src="https://img.shields.io/badge/Webots-R2025a-0A66C2?style=for-the-badge&logo=cyberbotics&logoColor=white" alt="Webots R2025a" /></a>
  <a href="https://www.python.org/"><img src="https://img.shields.io/badge/Python-3.9%2B-3776AB?style=for-the-badge&logo=python&logoColor=white" alt="Python 3.9+" /></a>
  <a href="https://opencv.org/"><img src="https://img.shields.io/badge/OpenCV-4.7%2B-5C3EE8?style=for-the-badge&logo=opencv&logoColor=white" alt="OpenCV 4.7+" /></a>
  <img src="https://img.shields.io/badge/Challenges-6%2F6%20Solved-2EA44F?style=for-the-badge" alt="6/6 Challenges Solved" />
  <a href="./LICENSE"><img src="https://img.shields.io/badge/License-MIT-F59E0B?style=for-the-badge" alt="MIT License" /></a>
</p>

<p>
  <a href="#-architecture">Architecture</a> •
  <a href="#-challenges">Challenges</a> •
  <a href="#-simulation-demos">Demos</a> •
  <a href="#-quick-start">Quick Start</a> •
  <a href="#-project-structure">Structure</a> •
  <a href="#-team-bi_energy">Team</a>
</p>

*Equal co-creation by **[Erfan Khalili](https://github.com/khalilierfan86-netizen)** & **[Antoush](https://github.com/0antuosh0-create)** — **Team BI_ENERGY (`بی انرژی`)***

</div>

---

## At a Glance

| Challenges | Robot Platforms | Multi-Agent Links | Core Stack |
| :---: | :---: | :---: | :---: |
| **6 / 6**<br><sub>Stage 1 & Stage 2</sub> | **5 Distinct**<br><sub>youBot · Crazyflie · NAO · Mavic 2 PRO · Pioneer 3-AT · Moose</sub> | **3 Radio Channels**<br><sub>CH04 (`ch. 4`) · CH05 (`ch. 1`) · CH06 (`ch. 6`)</sub> | **Modular Python**<br><sub>Shared PID · JSON Radio · ArUco · LiDAR</sub> |

> **Engineering Focus:** Clean separation between competition simulation worlds (`worlds/`), platform-specific controllers (`controllers/`), and reusable Stage 2 infrastructure (`controllers/stage2_common/`) — with zero hardcoded absolute paths and defensive runtime guards across sensors, cameras, and radio links.

---

## 🏗 Architecture

```mermaid
flowchart LR
    subgraph S1["Stage 1 — Single-Agent Autonomy"]
        C1["CH01: KUKA youBot<br/>(FSM + Mecanum FK/IK)"]
        C2["CH02: Crazyflie<br/>(Waypoint PID Flight)"]
        C3["CH03: SoftBank NAO<br/>(Visual-Free Striker FSM)"]
    end

    subgraph LIB["Shared Core: controllers/stage2_common/"]
        PID["crazyflie_pid.py<br/>mavic_pid.py"]
        COMMS["comms.py<br/>(JSON RadioLink)"]
        MATH["math_utils.py<br/>(ENU & Geometry)"]
        SWARM["crazyflie_swarm.py<br/>(Consensus Engine)"]
    end

    subgraph S2["Stage 2 — Multi-Robot Coordination"]
        C4["CH04: Mavic + Pioneer 3-AT<br/>(ArUco ID=0 · Radio ch. 4)"]
        C5["CH05: 4x Crazyflie Swarm<br/>(CCN1-CCN4 · Radio ch. 1)"]
        C6["CH06: Moose + Mavic<br/>(SickLms291 · Radio ch. 6)"]
    end

    PID --> C2
    PID --> C4
    PID --> C6
    PID --> SWARM
    MATH --> C4
    MATH --> C6
    MATH --> SWARM
    COMMS --> C4
    COMMS --> C6
    COMMS --> SWARM
    SWARM --> C5
```

---

## 🎯 Challenges

| Stage | ID | Challenge | World | Platform & Controllers | Key Technique |
| :---: | :---: | :--- | :--- | :--- | :--- |
| **1** | **CH01** | Autonomous Pick & Place | `worlds/SUCH1.wbt` | KUKA youBot<br>`youbot_mission1_controller` | Mecanum FK/IK, PI nav, analytical arm FK/IK, Supervisor lift/place checks |
| **1** | **CH02** | Quadrotor Waypoint Flight | `worlds/SUCH2.wbt` | Bitcraze Crazyflie<br>`crazyflie_mission2_controller` | Shared cascaded PID, 4 waypoints × 3 s hover, `Finish_Box` landing |
| **1** | **CH03** | Humanoid Soccer Striker | `worlds/SUCH3.wbt` | SoftBank NAO<br>`nao_soccer_player` | Rear standoff nav, goal alignment, body-frame approach, `Shoot.motion` |
| **2** | **CH04** | Cooperative UAV + UGV Search | `worlds/SUCH4.wbt` | DJI Mavic 2 PRO (`m4_uav_escort`)<br>Pioneer 3-AT (`m4_ugv_pioneer`) | Lawnmower sweep, `cv2.aruco` (`DICT_4X4_50`), radio `ch. 4` + re-ACK, deck landing |
| **2** | **CH05** | 4-Drone Coordinated Swarm | `worlds/SUCH5.wbt` | 4× Crazyflie<br>`CCN1` – `CCN4` | Radio consensus (`ch. 1`), 3D helical column maneuver, `1.0 × 1.0 m` square & landing |
| **2** | **CH06** | Forest Escort & Payload Landing | `worlds/SUCH6.wbt` | Clearpath Moose (`m6_moose_scout`)<br>DJI Mavic 2 PRO (`m6_uav_alt_escort`) | `SickLms291` LiDAR avoidance, radio `ch. 6` pose stream, 5 kg payload box landing |

<details>
<summary><b>🔎 Technical Breakdown per Challenge (Click to Expand)</b></summary>

<br>

* **CH01 — KUKA youBot (`SUCH1.wbt`)**
  * Navigates from `(0, -9)` to Box 1, picks a `25 mm` cube (`DEF TARGET_OBJECT`), transfers it onto the rear platform, traverses the west/north corridor to Box 2, and places it with world-coordinate stability verification.
  * Exact Mecanum permutation mapping (`DEVICE_TO_CHALLENGE_ROW = (2, 3, 1, 0)`) verified against analytical FK/IK.
  * Optional file logging via `YOUBOT_LOG_FILE` environment variable (zero hardcoded paths). Requires `supervisor TRUE` as provided in `worlds/SUCH1.wbt`.

* **CH02 — Crazyflie Navigation (`SUCH2.wbt`)**
  * Reuses `stage2_common.crazyflie_pid.CrazyfliePID` (eliminating controller duplication).
  * Takes off from `Start_box (-8, 8)`, visits **Red** `(-6, 4)`, **Green** `(8, 8)`, **Blue** `(2, -1)`, and **Yellow** `(-8, -7)` at `1.20 m` altitude with mandatory `3.0 s` hovers, and lands squarely on `Finish_Box (8, -8)`.

* **CH03 — SoftBank NAO Striker (`SUCH3.wbt`)**
  * Navigates from `(-1.0, 3.16)` to the rear standoff behind the ball, aligns yaw to opponent goal `(7.0, 0.0)`, performs body-frame fine positioning into the right-foot sweet spot (`X ∈ [0.15, 0.22] m`, `Y ∈ [-0.09, 0.01] m`), and executes full-duration `Shoot.motion`.
  * Local `motions/` loader validates file existence and `motion.isValid()`, with cross-platform `WEBOTS_HOME` fallback and `isOver()`/timeout safety guards.

* **CH04 — Cooperative Mavic + Pioneer 3-AT (`SUCH4.wbt`)**
  * Mavic performs a lawnmower scan at `5.2 m` altitude using `cv2.aruco` (`DICT_4X4_50`, `ID=0`) plus green-excess filtering to localize 5 unique ground targets via pinhole ground projection (`pixel_to_ground`).
  * Coordinates sequentially over Webots radio `ch. 4` with lost-packet re-ACK protection (`tag_reached`), escorts Pioneer back to `(-14, -14)`, and executes damped visual deck landing.

* **CH05 — 4-Crazyflie Coordinated Swarm (`SUCH5.wbt`)**
  * Four identical thin entrypoints (`CCN1`–`CCN4`) invoke `stage2_common.crazyflie_swarm.run_swarm_agent()`.
  * Executes 7 consensus-synchronized phases over radio `ch. 1`: takeoff → straight line (`0.35 m` spacing) → 3D helical column avoidance (`>= 0.285 m` clearance) → line reform → wall corridor traversal → `1.0 × 1.0 m` square formation → synchronized landing.
  * Validates sender membership in `DRONE_SPECS` and repeats `FAILED` broadcasts for reliable abort propagation.

* **CH06 — Forest Escort & Payload Landing (`SUCH6.wbt`)**
  * `basicTimeStep = 4 ms` terrain arena; Moose runs at `16 ms` using `SickLms291` sector clearance with turn-direction hysteresis and `NaN`-safe GPS/compass filtering while smoothing acceleration to keep the loose `5 kg` payload box stable.
  * Mavic maintains terrain-following canopy escort (`1.08–1.42 m` relative to Moose GPS) over radio `ch. 6` and aligns visually onto the cardboard payload box with dynamic timestep-multiple camera sampling.

</details>

---

## 🎬 Simulation Demos

> Capture lightweight previews (`1280×720`, 10–15 fps `.gif` or `.webp`) under `docs/media/` using the filenames below and replace the placeholder labels with image tags.

| CH01 — KUKA youBot | CH02 — Crazyflie Navigation | CH03 — NAO Soccer |
| :---: | :---: | :---: |
| `docs/media/ch01_youbot.gif`<br><sub>Pick · Rear Transfer · Place</sub> | `docs/media/ch02_crazyflie.gif`<br><sub>4-Target Hover · Box Landing</sub> | `docs/media/ch03_nao.gif`<br><sub>Standoff · Align · Kick</sub> |
| **CH04 — Mavic + Pioneer 3-AT** | **CH05 — 4-Crazyflie Swarm** | **CH06 — Moose + Mavic Forest** |
| `docs/media/ch04_coop.gif`<br><sub>ArUco Search · Radio · Deck Land</sub> | `docs/media/ch05_swarm.gif`<br><sub>Spiral · Corridor · Square</sub> | `docs/media/ch06_forest.gif`<br><sub>LiDAR Scout · Payload Land</sub> |

---

## 🚀 Quick Start

### 1. Prerequisites
* **Cyberbotics Webots R2025a** installed and available on `PATH`
* **Python 3.9+** configured inside Webots (`Tools → Preferences → General → Python command`)
* **Internet access on first launch** so Webots can cache standard `EXTERNPROTO` assets from GitHub

### 2. Clone & Install

```bash
git clone https://github.com/khalilierfan86-netizen/semnan-robotics-challenges-webots.git
cd semnan-robotics-challenges-webots
python -m pip install -r requirements.txt
```

> **Note:** Do **not** install `controller` from PyPI — Webots injects its own `controller` Python API automatically.

### 3. Launch Any Challenge

**Windows (PowerShell):**
```powershell
webots.exe --mode=realtime "worlds\SUCH1.wbt"   # CH01 — KUKA youBot
webots.exe --mode=realtime "worlds\SUCH2.wbt"   # CH02 — Crazyflie Navigation
webots.exe --mode=realtime "worlds\SUCH3.wbt"   # CH03 — NAO Soccer Striker
webots.exe --mode=realtime "worlds\SUCH4.wbt"   # CH04 — Mavic + Pioneer 3-AT
webots.exe --mode=realtime "worlds\SUCH5.wbt"   # CH05 — 4-Crazyflie Swarm
webots.exe --mode=realtime "worlds\SUCH6.wbt"   # CH06 — Moose + Mavic Forest
```

**Linux / macOS:**
```bash
webots --mode=realtime worlds/SUCH1.wbt
```

<details>
<summary><b>🛠 Troubleshooting & Notes</b></summary>

<br>

* **`ModuleNotFoundError: No module named 'cv2'` / `'numpy'`:** Install `requirements.txt` using the exact Python executable configured in Webots Preferences.
* **CH01 Optional File Logging:** Set `YOUBOT_LOG_FILE=/path/to/log.txt` before launching Webots to mirror CH01 console output to disk.
* **CH01 `Supervisor.getSelf() is unavailable`:** `youbot_mission1_controller` requires `supervisor TRUE` and `DEF TARGET_OBJECT` (already set in `worlds/SUCH1.wbt`).
* **CH06 `ElevationGrid` warning:** One tile in the adapted competition arena (`worlds/SUCH6.wbt`) declares `xDimension 65, yDimension 70` with `4225` heights; terrain geometry is intentionally kept unmodified to preserve competition parity.

</details>

---

## 📁 Project Structure

```text
.
├── controllers/
│   ├── youbot_mission1_controller/        # CH01 — KUKA youBot FSM, Mecanum & arm FK/IK
│   ├── crazyflie_mission2_controller/     # CH02 — Crazyflie waypoint flight (shared PID)
│   ├── nao_soccer_player/                 # CH03 — NAO striker + local motions/ library
│   ├── m4_uav_escort/                     # CH04 — Mavic ArUco detection & deck landing
│   ├── m4_ugv_pioneer/                    # CH04 — Pioneer 3-AT odometry & sonar nav
│   ├── CCN1/ ... CCN4/                    # CH05 — 4× Crazyflie swarm entrypoints
│   ├── m6_moose_scout/                    # CH06 — Clearpath Moose LiDAR forest scout
│   ├── m6_uav_alt_escort/                 # CH06 — Mavic terrain escort & payload landing
│   └── stage2_common/                     # Reusable PID, JSON radio, math & swarm core
├── worlds/
│   └── SUCH1.wbt ... SUCH6.wbt            # Webots R2025a challenge arenas
├── protos/
│   └── protos/RobocupSoccerField.proto    # Local RoboCup field PROTO (Apache-2.0)
├── photo/                                 # Competition banners & world textures
├── requirements.txt                       # Pinned Python dependencies (NumPy < 2, OpenCV)
├── .gitignore                             # Excludes .mp4 captures, .wbproj, logs & caches
└── LICENSE                                # MIT License
```

---

## 👥 Team BI_ENERGY

<table>
  <tr>
    <td align="center" width="50%">
      <a href="https://github.com/khalilierfan86-netizen">
        <img src="https://github.com/khalilierfan86-netizen.png?size=96" width="96" alt="Erfan Khalili" /><br />
        <b>Erfan Khalili</b>
      </a><br />
      <sub>Co-Project Lead & Control Developer</sub><br />
      <sub><a href="https://github.com/khalilierfan86-netizen">@khalilierfan86-netizen</a></sub>
    </td>
    <td align="center" width="50%">
      <a href="https://github.com/0antuosh0-create">
        <img src="https://github.com/0antuosh0-create.png?size=96" width="96" alt="Antoush" /><br />
        <b>Antoush</b>
      </a><br />
      <sub>Co-Project Lead & Control Developer</sub><br />
      <sub><a href="https://github.com/0antuosh0-create">@0antuosh0-create</a></sub>
    </td>
  </tr>
</table>

<p align="center"><sub>Both Co-Leads contributed equally across system architecture, control synthesis, simulation tuning, and verification for CH01–CH06.</sub></p>

---

## Attribution & License

* **Competition:** 1st National Robot Controller Design Competition — Semnan University (Webots R2025a)
* **Base Arenas:** Adapted from [`Proeagle2020/Semnan_University_Challenges`](https://github.com/Proeagle2020/Semnan_University_Challenges)
* **Third-Party PROTO:** `protos/protos/RobocupSoccerField.proto` © Cyberbotics Ltd., licensed under **Apache License 2.0**
* **Repository License:** Controller code and documentation are jointly released under the **[MIT License](./LICENSE)**

<div align="center">
  <sub>Built with precision in Webots R2025a by <b>Team BI_ENERGY</b> · Semnan University Robotics Challenges</sub>
</div>
