<div align="center">

<img src="docs/assets/hero-header.svg" alt="Team BI_ENERGY — Semnan Robotics Challenges" width="100%" />

<br />

<img src="photo/Robotics_Competition_Banner_4096x1024.png" alt="1st National Robot Controller Design Competition — Semnan University" width="100%" />

<br />

<p>
  <a href="https://cyberbotics.com/"><img src="https://img.shields.io/badge/Webots-R2025a-0A66C2?style=for-the-badge&logo=cyberbotics&logoColor=white" alt="Webots R2025a" /></a>
  <a href="https://www.python.org/"><img src="https://img.shields.io/badge/Python-3.9%2B-3776AB?style=for-the-badge&logo=python&logoColor=white" alt="Python 3.9+" /></a>
  <a href="https://opencv.org/"><img src="https://img.shields.io/badge/OpenCV-4.7%2B-5C3EE8?style=for-the-badge&logo=opencv&logoColor=white" alt="OpenCV 4.7+" /></a>
  <img src="https://img.shields.io/badge/Missions-6%2F6%20Verified-10B981?style=for-the-badge" alt="6/6 Missions Verified" />
  <a href="./LICENSE"><img src="https://img.shields.io/badge/License-MIT-F59E0B?style=for-the-badge" alt="MIT License" /></a>
</p>

<p>
  <a href="#-mission-matrix">Missions</a> &nbsp;·&nbsp;
  <a href="#-system-architecture">Architecture</a> &nbsp;·&nbsp;
  <a href="#-radio-coordination-protocol">Radio Protocol</a> &nbsp;·&nbsp;
  <a href="#-simulation-demos">Demos</a> &nbsp;·&nbsp;
  <a href="#-quick-start">Quick Start</a> &nbsp;·&nbsp;
  <a href="#-team-bi_energy">Team</a>
</p>

</div>

<img src="docs/assets/stats-strip.svg" alt="Project Engineering Metrics" width="100%" />

<br />

> **Equal Partnership:** Co-created and co-led by **[Erfan Khalili](https://github.com/khalilierfan86-netizen)** and **[Antoush](https://github.com/0antuosh0-create)** as **Team BI_ENERGY (`بی انرژی`)** across Stage 1 (CH01–CH03) and Stage 2 (CH04–CH06) of the **1st National Robot Controller Design Competition** at **Semnan University**.

<details>
<summary><b>🇮🇷 معرفی کوتاه پروژه (Persian Summary)</b></summary>

<div dir="rtl">

این ریپازیتوری شامل پیاده‌سازی کامل هر **۶ چالش** (مرحله اول: `CH01–CH03` و مرحله دوم: `CH04–CH06`) از **اولین دوره مسابقه ملی طراحی کنترل‌کننده ربات دانشگاه سمنان** در شبیه‌ساز **Cyberbotics Webots R2025a** است که به‌صورت مشترک و با مشارکت برابر توسط **عرفان خلیلی** و **آنتوش** (**تیم BI_ENERGY**) طراحی، کدنویسی و بهینه‌سازی شده است.

* معماری ماژولار با هسته مشترک `controllers/stage2_common/` (PID، پروتکل رادیویی JSON با رد `NaN`، هندسه ENU و الگوریتم اجماع Swarm).
* بدون هیچ مسیر مطلق/هاردکدشده؛ دارای محافظ‌های ایمنی در برابر خطاهای سنسور، فریم خالی دوربین و از دست رفتن پکت‌های رادیویی.
* محیط‌های شبیه‌سازی برگرفته از [`Proeagle2020/Semnan_University_Challenges`](https://github.com/Proeagle2020/Semnan_University_Challenges) و بدون دستکاری هندسه زمین مسابقه.

</div>

</details>

---

## 🎯 Mission Matrix

<img src="docs/assets/mission-matrix.svg" alt="6 Robotics Challenges Mission Matrix" width="100%" />

<br />

<details>
<summary><b>🔎 Deep-Dive Technical Specs for CH01 – CH06 (Click to Expand)</b></summary>

<br />

| ID | World | Controllers | Core Technical Highlights |
| :---: | :--- | :--- | :--- |
| **CH01** | `worlds/SUCH1.wbt` | `youbot_mission1_controller` | Exact Mecanum permutation mapping (`(2, 3, 1, 0)`), PI navigation, analytical 5-DOF arm FK/IK, Supervisor-verified lift & rear-cargo transfer (`25 mm` cube), optional `YOUBOT_LOG_FILE` logging. |
| **CH02** | `worlds/SUCH2.wbt` | `crazyflie_mission2_controller` | Reuses `stage2_common.crazyflie_pid.CrazyfliePID`, `1.20 m` cruise across 4 color pads (`3.0 s` stabilized hover each), horizontal-aligned landing on `Finish_Box`. |
| **CH03** | `worlds/SUCH3.wbt` | `nao_soccer_player` | Rear standoff navigation, goal heading alignment (`(7.0, 0.0)`), body-frame approach (`X ∈ [0.15, 0.22] m`, `Y ∈ [-0.09, 0.01] m`), validated `Shoot.motion` (`4.8 s`) with `WEBOTS_HOME` fallback & timeout guards. |
| **CH04** | `worlds/SUCH4.wbt` | `m4_uav_escort`<br>`m4_ugv_pioneer` | Lawnmower scan at `5.2 m`, `cv2.aruco` (`DICT_4X4_50`, `ID=0`) + green-excess ROI filter, pinhole ground projection, radio `ch. 4` with lost-packet re-ACK, damped visual deck landing. |
| **CH05** | `worlds/SUCH5.wbt` | `CCN1` – `CCN4` | Shared consensus engine (`stage2_common.crazyflie_swarm`), 7 synchronized barriers over radio `ch. 1`: takeoff → line (`0.35 m`) → 3D helical spiral (`≥ 0.285 m` clearance) → corridor → `1.0 × 1.0 m` square → landing. |
| **CH06** | `worlds/SUCH6.wbt` | `m6_moose_scout`<br>`m6_uav_alt_escort` | `4 ms` world step (`16 ms` Moose LiDAR loop), `SickLms291` avoidance with turn-direction hysteresis, `NaN`-safe GPS/compass, radio `ch. 6` pose stream, visual landing on the `5 kg` payload box. |

</details>

---

## 🏗 System Architecture

```mermaid
flowchart LR
    subgraph S1["Stage 1 · Single-Agent Autonomy"]
        direction TB
        C1["CH01 · KUKA youBot<br/>FSM + Mecanum FK/IK"]
        C2["CH02 · Crazyflie<br/>Waypoint PID Flight"]
        C3["CH03 · SoftBank NAO<br/>Striker FSM + Motions"]
    end

    subgraph LIB["Shared Core · controllers/stage2_common/"]
        direction TB
        PID["crazyflie_pid.py · mavic_pid.py<br/>Stabilized Attitude & Gimbal"]
        COMMS["comms.py<br/>JSON RadioLink + NaN Guard"]
        MATH["math_utils.py<br/>ENU Compass & 2-Opt Helpers"]
        SWARM["crazyflie_swarm.py<br/>3D Spiral & Consensus Engine"]
    end

    subgraph S2["Stage 2 · Multi-Robot Coordination"]
        direction TB
        C4["CH04 · Mavic + Pioneer 3-AT<br/>ArUco ID=0 · Radio ch. 4"]
        C5["CH05 · 4x Crazyflie Swarm<br/>CCN1-CCN4 · Radio ch. 1"]
        C6["CH06 · Moose + Mavic 2 PRO<br/>SickLms291 · Radio ch. 6"]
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

## 📡 Radio Coordination Protocol

Example cooperative handshake in **CH04** (`channel 4`) featuring lost-packet re-ACK protection:

```mermaid
sequenceDiagram
    autonumber
    participant UAV as Mavic 2 PRO (m4_uav_escort)
    participant UGV as Pioneer 3-AT (m4_ugv_pioneer)

    UAV->>UGV: uav_init (start pose)
    Note over UAV: Lawnmower sweep @ 5.2m<br/>ArUco ID=0 + pixel_to_ground()
    loop For each of 5 unique targets
        UAV->>UGV: target_tag (id, x, y)
        Note over UGV: Rotate + Sonar-Safe Drive
        UGV-->>UAV: tag_reached (id, x, y)
        Note over UGV: Re-ACK if duplicate target_tag received
    end
    UAV->>UGV: command_return_home (-14, -14)
    UGV-->>UAV: ugv_ready_for_landing (pose)
    Note over UAV: Visual Align + Overdamped Deck Landing
    UAV->>UGV: mission_done
```

---

## 🛡 Engineering Quality

| Safeguard | Implementation |
| :--- | :--- |
| **Zero Hardcoded Paths** | Removed local Windows paths; optional `YOUBOT_LOG_FILE` env var and cross-platform `WEBOTS_HOME` fallback. |
| **No Code Duplication** | CH02 directly imports `stage2_common.crazyflie_pid.CrazyfliePID`; CH05 shares one swarm engine across `CCN1`–`CCN4`. |
| **Defensive Sensing & Vision** | `None` / `NaN` guards on camera frames, `focal_px`, GPS, compass, and wheel encoders across all controllers. |
| **Resilient Radio Messaging** | `allow_nan=False`, `rx_errors` telemetry, sender allowlisting in CH05, and re-ACK deadlock prevention in CH04. |
| **Dynamic Timing** | Camera enable periods automatically round up to valid multiples of `basicTimeStep` in Webots R2025a. |
| **Verified Kinematics** | Offline test suite confirms exact Mecanum `FK(IK)` round-trip and `0` geometry errors for CH01. |

---

## 🎬 Simulation Demos

> Drop captured previews (`1280×720`, 10–15 fps `.gif` or `.webp`) into `docs/media/` using the filenames below to turn these slots into live animations.

| CH01 — KUKA youBot | CH02 — Crazyflie Navigation | CH03 — NAO Soccer |
| :---: | :---: | :---: |
| `docs/media/ch01_youbot.gif`<br><sub>Pick · Rear Transfer · Place</sub> | `docs/media/ch02_crazyflie.gif`<br><sub>4-Target Hover · Box Landing</sub> | `docs/media/ch03_nao.gif`<br><sub>Standoff · Align · Kick</sub> |
| **CH04 — Mavic + Pioneer 3-AT** | **CH05 — 4-Crazyflie Swarm** | **CH06 — Moose + Mavic Forest** |
| `docs/media/ch04_coop.gif`<br><sub>ArUco Search · Radio · Deck Land</sub> | `docs/media/ch05_swarm.gif`<br><sub>Spiral · Corridor · Square</sub> | `docs/media/ch06_forest.gif`<br><sub>LiDAR Scout · Payload Land</sub> |

---

## 🚀 Quick Start

### 1. Prerequisites
* **Cyberbotics Webots R2025a** installed and on `PATH`
* **Python 3.9+** configured inside Webots (`Tools → Preferences → General → Python command`)
* **Internet access on first launch** so Webots caches standard `EXTERNPROTO` models from GitHub

### 2. Clone & Install Dependencies

```bash
git clone https://github.com/khalilierfan86-netizen/semnan-robotics-challenges-webots.git
cd semnan-robotics-challenges-webots
python -m pip install -r requirements.txt
```

> **Important:** Do **not** install `controller` from PyPI — Webots injects its own `controller` API automatically.

### 3. Run Any Challenge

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
<summary><b>🛠 Troubleshooting & Environment Notes</b></summary>

<br>

* **`ModuleNotFoundError: No module named 'cv2'` or `'numpy'`:** Install `requirements.txt` into the exact Python executable configured in Webots Preferences.
* **CH01 Optional File Logging:** Set `YOUBOT_LOG_FILE=/path/to/log.txt` before launching Webots to mirror stdout/stderr to disk.
* **CH01 `Supervisor.getSelf() is unavailable`:** `youbot_mission1_controller` requires `supervisor TRUE` and `DEF TARGET_OBJECT` (already present in `worlds/SUCH1.wbt`).
* **CH06 `ElevationGrid` warning:** One terrain tile in `worlds/SUCH6.wbt` declares `xDimension 65, yDimension 70` with `4225` heights; left intentionally unmodified to preserve competition arena parity.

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
├── docs/
│   └── assets/                            # Vector SVGs for README showcase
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
      <sub>Co-Project Lead &amp; Control Developer</sub><br />
      <sub><a href="https://github.com/khalilierfan86-netizen">@khalilierfan86-netizen</a></sub>
    </td>
    <td align="center" width="50%">
      <a href="https://github.com/0antuosh0-create">
        <img src="https://github.com/0antuosh0-create.png?size=96" width="96" alt="Antoush" /><br />
        <b>Antoush</b>
      </a><br />
      <sub>Co-Project Lead &amp; Control Developer</sub><br />
      <sub><a href="https://github.com/0antuosh0-create">@0antuosh0-create</a></sub>
    </td>
  </tr>
</table>

<p align="center"><sub>Equal joint contribution across system architecture, control design, simulation tuning, and verification for CH01–CH06.</sub></p>

---

## Attribution & License

* **Competition:** 1st National Robot Controller Design Competition — Semnan University (Webots R2025a)
* **Base Arenas:** Adapted from [`Proeagle2020/Semnan_University_Challenges`](https://github.com/Proeagle2020/Semnan_University_Challenges)
* **Third-Party PROTO:** `protos/protos/RobocupSoccerField.proto` © Cyberbotics Ltd., licensed under **Apache License 2.0**
* **Repository License:** Controller source code and documentation are jointly released under the **[MIT License](./LICENSE)**

<div align="center">
  <br />
  <sub>⚡ Engineered in Webots R2025a by <b>Team BI_ENERGY (`بی انرژی`)</b> · Semnan University Robotics Challenges</sub>
</div>
