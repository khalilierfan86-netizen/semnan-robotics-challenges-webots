# Team BI_ENERGY — Semnan University Robotics Challenges (Webots R2025a)

A collaborative robotics control engineering project co-created and co-led by **[Erfan Khalili](https://github.com/khalilierfan86-netizen)** and **[Antoush](https://github.com/0antuosh0-create)** as **Team BI_ENERGY (`بی انرژی`)** for all **6 challenges** of the **1st National Robot Controller Design Competition** at **Semnan University** (Cyberbotics Webots R2025a).

> **Equal Partnership:** Both team members contributed equally across system architecture, control design, simulation tuning, and testing for Stage 1 (CH01–CH03) and Stage 2 (CH04–CH06), serving jointly as Co-Project Leads.  
> **Base Arenas:** Adapted from [`Proeagle2020/Semnan_University_Challenges`](https://github.com/Proeagle2020/Semnan_University_Challenges).  
> **Media Policy:** Simulation video recordings (`.mp4`, ~91 MB) are excluded to keep this repository lightweight (~6.6 MB). Only the 6 unique textures referenced by the `.wbt` worlds are stored in `photo/`.

---

## Project Leadership & Team

| Member | GitHub | Role | Scope |
| :--- | :--- | :--- | :--- |
| **Erfan Khalili** | [@khalilierfan86-netizen](https://github.com/khalilierfan86-netizen) | Co-Project Lead & Control Developer | Equal joint contribution across CH01–CH06 |
| **Antoush** | [@0antuosh0-create](https://github.com/0antuosh0-create) | Co-Project Lead & Control Developer | Equal joint contribution across CH01–CH06 |

---

## Competition Challenges (Stage 1 & Stage 2)

| Stage | Challenge | World File | Platform & Controllers | Engineering Summary |
| :---: | :--- | :--- | :--- | :--- |
| 1 | **CH01 — Autonomous Pick & Place** | `worlds/SUCH1.wbt` | KUKA youBot (`youbot_mission1_controller`) | Navigates to Box 1, grasps a 25 mm payload, transfers it onto the rear platform, traverses the corridor to Box 2, and places it with world-coordinate lift verification. |
| 1 | **CH02 — Quadrotor Waypoint Flight** | `worlds/SUCH2.wbt` | Bitcraze Crazyflie (`crazyflie_mission2_controller`) | Takes off from `Start_box`, visits 4 color-coded waypoints with a 3-second stabilized hover at each target, and performs a controlled landing on `Finish_Box`. |
| 1 | **CH03 — Humanoid Soccer Striker** | `worlds/SUCH3.wbt` | SoftBank NAO (`nao_soccer_player`) | Moves to the rear standoff position behind the ball, aligns heading toward the opponent goal, performs fine body-frame positioning, and executes `Shoot.motion` to score. |
| 2 | **CH04 — Cooperative UAV + UGV Search** | `worlds/SUCH4.wbt` | DJI Mavic 2 PRO (`m4_uav_escort`), Pioneer 3-AT (`m4_ugv_pioneer`) | Aerial lawnmower sweep detects 5 green ArUco (`ID=0`) targets via `cv2.aruco`, dispatches coordinates over radio channel 4 to guide the UGV, escorts it back, and lands on its top deck. |
| 2 | **CH05 — 4-Drone Coordinated Swarm** | `worlds/SUCH5.wbt` | 4× Crazyflie (`CCN1`–`CCN4`) | Executes synchronized takeoff, consensus line formation, 3D helical obstacle maneuver around columns, corridor traversal, `1.0 × 1.0 m` square formation, and synchronized landing. |
| 2 | **CH06 — Forest Escort & Payload Landing** | `worlds/SUCH6.wbt` | Clearpath Moose (`m6_moose_scout`), DJI Mavic 2 PRO (`m6_uav_alt_escort`) | Moose traverses undulating forest terrain using `SickLms291` LiDAR avoidance while broadcasting live pose on radio channel 6; Mavic escorts below canopies and lands visually on the 5 kg payload box. |

---

## Workspace Layout

Organized in standard Cyberbotics Webots project structure so all `.wbt` relative asset paths (`../photo/`, `../protos/`) and shared Stage 2 modules (`stage2_common/`) resolve cleanly out of the box:

```text
.
├── controllers/
│   ├── youbot_mission1_controller/        # CH01 — KUKA youBot FSM & analytical FK
│   ├── crazyflie_mission2_controller/     # CH02 — Crazyflie PID waypoint flight
│   ├── nao_soccer_player/                 # CH03 — NAO striker + 15 .motion files
│   ├── m4_uav_escort/                     # CH04 — Mavic ArUco detection, escort & deck landing
│   ├── m4_ugv_pioneer/                    # CH04 — Pioneer 3-AT waypoint navigation
│   ├── CCN1/ ... CCN4/                    # CH05 — 4-Crazyflie swarm agents
│   ├── m6_moose_scout/                    # CH06 — Clearpath Moose LiDAR forest scout
│   ├── m6_uav_alt_escort/                 # CH06 — Mavic canopy escort & payload landing
│   └── stage2_common/                     # Shared Stage 2 radio, PID, math & swarm modules
├── worlds/
│   └── SUCH1.wbt ... SUCH6.wbt            # Webots R2025a simulation environments
├── protos/
│   └── protos/RobocupSoccerField.proto    # Local RoboCup field PROTO for CH03
├── photo/                                 # 6 deduplicated textures referenced by SUCH1–SUCH4
├── requirements.txt
├── .gitignore
└── LICENSE
```

---

## Setup & Execution (Webots R2025a)

1. **Prerequisites:** Install **Cyberbotics Webots R2025a** and **Python 3.x**.
2. **Clone & install Python dependencies:**

```powershell
git clone https://github.com/khalilierfan86-netizen/semnan-robotics-challenges-webots.git
cd semnan-robotics-challenges-webots
pip install -r requirements.txt
```

3. **Launch any challenge world (Windows / PowerShell):**

```powershell
webots.exe --mode=realtime "worlds\SUCH1.wbt"
webots.exe --mode=realtime "worlds\SUCH2.wbt"
webots.exe --mode=realtime "worlds\SUCH3.wbt"
webots.exe --mode=realtime "worlds\SUCH4.wbt"
webots.exe --mode=realtime "worlds\SUCH5.wbt"
webots.exe --mode=realtime "worlds\SUCH6.wbt"
```

---

## Attribution & License

- **Co-Project Leads:** [Erfan Khalili](https://github.com/khalilierfan86-netizen) & [Antoush](https://github.com/0antuosh0-create) — **Team BI_ENERGY (`بی انرژی`)**
- **Competition:** 1st National Robot Controller Design Competition, Semnan University (Webots 2025)
- **Base Worlds & Competition Assets:** [`Proeagle2020/Semnan_University_Challenges`](https://github.com/Proeagle2020/Semnan_University_Challenges)
- **License:** Controller source code and documentation are jointly licensed under the [MIT License](./LICENSE).
