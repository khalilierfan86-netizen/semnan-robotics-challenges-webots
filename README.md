# Semnan University Robotics Controller Challenges (Webots R2025a)

Python robot controllers and simulation setups developed by team **BI_ENERGY** (`بی انرژی`) for all **6 challenges** of the **1st National Robot Controller Design Competition** at **Semnan University** (Webots R2025a).

> **Base competition environments:** Adapted from [`Proeagle2020/Semnan_University_Challenges`](https://github.com/Proeagle2020/Semnan_University_Challenges).  
> **Note on media:** Simulation recording videos (`.mp4`, ~91 MB) are intentionally excluded to keep the repository lightweight (~6.6 MB). Only the 6 unique arena textures referenced by the `.wbt` worlds are included in `photo/`.

---

## Challenges Overview

| Stage | Challenge | World | Robots / Controllers | Task Summary |
| :---: | :--- | :--- | :--- | :--- |
| 1 | **CH01 — Pick & Place** | `worlds/SUCH1.wbt` | KUKA youBot (`youbot_mission1_controller`) | Navigate to Box 1, pick a 25 mm object, place it on the rear platform, navigate to Box 2, and place it near the west edge with pose/lift verification. |
| 1 | **CH02 — UAV Waypoint Navigation** | `worlds/SUCH2.wbt` | Bitcraze Crazyflie (`crazyflie_mission2_controller`) | Autonomous takeoff from `Start_box`, fly through 4 colored waypoints with a 3-second hover at each target, and land smoothly on `Finish_Box`. |
| 1 | **CH03 — Humanoid Soccer Striker** | `worlds/SUCH3.wbt` | SoftBank NAO (`nao_soccer_player`) | Navigate behind the ball, align heading toward the opponent goal, execute fine body-frame positioning, and kick (`Shoot.motion`) to score. |
| 2 | **CH04 — UAV + UGV Cooperative Search** | `worlds/SUCH4.wbt` | DJI Mavic 2 PRO (`m4_uav_escort`), Pioneer 3-AT (`m4_ugv_pioneer`) | Mavic searches via lawnmower pattern, detects 5 green ArUco (`ID=0`) targets with `cv2.aruco`, relays coordinates over radio channel 4 for Pioneer to visit, escorts UGV home, and lands on its top deck. |
| 2 | **CH05 — 4-Drone Coordinated Swarm** | `worlds/SUCH5.wbt` | 4× Crazyflie (`CCN1`–`CCN4`) | Synchronous takeoff, consensus line formation, 3D spiral helical maneuver around cylindrical columns, corridor traversal, transition to a 1.0 × 1.0 m square formation, and synchronized landing. |
| 2 | **CH06 — Forest Traversal & Payload Escort** | `worlds/SUCH6.wbt` | Clearpath Moose (`m6_moose_scout`), DJI Mavic 2 PRO (`m6_uav_alt_escort`) | Moose navigates undulating forest terrain using `SickLms291` LiDAR obstacle avoidance and shares live pose over radio channel 6; Mavic escorts above Moose below tree canopies and lands visually on Moose's 5 kg payload box. |

---

## Repository Structure

All 6 worlds, controllers, protos, and referenced textures follow the standard Cyberbotics Webots project layout so every `.wbt` file resolves relative paths (`../photo/`, `../protos/`) and shared modules (`stage2_common/`) out of the box without editing code.

```text
.
├── controllers/
│   ├── youbot_mission1_controller/        # CH01 (KUKA youBot FSM + analytical FK)
│   ├── crazyflie_mission2_controller/     # CH02 (Crazyflie PID waypoint controller)
│   ├── nao_soccer_player/                 # CH03 (NAO striker + 15 bundled .motion files)
│   ├── m4_uav_escort/                     # CH04 (Mavic ArUco search, escort & landing)
│   ├── m4_ugv_pioneer/                    # CH04 (Pioneer 3-AT waypoint navigation)
│   ├── CCN1/ ... CCN4/                    # CH05 (4-Crazyflie swarm agents)
│   ├── m6_moose_scout/                    # CH06 (Moose LiDAR forest scout)
│   ├── m6_uav_alt_escort/                 # CH06 (Mavic escort & box landing)
│   └── stage2_common/                     # Shared Stage 2 utilities (radio, PID, math, swarm)
├── worlds/
│   ├── SUCH1.wbt ... SUCH6.wbt            # Webots R2025a simulation worlds
├── protos/
│   └── protos/RobocupSoccerField.proto    # Local RoboCup field PROTO for CH03
├── photo/                                 # 6 deduplicated textures referenced by SUCH1–SUCH4
├── requirements.txt
├── .gitignore
└── LICENSE
```

---

## Requirements

- **Webots R2025a** (Cyberbotics)
- **Python 3.x**
- Python packages (for Stage 1 CH02 and Stage 2 CH04–CH06):

```powershell
pip install -r requirements.txt
```

*(Uses `numpy>=1.24.0` and `opencv-python>=4.7.0` with `cv2.aruco`.)*

---

## How to Run (Windows / PowerShell)

```powershell
git clone https://github.com/khalilierfan86-netizen/semnan-robotics-challenges-webots.git
cd semnan-robotics-challenges-webots
pip install -r requirements.txt
```

Open any challenge world directly in Webots R2025a:

```powershell
webots.exe --mode=realtime "worlds\SUCH1.wbt"
webots.exe --mode=realtime "worlds\SUCH2.wbt"
webots.exe --mode=realtime "worlds\SUCH3.wbt"
webots.exe --mode=realtime "worlds\SUCH4.wbt"
webots.exe --mode=realtime "worlds\SUCH5.wbt"
webots.exe --mode=realtime "worlds\SUCH6.wbt"
```

---

## Credits & Attribution

- **Team:** BI_ENERGY (`بی انرژی`)
- **Competition:** 1st National Robot Controller Design Competition — Semnan University (Webots 2025)
- **Original simulation worlds & banners:** [`Proeagle2020/Semnan_University_Challenges`](https://github.com/Proeagle2020/Semnan_University_Challenges)

---

## License

The controller code and repository documentation are released under the [MIT License](./LICENSE). Competition banners, logos, and base simulation world assets remain attributed to their original creators.
