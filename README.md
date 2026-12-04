# rov_sim — ROV Software-in-the-Loop Simulator

| | |
|---|---|
| **Purpose** | Run mission software against a simulated vehicle through the same interfaces as the real ROV |
| **Platform** | Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic 8.15, ArduSub 4.7.3 SITL |
| **Vehicle model** | Stock BlueROV2 (vectored, 6 thrusters); own vehicle pending (§11) |
| **Status** | Phases 1–5 done; 6–7 open (§11) |

**Quick links:** [Install](#6-installation) · [Run](#7-operation) · [Verify](#8-verification) · [Plug in mission code](#9-integrating-mission-software) · [Interfaces](#4-interface-specification)

## Contents

- [1. Purpose and scope](#1-purpose-and-scope)
- [2. System context](#2-system-context)
- [3. Architecture](#3-architecture)
  - [3.1 Processes and data flow](#31-processes-and-data-flow)
  - [3.2 ROS 2 node and topic graph](#32-ros-2-node-and-topic-graph)
- [4. Interface specification](#4-interface-specification)
  - [4.1 MAVLink](#41-mavlink)
  - [4.2 ROS 2 topics](#42-ros-2-topics)
  - [4.3 Time](#43-time)
  - [4.4 Coordinate frames](#44-coordinate-frames)
- [5. Repository structure](#5-repository-structure)
  - [5.1 Root](#51-root)
  - [5.2 config/](#52-config)
  - [5.3 hooks/](#53-hooks)
  - [5.4 launch/](#54-launch)
  - [5.5 models/](#55-models)
  - [5.6 worlds/](#56-worlds)
  - [5.7 nodes/](#57-nodes)
  - [5.8 examples/](#58-examples)
  - [5.9 scripts/](#59-scripts)
  - [5.10 Outside the repository](#510-outside-the-repository)
- [6. Installation](#6-installation)
- [7. Operation](#7-operation)
- [8. Verification](#8-verification)
- [9. Integrating mission software](#9-integrating-mission-software)
- [10. Design decisions and known limitations](#10-design-decisions-and-known-limitations)
- [11. Roadmap](#11-roadmap)
  - [Own vehicle model (TODO)](#own-vehicle-model-todo)

---

## 1. Purpose and scope

The mission software lives in a separate repository and talks to the vehicle over MAVLink
(pymavlink, MAVROS) and ROS 2 topics (cameras, ESP32 sensors and actuators). `rov_sim`
puts a simulated vehicle behind **exactly those interfaces**, so mission code runs unchanged
against either target.

In scope: vehicle dynamics and autopilot (ArduSub SITL), cameras, ESP32 I/O, competition
pool environment, verification scripts, RViz monitoring, Docker packaging.
Out of scope: mission logic, perception algorithms, real hardware drivers.

## 2. System context

```mermaid
flowchart LR
  MIS[Mission software<br/>external repo]
  QGC[QGroundControl]
  OP[Operator<br/>Gazebo GUI / RViz]
  subgraph SIM[rov_sim]
    direction TB
    V[Simulated vehicle<br/>+ environment]
  end
  MIS <-->|MAVLink UDP 14555| SIM
  MIS <-->|ROS 2 topics| SIM
  QGC <-->|MAVLink UDP 14551| SIM
  OP --- SIM
```

The boundary is defined in one file, `config/interface_contract.yaml` (§4). Anything not in
that file is internal to the simulator and may change without notice.

## 3. Architecture

### 3.1 Processes and data flow

```mermaid
flowchart LR
  subgraph GZP[gz sim process]
    PHY[Physics 1 kHz<br/>buoyancy, drag, thrusters]
    CAM[Camera sensors<br/>front, bottom]
    POSE[PosePublisher]
    APP[ArduPilotPlugin]
  end
  SITL[ardusub<br/>SITL, lockstep]
  MP[MAVProxy]
  BR[gz_bridge]
  MR[mavros_node]
  ESP[fake_esp32]

  APP <-->|UDP JSON :9002<br/>IMU + pose / PWM x6| SITL
  APP --> PHY
  SITL <-->|TCP 5760| MP
  MP -->|UDP 14550| MR
  MP -->|UDP 14555| MIS[mission<br/>pymavlink]
  MP -->|UDP 14551| QGC[QGC]
  MP -->|UDP 14556| SP[spare]
  CAM -->|gz-transport| BR
  POSE -->|gz-transport| BR
  BR --> ROS((ROS 2<br/>DDS))
  MR --> ROS
  ESP <--> ROS
```

| Process | Package | Role |
|---|---|---|
| `gz sim` | Gazebo Harmonic | World, rigid-body physics, buoyancy/hydrodynamics/thruster systems, camera rendering |
| `ardusub` | ArduPilot SITL | Flight controller firmware. Lockstepped to Gazebo: neither advances without the other |
| `mavproxy.py` | MAVProxy | Single MAVLink connection to SITL, fanned out to four UDP endpoints |
| `parameter_bridge` (`/gz_bridge`) | ros_gz_bridge | gz-transport → ROS 2 for cameras, camera_info, clock, ground truth |
| `mavros_node` | MAVROS | MAVLink ↔ ROS 2 (`/mavros/*`) |
| `fake_esp32.py` (`/fake_esp32`) | rov_sim | Replaces the ESP32 board: sensors out, actuator commands in |
| `create` | ros_gz_sim | Spawns the vehicle once, then exits |

### 3.2 ROS 2 node and topic graph

Rectangles are nodes, rounded boxes are topics. Solid arrows carry sensor data, dashed arrows
carry actuator commands. Every topic is a contract topic except `/sim/*` and `/clock` (sim only).

```mermaid
flowchart LR
  subgraph GZ[Gazebo, gz-transport]
    g_fi(["/rov_sim/front/image"])
    g_fc(["/rov_sim/front/camera_info"])
    g_bi(["/rov_sim/bottom/image"])
    g_bc(["/rov_sim/bottom/camera_info"])
    g_p(["/model/bluerov2/pose"])
    g_clk(["/clock"])
  end

  BR["/gz_bridge"]
  MR["/mavros"]
  ESP["/fake_esp32"]
  MIS[mission nodes<br/>external]

  g_fi & g_fc & g_bi & g_bc & g_p & g_clk --> BR

  BR --> t_fi(["/camera/image_raw/front"])
  BR --> t_fc(["/camera/camera_info/front"])
  BR --> t_bi(["/camera/image_raw/bottom"])
  BR --> t_bc(["/camera/camera_info/bottom"])
  BR --> t_mi(["/camera/image_raw<br/>= front or bottom"])
  BR --> t_mc(["/camera/camera_info"])
  BR --> t_gt(["/sim/ground_truth/pose"])
  BR --> t_clk(["/clock"])

  MR --> t_st(["/mavros/state"])
  MR --> t_imu(["/mavros/imu/data"])
  MR --> t_lp(["/mavros/local_position/pose"])
  MR --> t_more(["/mavros/... other plugins"])

  ESP --> t_bv(["/sensors/battery_voltage"])
  ESP --> t_bp(["/sensors/battery_percentage"])
  ESP --> t_lk(["/sensors/leak_detected"])
  ESP --> t_gs(["/sim/gripper_state"])
  t_gm(["/gripper/motor_command"]) -.-> ESP
  t_gv(["/gripper/servo_command"]) -.-> ESP
  t_gv2(["/gripper/servo2_command"]) -.-> ESP
  t_led(["/led/command"]) -.-> ESP
  t_eye(["/esp32/eye_command"]) -.-> ESP

  t_fi & t_mi & t_bi & t_st & t_imu & t_lp & t_bv & t_bp & t_lk --> MIS
  MIS -.-> t_gm & t_gv & t_gv2 & t_led & t_eye
```

## 4. Interface specification

Source of truth: `config/interface_contract.yaml`. The tables below describe the default contract.

### 4.1 MAVLink

| Endpoint | Consumer | Notes |
|---|---|---|
| `udp:127.0.0.1:14550` | MAVROS (`fcu_url: udp://:14550@`) | |
| `udp:127.0.0.1:14555` | Mission scripts (pymavlink) | Listen with `udpin:127.0.0.1:14555` |
| `udp:127.0.0.1:14551` | QGroundControl | |
| `udp:127.0.0.1:14556` | Spare | |
| `tcp:127.0.0.1:5760` | MAVProxy only | SITL serial0, internal |

**GCS system ID = 255.** ArduSub drops `MANUAL_CONTROL` and `RC_CHANNELS_OVERRIDE`
from any other system ID, so mission scripts must set `source_system=255`.

### 4.2 ROS 2 topics

| Topic | Type | Dir* | Rate | Real vehicle |
|---|---|---|---|---|
| `/camera/image_raw/front` | `sensor_msgs/Image` | out | 30 Hz, 640×360 | onboard camera node |
| `/camera/camera_info/front` | `sensor_msgs/CameraInfo` | out | 30 Hz | onboard camera node |
| `/camera/image_raw/bottom` | `sensor_msgs/Image` | out | 30 Hz, 640×360 | onboard camera node |
| `/camera/camera_info/bottom` | `sensor_msgs/CameraInfo` | out | 30 Hz | onboard camera node |
| `/camera/image_raw` | `sensor_msgs/Image` | out | 30 Hz | selected main camera (`camera_main`) |
| `/camera/camera_info` | `sensor_msgs/CameraInfo` | out | 30 Hz | selected main camera |
| `/mavros/*` | MAVROS | in/out | per plugin | MAVROS on the topside/Jetson |
| `/sensors/battery_voltage` | `std_msgs/Float32` | out | 2 Hz | ESP32 |
| `/sensors/battery_percentage` | `std_msgs/Float32` | out | 2 Hz | ESP32 |
| `/sensors/leak_detected` | `std_msgs/Bool` | out | 2 Hz | ESP32 |
| `/gripper/motor_command` | `std_msgs/Float32` | in | – | ESP32 |
| `/gripper/servo_command` | `std_msgs/Float32` | in | – | ESP32 |
| `/gripper/servo2_command` | `std_msgs/Float32` | in | – | ESP32 |
| `/led/command` | `std_msgs/String` | in | – | ESP32 |
| `/esp32/eye_command` | `std_msgs/String` | in | – | ESP32 |
| `/sim/gripper_state` | `std_msgs/String` (JSON) | out | 2 Hz + on change | **sim only** |
| `/sim/ground_truth/pose` | `geometry_msgs/PoseStamped` | out | 30 Hz, world ENU | **sim only** |
| `/clock` | `rosgraph_msgs/Clock` | out | sim rate | **sim only**, unused (no `use_sim_time`) |

\* direction relative to the simulator. Images are published reliable; subscribe best-effort
(`qos_profile_sensor_data`) so the same code works against cameras that publish best-effort.

### 4.3 Time

SITL runs lockstepped with Gazebo at real-time factor ≈ 1.0, so wall time ≈ sim time.
Nodes use wall time; `use_sim_time` is not set anywhere. If the machine can't hold RTF 1,
the whole sim slows down evenly; it does not drop sensor data.

### 4.4 Coordinate frames

| Frame | Where | Convention |
|---|---|---|
| Gazebo world | `/sim/ground_truth/pose` (`frame_id` = world name) | ENU, z up, z=0 = water surface |
| ArduSub / MAVLink | depth, attitude | NED; `VFR_HUD.alt` = −depth |
| MAVROS | `/mavros/local_position/pose` | `map` (ENU), `base_link` |

## 5. Repository structure

The repo root **is** the ROS 2 package `rov_sim`, symlinked into `~/sim_ws/src/rov_sim` and
built there with `colcon build --symlink-install`. Installed files are links back to the repo, so
edits to existing files take effect immediately; new files need a rebuild.

```
gazebo_sim/
├── package.xml              ROS package manifest
├── CMakeLists.txt           install rules
├── sim.repos                pinned upstream repos for ~/sim_ws/src
├── config/
│   ├── interface_contract.yaml   every port, topic and size (the one file to edit)
│   ├── vehicle.parm         ArduSub params for the simulated vehicle
│   └── mavros_sim.yaml      sim-only MAVROS overrides
├── hooks/
│   └── rov_sim.dsv          puts our models/worlds on Gazebo's resource path
├── launch/
│   └── sim.launch.py        starts the whole sim
├── models/
│   ├── rov_bluerov2/        the vehicle (stock BlueROV2 + our cameras)
│   └── aruco_0 … aruco_9/   generated marker models
├── worlds/
│   ├── underwater.sdf       open water, sand seabed
│   └── tac_pool.sdf         competition pool: pipe, markers, dock, valve
├── nodes/
│   └── fake_esp32.py        fake ESP32 board
├── examples/
│   └── follow_pipe_demo.py  mission-style client, contract interfaces only
└── scripts/                 install, environment, tests, generators
```

### 5.1 Root

| File | Description |
|---|---|
| `package.xml` | Package name, version, dependencies (`mavros`, `ros_gz_*`, `bluerov2_gz`, …). Read by `rosdep` and `colcon`. |
| `CMakeLists.txt` | Nothing is compiled. Installs `config/ launch/ models/ worlds/` to `share/rov_sim/`, `nodes/fake_esp32.py` to `lib/rov_sim/`, and registers the env hook. |
| `sim.repos` | `ardupilot_gazebo` (Gazebo↔ArduSub plugin) and `bluerov2_gz` (BlueROV2 meshes, sand seabed), pinned to commits. Cloned by `install_deps.sh` via `vcs import`. |
| `CLAUDE_CODE_SIM_PROMPT.md` | Original requirements. |

### 5.2 `config/`

| File | Description |
|---|---|
| `interface_contract.yaml` | MAVLink endpoints and GCS sysid, MAVROS `fcu_url`, camera topics/size/rate/FOV, fake ESP32 topics and battery/leak behaviour, ground-truth topic, SITL defaults/vehicle params/home. Read by the launch file and every script. Swap the whole file with `contract:=`. |
| `vehicle.parm` | ArduSub parameters loaded after the stock `sub.parm` (later file wins). Empty for now; vehicle-specific params for our own model go here. |
| `mavros_sim.yaml` | Loaded after MAVROS's stock `apm_config.yaml`. Plugin denylist without two stale entries; `timesync_rate: 0` (see §10). |

### 5.3 `hooks/`

| File | Description |
|---|---|
| `rov_sim.dsv` | Environment hook. Sourcing `~/sim_ws/install/setup.bash` prepends `share/rov_sim/models` and `share/rov_sim/worlds` to `GZ_SIM_RESOURCE_PATH`, so Gazebo resolves `model://aruco_3` and bare world names. |

### 5.4 `launch/`

| File | Description |
|---|---|
| `sim.launch.py` | Loads the contract; renders the vehicle SDF with the contract's camera size/rate/FOV into `~/.ros/rov_sim/model.sdf`; writes the bridge config; starts `gz sim`, spawns the vehicle, starts `ardusub` (`sub.parm` + `vehicle.parm`), MAVProxy as a pure router (after 2 s), `parameter_bridge`, MAVROS (after 4 s; stock `apm_config.yaml` + `mavros_sim.yaml`), and `fake_esp32`. Gazebo exiting shuts everything down. Args in §7. |

### 5.5 `models/`

| Path | Description |
|---|---|
| `rov_bluerov2/model.sdf` | Copy of `bluerov2_gz`'s BlueROV2: 10 kg, buoyancy volume, quadratic drag, 6 thrusters, 1 kHz IMU, ArduPilot plugin. Added: front camera, down-looking bottom camera, `PosePublisher`. Meshes are referenced from `model://bluerov2`. To be replaced by our vehicle (§11). |
| `rov_bluerov2/model.config` | Gazebo model metadata. |
| `aruco_<id>/` | Flat ArUco plate (`model.sdf`, `model.config`, `materials/textures/aruco_<id>.png`). Generated by `scripts/generate_aruco.py`; do not edit by hand. |

### 5.6 `worlds/`

| File | Description |
|---|---|
| `underwater.sdf` | Default world. Physics (1 ms), sensors (ogre2), IMU, graded buoyancy (water below z=0), blue ambient, translucent surface, sand seabed at −10 m. No vehicle; the launch file spawns it. |
| `tac_pool.sdf` | 10×6×3 m pool (floor z=−3). Yellow pipeline Ø0.11 m with a 90° corner, ArUco ids 0–9 0.3 m beside it, docking-station and valve placeholders. Layout coordinates in the file header. |

### 5.7 `nodes/`

| File | Description |
|---|---|
| `fake_esp32.py` | Publishes battery voltage/percentage (linear drain) and leak flag; subscribes to gripper/servo/LED/eye commands and echoes the latest values as JSON on `/sim/gripper_state`. Param `leak_at_sec` (live-settable) triggers a leak. |

### 5.8 `examples/`

| File | Description |
|---|---|
| `follow_pipe_demo.py` | Example external client. Uses only the contract: pymavlink on the missions port and `/camera/image_raw`. ALT_HOLD, arm, descend to 1.8 m, then per frame: HSV-mask the pipe, fit a line in the lower half of the image, yaw to align, strafe to centre, go forward; stops when a long sideways segment fills the middle of the image (the corner). Needs `camera_main:=bottom`. |

### 5.9 `scripts/`

| File | Description |
|---|---|
| `install_deps.sh` | Idempotent installer: ROS 2 Jazzy, ros_gz, MAVROS + GeographicLib, CycloneDDS, OpenCV 4.10 (pip), ArduSub SITL, `~/sim_ws`. Reused by Docker. |
| `env.sh` | Source in every terminal: ROS + `~/sim_ws`, CycloneDDS, `ROS_DOMAIN_ID=0`, `ardusub`/MAVProxy paths, `QT_QPA_PLATFORM=xcb` on Wayland. |
| `run_sitl.sh` | Stock world + ArduSub + MAVProxy without ROS. For debugging the SITL↔Gazebo link. Logs in `logs/`. |
| `smoke_test.py` | V-01 (§8). |
| `check_interfaces.py` | V-02 (§8). |
| `generate_aruco.py` | Writes `models/aruco_<id>/`. Defaults: ids 0–9, 15 cm, `DICT_ARUCO_ORIGINAL`. |
| `check_pool_vision.py` | V-03 (§8). Annotated frame saved to `~/.ros/rov_sim/pool_check.png`. |
| `check_pipe_demo.py` | V-06 (§8). Runs the demo and scores it against ground truth; track saved to `~/.ros/rov_sim/pipe_demo_track.csv`. |

### 5.10 Outside the repository

| Path | Description |
|---|---|
| `~/ardupilot` | ArduPilot at tag `Sub-4.7.3`; SITL binary `build/sitl/bin/ardusub`. |
| `~/venv-ardupilot` | Python venv with MAVProxy. Not auto-activated (it would shadow ROS's Python). |
| `~/sim_ws` | colcon workspace: `ardupilot_gazebo`, `bluerov2_gz`, `rov_sim` → this repo. |
| `~/.ros/rov_sim/` | Runtime: rendered `model.sdf`, `bridge.yaml`, SITL `eeprom.bin`, MAVProxy logs, `pool_check.png`, `pipe_demo_track.csv`. |

## 6. Installation

```bash
./scripts/install_deps.sh                 # once; asks for sudo
source scripts/env.sh                     # every terminal
```

Rebuild after adding files or changing `package.xml` / `CMakeLists.txt`:

```bash
(cd ~/sim_ws && colcon build --symlink-install --packages-select rov_sim)
```

## 7. Operation

```bash
ros2 launch rov_sim sim.launch.py                                          # open water
ros2 launch rov_sim sim.launch.py world:=tac_pool.sdf x:=-4 y:=-1.5 z:=-1  # pool, over the pipe
```

Pipe-following demo (bottom camera as main camera):

```bash
ros2 launch rov_sim sim.launch.py world:=tac_pool.sdf x:=-3.5 y:=-1.5 z:=-1 camera_main:=bottom
./examples/follow_pipe_demo.py               # second terminal
```

| Arg | Default | Description |
|---|---|---|
| `world` | `underwater.sdf` | File in `worlds/` or absolute path |
| `gui` | `true` | `false` = headless (`gz sim -s --headless-rendering`) |
| `mavros` | `true` | Start MAVROS |
| `fake_hw` | `true` | Start the fake ESP32 |
| `camera_main` | contract (`front`) | Camera behind `/camera/image_raw`: `front` or `bottom` |
| `contract` | `config/interface_contract.yaml` | Interface contract to use |
| `x y z yaw` | `0 0 -2 0` | Spawn pose (m, rad) |

Stop: Ctrl-C, or close the Gazebo window. Simulate a leak: `ros2 param set /fake_esp32 leak_at_sec 0.0`.

## 8. Verification

Run each script against a running sim. All exit 0 on pass.

| ID | Requirement | Script | Pass criteria | Last result |
|---|---|---|---|---|
| V-01 | Vehicle dives on MAVLink command | `smoke_test.py` | MANUAL, arm, 5 s full down, depth change > 0.3 m | PASS, +0.45 m from surface (GUI + headless) |
| V-02 | ROS interfaces match contract | `check_interfaces.py` | Images 30 Hz ±20 %, 640×360; camera_info, ground truth, fake sensors publish; MAVROS connected | PASS, 26–29 Hz |
| V-03 | Pool is visible to mission vision | `check_pool_vision.py` | Bottom frame: HSV mask H 15–82, S ≥ 101, V ≥ 143 ≥ 500 px; ArUco detected | PASS, 3 poses, 5–20 k px, ids found |
| V-04 | `camera_main` selects the camera | manual | `/camera/image_raw` identical to selected camera | PASS |
| V-05 | Leak injection | manual | `leak_at_sec` set live → `/sensors/leak_detected` true | PASS |
| V-06 | External client can fly a mission | `check_pipe_demo.py` | Demo exits 0; cross-track ≤ 0.5 m; ≥ 4 m along the pipe; stops ≤ 0.8 m from the corner (ground truth) | PASS, 0.10 m cross-track, 6.3 m, 0.32 m from corner |

## 9. Integrating mission software

1. Same `ROS_DOMAIN_ID` (0) and `RMW_IMPLEMENTATION` (`rmw_cyclonedds_cpp`) as `scripts/env.sh`.
2. MAVLink: connect pymavlink to `udpin:127.0.0.1:14555` with `source_system=255`.
   `examples/follow_pipe_demo.py` is a complete working template.
3. ROS: use the topic names from the contract; subscribe to images best-effort.
4. Never depend on `/sim/*`. It doesn't exist on the vehicle.
5. To match a renamed topic on the real vehicle, edit the contract, not the code.

## 10. Design decisions and known limitations

| Topic | Decision / limitation |
|---|---|
| ArduSub version | `Sub-4.7.3` (stable). 4.5.x doesn't build on Python 3.12 (`imp` removed). |
| Pilot gain | `MANUAL_CONTROL` throttle is scaled by `0.8 × gain` (gain 50 % at boot). The buoyant BlueROV2 barely leaves the surface on it. `RC_CHANNELS_OVERRIDE` is not scaled; the smoke test uses it. |
| Buoyancy | Stock BlueROV2 is positively buoyant and rests at the surface (z ≈ −0.09 m) when idle. |
| Model copy | Only `model.sdf`/`model.config` are copied; 17 MB of meshes stay in `bluerov2_gz`. |
| Camera params | Kept valid in `model.sdf`, overwritten from the contract at launch. |
| Rendering | Intel UHD iGPU: two 640×360 cameras at 26–29 Hz with RTF 1.0. CPU load from other apps lowers the camera rate. |
| Water look | Blue background/ambient and a translucent surface; no fog or caustics (not supported by gz ogre2). |
| Offline | No Fuel downloads; all models are local. MAVProxy runs without modules, so its terrain module can't fetch SRTM tiles either. |
| GPS | SITL simulates a GPS (stock `sub.parm`); the real vehicle has none. Kept because localization isn't tested here; don't build mission logic on a position fix. MAVROS logs `GP: No GPS fix` and `TM: Wrong FCU time` once at startup until the simulated GPS locks (~15 s). |
| MAVROS timesync | Off in sim (`mavros_sim.yaml`). SITL's clock follows sim time (RTF ≈ 0.99), so timesync drifted ~1 % and reset every ~50 s ("Time jump detected"), making `/mavros/*` stamps jump. Now stamps are receive time (measured ≤ 2.4 ms old). |
| MAVProxy | Pure router (`--default-modules=`): no parameter download at startup, no terrain, no waypoint/fence polling. Still requests 4 Hz telemetry streams. Stream rates are per autopilot port, so a client that requests other rates changes them for every client. |
| Shared link | All MAVLink clients see each other's traffic: MAVROS logs `CMD: Unexpected command 176/400/512` when a pymavlink script or MAVProxy changes mode, arms or requests a message. Harmless. |
| Gazebo GUI | Two QML `Binding loop detected` warnings come from Gazebo's own WorldStats/ComponentInspector panels; layout only, not fixable on our side. |
| Smoke test | Assumes room to dive. In the 3 m pool after another mission it can bottom out and fail; run it first, or in `underwater.sdf`. |
| Shutdown | `ardusub` ignores SIGINT while blocked on Gazebo; ros2 launch escalates to SIGTERM/SIGKILL (a few seconds). |

## 11. Roadmap

| Phase | Deliverable | Status |
|---|---|---|
| 1 | Native install | done |
| 2 | Stock BlueROV2 dives (SITL + MAVProxy) | done |
| 3 | `rov_sim` package, `sim.launch.py`, bridges, MAVROS, fake ESP32 | done |
| 4 | `tac_pool.sdf`, ArUco generator, vision check | done |
| 5 | `examples/follow_pipe_demo.py`: external-style client follows the pipe | done |
| 6 | RViz config + `stream_monitor` (sim and real vehicle) | open |
| 7 | Docker image (sim + `viz` entrypoint) | open |

### Own vehicle model (TODO)

- [ ] Thruster layout → ArduSub `FRAME_CONFIG` (or custom motor matrix); update the `<control channel>` mapping in the ArduPilot plugin.
- [ ] Mass, inertia, centre of gravity from CAD.
- [ ] Buoyancy volume (collision box) and centre of buoyancy, matched to measured trim.
- [ ] Drag coefficients (`Hydrodynamics` plugin).
- [ ] Thruster coefficients and PWM range for our thrusters.
- [ ] Camera poses and FOV from the real mounts; update the contract if resolution or rate differ.
- [ ] Own defaults `.parm` for vehicle-specific ArduSub params; point `sitl.defaults` at it.
