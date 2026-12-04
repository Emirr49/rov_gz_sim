# rov_sim

ArduSub SITL + Gazebo Harmonic simulator for our ROV. Mission code connects to it
exactly like the real vehicle: same MAVLink ports, same ROS topics.

Stock BlueROV2 for now. Ubuntu 24.04, ROS 2 Jazzy.

## Data flow

```mermaid
flowchart LR
  subgraph sim[rov_sim]
    GZ[Gazebo Harmonic<br/>world + BlueROV2]
    SITL[ArduSub SITL<br/>vectored, sub.parm]
    MP[MAVProxy]
    BR[ros_gz bridges]
    MR[MAVROS]
    ESP[fake ESP32 node]
  end
  GZ -->|IMU, pose<br/>JSON :9002| SITL
  SITL -->|thruster PWM| GZ
  SITL <-->|tcp:5760| MP
  MP -->|udp:14550| MR
  MP -->|udp:14555| MIS[your mission code<br/>pymavlink]
  MP -->|udp:14551| QGC[QGroundControl]
  MP -->|udp:14556| SP[spare]
  GZ -->|camera images, pose| BR
  BR -->|/camera/image_raw*<br/>/sim/ground_truth/pose| ROS((ROS 2 topics))
  MR -->|/mavros/*| ROS
  ESP <-->|/sensors/* /gripper/* /led/*| ROS
  ROS <--> MIS
```

## What's what

| Path | What |
|---|---|
| `config/interface_contract.yaml` | **Every port and topic name.** Change interfaces here, nowhere else. |
| `launch/sim.launch.py` | The full sim: Gazebo, ArduSub, MAVProxy, bridges, MAVROS, fake ESP32. |
| `models/rov_bluerov2/` | Stock BlueROV2 + front/bottom cameras + ground-truth pose. |
| `worlds/` | `underwater.sdf`: open water, sand seabed at 10 m. |
| `nodes/fake_esp32.py` | Fake battery/leak sensors, echoes gripper/LED/eye commands. |
| `scripts/install_deps.sh` | One-shot installer (idempotent; Docker reuses it). |
| `scripts/env.sh` | `source` in every terminal: ROS, sim_ws, CycloneDDS, paths. |
| `scripts/run_sitl.sh` | Bare sim: Gazebo + ArduSub + MAVProxy, no ROS. |
| `scripts/smoke_test.py` | Arms, dives 5 s, checks depth changed. Exit 0 = pass. |
| `scripts/check_interfaces.py` | Checks every contract topic publishes (camera rates, MAVROS, fake HW). |
| `sim.repos` | Pinned upstream repos cloned into `~/sim_ws/src`. |

Outside the repo: `~/ardupilot` (ArduSub `Sub-4.7.3`), `~/venv-ardupilot` (MAVProxy),
`~/sim_ws` (colcon workspace; this repo is symlinked in as `src/rov_sim`).

## Install

```bash
./scripts/install_deps.sh
```

Build `rov_sim` after changing `package.xml`/`CMakeLists.txt` or adding files
(edits to existing files are live thanks to `--symlink-install`):

```bash
source scripts/env.sh && (cd ~/sim_ws && colcon build --symlink-install --packages-select rov_sim)
```

## Run

```bash
source scripts/env.sh
ros2 launch rov_sim sim.launch.py          # gui:=false camera_main:=bottom mavros:=false fake_hw:=false
./scripts/check_interfaces.py              # second terminal
./scripts/smoke_test.py
```

Closing the Gazebo window or Ctrl-C stops everything. SITL/MAVProxy files land in `~/.ros/rov_sim/`.
Simulate a leak: `ros2 param set /fake_esp32 leak_at_sec 0.0`.

`scripts/run_sitl.sh` runs the bare stock world without ROS (debugging the ArduSub ↔ Gazebo link).

## Plugging in your mission code

- MAVLink: listen on `udpin:127.0.0.1:14555`. **Send with `source_system=255`**:
  ArduSub ignores manual control from any other system id.
- ROS: same `ROS_DOMAIN_ID` / RMW as `scripts/env.sh`. Topics are in the contract.
- The stock BlueROV2 floats; `MANUAL_CONTROL` throttle is scaled by the pilot gain
  (50% at boot), so it barely leaves the surface. `RC_CHANNELS_OVERRIDE` isn't scaled.