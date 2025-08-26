# CLAUDE.md

Guidance for Claude Code (and humans) working in this repository.

## What this is

`ros2_ws` is the control software for the **Nexa** knee exoskeleton — a wearable
assistive/rehabilitation robot with two knee motors. It is a **ROS 2 Jazzy**
workspace (Python 3.11) that:

1. Reads sensors over a **CAN bus** (thigh + trunk IMUs, hip encoders, motor
   feedback, foot force sensors / FSRs).
2. Runs a **Locomotion Mode Recognition (LMR)** finite-state machine that
   detects the wearer's gait state (walking sub-phases, sit-to-stand, squat,
   turning, standing).
3. Generates **assistive knee torque** profiles for the detected state.
4. Commands two MIT/T-Motor-style CAN motors (right + left knee).
5. Exposes a **WebSocket server** so a web/mobile GUI can tune parameters, pick
   tasks, manage patients (SQLite), and record sessions.

## Where it runs — two machines

This exact workspace exists on two hosts and is kept in sync:

| Host | Path | User | Role |
|------|------|------|------|
| Dev laptop (this repo) | `~/ros2_ws` | developer | editing / off-robot dev |
| Robot Raspberry Pi (`ssh robot-host`) | `~/ros2_ws` | robot user | runs on real hardware |

The CAN/hardware nodes only work on the Pi (they open `can0` and shell out to
`sudo ip link ...`). Several scripts hardcode `~/...` paths
(`websocket_server.py`, `DataGather_node*.py`, `sensors_read_simulator.py`) —
keep that in mind when running or editing off-robot.

## Build & run

```bash
# from the workspace root (~/ros2_ws)
colcon build
source install/setup.bash

# launch the full robot app (motor + CAN read + control + LMR state detection)
ros2 launch nexa_robot_bringup nexa_app.launch.py
```

- The launch file is `src/nexa_robot_bringup/launch/nexa_app.launch.py`. It
  currently starts: `motor_executable`, `canread_executable`,
  `Control_node_web.py`, `LMR_node_flag.py`. The websocket and data-gather
  nodes are commented out there and are started separately when needed.
- `can0` is brought up **at boot** on the Pi (1 Mbps). `motor_node` only brings
  it up if it finds it **down** (needs passwordless sudo for `ip`); it never
  takes a healthy interface down. Do not reintroduce an `ip link set can0 down`
  at startup — that flaps the bus, races `canread_node` ("Network is down"), and
  can leave `can0` down if the process is interrupted mid-init.
- **No hardware?** Use `sensors_read_simulator.py` to replay a recorded CSV onto
  the `CANdata` topic instead of `canread_executable`.

## Packages

- **`my_cpp_py_pkg`** — all the runtime nodes (C++ hardware nodes + Python
  logic nodes). Build type `ament_cmake`; Python scripts installed via
  `install(PROGRAMS ...)` in `CMakeLists.txt` (add new scripts there).
- **`tutorial_interfaces`** — all custom `.msg` / `.srv` definitions.
- **`nexa_robot_bringup`** — launch files only.

## Node / data-flow architecture

```
                 CAN bus (can0)
                      │
         ┌────────────▼─────────────┐
         │ canread_executable       │  (CANread_node.cpp)
         │ decode IMU/enc/motor/FSR,│
         │ subtract bias            │
         └────────────┬─────────────┘
                      │ CANdata (CANrespond) ~200 Hz
        ┌─────────────┼───────────────────────────┐
        ▼             ▼                            ▼
 LMR_node_flag.py   Control_node_web.py     DataGather_node*.py
 (state machine)    (torque profiles)       (CSV logging)
        │ LMR_node          │ Torque (Mcmd) 500 Hz
        │ (LMRdata)         ▼
        └──────────►  motor_executable (motor_node.cpp)
                           │ CAN torque commands
                           ▼  motor id 0x1 = right, 0x2 = left knee

 websocket_server.py  ◄──► web GUI (WebSocket + SQLite patient DB)
   publishes: WebsocketLmr, WebsocketControl, PatientNumber
```

### Nodes (`src/my_cpp_py_pkg`)

- **`src/CANread_node.cpp`** → executable `canread_executable`. Reads `can0`,
  decodes by CAN ID, removes a startup bias (1500-sample average), publishes the
  full sensor bundle on **`CANdata`** every 5 ms. Decoded CAN IDs:
  - `1092` right hip encoder, `1093` left hip encoder
  - motor feedback: the **older-firmware** motor replies on CAN id `0x000`, the
    **newer-firmware** motor replies on its **own** id (`0x001`/`0x002`).
    `data[0]` always holds the true motor id (1=right, 2=left) and disambiguates.
  - `5` right thigh IMU, `4` left thigh IMU, `0x448` trunk/back IMU
  - `644` foot FSRs
- **`src/motor_node.cpp`** → executable `motor_executable`. Subscribes
  **`Torque`**, packs MIT-protocol CAN frames (position ±12.5, velocity ±50,
  kp 0–500, kd 0–5, torque ±16). On startup: init CAN, enable + zero both
  motors; on shutdown: zero torque + disable.
- **`scripts/LMR_node_flag.py`** (the launched LMR) → subscribes `CANdata` +
  `WebsocketLmr`, publishes **`LMR_node`** (`LMRdata`) + `BoolArray`. Large
  flag-based FSM over the `State` enum (walking phases 1–13, sit/stand -4..-9,
  squat -10..-12, turning -1..-3, standing-still 0). `LMR_node.py` is an older
  variant.
- **`scripts/Control_node_web.py`** (the launched controller) → subscribes
  `CANdata`, `LMR_node`, `WebsocketControl`; runs per-state torque profiles
  (tanh flexion/extension, eccentric, sit/stand torque-profile lookup tables);
  publishes **`Torque`** (`Mcmd`) every 2 ms. `Control_node.py` is the
  non-websocket variant.
- **`scripts/websocket_server.py`** → asyncio `websockets` server bridging a web
  GUI to ROS. Publishes tuning (`WebsocketLmr`, `WebsocketControl`) and
  `PatientNumber`; manages the SQLite patient DB and session recordings under
  `records/`.
- **`scripts/DataGather_node.py` / `DataGather_node_w.py`** → log synchronized
  `CANdata` + `LMR_node` + `Torque` to CSV in `records/`, keyed by patient.
- **`scripts/sensors_read_simulator.py`** → replays a recorded CSV as `CANdata`
  for off-hardware testing.

### Topics

| Topic | Type | Publisher → Subscriber |
|-------|------|------------------------|
| `CANdata` | `CANrespond` | canread → control, LMR, datagather |
| `LMR_node` | `LMRdata` | LMR → control, datagather |
| `Torque` | `Mcmd` | control → motor, datagather |
| `WebsocketLmr` | `WebsocketLmr` | websocket → LMR |
| `WebsocketControl` | `WebsocketControl` | websocket → control |
| `PatientNumber` | `PatientNumber` | websocket → datagather |
| `BoolArray` | `BoolArray` | LMR (debug flags) |

Custom interfaces live in `src/tutorial_interfaces/{msg,srv}` and are registered
in that package's `CMakeLists.txt` — **add new `.msg`/`.srv` files there** or
they won't be generated.

## Conventions & gotchas

- The gait `State` enum is duplicated across `LMR_node*.py` and `Control_node*.py`.
  If you change a state value, change it in **all** of them — the controller and
  detector must agree on the integer codes.
- `motor_node.cpp`'s inter-command `sleep_for` is a tuned real-time knob (comment
  in the file: ~900 µs with FSR logging, ~1350 µs without, targeting ~240 Hz).
  Treat timing changes there as hardware-affecting.
- **Mixed motor firmware / CAN reply ids.** The two knee motors run different
  firmware: one answers on CAN id `0x000`, the other on its own id
  (`0x001`/`0x002`). Both `CANread_node.cpp` and `motor_node.cpp` accept a reply
  on `0x000` **or** on the motor's own id and use `data[0]` (the true motor id)
  to route it — do **not** narrow these filters back to `can_id == 0` only, or
  the newer-firmware motor's feedback is lost (its `motor_flag` never sets and
  the read loop can stall / the enable handshake can hang). The standalone
  `drive_motor.py` in the Pi home dir first exposed this and uses the same
  dual-id `CAN_RAW_FILTER`.
- **Clean shutdown / Ctrl-C.** The C++ nodes read CAN with a **blocking**
  `read()`, and rclcpp masks SIGINT in the executor thread — so a plain blocking
  read makes the node ignore Ctrl-C (and `ros2 launch` / `make run` then hangs).
  `motor_node` and `canread_node` avoid this by: setting `SO_RCVTIMEO` (100 ms)
  on the CAN socket, calling `rclcpp::init()` **before** their CAN handshake/bias
  loops, and gating every read loop (and `rclcpp::spin()`) on `rclcpp::ok()`.
  Keep that pattern for any new blocking CAN loop. Note `canread_node` also
  blocks its collect loop until all sensor flags are seen, so it only shuts down
  cleanly once it has reached `spin` (i.e. all sensors, including both motors,
  were streaming at least once).
- Dates in script comments use the Persian (Jalali) calendar, e.g. `1404/03/14`.
- Patient recordings and the SQLite DB in `src/my_cpp_py_pkg/records/` contain
  personal health data and are git-ignored by default.

## Keeping the two machines in sync

The laptop and Pi copies should be byte-identical in `src/`. To compare:

```bash
diff <(cd ~/ros2_ws && find src -type f -exec md5sum {} \; | sort -k2) \
     <(ssh robot-host 'cd ~/ros2_ws && find src -type f -exec md5sum {} \;' | sort -k2)
```

Only `src/` is meaningful; `build/`, `install/`, and `log/` are generated per
machine and are git-ignored.
