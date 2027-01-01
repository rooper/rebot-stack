# rebot-stack

[![ci](https://github.com/rooper/rebot-stack/actions/workflows/ci.yml/badge.svg)](https://github.com/rooper/rebot-stack/actions/workflows/ci.yml)

ROS 2 control stack for the Seeed reBot Arm B601-DM (Damiao motors). Gamepad jogging, MoveIt planning, and an MCP server so AI agents can use the arm safely.

```
 Host (Mac or Linux)                            Docker: ROS 2 Jazzy
 ┌───────────────────────────┐   UDP 250 Hz    ┌─────────────────────────────────────┐
 │ rebot-driver               │◄──────────────►│ ros2_control (rebot_hardware plugin) │
 │  motorbridge → USB-CAN     │   HTTP 7700     │  joint_trajectory_controller ×2      │
 │  MIT + gravity feedforward │◄──────────────►│ MoveIt move_group (OMPL, Pilz LIN)   │
 │  safety state machine      │                 │ MoveIt Servo ◄── joy_teleop          │
 └───────────────────────────┘                 │ rebot manager (enable/park/clear)    │
 gamepad_bridge.py ── rosbridge 9090 ─────────►│ MCP server :8081   RViz (noVNC :6080) │
                                                └─────────────────────────────────────┘
```

The driver runs natively because Docker on macOS can't reach USB fast enough (serial through Docker: 18 ms median, 50 ms p95; native: 2.7 ms).

## Run

```sh
./rebot up real      # real arm (24 V on, USB-CAN plugged in); or: sim (simulated arm), mock (ROS only)
./rebot status
./rebot down         # parks the arm (home, then torque off), then stops everything
```

- Linux and macOS (Docker Desktop). CI runs the whole stack against the simulated arm on every push.
- No Docker on an Apple Silicon Mac: `pixi install && ./rebot up sim --native` ([docs/native-macos.md](docs/native-macos.md))
- RViz: `./rebot up real --rviz`, then http://127.0.0.1:6080/vnc.html?autoconnect=1&resize=remote (off by default: ~2 CPU cores)
- USB-CAN adapter: found automatically; with several USB serial devices set `REBOT_PORT=/dev/...`
- Per-setup values (table height, fitted tool): `cp site.env.example site.env`, or `./rebot touch-table`
- End tool: `REBOT_TOOL=gripper` (default) or `phone` (phone holder, no gripper motor; needs its measured geometry) in `site.env`
- Agents: `claude mcp add --transport http rebot http://127.0.0.1:8081/mcp`
- Logs: `host/logs/` (driver events, `run/*.out`) and `logs/` (ROS, MCP audit)

`up` starts the host driver, the ROS container and the gamepad bridge. It reports ready only once MCP sees live joint states. `down` won't stop a driver that is holding the arm in a fault. It tells you what to do instead.

## Gamepad

Hold **LB** to move; release and the arm holds. Press LB + A first: at home the arm is folded against its joint limits. A blocked jog makes the controller rumble. **Y** switches between the two modes.

**Top-down (default, pick and place)**: the gripper stays pointing straight down.

| Input | Action |
|---|---|
| LB + A | hover pose: gripper down, 12 cm over the table |
| LB + left stick | move over the table |
| LB + right stick ↕ / ↔ | down-up / turn the gripper |
| LB + RB + sticks | slow, for lining up |
| A | open / close the gripper |

Going down, the fingertips stop about 4 mm above the table (other tools: 35 mm); up and sideways always work. Reach pointing down: 10–44 cm from the base, up to about 10 cm high (16 cm mid-range).

**Free (6-DOF)**

| Input | Action |
|---|---|
| LB + A | ready pose |
| LB + left stick | move horizontally |
| LB + right stick ↕ / ↔ | up-down / yaw |
| LB + RB + sticks | tilt (roll, pitch) |
| LB + D-pad | wrist roll / pitch |
| X | base / tool frame |

**Both**

| Input | Action |
|---|---|
| RT / LT | close / open gripper gradually |
| B | stop and hold |
| LB + Y | home |
| hold Start 1 s | enable |
| hold Back 1 s | park (wrist, then arm, home; torque off) |

## Agent tools (MCP)

`get_state`, `enable`, `park`, `stop`, `clear_fault`, `move_to_pose`, `move_relative`, `move_joints`, `go_to_named_pose` (home, ready, hover), `plan`, `add_box`, `remove_object`, `list_objects`; with the gripper fitted also `gripper`, `pick`, `place`.

Every motion is collision-checked by MoveIt against the arm, a floor at the base plane, and any added boxes. Policy limits (in `rebot_mcp/safety.py`, overridable as ROS parameters): a TCP workspace box, a speed cap of 0.5, at most 0.4 m / 1.6 rad per relative move, and gripper width 0–0.08 m. Every call is logged to `logs/mcp_audit.jsonl`.

Frames: `base_link`, with +X forward, +Y left, +Z up. `tool_tcp` is the tool point: between the fingertips for the gripper, the camera for the phone holder. Its +Z is the approach (view) direction.

## Safety model

| Situation | Behaviour |
|---|---|
| Release dead-man, client crashes, ROS stops | driver decelerates and **holds** (torque on) |
| Following error > 0.25 rad (collision, jam) | FAULT: hold where it is; `clear` to resume |
| Motor silent, fault code, > 70 °C | FAULT: other joints hold |
| Pose drifts > 0.1 rad while enabling | FAULT: hold (gravity model or gains wrong) |
| Setpoint stream that doesn't start at the arm | refused; controllers resync from the current pose |
| Operator holds LB (or Start/Back) on the gamepad | any agent motion stops; agent commands are refused until the pad has been released for 3 s |
| Disable away from home | refused: use `park`, or `force` while supporting the arm |
| Driver process stalls > 1 s or dies | motors' own CAN timeout (set to 1 s on connect) trips and **the arm goes limp**. This is the one unprotected case. Shorter stalls hold (0.8 s tested on the real arm). |

Torque is only cut by `park` (at home) or an explicit disable. The driver keeps the Mac awake while it runs. Only one program may own the bus; a lock file enforces this.

## Packages

| Path | What |
|---|---|
| `host/rebot_driver` | real-time driver: motorbridge backend, simulator, safety state machine, UDP/HTTP API |
| `host/tools/fake_damiao_bridge.py` | fake Damiao USB-CAN adapter on a pty; motorbridge talks to simulated motors |
| `host/gamepad_bridge.py` | SDL gamepad → `/joy` via rosbridge |
| `ws/src/rebot_hardware` | ros2_control `SystemInterface` that streams to the driver over UDP |
| `ws/src/rebot_b601_description` | URDF + meshes (Seeed, CERN-OHL-W-2.0) and ros2_control xacro |
| `ws/src/rebot_b601_moveit_config` | SRDF, kinematics, limits, controllers, Servo |
| `ws/src/rebot_b601_bringup` | launch, arm manager, gamepad teleop, RViz config |
| `ws/src/rebot_mcp` | MCP server and safety policy |

## Acceptance test (real arm, person present)

```sh
./rebot up real
host/.venv/bin/python tests/acceptance.py      # pauses before each step; Ctrl-C parks
```

Checks: preflight, enable and hold, per-joint moves, straight-line moves, gripper, park. Each step prints PASS or FAIL with measurements.

## Tests

```sh
cd host && .venv/bin/python -m pytest -q tests                         # driver vs simulated arm
docker run --rm -v $PWD/..:/stack -w /stack/host rebot-ros:jazzy \
  python3 -m pytest -q tests/test_motorbridge_fake.py                  # real motorbridge vs fake adapter
host/.venv/bin/python -m pytest -q tests/test_e2e_mcp.py tests/test_e2e_teleop.py   # stack up; REBOT_TOOL as the stack
```

## Setup

```sh
./stack image && ./stack build
cd host && uv venv -p 3.12 .venv && uv pip install -p .venv/bin/python motorbridge==0.6.1 pin numpy pyyaml pygame-ce roslibpy "mcp>=2" pytest
```

## License

Apache-2.0, except `ws/src/rebot_b601_description` (Seeed Studio's model, CERN-OHL-W-2.0).
