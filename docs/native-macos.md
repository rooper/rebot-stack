# Native macOS (no Docker)

ROS 2 Jazzy from [RoboStack](https://robostack.github.io) via [pixi](https://pixi.sh), on Apple Silicon. Docker (`./rebot up`) stays the default.

## Prerequisites

- Apple Silicon Mac, Xcode Command Line Tools (`xcode-select --install`), ~4 GB disk.
- pixi: `curl -fsSL https://pixi.sh/install.sh | sh`

## Install and run

```sh
pixi install
./rebot up sim --native      # first run builds ws/ (pixi run build)
./rebot status --native
./rebot down --native
```

`real` works the same way (`./rebot up real --native`). The launcher runs the driver, the gamepad bridge and the tests from the pixi environment, so `host/.venv` isn't needed.

Ports (env, defaults as Docker): `REBOT_DRIVER_HTTP_PORT` 7700, `REBOT_DRIVER_UDP_PORT` 7701, `REBOT_ROSBRIDGE_PORT` 9090, `REBOT_FOXGLOVE_PORT` 8765, `REBOT_MCP_PORT` 8081. Other settings: `REBOT_GAMEPAD=0` (no gamepad bridge), `ROS_DOMAIN_ID`. Logs are in `host/logs/native/`.

## Tests

```sh
pixi run python -m pytest -q tests/test_e2e_mcp.py tests/test_e2e_teleop.py   # stack up; same REBOT_*_PORT env
```

## Known issues

- No RViz. Use Foxglove on `ws://127.0.0.1:8765`.
- Sometimes `ros2_control_node` never receives `/robot_description`, and `up` fails with a message saying so. Run `down`, then `up` again. On a memory-starved 16 GB Mac (swap nearly full) it hit 0 of 6 to 5 of 8 starts. It happened with Fast DDS over shared memory, Fast DDS over UDP, and Cyclone DDS alike.
- Under heavy CPU or memory load, the teleop test's jog-distance checks can fall 10–20 % short.
- DDS uses shared memory only (`FASTDDS_BUILTIN_TRANSPORTS=SHM`, set in `pixi.toml`) and opens no network sockets. The driver, rosbridge, Foxglove and MCP listen on 127.0.0.1. A firewall or network filter (Little Snitch, LuLu) that prompts on loopback connections can block these. Allow them for this folder's `.pixi/envs/default` binaries.
- `ros2` CLI: run it inside `pixi shell`, then `source ws/install/setup.bash`. `RTPS_TRANSPORT_SHM ... open_and_lock_file failed` lines are harmless. `fastdds shm clean` removes stale segments left by killed processes.
