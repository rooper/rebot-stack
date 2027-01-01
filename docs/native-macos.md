# Native macOS (no Docker)

ROS 2 Jazzy from [RoboStack](https://robostack.github.io) via [pixi](https://pixi.sh), on Apple Silicon. Docker (`./rebot up`) stays the default.

## Prerequisites

- Apple Silicon Mac, Xcode Command Line Tools (`xcode-select --install`), ~4 GB disk.
- pixi: `curl -fsSL https://pixi.sh/install.sh | sh`

## Install and run

```sh
pixi install
./rebot up sim --native      # first run builds ws/ into build-macos/, install-macos/ (pixi run build)
./rebot status --native
./rebot down --native
```

`real` works the same way (`./rebot up real --native`). The launcher runs the driver, the gamepad bridge and the tests from the pixi environment, so `host/.venv` isn't needed.

Ports (env, defaults as Docker): `REBOT_DRIVER_HTTP_PORT` 7700, `REBOT_DRIVER_UDP_PORT` 7701, `REBOT_ROSBRIDGE_PORT` 9090, `REBOT_FOXGLOVE_PORT` 8765, `REBOT_MCP_PORT` 8081. Other settings: `REBOT_GAMEPAD=0` (no gamepad bridge), `ROS_DOMAIN_ID`. Logs are in `host/logs/native/`.

## Tests

```sh
pixi run python -m pytest -q tests/test_e2e_mcp.py tests/test_e2e_teleop.py   # stack up; same REBOT_*_PORT env
```

## DDS

Cyclone DDS on loopback (`dds/cyclonedds.xml`, selected in `pixi.toml` and `stack`): no multicast, 8 KB messages, sent only to 127.0.0.1. Its sockets bind all interfaces, but with multicast off nothing else on the network discovers them. ROS 2 nodes started the usual way inside `pixi shell` pick up the same settings.

Not Fast DDS (the ROS default): on macOS, version 2.14 deadlocked in discovery when the stack's ~15 nodes started together. The affected node stopped answering services or never received `/robot_description`. Its shared-memory transport also leaves half-created segments behind when a process is killed, and every later start spins on them. Either DDS needs messages of 8 KB or less, because macOS caps UDP datagrams at 9216 bytes (`net.inet.udp.maxdgram`) and `/robot_description` is 25 KB.

The Docker stack uses the same config. Measured on an M-series 16 GB Mac, sim: 8 of 8 native starts in 5 to 8 s; the stack idles at about 0.6 cores natively and 0.7 in Docker (3.5 in Docker on Fast DDS).

## Known issues

- No RViz. Use Foxglove on `ws://127.0.0.1:8765`.
- Under heavy CPU or memory load, the teleop test's jog-distance checks can fall 10–20 % short (Docker too).
- The driver, rosbridge, Foxglove and MCP listen on 127.0.0.1. A firewall or network filter (Little Snitch, LuLu) that prompts on loopback connections can block these. Allow them for this folder's `.pixi/envs/default` binaries.
- `ros2` CLI: run it inside `pixi shell`, then `source ws/install-macos/setup.bash`.
