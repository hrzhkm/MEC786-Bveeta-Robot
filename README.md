# Bveeta Robot (MEC786)

ROS 2 Humble workspace for the Bveeta mobile robot, managed with [pixi](https://pixi.sh) (RoboStack). No system ROS install needed.

## Setup (once)

```bash
git clone https://github.com/hrzhkm/MEC786-Bveeta-Robot.git bveeta_ws
cd bveeta_ws
pixi install          # ROS 2 Humble + deps into .pixi/
pixi run deps         # fetch third-party sources listed in deps.repos
pixi run build        # colcon build
```

Robot SBC (linux-aarch64): use the lighter env with `-e robot`, e.g. `pixi run -e robot build`.

## Daily use

```bash
cd bveeta_ws
pixi shell                     # Mac. Robot: pixi shell -e robot
source install/setup.zsh       # bash: setup.bash
ros2 launch bveeta_description classic_gazebo.launch.py
```

| Command | Does |
|---|---|
| `pixi run build` | `colcon build --symlink-install` |
| `pixi run sim` | build, then Gazebo with Bveeta (Mac) |
| `pixi run rviz` | RViz (Mac) |
| `pixi run clean` | delete build/install/log |
| `pixi run deps` | fetch `deps.repos` sources into `src/` |

## Layout

```
src/        ROS 2 packages (audio_common is fetched, not committed)
scripts/    helper scripts (SLAM, nav2 pipeline, voice, MCP bridge)
config/     nav2 params, URDF
maps/       saved maps
cmake/      toolchain file pixi loads for every build
```

## Secrets

`scripts/mcp_ros_bridge.py` needs a Xiaozhi MCP token. Put it in `.env` (gitignored):

```bash
export XIAOZHI_MCP_TOKEN="..."
```

then `source .env` before running the script.

## Hardware notes

- `ydlidar_ros2_driver` needs [YDLidar-SDK](https://github.com/YDLIDAR/YDLidar-SDK) installed to `/usr/local`.
