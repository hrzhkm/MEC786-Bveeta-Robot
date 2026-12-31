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

`pixi run build` needs YDLidar-SDK installed first: see [External dependencies](#external-dependencies).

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
| `pixi run nav` | build, then Gazebo + Nav2 + RViz + voice waypoints in one terminal (Mac) |
| `pixi run rviz` | RViz (Mac) |
| `pixi run clean` | delete build/install/log |
| `pixi run deps` | fetch `deps.repos` sources into `src/` |

### Voice navigation in one command

```bash
pixi run nav
```

1. Wait for RViz, then click **2D Pose Estimate** at the robot's pose on the map.
2. Wait for `Voice navigation ready` in the terminal.
3. Say "Go to Kitchen" (also: Home, Gallery, Wall).

Ctrl+C stops everything. The nodes are listed in `src/bveeta_description/launch/voice_nav.launch.py`.

## Assignment 1: simulation experiments

Report: `report/report.pdf`. Raw data: `results/`. Maps: `maps/museum_cartographer.*`, `maps/museum_slam_toolbox.*`.

Run every command inside `pixi shell` with `source install/setup.zsh`, from the workspace root.

```bash
# Simulator without a window (leave out gui:=false to see it)
ros2 launch bveeta_description classic_gazebo.launch.py gui:=false

# Track width calibration (argument = value used by the plugin)
python scripts/assignment1/calibrate.py 0.1786

# E2: label, speed, repeats. For the "original" rows launch with wheel_separation:=0.15323
python scripts/assignment1/square_test.py calibrated 0.1 3

# E3: record one bag, then replay it to each SLAM method (stop the simulator first)
ros2 bag record -o bags/museum_run1 /scan /odom /tf /tf_static /ground_truth
python scripts/assignment1/map_route.py
python scripts/assignment1/restamp_bag.py bags/museum_run1   # clock on replay = simulation time
python scripts/assignment1/slam_eval.py cartographer bags/museum_run1
python scripts/assignment1/slam_eval.py slam_toolbox bags/museum_run1

# E4 and E5: restart the simulator, start Nav2, then run the goals (E5: bveeta_nav2_params-inflation025.yaml,
# new simulator for each run, labels e5_run1 to e5_run3, 1 repeat)
ros2 launch nav2_bringup bringup_launch.py use_sim_time:=true use_composition:=False \
  map:=$PWD/maps/museum_slam_toolbox.yaml params_file:=$PWD/config/bveeta_nav2_params-simulation.yaml
rviz2 -d src/bveeta_description/rviz/nav.rviz
python scripts/assignment1/nav_test.py e4_inflation055 3

# Tables and figures (needs numpy scipy matplotlib pillow pyyaml), then the PDF
python scripts/assignment1/analyse.py
cd report && tectonic report.tex
```

Video of mapping and navigation: `report/video/MEC786_A1_video.mp4`.

The macOS build of `cartographer_node` aborts at start-up because it registers flags twice; `slam_eval.py` works around this with `tools/gflags_shim.cpp`.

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

## External dependencies

Things pixi does not install. Do these once per machine.

### YDLidar-SDK (needed to build `ydlidar_ros2_driver`)

Install it before `pixi run build`, or the build fails at `find_package(ydlidar_sdk)`.

```bash
git clone https://github.com/YDLIDAR/YDLidar-SDK.git ~/YDLidar-SDK
cd ~/YDLidar-SDK && mkdir build && cd build
cmake .. -DCMAKE_POLICY_VERSION_MINIMUM=3.5   # the SDK asks for CMake 2.8, which CMake 4 rejects without this
make
sudo make install                             # installs to /usr/local
```

Check: `ls /usr/local/include/ydlidar_config.h` prints the path.

### Vosk speech model (needed by `vosk_node`)

```bash
mkdir -p ~/vosk_models && cd ~/vosk_models
curl -LO https://alphacephei.com/vosk/models/vosk-model-small-en-us-0.15.zip
unzip vosk-model-small-en-us-0.15.zip
```

`stt_node` needs no manual step: it downloads its model (~50 MB) from Hugging Face on first run.

### Multilingual TTS model (needed by `tts_node`, Mac only)

`tts_node` speaks with [Scicom-intl/Multilingual-TTS-1.7B-Base](https://huggingface.co/Scicom-intl/Multilingual-TTS-1.7B-Base). Its audio decoder is a gated model, so log in once:

1. Open https://huggingface.co/neuphonic/neucodec and accept the access terms.
2. Create a read token at https://huggingface.co/settings/tokens.
3. Run `pixi run hf auth login` and paste the token.

Then run it in place of `speech_synthesis_node` (same `/speech_synthesis/text` topic):

```bash
ros2 run speech_synthesis tts_node --ros-args -p speaker:=husein
```

First run downloads ~7 GB. On an M3 it takes about 10 seconds to generate one short sentence, so `pixi run nav` still uses the instant macOS `say` voice.

### Adding another third-party ROS package

1. Add it to `deps.repos` (name, git url, pinned commit), like the `audio_common` entry.
2. Add `src/<name>/` to `.gitignore`.
3. Run `pixi run deps`, then `pixi run build`.
