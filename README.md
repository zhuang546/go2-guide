# Go2 Guide: A Robotic Guide Dog Prototype

Go2 Guide turns a [Unitree Go2](https://www.unitree.com/go2) quadruped robot into a guide dog prototype. You tell the robot where you want to go, it confirms the destination, and then it walks there, avoiding obstacles and announcing turns, pauses, and arrival by voice.

A team of four built it for a Physical AI course hackathon. Guide dogs are in short supply, costly to train, and need daily care, so the project explores how voice interaction and autonomous walking could help people with visual impairments over short distances.

![Concept illustration: a person with a visual impairment holds the Go2's leash and follows it through a subway station](docs/images/go2-guide-concept.png)

*Concept illustration. The actual demo runs in a classroom.*

> [!WARNING]
> This is a course prototype, not an assistive device. Do not rely on it to guide a person with a visual impairment. Always have someone ready to stop the robot with the remote control.

## What it does

1. **Wake:** Say "Hey Jarvis" or "Alexa".
2. **Choose a destination:** Say, in Japanese, 「トイレに行きたい」 ("I want to go to the restroom"). The robot asks you to confirm before it moves.
3. **Walk:** The robot plans a route, walks it, and announces directions such as 「左に曲がります」 ("Turning left").
4. **Handle obstacles:** It goes around desks and other objects. If the way is blocked, it waits or takes a detour.
5. **Arrive:** It stops and says 「目的地に到着しました」 ("We have arrived").

The dialogue and announcements are in Japanese. The only destination registered for voice requests is the restroom (トイレ), which stands for floor mat `J23` in the demo classroom.

## How it works

```mermaid
flowchart LR
    Mic["PC microphone<br>(browser)"] --> Dialogue["Voice dialogue<br>wake word, STT, LLM, TTS"]
    Dialogue -->|destination| Engine["Driving engine<br>obstacle memory, planning, following"]
    LiDAR["Go2 LiDAR and odometry"] --> Engine
    Engine -->|velocity| Go2["Go2 Sport API"]
    Engine -->|state and route| Guide["Guidance<br>directions and obstacle messages"]
    Camera["Go2 front camera"] --> YOLO["YOLO11n-seg"] --> Guide
    Dialogue --> Speaker["Go2 speaker"]
    Guide --> Speaker
```

| Part | Approach |
|---|---|
| Map | The classroom floor is a grid of 14 × 27 mats (0.5 m each), named `A01` to `N27`. The map holds only the room boundary. Desks are detected while walking. |
| Localization | A known starting mat and heading, then Go2 odometry. There is no map-based correction. |
| Obstacle memory | LiDAR points are accumulated over several seconds, because a single scan is sparse. |
| Planning | Dijkstra's algorithm on a 5 cm grid, recalculated about every 0.4 s. |
| Motion | Up to 0.45 m/s forward and 0.9 rad/s turning. Before each command, the engine checks the robot's outline against nearby obstacles. |
| Camera | YOLO detects people so that the announcement fits the situation. Stopping and avoidance use LiDAR only. |
| Speech | openWakeWord on the PC. Speech recognition, the language model, and speech synthesis run through OpenRouter. |

The driving engine replaced Nav2 as the default because Nav2 kept losing obstacles between the sparse scans, which made the robot turn back and forth. Nav2 is still available with `GO2_NAV_ENGINE=nav2`. See the [driving engine notes](navigation/docs/local_nav.md) (Japanese) for details.

## Requirements

- Unitree Go2 EDU, connected to the PC by Ethernet
- Ubuntu 22.04 with [ROS 2 Humble](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html)
- Chrome or Edge, and a microphone on the PC
- Internet access and an [OpenRouter](https://openrouter.ai/) API key for the voice dialogue
- The Go2's AES key for the WebRTC audio connection

For other setups, see the guides for [Docker on Ubuntu 24.04](scripts/classroom/README.md) (Korean) and [Windows 11 with WSL2](scripts/windows/README_ja.md) (Japanese).

## Setup

```bash
git clone https://github.com/zhuang546/go2-guide.git
cd go2-guide
bash scripts/setup_once.sh
```

The script installs the missing packages, builds `unitree_ros2` and the workspace, creates a Python environment, and downloads the YOLO weights. It also creates two local settings files, which Git ignores:

| File | What to fill in |
|---|---|
| `interaction/go2_voice/.env` | `UNITREE_ROBOT_IP`, `UNITREE_AES_128_KEY`, `OPENROUTER_API_KEY` |
| `scripts/go2_local.env` | `GO2_NETWORK_INTERFACE`, the network interface connected to the Go2. If empty, the interface with a `192.168.123.x` address is used. |

After adding the keys, run `setup_once.sh` again to generate the announcement audio. It skips the steps that are already done.

## Run the demo

**Before you start**

- Place the robot at the center of the starting mat, facing the direction given by `--start-yaw` (`0` = right on the map, `90` = up). A heading error of 1° shifts the robot about 12 cm sideways after 7 m.
- Keep people and objects at least 0.5 m away from the robot.
- Close the Unitree phone app. The Go2 accepts only one WebRTC connection at a time.

**Choose the destination by voice**

```bash
bash scripts/run_guide.sh E03 --start-yaw 90
```

Open `http://127.0.0.1:8765` in Chrome or Edge, click 「マイクを有効にする」 (enable microphone), and say "Hey Jarvis". You can also type a request on the page, or type a mat name such as `J23` in the terminal.

**Go straight to a mat**

```bash
bash scripts/run_guide.sh E03 J23 --start-yaw 90
```

**Useful options**

| Option | Effect |
|---|---|
| `--plan-only` | Plans and displays the route without moving the robot |
| `--voice go2\|local\|none` | Plays announcements on the Go2, on the PC, or not at all |
| `--no-rviz` | Does not open RViz |
| `--dry-run` | Only prints the command that would run |

Press `Ctrl+C` to stop the robot and exit. To add destinations, edit [`integration/guide_places.json`](integration/guide_places.json).

## Current status and limitations

In the final classroom tests on December 23, 2026, the robot completed three of four runs to `J23`, starting from `E03` or `F03`. The other run was canceled partway. The main known issues are:

- **Late or mismatched guidance:** Announcements can lag behind the robot's movement, especially when it changes direction often.
- **People crossing:** The engine treats legs like any other obstacle, so the robot may try to go around a person instead of waiting.
- **Unsteady avoidance:** In tight spaces, the robot may turn repeatedly or wait a long time.
- **Arrival offset:** Odometry errors build up over distance. If the destination looks occupied, the robot also counts as arrived within 0.85 m of it.
- **Speech recognition:** Background noise or unclear pronunciation can stall the dialogue.

## Repository structure

```text
go2-guide/
├── interaction/    Voice dialogue and Go2 audio
├── integration/    Links the dialogue and announcements to navigation
├── navigation/     ROS 2 workspace, simulation, and navigation docs
│   └── ros2_ws/src/
│       ├── go2_guide/            Single-command launcher
│       ├── go2_mat_navigation/   Mat map, driving engine, robot commands
│       └── go2_perception/       Camera, YOLO, and guidance messages
├── scripts/        Setup and launch scripts
└── docs/           Project overview and contribution guide
```

## Development

The following tests need neither a robot nor a running ROS system:

```bash
source navigation/.venv/bin/activate
python -m pytest integration/tests interaction/LLM
(cd navigation/ros2_ws/src/go2_mat_navigation && python -m unittest test_local_nav test_mat_navigation test_mat_layout)
```

You can also try the driving engine in simulation. This example runs 12 generated classrooms with a person crossing:

```bash
OMP_NUM_THREADS=1 python navigation/sim/fast.py --kind stagger --seeds 0-11 --crossing
```

## Documentation

- [Project overview](docs/other%20languages/PROJECT_OVERVIEW_en.md): the original concept and interaction design, which differ in places from the final demo
- [Contributing guide](docs/other%20languages/CONTRIBUTING_en.md)
- [Launcher options and behavior](navigation/ros2_ws/src/go2_guide/README.md) (Japanese)
- [Driving engine, logs, and tuning](navigation/docs/local_nav.md) (Japanese)
- [Voice integration](integration/README.md) (Japanese)
