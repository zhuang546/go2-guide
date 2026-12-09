# 수업용 머신(Ubuntu 24.04, x86_64)에서 Docker로 실행하기

ROS 2 Humble은 Ubuntu 22.04용만 있어서 24.04 머신에는 직접 설치할 수 없습니다. 이 폴더의 스크립트는 다음을 Docker 이미지 하나에 넣습니다.

- Ubuntu 22.04
- ROS 2 Humble 본체
- Nav2, RViz2, CycloneDDS
- unitree_ros2
- Python 라이브러리

버전은 개발에 쓴 맥북 환경과 같게 고정했습니다.

- ROS: snapshot `2026-11-16`
- Python: `requirements.lock`
- unitree_ros2: 커밋 `668d1ec`

**머신에는 ROS를 설치하지 않습니다.** 머신에서 할 일은 Docker 설치, LAN 어댑터 IP 설정, RViz 창 표시 허용, 이렇게 셋입니다. RViz 창 표시 허용은 4번 스크립트가 자동으로 합니다.

## 순서

| 순서 | 명령 | 언제 | sudo |
|---|---|---|---|
| 0 | 레포 clone과 `.env` 작성 | 처음 1번 (이미 함) | — |
| 1 | `bash scripts/classroom/1_install_docker.sh` → **로그아웃·로그인** | 처음 1번 | 필요 |
| 2 | `bash scripts/classroom/2_setup_nic.sh` | 처음 1번 (LAN 어댑터를 바꾸면 다시) | 필요 |
| 3 | `bash scripts/classroom/3_build_image.sh` | 처음 1번 (`Dockerfile`이나 `requirements.lock`이 바뀌면 다시) | 불필요 |
| 4 | `bash scripts/classroom/4_run_guide.sh <출발> <도착> [옵션]` | **시연할 때마다** | 불필요 |

모든 명령은 머신에서 연 터미널(컨테이너 밖)의 레포 폴더에서 실행합니다. 컨테이너는 4번과 `shell.sh`가 알아서 띄우고 끝나면 지웁니다.

### 0) 준비 (이미 한 것)
```bash
git clone https://github.com/zhuang546/go2-guide.git && cd go2-guide
```
아래 세 파일을 준비해 둡니다. 모두 Git에 올라가지 않습니다.
- `interaction/go2_voice/.env`: `UNITREE_ROBOT_IP`, `UNITREE_AES_128_KEY`, `OPENROUTER_API_KEY` 등
- `interaction/LLM/.env`: 음성 대화 데모를 쓸 때
- `scripts/go2_local.env`: `GO2_NETWORK_INTERFACE=<LAN 어댑터의 NIC 이름>`. 이름은 `ip -br link`로 확인합니다. USB-LAN이면 보통 `enx…`, 내장 LAN이면 `enp…`입니다.

코드를 받은 뒤에는 늘 `git pull`로 최신으로 맞춥니다.

### 1) Docker 설치
```bash
bash scripts/classroom/1_install_docker.sh
```
- Docker 공식 저장소에서 Docker Engine을 설치합니다. 이미 있으면 건너뜁니다.
- 내 계정을 `docker` 그룹에 넣고, RViz 창 표시에 쓰는 `xhost`를 설치합니다.
- **끝나면 로그아웃한 뒤 다시 로그인합니다.** 그래야 `sudo` 없이 `docker`를 쓸 수 있습니다. 확인은 `docker info`로 합니다.
- 오늘 직접 만든 `ros2-humble` 컨테이너는 쓰지 않으니 지워도 됩니다: `sudo docker rm -f ros2-humble`.

### 2) LAN 어댑터에 Go2용 IP 고정
LAN 케이블로 Go2와 연결한 상태에서 실행합니다.
```bash
bash scripts/classroom/2_setup_nic.sh
ip -br addr                    # 해당 NIC 줄에 192.168.123.222/24 가 보이면 OK
ping -c 3 192.168.123.161      # Go2가 응답하면 OK
```
- `scripts/go2_local.env`의 NIC에 NetworkManager 연결 프로필 `go2-lan`(192.168.123.222/24 고정)을 만들고 활성화합니다.
- 재부팅이나 케이블을 다시 꽂은 뒤에도 자동으로 적용됩니다.
- 인터넷 경로는 이 NIC로 보내지 않으므로 Wi-Fi 인터넷은 그대로 쓸 수 있습니다.
- `ip -br addr`에서 NIC 오른쪽에 `fe80::…`만 보이는 것은 IPv4가 없는 상태입니다. 이 상태로는 Go2와 통신할 수 없습니다.
- 되돌리려면 `sudo nmcli connection delete go2-lan`을 실행합니다.

### 3) 이미지 만들기 (10~20분, 인터넷 필요)
```bash
bash scripts/classroom/3_build_image.sh
```
- `go2-guide:humble` 이미지를 만듭니다.
- 레포 코드는 이미지에 넣지 않으므로, `git pull`로 코드만 바뀐 경우에는 다시 만들 필요가 없습니다.

### 4) 실행 (매번)
```bash
bash scripts/classroom/4_run_guide.sh G07 G03 --plan-only   # 경로 계산과 RViz만 (기체는 움직이지 않음)
bash scripts/classroom/4_run_guide.sh G07 G03 --speed 0.3   # 실제 주행 (리모컨으로 멈출 사람 배치)
```
옵션은 `scripts/run_guide.sh`와 같습니다(`--help`). 종료는 Ctrl+C입니다. 실행하면 다음을 자동으로 합니다.
1. NIC에 192.168.123.x 주소가 있는지 확인합니다. 없으면 2번을 하라고 안내합니다.
2. `xhost +local:`로 RViz 창 표시를 허용합니다.
3. 레포 폴더를 컨테이너의 `/workspace`로 연결하고, 컨테이너 안에서 `scripts/run_guide.sh`를 실행합니다.
4. 필요한 패키지를 빌드하고, Go2에 ping과 음성 접속구를 확인하고, 음성 WAV가 없으면 만든 뒤 출발합니다.

빌드 결과는 `navigation/.docker_colcon/`에 생깁니다. 파일은 내 계정 소유입니다.

## 그 밖에
- **컨테이너 안에서 직접 명령을 쓰고 싶을 때:** `bash scripts/classroom/shell.sh`를 실행합니다. ROS 환경이 읽힌 bash가 열립니다. 예:
  ```bash
  ros2 topic list
  python -m pytest -q integration/tests
  (cd navigation/ros2_ws/src/go2_perception && python -m pytest -q test)
  (cd navigation/ros2_ws/src/go2_mat_navigation && python -m pytest -q test_mat_navigation.py)
  ```
- **RViz 창이 안 뜨거나 화면이 깨질 때:** `GO2_SOFTWARE_GL=1 bash scripts/classroom/4_run_guide.sh ...`로 그래픽 카드 대신 CPU로 그립니다.
- **SSH로 접속한 터미널에서는 RViz 창이 뜨지 않습니다.** 머신 화면에서 연 터미널에서 실행합니다.
- **IP를 바꾸고 싶을 때:** `GO2_PC_IP=192.168.123.50 bash scripts/classroom/2_setup_nic.sh`
- **PC와 Go2의 시계는 맞추지 않아도 됩니다.** `go2_restamp.py`가 Go2의 시각을 PC 시계로 고칩니다.
- **이 머신에 직접 만든 것들은 컨테이너가 쓰지 않습니다.** `setup_once.sh`로 만든 `navigation/.venv`와 `navigation/ros2_ws/build`, `navigation/ros2_ws/install`이 해당합니다. 지우지 않아도 됩니다.
- **버전을 바꿀 때 (맥북에서):** 동작을 확인한 뒤 다음 순서로 진행합니다.
  1. `uv pip freeze --python navigation/.venv/bin/python`의 결과로 `requirements.lock`을 갱신합니다. 맨 위 설명에 적힌 제외 항목은 빼고 넣습니다.
  2. 수업용 머신에서 3번을 다시 실행합니다.
