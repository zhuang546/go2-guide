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
| 3 | `docker load -i <외장 SSD>/go2-guide-humble-amd64.tar.gz` (미리 빌드한 이미지)<br>또는 `bash scripts/classroom/3_build_image.sh` (그 자리에서 빌드) | 처음 1번 (`Dockerfile`이나 `requirements.lock`이 바뀌면 다시) | 불필요 |
| 4 | `bash scripts/classroom/4_run_guide.sh <출발> [<도착>] [옵션]` (도착을 생략하면 음성 대화 모드) | **시연할 때마다** | 불필요 |
| 5 | `bash scripts/classroom/5_add_wakeword.sh` (호출어 「Hey Jarvis」를 쓸 때) | 이미지를 준비(3번)한 뒤 1번 | 불필요 |

모든 명령은 머신에서 연 터미널(컨테이너 밖)의 레포 폴더에서 실행합니다. 컨테이너는 4번과 `shell.sh`가 알아서 띄우고 끝나면 지웁니다.

### 0) 준비 (이미 한 것)
```bash
git clone https://github.com/zhuang546/go2-guide.git && cd go2-guide
```
아래 세 파일을 준비해 둡니다. 모두 Git에 올라가지 않습니다.
- `interaction/go2_voice/.env`: `UNITREE_ROBOT_IP`, `UNITREE_AES_128_KEY`, `OPENROUTER_API_KEY` 등
- `interaction/LLM/.env`: 음성 대화의 설정(`WAKE_MODEL` 등)을 바꿀 때. `OPENROUTER_API_KEY`는 이 파일과 위 파일 중 한 곳에만 있어도 됩니다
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
- **NIC 이름을 잘못 적었을 때의 보호:**
  - Wi-Fi 어댑터면 바로 중지합니다.
  - 지금 인터넷에 쓰이는 NIC(머신 본체의 유선 랜 등)면 경고하고, `YES`를 직접 입력해야 진행합니다. 바꾸면 그 NIC의 인터넷이 끊기기 때문입니다. `--yes`로 실행하면 이 경우 진행하지 않습니다.
- 되돌리려면 `sudo nmcli connection delete go2-lan`을 실행합니다.

### 3) 이미지 준비
4번은 `go2-guide:humble`이라는 이름의 이미지를 씁니다. 아래 A나 B 중 하나로 준비합니다.
레포 코드는 이미지에 넣지 않으므로, `git pull`로 코드만 바뀐 경우에는 다시 준비할 필요가 없습니다.

#### A. 미리 빌드한 이미지 불러오기 (권장, 몇 분, 인터넷 불필요)
맥북에서 amd64용으로 빌드해 `docker save`한 파일(아래 "미리 빌드해 가져가는 방법")을 외장 SSD로 가져와 불러옵니다.
```bash
df -h ~                                                            # 여유 공간 확인 (파일 크기의 3배 정도 권장)
cp /media/$USER/<SSD 이름>/go2-guide-humble-amd64.tar.gz ~/          # SSD에서 바로 불러와도 되지만, 복사하면 SSD를 빨리 뺄 수 있음
docker load -i ~/go2-guide-humble-amd64.tar.gz                     # gzip 압축 파일도 그대로 불러옴
docker image inspect go2-guide:humble --format '{{.Os}}/{{.Architecture}}'   # linux/amd64 이면 OK
```
- `Loaded image: go2-guide:humble`이 나오면 성공입니다. 다른 이름으로 나오면 `docker tag <나온 이름> go2-guide:humble`로 이름을 맞춥니다.
- `linux/arm64`가 나오면 맥북에서 `--platform linux/amd64` 없이 빌드한 이미지입니다. 이 머신에서는 실행되지 않으므로 B로 빌드합니다.
- 불러온 뒤 복사한 파일은 지워도 됩니다: `rm ~/go2-guide-humble-amd64.tar.gz`

#### B. 이 머신에서 빌드하기 (10~20분, 인터넷 필요, A가 안 될 때의 예비안)
```bash
bash scripts/classroom/3_build_image.sh
```

### 4) 실행 (매번)
이 머신에는 ROS 2가 없으므로 `scripts/run_guide.sh`를 직접 실행하지 않습니다(`ros2`가 없다는 오류가 납니다). 항상 4번 스크립트로 실행하면, 같은 인자를 컨테이너 안의 `scripts/run_guide.sh`에 넘깁니다.
```bash
bash scripts/classroom/4_run_guide.sh D10 --dry-run         # Go2 없이: 빌드하고 실행할 명령만 표시
bash scripts/classroom/4_run_guide.sh D10 --plan-only       # Go2 연결 필요: 음성 대화로 행선지를 정하고 경로 계산과 RViz만 (기체는 움직이지 않음)
bash scripts/classroom/4_run_guide.sh D10                   # 음성 대화 모드로 실제 주행 (리모컨으로 멈출 사람 배치)
bash scripts/classroom/4_run_guide.sh D10 J23               # 대화 없이 D10에서 J23으로 바로 주행
```
- **`--plan-only`도 Go2가 연결되어 있어야 합니다.** 기체는 움직이지 않지만, Go2의 LiDAR와 위치 정보로 경로를 계산하고 실행 전에 Go2에 ping을 보냅니다.
- **Go2 없이 확인할 수 있는 것:**
  - `--dry-run`: 컨테이너가 뜨는지, 패키지가 빌드되는지, 실행 명령이 올바른지 확인합니다. LAN 어댑터가 없어도 됩니다.
    - 도착을 생략한 `--dry-run`도 OpenRouter 키, 안내 음성 WAV, `interaction/go2_voice/.env`를 먼저 확인합니다. 아직 준비 전이면 `--voice none`을 붙입니다(`D10 --dry-run --voice none`).
  - `shell.sh`에서 테스트 실행(아래 "그 밖에" 참고).

#### 음성 대화 모드 (도착을 생략했을 때)
출발 매트에서 대기하다가, 음성 대화로 행선지를 정해 안내하고, 도착하면 다시 대기로 돌아갑니다(여러 번 반복 가능).
1. 터미널에 `音声対話を始めます…「…」で呼びかけます。`가 나오면, **이 머신의 Chrome이나 Edge**에서 `http://127.0.0.1:8765`를 열고 「マイクを有効にする」를 눌러 마이크를 허용합니다. 컨테이너는 호스트 네트워크로 실행되므로 이 주소로 바로 열립니다.
2. 터미널의 「…」 안에 나온 호출어를 말합니다.
   - **5번을 했으면** 「Hey Jarvis」나 「Alexa」입니다. 터미널에 `呼びかけの検出: openWakeWord（hey_jarvis、alexa）`가 나옵니다.
   - **5번을 하지 않았으면** 이미지에 openWakeWord가 없으므로, 음성 인식 결과의 글자로 「ロボット」「ハロー、ロボット」를 판정합니다. 터미널에 `呼びかけの検出: 音声認識`이 나오고, 대기 중에 들린 말도 OpenRouter로 보내 글자로 바꿉니다.
   - 이때 함께 나오는 「`bash scripts/setup_once.sh`를 실행하라」는 안내는 무시합니다(이 머신에서는 5번으로 설치합니다).
3. 일본어로 행선지를 말하고(예: 「トイレに行きたいです」), Go2가 되물으면 「はい」로 확정합니다. 행선지 목록은 `integration/guide_places.json`입니다(현재 「トイレ」=J23).
- **마이크는 이 PC의 마이크입니다(Go2의 마이크가 아님).** 데스크톱이면 USB 마이크나 헤드셋을 연결합니다. 소리는 Go2 스피커로 나옵니다.
- OpenRouter 키가 꼭 필요합니다(음성 인식, 대화, 응답 음성 생성).
- 터미널에서도 조작할 수 있습니다: `J23`처럼 매트 번호를 입력하면 바로 주행, `停止`는 정지, `終了`는 종료입니다. 화면의 「案内を中止する」로도 멈춥니다.
- `--voice none`을 붙이면 음성 대화 없이 터미널 입력만으로 행선지를 받습니다.

옵션은 `scripts/run_guide.sh`와 같습니다(`--help`). 실행하면 다음을 자동으로 합니다.
1. NIC에 192.168.123.x 주소가 있는지 확인합니다. 없으면 2번을 하라고 안내합니다(`--dry-run`, `--help`일 때는 확인하지 않음).
2. 이전 실행의 컨테이너 `go2-guide`가 남아 있는지 확인합니다(아래 "끝내는 방법" 참고).
3. `xhost +local:`로 RViz 창 표시를 허용합니다.
4. 레포 폴더를 컨테이너의 `/workspace`로 연결하고, 컨테이너 안에서 `scripts/run_guide.sh`를 실행합니다.
5. 필요한 패키지를 빌드하고, Go2에 ping과 음성 접속구를 확인하고, 음성 WAV가 없으면 만든 뒤 출발합니다.

#### 끝내는 방법
- **Ctrl+C로 끝내 주세요.** 안내 프로그램이 로봇을 멈추고 Go2 설정을 되돌린 뒤 컨테이너가 지워집니다.
- **실수로 터미널 창을 닫았을 때:** 스크립트가 컨테이너에 Ctrl+C와 같은 신호를 보내 같은 방식으로 끝냅니다. 15초 안에 끝나지 않으면 강제로 멈춥니다. 그래도 **로봇은 리모컨으로 먼저 멈춰 주세요.**
- **다음 실행 때 「컨테이너 go2-guide가 아직 실행 중」이 나오면:** 이전 실행이 아직 살아 있는 것입니다. 로봇을 리모컨으로 멈추고 다음을 실행한 뒤 다시 시작합니다.
  ```bash
  docker kill --signal INT go2-guide   # 정상 종료 (로봇 정지, 설정 복원)
  docker rm -f go2-guide               # 15초쯤 지나도 남아 있으면
  ```

빌드 결과는 `navigation/.docker_colcon/`에 생깁니다. 파일은 내 계정 소유입니다.

### 5) 호출어 openWakeWord 추가 (「Hey Jarvis」를 쓸 때, 처음 1번)
이미지에는 openWakeWord가 들어 있지 않습니다. 다시 빌드하지 않고, 컨테이너 안에서 설치한 결과를 같은 이름의 이미지(`go2-guide:humble`)로 저장합니다(`docker commit`).
```bash
bash scripts/classroom/5_add_wakeword.sh                      # A. 이 머신에서 인터넷으로 받기 (약 100MB, 1~2분)
bash scripts/classroom/5_add_wakeword.sh --from <폴더>         # B. 미리 받은 폴더에서 설치 (인터넷 불필요)
```
- B의 폴더는 인터넷이 되는 PC(맥 등)에서 `bash scripts/classroom/5_add_wakeword.sh --download <폴더>`로 만들어 외장 SSD로 가져옵니다(Docker 불필요, `python3`의 pip와 `curl`만 필요).
- 설치는 **이미지 안**(`/opt/go2venv`)에 들어갑니다. 그래서 이후에 `git checkout`으로 다른 브랜치로 바꿔도 그대로 쓰입니다.
- 이미 설치되어 있으면 아무것도 하지 않고 끝납니다. 끝날 때 일반 사용자, 인터넷 없음 조건으로 호출어 모델을 불러 보고 확인합니다.
- 원래 이미지는 `go2-guide:humble-before-wakeword`로 남깁니다. 되돌리려면 `docker tag go2-guide:humble-before-wakeword go2-guide:humble`을 실행합니다.
- **`docker load`로 이미지를 다시 불러오면 설치가 사라집니다.** 그때는 이 스크립트를 다시 실행합니다.
- 설치하는 것: `openwakeword==0.6.0`, `onnxruntime`, `scipy`, `scikit-learn`, `tqdm`과 호출어 모델(「Hey Jarvis」「Alexa」). 이미지에 이미 있는 패키지는 `requirements.lock`의 버전 그대로 둡니다.

## 그 밖에
- **컨테이너 안에서 직접 명령을 쓰고 싶을 때:** `bash scripts/classroom/shell.sh`를 실행합니다. ROS 환경이 읽힌 bash가 열립니다. 예:
  ```bash
  ros2 topic list
  python -m pytest -q integration/tests
  (cd navigation/ros2_ws/src/go2_perception && python -m pytest -q test)
  (cd navigation/ros2_ws/src/go2_mat_navigation && python -m pytest -q test_mat_navigation.py)
  ```
- **RViz 그리기 방식(그래픽 카드 / CPU)은 자동으로 정합니다.**
  - NVIDIA 독점 드라이버가 설치된 머신이면 CPU로 그립니다. 컨테이너 안에서는 NVIDIA 그래픽 가속을 쓸 수 없기 때문입니다. 이때 실행 시 「NVIDIA 드라이버가 있어 RViz를 CPU로 그립니다」가 표시됩니다.
  - 그 밖의 머신(Intel·AMD 내장 그래픽 등)은 그래픽 카드로 그립니다.
  - 어느 쪽인지 직접 확인하려면: `lspci | grep -iE 'vga|3d'` (그래픽 카드 이름), `nvidia-smi` (NVIDIA 드라이버가 있으면 표가 나옴).
  - **RViz 창이 안 뜨거나 화면이 깨지면** `GO2_SOFTWARE_GL=1 bash scripts/classroom/4_run_guide.sh ...`로 CPU 그리기를 강제합니다. 반대로 그래픽 카드를 강제하려면 `GO2_SOFTWARE_GL=0`입니다.
- **SSH로 접속한 터미널에서는 RViz 창이 뜨지 않습니다.** 머신 화면에서 연 터미널에서 실행합니다.
- **IP를 바꾸고 싶을 때:** `GO2_PC_IP=192.168.123.50 bash scripts/classroom/2_setup_nic.sh`
- **PC와 Go2의 시계는 맞추지 않아도 됩니다.** `go2_restamp.py`가 Go2의 시각을 PC 시계로 고칩니다.
- **이 머신에 직접 만든 것들은 컨테이너가 쓰지 않습니다.** `setup_once.sh`로 만든 `navigation/.venv`와 `navigation/ros2_ws/build`, `navigation/ros2_ws/install`이 해당합니다. 지우지 않아도 됩니다.
- **버전을 바꿀 때 (맥북에서):** 동작을 확인한 뒤 다음 순서로 진행합니다.
  1. `uv pip freeze --python navigation/.venv/bin/python`의 결과로 `requirements.lock`을 갱신합니다. 맨 위 설명에 적힌 제외 항목은 빼고 넣습니다.
  2. 아래 "미리 빌드해 가져가는 방법"으로 이미지를 다시 만들거나, 수업용 머신에서 3번 B를 다시 실행합니다.
- **미리 빌드해 가져가는 방법 (맥북, Apple Silicon):** 맥북은 arm64라서 그냥 빌드하면 수업용 머신(x86_64)에서 실행되지 않습니다(`exec format error`). 반드시 `--platform linux/amd64`로 빌드합니다. 에뮬레이션이라 오래 걸리고(1~3시간), 디스크가 30GB 이상 비어 있어야 합니다.
  ```bash
  docker buildx build --platform linux/amd64 -t go2-guide:humble --load \
    -f scripts/classroom/Dockerfile scripts/classroom
  docker image inspect go2-guide:humble --format '{{.Os}}/{{.Architecture}}'   # linux/amd64 확인
  docker run --rm --platform linux/amd64 go2-guide:humble bash -c \
    'source /opt/ros/humble/setup.bash && /opt/go2venv/bin/python -c "import rclpy, torch, ultralytics" && ls -l /opt/go2/yolo11n-seg.pt'
  docker save go2-guide:humble | gzip > go2-guide-humble-amd64.tar.gz
  ```
  - 외장 SSD는 **exFAT 또는 ext4**로 포맷합니다. FAT32는 4GB가 넘는 파일을 담을 수 없습니다.
  - 맥북에서 확인할 수 있는 것은 설치와 import까지입니다. RViz, Go2 연결, 속도는 수업용 머신에서 4번(`--dry-run`, `--plan-only`)으로 확인합니다.
