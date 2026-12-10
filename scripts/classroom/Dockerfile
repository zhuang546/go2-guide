# 수업용 머신(Ubuntu 24.04, x86_64)에서 맥북 개발 환경(Ubuntu 22.04 + ROS 2 Humble)과 같은 버전을 재현하는 이미지.
# 빌드: bash scripts/classroom/3_build_image.sh   （이 Dockerfile을 직접 쓰지 않아도 됨）
#
# 고정한 것
# - OS: Ubuntu 22.04（ROS 2 Humble은 22.04용만 있음. 24.04 호스트에는 설치할 수 없음）
# - ROS apt 패키지: ROS 공식 snapshot 저장소의 날짜(ROS_SNAPSHOT)로 고정. 맥북과 같은 upstream 버전
#   （navigation2 1.1.20, rviz2 11.2.29, rmw_cyclonedds 1.3.6, ros-base 0.10.0）
# - Python 패키지: requirements.lock（맥북 venv의 freeze）
# - unitree_ros2: 맥북과 같은 커밋
# 레포의 코드와 .env는 이미지에 넣지 않는다（실행할 때 레포 폴더를 /workspace로 연결）。
FROM ubuntu:22.04

ARG ROS_SNAPSHOT=2026-11-16
ARG UNITREE_ROS2_COMMIT=668d1ec
ENV DEBIAN_FRONTEND=noninteractive \
    LANG=C.UTF-8 \
    LC_ALL=C.UTF-8 \
    TZ=Asia/Tokyo

RUN apt-get update \
 && apt-get install -y --no-install-recommends ca-certificates curl gnupg tzdata \
 && rm -rf /var/lib/apt/lists/*

# ROS 2 Humble（snapshot 저장소）。공개키는 레포에 넣어 두고 지문을 확인한다。
COPY ros-snapshot.asc /tmp/ros-snapshot.asc
RUN gpg --batch --show-keys --with-colons /tmp/ros-snapshot.asc \
        | grep -q '^fpr:::::::::4B63CF8FDE49746E98FA01DDAD19BAB3CBF125EA:' \
 && gpg --batch --dearmor -o /usr/share/keyrings/ros-snapshot.gpg /tmp/ros-snapshot.asc \
 && echo "deb [signed-by=/usr/share/keyrings/ros-snapshot.gpg] http://snapshots.ros.org/humble/${ROS_SNAPSHOT}/ubuntu jammy main" \
        > /etc/apt/sources.list.d/ros2-snapshot.list

# scripts/setup_once.sh의 apt 목록 + Docker에서 필요한 것
# （portaudio19-dev·python3-dev·build-essential: pyaudio 빌드、iproute2·iputils-ping: NIC 확인、mesa: RViz 표시）
RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-humble-ros-base \
        git python3-venv python3-pip python3-dev python3-colcon-common-extensions python3-yaml python3-pil \
        ros-humble-rmw-cyclonedds-cpp ros-humble-rosidl-generator-dds-idl libyaml-cpp-dev \
        ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-pointcloud-to-laserscan ros-humble-rviz2 \
        gstreamer1.0-tools gstreamer1.0-plugins-good gstreamer1.0-plugins-bad gstreamer1.0-libav \
        python3-gi gir1.2-gst-plugins-base-1.0 \
        ffmpeg alsa-utils fonts-noto-cjk \
        portaudio19-dev build-essential iproute2 iputils-ping \
        libgl1-mesa-dri libglx-mesa0 mesa-utils \
 && rm -rf /var/lib/apt/lists/*

# unitree_ros2（Go2のTopic型）
RUN git clone https://github.com/unitreerobotics/unitree_ros2 /opt/unitree_ros2 \
 && git -C /opt/unitree_ros2 checkout "${UNITREE_ROS2_COMMIT}" \
 && bash -c 'source /opt/ros/humble/setup.bash && cd /opt/unitree_ros2/cyclonedds_ws && colcon build' \
 && rm -rf /opt/unitree_ros2/cyclonedds_ws/build /opt/unitree_ros2/cyclonedds_ws/log

# Python 가상환경（맥북과 같은 uv 0.13.8、같은 패키지 버전）
# 컨테이너는 일반 사용자로 실행되어 /opt/go2venv에 __pycache__를 쓸 수 없으므로、
# 빌드할 때 미리 .pyc로 컴파일해 둔다（--compile-bytecode。없으면 실행할 때마다 다시 컴파일해서 시작이 느림）。
COPY --from=ghcr.io/astral-sh/uv:0.13.8 /uv /usr/local/bin/uv
COPY requirements.lock /opt/go2/requirements.lock
RUN uv venv --python /usr/bin/python3 --system-site-packages /opt/go2venv \
 && uv pip install --python /opt/go2venv/bin/python --no-deps --no-cache --compile-bytecode \
        --index-strategy unsafe-best-match --extra-index-url https://download.pytorch.org/whl/cpu \
        -r /opt/go2/requirements.lock \
 && bash -c 'source /opt/ros/humble/setup.bash && /opt/go2venv/bin/python -c \
        "import rclpy, colcon_core, ultralytics, torch, cv2, unitree_webrtc_connect, aiortc, av, pyaudio, dotenv, yaml, gi; \
         print(\"Python packages OK, torch\", torch.__version__)"'

# YOLOの重み（実行時にネットワークがなくても使えるように）
RUN mkdir -p /opt/go2 && cd /opt/go2 \
 && YOLO_CONFIG_DIR=/tmp/ultralytics /opt/go2venv/bin/python -c "from ultralytics import YOLO; YOLO('yolo11n-seg.pt')" \
 && test -s /opt/go2/yolo11n-seg.pt

# env_go2.sh가 읽는 경로（컨테이너용）
ENV UNITREE_ROS2_DIR=/opt/unitree_ros2 \
    GO2_VENV=/opt/go2venv \
    GO2_IN_DOCKER=1

WORKDIR /workspace
CMD ["bash"]
