#!/usr/bin/env bash
# [수업용 머신 / 처음 1번] 이미지 go2-guide:humble에 openWakeWord（호출어「Hey Jarvis」「Alexa」）를 추가한다。
# Dockerfile로 다시 빌드하지 않고、컨테이너 안에서 설치한 결과를 같은 이름의 이미지로 저장（docker commit）한다。
# 설치는 이미지 안（/opt/go2venv）에 들어가므로、이후에는 어느 브랜치로 checkout해도 4번에서 그대로 쓰인다。
#   bash scripts/classroom/5_add_wakeword.sh                  # 인터넷에서 받아 설치（약 90MB）
#   bash scripts/classroom/5_add_wakeword.sh --from <폴더>     # 미리 받은 폴더에서 설치（인터넷 불필요）
#   bash scripts/classroom/5_add_wakeword.sh --download <폴더> # 인터넷이 되는 PC（맥 등）에서 그 폴더를 만든다
# docker load로 이미지를 다시 불러오면 원래대로 돌아가므로、그때는 이 스크립트를 다시 실행한다。
# 되돌리기: docker tag go2-guide:humble-before-wakeword go2-guide:humble
set -eo pipefail
# shellcheck disable=SC1091
source "$(dirname -- "${BASH_SOURCE[0]}")/_common.sh"

OWW_VERSION=0.6.0
WAKE_MODELS=(hey_jarvis alexa)
DEPS=(onnxruntime scipy scikit-learn tqdm requests)
MODEL_URL=https://github.com/dscripka/openWakeWord/releases/download/v0.5.1
# openwakeword의 download_models()가 있는지 확인하는 파일 전부（하나라도 없으면 실행할 때마다 받으려 한다）
MODEL_FILES=(melspectrogram.tflite melspectrogram.onnx embedding_model.tflite embedding_model.onnx silero_vad.onnx)
for name in "${WAKE_MODELS[@]}"; do MODEL_FILES+=("${name}_v0.1.tflite" "${name}_v0.1.onnx"); done

mode=online from=""
case "${1:-}" in
    "") ;;
    --from|--download)
        [[ -n "${2:-}" ]] || fail "$1 다음에 폴더를 적어 주세요。"
        mode="${1#--}"
        [[ "$mode" == download ]] && mkdir -p "$2"
        from="$(cd "$2" 2>/dev/null && pwd)" || fail "폴더가 없습니다: $2" ;;
    -h|--help) sed -n '2,9p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; exit 0 ;;
    *) fail "알 수 없는 인자: $1（--help 참고）" ;;
esac

# ---- --download: 다른 PC에서 오프라인 설치용 폴더（wheels/、models/）를 만든다 ----
if [[ "$mode" == download ]]; then
    command -v curl >/dev/null || fail "curl이 필요합니다。"
    python3 -m pip --version >/dev/null 2>&1 || fail "python3의 pip가 필요합니다。"
    # 수업용 머신의 컨테이너（Linux x86_64、Python 3.10）용 wheel을 받는다。이미지의 버전은 바꾸지 않도록 lock을 제약으로 쓴다。
    platform=(--only-binary=:all: --platform manylinux2014_x86_64 --platform manylinux_2_17_x86_64
              --platform manylinux_2_28_x86_64 --python-version 3.10 --implementation cp
              -c "$CLASSROOM_DIR/requirements.lock" -d "$from/wheels")
    say "wheel을 받습니다: $from/wheels"
    python3 -m pip download -q "${platform[@]}" --no-deps "openwakeword==$OWW_VERSION"
    python3 -m pip download -q "${platform[@]}" "${DEPS[@]}"
    mkdir -p "$from/models"
    for file in "${MODEL_FILES[@]}"; do
        [[ -s "$from/models/$file" ]] || curl -fsSL -o "$from/models/$file" "$MODEL_URL/$file"
    done
    say "완료。이 폴더를 수업용 머신으로 옮겨 다음을 실행합니다: bash scripts/classroom/5_add_wakeword.sh --from <폴더>"
    exit 0
fi

need_docker
need_image
if [[ "$mode" == from ]]; then
    [[ -d "$from/wheels" ]] || fail "$from/wheels 가 없습니다。--download로 만든 폴더를 지정해 주세요。"
    for file in "${MODEL_FILES[@]}"; do
        [[ -s "$from/models/$file" ]] || fail "모델 파일이 없습니다: $from/models/$file"
    done
fi

# 일반 사용자·인터넷 없음으로 호출어 모델을 불러 본다（4번에서 실제로 쓰는 조건과 같게）。
check_cmd='from openwakeword.utils import download_models
from openwakeword.model import Model
download_models(["'"${WAKE_MODELS[0]}"'", "'"${WAKE_MODELS[1]}"'"])
Model(wakeword_models=["'"${WAKE_MODELS[0]}"'", "'"${WAKE_MODELS[1]}"'"], inference_framework="onnx")
print("openWakeWord OK")'
works() {
    docker run --rm --network none --user "$(id -u):$(id -g)" -e HOME=/tmp "$IMAGE" \
        /opt/go2venv/bin/python -c "$check_cmd"
}
if works >/dev/null 2>&1; then
    say "이미지 $IMAGE 에는 이미 openWakeWord와 호출어 모델이 있습니다。할 일이 없습니다。"
    exit 0
fi

name=go2-guide-wakeword
docker rm -f "$name" >/dev/null 2>&1 || true
backup="${IMAGE%:*}:${IMAGE##*:}-before-wakeword"
docker image inspect "$backup" >/dev/null 2>&1 || docker tag "$IMAGE" "$backup"
say "원래 이미지를 $backup 으로 남겨 둡니다。"

# 컨테이너 안（root）에서 /opt/go2venv에 설치한다。이미 있는 패키지는 requirements.lock의 버전 그대로 둔다。
# tflite-runtime은 설치하지 않는다（interaction/LLM/hotword.py는 onnx로 추론）。
install='set -e
py=/opt/go2venv/bin/python
pip=(uv pip install --python "$py" --no-cache --compile-bytecode -c /opt/go2/requirements.lock)
[ "$MODE" = from ] && pip+=(--no-index --find-links /oww/wheels)
"${pip[@]}" --no-deps "openwakeword==$OWW_VERSION"
"${pip[@]}" $DEPS
models="$("$py" -c "import os, openwakeword; print(os.path.join(os.path.dirname(openwakeword.__file__), \"resources\", \"models\"))")"
mkdir -p "$models"
if [ "$MODE" = from ]; then
    cp /oww/models/* "$models/"
else
    "$py" -c "from openwakeword.utils import download_models; download_models([\"hey_jarvis\", \"alexa\"])"
fi
chmod -R a+rX "$models"'
args=(--name "$name" --network host -e MODE="$mode" -e OWW_VERSION="$OWW_VERSION" -e DEPS="${DEPS[*]}")
[[ "$mode" == from ]] && args+=(-v "$from:/oww:ro")
say "설치합니다（$([[ $mode == from ]] && echo "폴더 $from" || echo 인터넷)）。"
if ! docker run "${args[@]}" "$IMAGE" bash -c "$install"; then
    docker rm -f "$name" >/dev/null 2>&1 || true
    fail "설치에 실패했습니다。이미지는 바뀌지 않았습니다。"
fi
# 실행 명령（bash -c ...）이 이미지에 남지 않도록 원래의 CMD로 되돌려 저장한다。
docker commit --change 'CMD ["bash"]' "$name" "$IMAGE" >/dev/null
docker rm "$name" >/dev/null

if ! works; then
    fail "설치 후 확인에 실패했습니다。되돌리려면: docker tag $backup $IMAGE"
fi
say "완료。4번을 실행하면 터미널에「呼びかけの検出: openWakeWord（hey_jarvis、alexa）」가 나옵니다。"
say "다른 브랜치로 checkout해도 이 설치는 이미지 안에 있으므로 그대로 쓰입니다。"
