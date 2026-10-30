#!/usr/bin/env bash
# Install Fast-FoundationStereo (clone + weights + pip deps) for flifltbot stereo.
# Specs used for config/stereo_K.txt (from models/flifltbot/model.sdf):
#   640x480, hfov=1.047 → fx=fy≈554.38, cx=319.5, cy=239.5
#   baseline B = |0.3025 - (-0.3025)| = 0.605 m (parallel cameras)
set -euo pipefail
export PYTHONNOUSERSITE=1
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
FFS="${ROOT}/third_party/Fast-FoundationStereo"
WEIGHT_DIR="${FFS}/weights/23-36-37"
WEIGHT="${WEIGHT_DIR}/model_best_bp2_serialize.pth"
CFG="${WEIGHT_DIR}/cfg.yaml"
HF_BASE="https://huggingface.co/nvidia/c-fast-foundationstereo/resolve/main"

mkdir -p "${ROOT}/third_party"

if [[ ! -d "${FFS}/.git" ]]; then
  echo "Cloning Fast-FoundationStereo..."
  git clone --depth 1 https://github.com/NVlabs/Fast-FoundationStereo.git "${FFS}"
else
  echo "FFS already cloned: ${FFS}"
fi

mkdir -p "${WEIGHT_DIR}"
_curl() {
  # Workspace proxies sometimes break HuggingFace; strip them for this download.
  env -u http_proxy -u https_proxy -u HTTP_PROXY -u HTTPS_PROXY \
      -u ALL_PROXY -u all_proxy \
    curl -L --fail --retry 3 "$@"
}

if [[ ! -f "${WEIGHT}" ]]; then
  echo "Downloading weights (~68MB)..."
  _curl -o "${WEIGHT}" "${HF_BASE}/model_best_bp2_serialize.pth"
fi
if [[ ! -f "${CFG}" ]]; then
  _curl -o "${CFG}" "${HF_BASE}/cfg.yaml"
fi

echo "Installing Python deps (user)..."
env -u http_proxy -u https_proxy -u HTTP_PROXY -u HTTPS_PROXY -u ALL_PROXY -u all_proxy \
  python3 -m pip install --user -q 'packaging>=23' 'numpy>=1.26.4,<2' omegaconf timm imageio
env -u http_proxy -u https_proxy -u HTTP_PROXY -u HTTPS_PROXY -u ALL_PROXY -u all_proxy \
  python3 -m pip install --user -q huggingface_hub safetensors || true

K_FILE="${ROOT}/simulation/config/common/stereo_K.txt"
if [[ ! -f "${K_FILE}" ]]; then
  ROOT="${ROOT}" python3 - <<'PY'
import math, os
root = os.environ["ROOT"]
w, h, hfov = 640, 480, 1.047
fx = (w / 2.0) / math.tan(hfov / 2.0)
cx, cy = (w - 1) * 0.5, (h - 1) * 0.5
B = 0.605
path = os.path.join(root, "simulation", "config", "common", "stereo_K.txt")
os.makedirs(os.path.dirname(path), exist_ok=True)
with open(path, "w", encoding="utf-8") as f:
    f.write(f"{fx:.6f} 0.0 {cx} 0.0 {fx:.6f} {cy} 0.0 0.0 1.0\n")
    f.write(f"{B}\n")
print("wrote", path)
PY
fi

echo ""
echo "Fast-FoundationStereo ready."
echo "  repo:    ${FFS}"
echo "  weights: ${WEIGHT}"
echo "  K.txt:   ${ROOT}/simulation/config/common/stereo_K.txt  (B=0.605 m)"
echo ""
python3 - <<'PY'
import torch
print(f"  torch {torch.__version__}  cuda={torch.cuda.is_available()}")
if not torch.cuda.is_available():
    print("  WARNING: no CUDA — FFS will run on CPU (very slow).")
PY
echo "Viewer: ./fliftbot_simulation/scripts/simulator/view_cameras.sh  → pick /camera_stereo/image"
