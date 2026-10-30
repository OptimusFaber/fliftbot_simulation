#!/usr/bin/env bash
# Symlink cached Ignition Fuel models into models/ so model:// URIs work offline.
set -eo pipefail
export PYTHONNOUSERSITE=1

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
MODELS="${ROOT}/simulation/models"

find_fuel_root() {
  for base in "${HOME}/.ignition/fuel/fuel.gazebosim.org" \
              "${HOME}/.ignition/fuel/fuel.ignitionrobotics.org"; do
    if [[ -d "${base}/openrobotics/models" || -d "${base}/movai/models" ]]; then
      echo "${base}"
      return 0
    fi
  done
  return 1
}

latest_version_dir() {
  local model_root="$1"
  local best=""
  local best_n=-1
  local d n
  shopt -s nullglob
  for d in "${model_root}"/*/; do
    n="$(basename "${d}")"
    if [[ "${n}" =~ ^[0-9]+$ ]] && (( n > best_n )); then
      best_n="${n}"
      best="${d%/}"
    fi
  done
  shopt -u nullglob
  [[ -n "${best}" && -f "${best}/model.sdf" ]] || return 1
  echo "${best}"
}

link_model() {
  local owner="$1" model_name="$2" link_name="$3"
  local fuel_root model_root version_dir target link_path

  # The repository includes all required models for offline use.
  link_path="${MODELS}/${link_name:-${model_name}}"
  if [[ -d "${link_path}" && ! -L "${link_path}" && -f "${link_path}/model.sdf" ]]; then
    return 0
  fi

  fuel_root="$(find_fuel_root)" || {
    echo "ERROR: Ignition Fuel cache not found under ~/.ignition/fuel/" >&2
    echo "  Launch once with network or run: ign fuel download -v 4 -t <owner> <model>" >&2
    return 1
  }

  model_root="${fuel_root}/${owner}/models/${model_name}"
  version_dir="$(latest_version_dir "${model_root}")" || {
    echo "ERROR: missing Fuel model ${owner}/${model_name} (expected under ${model_root})" >&2
    return 1
  }

  link_name="${link_name:-${model_name}}"
  link_path="${MODELS}/${link_name}"
  target="$(readlink -f "${version_dir}")"

  if [[ -L "${link_path}" ]]; then
    if [[ "$(readlink -f "${link_path}")" == "${target}" ]]; then
      return 0
    fi
    rm -f "${link_path}"
  elif [[ -e "${link_path}" ]]; then
    echo "ERROR: ${link_path} exists and is not a symlink" >&2
    return 1
  fi

  ln -s "${target}" "${link_path}"
  echo "Linked model://${link_name} -> ${target}"
}

mkdir -p "${MODELS}"

link_model openrobotics warehouse warehouse
link_model movai tugbot-charging-station tugbot-charging-station
link_model movai cart_model_2 cart_model_2
link_model movai shelf_big shelf_big
link_model movai shelf shelf
link_model movai pallet_box_mobile pallet_box_mobile
