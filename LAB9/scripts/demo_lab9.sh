#!/usr/bin/env bash
set -euo pipefail

lab="${LAB9_DIR:-$HOME/lab9}"
dataset="${VNAV_DATASETS:-$HOME/datasets/vnav}"
system="${1:-}"

case "$system" in
  orbslam|kimera|ldso) ;;
  *) echo "Usage: bash demo_lab9.sh {orbslam|kimera|ldso}" >&2; exit 2 ;;
esac

: "${DISPLAY:?Run this command in the Ubuntu desktop terminal}"
output=$(mktemp -d "$lab/demo_${system}_XXXXXX")
mkdir -p "$output/$system"

if ! xhost | grep -Fqi 'SI:localuser:root'; then
  xhost +si:localuser:root >/dev/null
  trap 'xhost -si:localuser:root >/dev/null' EXIT
fi

docker_args=(--rm --init -it -e DISPLAY
  -v /tmp/.X11-unix:/tmp/.X11-unix:ro
  -v "$dataset:/datasets:ro"
  -v "$output:/output")

echo "Demo output: $output"
case "$system" in
  orbslam) docker run "${docker_args[@]}" orbslam:latest ;;
  kimera)
    docker run "${docker_args[@]}" \
      -v "$lab/third_party/Kimera-VIO-master/params/Euroc:/kimera_params:ro" \
      kimera:latest
    ;;
  ldso)
    docker run "${docker_args[@]}" --entrypoint /bin/bash ldso:latest -c \
      'cd /workspace/LDSO && exec ./bin/run_dso_euroc preset=0 files=/datasets/MH_01_easy/mav0/cam0 end=500 output=/output/ldso/demo.txt'
    ;;
esac
