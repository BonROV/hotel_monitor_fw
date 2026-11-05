#!/usr/bin/env bash
# Regenerate third_party/hh_ros_types/include/hh_ros_types.h and verify every RIHS01 hash.
#
# Runs the Pico-ROS type generator (tools/type-gen from the Pico-ROS checkout nested in the
# picoros-espidf-component submodule, third_party/picoros/picoros, including its rosidl submodule) INSIDE the Lyrical container against per-file staged msg subsets, then
# tools/docker/check_hashes.py compares each hash with the type descriptions installed by ROS
# (/opt/ros/lyrical/share/<pkg>/msg/<Type>.json) and by the colcon build of io_interfaces inside the image.
#
# Usage: tools/gen_ros_types.sh [--check]     (--check: regenerate to a temp file and diff, no write)
# Prerequisites: colima running; `docker compose` (Homebrew plugins: see tools/docker/compose.yaml header).
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
COMPOSE=(docker compose -f "$ROOT/tools/docker/compose.yaml")
if ! docker compose version >/dev/null 2>&1 && command -v docker-compose >/dev/null 2>&1; then
    COMPOSE=(docker-compose -f "$ROOT/tools/docker/compose.yaml")
fi

MODE="${1:-}"
PR="$ROOT/third_party/picoros/picoros"
ROSIDL="$PR/tools/type-gen/rosidl"
if [ ! -f "$PR/tools/type-gen/generate_type_header.py" ] || [ ! -d "$ROSIDL/rosidl_parser" ]; then
    echo "error: Pico-ROS submodule (or its rosidl submodule) not initialised: git submodule update --init --recursive" >&2
    exit 1
fi
# Pins recorded in the header banner, read on the host (the container has no git identity for /fw).
PICOROS_PIN="$(git -C "$PR" rev-parse HEAD)"
ROSIDL_PIN="$(git -C "$ROSIDL" rev-parse HEAD)"
if [ -n "$(git -C "$PR" status --porcelain --ignore-submodules=dirty)" ]; then
    if [ "$MODE" = "--check" ]; then
        echo "error: $PR has local changes; the banner pin would be wrong" >&2; exit 1
    fi
    PICOROS_PIN="$PICOROS_PIN-dirty"
fi

echo "== build harness image (cached after the first run)"
"${COMPOSE[@]}" build router >/dev/null

echo "== generate + verify inside the Lyrical container (Pico-ROS $PICOROS_PIN, rosidl $ROSIDL_PIN)"
"${COMPOSE[@]}" run --rm --no-deps -T -e PICOROS_PIN="$PICOROS_PIN" -e ROSIDL_PIN="$ROSIDL_PIN" \
    ros bash /fw/tools/docker/gen_types_inner.sh "$MODE"
