#!/usr/bin/env bash
set -euo pipefail

usage() {
    printf 'Usage: bash %s [--build-only]\n' "$0"
}

if (( $# > 1 )); then
    usage >&2
    exit 2
fi

case "${1:-}" in
    ""|--build-only) ;;
    -h|--help) usage; exit 0 ;;
    *) usage >&2; exit 2 ;;
esac

test_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
project_dir="$(cd -- "$test_dir/../.." && pwd -P)"
cd -- "$project_dir"

export ZEPHYR_BASE="${ZEPHYR_BASE:-$project_dir/../../zephyr}"
zephyr_workspace="$(cd -- "$ZEPHYR_BASE/.." && pwd -P)"
build_dir="${ROBOT_TEST_BUILD_DIR:-$project_dir/build/transport_stm32f103}"
if [[ "$build_dir" != /* ]]; then
    build_dir="$project_dir/$build_dir"
fi

if ! command -v west >/dev/null && [[ -x "$zephyr_workspace/.venv/bin/west" ]]; then
    export PATH="$zephyr_workspace/.venv/bin:$PATH"
fi
if ! command -v west >/dev/null; then
    printf 'west not found. Activate your Zephyr environment and try again.\n' >&2
    exit 1
fi

cmake_args=("-DUSER_CACHE_DIR=$build_dir/.cache")
if [[ -z "${ZEPHYR_MODULES:-}" &&
      -f "$zephyr_workspace/modules/hal/cmsis/zephyr/module.yml" &&
      -f "$zephyr_workspace/modules/hal/stm32/zephyr/module.yml" ]]; then
    cmake_args+=("-DZEPHYR_MODULES=$zephyr_workspace/modules/hal/cmsis;$zephyr_workspace/modules/hal/stm32")
fi

west build -b stm32f103 -d "$build_dir" "$test_dir" -- "${cmake_args[@]}"

if [[ "${1:-}" != --build-only ]]; then
    west flash -d "$build_dir" -r openocd --verify
fi
