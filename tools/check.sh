#!/usr/bin/env bash
# Repository gate: formatting, host tests, firmware build. Run from anywhere.
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
cd "$ROOT"

echo "== clang-format"
find main app bsp tests -name '*.[ch]' \
    | xargs clang-format --dry-run --Werror

echo "== host tests"
# UBSan is always on. ASan (HH_ASAN=ON) needs Homebrew LLVM; Apple clang's ASan runtime hangs here.
cmake -S tests -B build-host -G Ninja -DHH_ASAN="${HH_ASAN:-OFF}" >/dev/null
cmake --build build-host >/dev/null
ctest --test-dir build-host --output-on-failure

echo "== firmware build"
# shellcheck disable=SC1091
source tools/env.sh >/dev/null
# reconfigure so component directories added since the last configure are discovered
idf.py reconfigure >/dev/null
idf.py build

echo "== partition table unchanged"
# The partition table is fixed by the legacy image; OTA cannot change it.
echo "71b022c6a1d76754042fed4eecd3ac32221b7833cde037168d552ee9d180c760  partitions_ota.csv" | sha256sum -c -
