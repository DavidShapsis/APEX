#!/usr/bin/env bash
# Run with: bash Code/Pico/firmware/build.sh [leg ...]     (legs 0-3; default: all four)
# Builds one UF2 per leg: stock MicroPython for the Pico 2 (RP2350) plus a filesystem
# image holding Code/Pico/*.py, main.py and a leg_config.py with that leg's number.
# Needs: git, make, cmake, python3 and `pip install littlefs-python`.
# Output: Code/Pico/firmware/out/apex_leg<N>_<FL|FR|RR|RL>.uf2
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CODE="$(cd "$HERE/.." && pwd)"
MPY_TAG="${MPY_TAG:-v1.29.0}"
GCC_URL="https://github.com/xpack-dev-tools/arm-none-eabi-gcc-xpack/releases/download/v14.2.1-1.1/xpack-arm-none-eabi-gcc-14.2.1-1.1-linux-x64.tar.gz"
WORK="${WORK:-$HERE/work}"
MPY_DIR="${MPY_DIR:-$WORK/micropython}"
NAMES=(FL FR RR RL)
LEGS=("$@"); [ ${#LEGS[@]} -gt 0 ] || LEGS=(0 1 2 3)
mkdir -p "$WORK" "$HERE/out"
python3 -c "import littlefs" 2>/dev/null || { echo "run: pip install littlefs-python" >&2; exit 1; }

if ! command -v arm-none-eabi-gcc >/dev/null; then
  if [ ! -x "$WORK/gcc/bin/arm-none-eabi-gcc" ]; then
    mkdir -p "$WORK/gcc"
    curl -fsSL "$GCC_URL" | tar xz -C "$WORK/gcc" --strip-components=1
  fi
  export PATH="$WORK/gcc/bin:$PATH"
fi
[ -d "$MPY_DIR" ] || git clone --depth 1 --branch "$MPY_TAG" https://github.com/micropython/micropython.git "$MPY_DIR"
make -C "$MPY_DIR/mpy-cross" -j4
rm -rf "$MPY_DIR/ports/rp2/build-RPI_PICO2"      # always build clean
make -C "$MPY_DIR/ports/rp2" BOARD=RPI_PICO2 submodules
make -C "$MPY_DIR/ports/rp2" BOARD=RPI_PICO2 -j4
STOCK="$MPY_DIR/ports/rp2/build-RPI_PICO2/firmware.uf2"

for LEG in "${LEGS[@]}"; do
  case "$LEG" in 0|1|2|3) ;; *) echo "leg must be 0-3, got '$LEG'" >&2; exit 1;; esac
  OUT="$HERE/out/apex_leg${LEG}_${NAMES[$LEG]}.uf2"
  python3 "$HERE/make_uf2.py" "$STOCK" "$CODE" "$LEG" "$OUT"
  sha256sum "$OUT"
done
