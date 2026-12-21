#!/usr/bin/env bash
# Run with: bash Code/Pico/firmware/build.sh
# Builds apex_pico_firmware.uf2: MicroPython (Pico 2 / RP2350) with Code/Pico frozen in.
# Output: Code/Pico/firmware/out/apex_pico_firmware.uf2
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
MPY_TAG="${MPY_TAG:-v1.29.0}"
GCC_URL="https://github.com/xpack-dev-tools/arm-none-eabi-gcc-xpack/releases/download/v14.2.1-1.1/xpack-arm-none-eabi-gcc-14.2.1-1.1-linux-x64.tar.gz"
WORK="${WORK:-$HERE/work}"
MPY_DIR="${MPY_DIR:-$WORK/micropython}"
mkdir -p "$WORK" "$HERE/out"

if ! command -v arm-none-eabi-gcc >/dev/null; then
  if [ ! -x "$WORK/gcc/bin/arm-none-eabi-gcc" ]; then
    mkdir -p "$WORK/gcc"
    curl -fsSL "$GCC_URL" | tar xz -C "$WORK/gcc" --strip-components=1
  fi
  export PATH="$WORK/gcc/bin:$PATH"
fi
[ -d "$MPY_DIR" ] || git clone --depth 1 --branch "$MPY_TAG" https://github.com/micropython/micropython.git "$MPY_DIR"
make -C "$MPY_DIR/mpy-cross" -j4
make -C "$MPY_DIR/ports/rp2" BOARD=RPI_PICO2 submodules
make -C "$MPY_DIR/ports/rp2" BOARD=RPI_PICO2 FROZEN_MANIFEST="$HERE/manifest.py" -j4
cp "$MPY_DIR/ports/rp2/build-RPI_PICO2/firmware.uf2" "$HERE/out/apex_pico_firmware.uf2"
sha256sum "$HERE/out/apex_pico_firmware.uf2"
