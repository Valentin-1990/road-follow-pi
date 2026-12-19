#!/usr/bin/env bash
# Збірка ArduRover 4.7.3 з драйвером VESC CAN (AP_VESC) для Matek H743.
# Linux (Ubuntu/Debian/WSL2). Результат: ardupilot/build/<board>/bin/ardurover.apj
#
#   ./build.sh                 # MatekH743 (H743-WING / SLIM / MINI, V1-V3)
#   ./build.sh MatekH743-bdshot
#   ./build.sh sitl            # симулятор для перевірки
set -euo pipefail
BOARD="${1:-MatekH743}"
TAG="Rover-4.7.3"
HERE="$(cd "$(dirname "$0")" && pwd)"
DIR="${AP_DIR:-$HERE/ardupilot}"

if [ ! -d "$DIR/.git" ]; then
  git clone --branch "$TAG" --depth 1 --recurse-submodules --shallow-submodules \
      https://github.com/ArduPilot/ardupilot.git "$DIR"
fi
cd "$DIR"
if [ ! -d libraries/AP_VESC ]; then
  git apply "$HERE/AP_VESC-Rover-4.7.3.patch"
  echo "патч AP_VESC застосовано"
fi

# інструменти збірки (один раз): Tools/environment_install/install-prereqs-ubuntu.sh -y
# або мінімально: pip3 install empy==3.3.4 pexpect future lxml + gcc-arm-none-eabi 10-2020-q4
command -v arm-none-eabi-gcc >/dev/null || [ "$BOARD" = sitl ] || {
  echo "немає arm-none-eabi-gcc: запустіть Tools/environment_install/install-prereqs-ubuntu.sh -y"; exit 1; }

./waf configure --board "$BOARD"
./waf rover
ls -l "build/$BOARD/bin/"
