#!/usr/bin/env bash
# Встановлення road-follow на Raspberry Pi (Raspberry Pi OS Bookworm, 64-bit).
# Запуск з папки проєкту від звичайного користувача:   ./install.sh
#   ./install.sh --no-service   — не встановлювати автозапуск
set -euo pipefail

DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
RUN_USER="$(id -un)"
SERVICE=1
[ "${1:-}" = "--no-service" ] && SERVICE=0

if [ "$(id -u)" -eq 0 ]; then
  echo "Запускайте без sudo: ./install.sh (sudo скрипт попросить сам)"; exit 1
fi

step() { printf '\n\033[1;34m==> %s\033[0m\n' "$*"; }

step "1/6 Системні пакети (OpenCV з GStreamer, ffmpeg, git, RTSP-сервер)"
sudo apt-get update
sudo apt-get install -y \
  python3-opencv python3-numpy python3-yaml python3-venv python3-pip \
  ffmpeg git v4l-utils \
  gstreamer1.0-tools gstreamer1.0-plugins-base gstreamer1.0-plugins-good \
  gstreamer1.0-plugins-bad gstreamer1.0-plugins-ugly gstreamer1.0-libav \
  python3-gi gir1.2-gst-rtsp-server-1.0 gstreamer1.0-rtsp

# CSI-камери (шлейф): Picamera2 є тільки в репозиторії Raspberry Pi OS
if apt-cache show python3-picamera2 >/dev/null 2>&1; then
  sudo apt-get install -y python3-picamera2 rpicam-apps-lite || sudo apt-get install -y python3-picamera2
else
  echo "python3-picamera2 недоступний (не Raspberry Pi OS?) — CSI-камери працювати не будуть"
fi

step "2/6 Віртуальне середовище Python + pymavlink + onnxruntime"
# --system-site-packages: OpenCV/numpy беруться з apt (з апаратним декодером), pymavlink — з pip
python3 -m venv --system-site-packages "$DIR/.venv"
"$DIR/.venv/bin/pip" install --upgrade pip
"$DIR/.venv/bin/pip" install --upgrade pymavlink
# нейромережа перешкод; збірки є тільки для 64-бітної системи (aarch64)
if ! "$DIR/.venv/bin/pip" install --upgrade onnxruntime; then
  echo "onnxruntime не встановився ($(uname -m)) — виявлення перешкод не працюватиме."
  echo "Потрібна 64-бітна Raspberry Pi OS (uname -m має показати aarch64)."
fi

step "3/6 Права доступу до UART (група dialout)"
sudo usermod -aG dialout,video "$RUN_USER"

step "4/6 Перевірка бібліотек"
"$DIR/.venv/bin/python" - <<'PY'
import re, cv2, numpy, yaml, pymavlink
try:
    import gi
    gi.require_version("GstRtspServer", "1.0")
    from gi.repository import GstRtspServer  # noqa: F401
    print("RTSP-сервер: є")
except Exception:
    print("RTSP-сервер: немає (стрім не працюватиме)")
try:
    import onnxruntime
    print(f"onnxruntime {onnxruntime.__version__}: є (перешкоди доступні)")
except ImportError:
    print("onnxruntime: немає (перешкоди недоступні)")
try:
    import picamera2  # noqa: F401
    print("picamera2: є (CSI-камери доступні)")
except ImportError:
    print("picamera2: немає (CSI-камери недоступні)")
gst = "так" if re.search(r"GStreamer:\s+YES", cv2.getBuildInformation()) else "ні (backend: gstreamer не працюватиме)"
print(f"OpenCV {cv2.__version__}, numpy {numpy.__version__}, GStreamer в OpenCV: {gst}")
PY

step "5/6 Самоперевірка детектора на синтетичних кадрах"
(cd "$DIR" && "$DIR/.venv/bin/python" tools/synthetic_test.py)

if [ "$SERVICE" -eq 1 ]; then
  step "6/6 Автозапуск (systemd: road-follow)"
  sed -e "s#__USER__#$RUN_USER#g" -e "s#__DIR__#$DIR#g" \
      "$DIR/systemd/road-follow.service" | sudo tee /etc/systemd/system/road-follow.service >/dev/null
  sudo systemctl daemon-reload
  sudo systemctl enable road-follow
  sudo systemctl restart road-follow
  sleep 2
  systemctl --no-pager --lines=5 status road-follow || true
else
  step "6/6 Автозапуск пропущено (--no-service)"
fi

IP="$(hostname -I | awk '{print $1}')"
echo
echo "Готово. Сторінка налаштувань: http://${IP}:8080"
echo "Логи: journalctl -u road-follow -f"
echo "Якщо додали користувача в dialout вперше — перезавантажте Pi (sudo reboot) перед роботою з UART."
