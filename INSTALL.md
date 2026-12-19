# Встановлення на Raspberry Pi #2 — крок за кроком

Потрібно: Raspberry Pi 4 (2–4 ГБ), microSD від 16 ГБ, блок живлення 5 В / 3 А, мережевий кабель або Wi-Fi
у тій самій мережі, де IP-камера і Pi #1, і компʼютер для налаштування.

---

## Крок 1. Записати систему на карту

1. На компʼютері встановіть **Raspberry Pi Imager** (raspberrypi.com/software).
2. Виберіть **Raspberry Pi 4** → **Raspberry Pi OS Lite (64-bit)** → вашу карту.
3. Натисніть **«Змінити налаштування»** (або Ctrl+Shift+X):
   * **Ім'я хоста:** `road-pi2`
   * **Користувач і пароль:** наприклад `rover` і надійний пароль (`pi` без пароля в нових системах не працює)
   * **Wi-Fi:** тільки якщо Pi буде не на кабелі; країна `UA`
   * **Часовий пояс:** `Europe/Kyiv`
   * вкладка **Служби** → **Увімкнути SSH** → «з паролем»
4. Запишіть карту, вставте в Pi, підключіть мережевий кабель і живлення. Перший запуск триває 1–2 хв.

## Крок 2. Знайти Pi в мережі і підключитися

З компʼютера (Windows: PowerShell; Linux/Mac: термінал):
```bash
ssh rover@road-pi2.local
```
Якщо `road-pi2.local` не знаходиться, подивіться IP у роутері (список DHCP-клієнтів) і використайте
`ssh rover@192.168.1.XX`.

## Крок 3. Постійна IP-адреса (рекомендовано)

Найпростіше — у роутері: «DHCP reservation» / «Резервування адрес» для Pi.
Або на самій Pi (замініть адреси на свої):
```bash
nmcli con show                       # подивіться назву з'єднання, зазвичай "Wired connection 1"
sudo nmcli con mod "Wired connection 1" ipv4.method manual \
  ipv4.addresses 192.168.1.50/24 ipv4.gateway 192.168.1.1 ipv4.dns 192.168.1.1
sudo nmcli con up "Wired connection 1"
```
Після цього SSH-сесія обірветься: підключіться знову за новою адресою.

## Крок 4. Оновити систему
```bash
sudo apt update && sudo apt full-upgrade -y
sudo reboot
```

## Крок 5. Завантажити проєкт

Репозиторій приватний, тому потрібен доступ. Виберіть один спосіб.

**А) Через git з токеном (зручно оновлювати).**
На GitHub: Settings → Developer settings → Personal access tokens → **Fine-grained tokens** → Generate:
доступ тільки до `road-follow-pi`, права **Contents: Read-only**. На Pi:
```bash
sudo apt install -y git
git clone https://github.com/Valentin-1990/road-follow-pi.git ~/road-follow-pi
# Username: Valentin-1990     Password: <вставте токен>
git -C ~/road-follow-pi config credential.helper store   # запам'ятати для git pull
```

**Б) Без git.** На GitHub натисніть Code → Download ZIP. Потім на компʼютері:
```bash
scp road-follow-pi-main.zip rover@road-pi2.local:~
ssh rover@road-pi2.local "sudo apt install -y unzip && unzip -q road-follow-pi-main.zip && mv road-follow-pi-main road-follow-pi"
```

## Крок 6. Встановити
```bash
cd ~/road-follow-pi
./install.sh
sudo reboot        # щоб застосувався доступ до UART (група dialout)
```
Скрипт ставить OpenCV, ffmpeg, GStreamer і pymavlink, проганяє тест детектора (4× `PASS`)
і вмикає автозапуск. Наприкінці він покаже адресу сторінки: `http://192.168.1.50:8080`.

## Крок 7. Перевірити камеру

1. Дізнайтеся адресу **саб-потоку** камери (менша роздільність, 10–15 fps). Типові варіанти:
   | Камера | RTSP саб-потік |
   |---|---|
   | Hikvision | `rtsp://admin:ПАРОЛЬ@IP:554/Streaming/Channels/102` |
   | Dahua / Imou | `rtsp://admin:ПАРОЛЬ@IP:554/cam/realmonitor?channel=1&subtype=1` |
   | XMeye / дешеві | `rtsp://IP:554/user=admin&password=ПАРОЛЬ&channel=1&stream=1.sdp` |
   | Reolink | `rtsp://admin:ПАРОЛЬ@IP:554/h264Preview_01_sub` |
2. Перевірте з Pi:
   ```bash
   ffprobe -v error -rtsp_transport tcp -show_entries stream=codec_name,width,height,avg_frame_rate \
     "rtsp://admin:ПАРОЛЬ@192.168.1.64:554/Streaming/Channels/102"
   ```
   Має показати `h264`, роздільність і fps. Помилка `401` означає неправильний логін чи пароль,
   `Connection refused` — неправильну адресу, порт або вимкнений RTSP у камері.
3. У вебінтерфейсі камери для саб-потоку поставте: **H.264** (не H.265), 640×360…704×576,
   10–15 fps, I-кадр (GOP) = 1–2 × fps.

## Крок 8. Налаштувати через сторінку

1. Відкрийте `http://<IP-Pi>:8080` у браузері телефона чи ноутбука.
2. Вкладка **Камера** → вставте RTSP-адресу → натисніть Enter. Через кілька секунд з'явиться відео.
3. Вкладка **Веб і запис** → **Пароль сторінки**.
4. Натисніть **Зберегти**.
5. Поставте платформу посеред дороги і налаштуйте вкладку **Детектор дороги** (див. README, «Фаза 1»):
   горизонт (клік по відео), кут огляду камери, зразок дороги, поріг маски.
6. Пройдіть з платформою в ручному режимі різні ділянки й перевірте, що маска тримається дороги.
   Увімкніть **⏺ Запис кадрів**, щоб зберегти приклади для подальшого налаштування.

> Якщо процесор перевантажений (fps < 8, температура > 75 °C): вкладка **Камера** → **Декодер:
> gstreamer** (апаратний декодер), а Pi поставте з радіатором і вентилятором.

## Крок 9. Підключити ArduRover (коли бачення працює)

**UART напряму (рекомендовано):**
1. Вимкніть Bluetooth, щоб Pi віддала повноцінний UART на піни:
   ```bash
   echo "dtoverlay=disable-bt" | sudo tee -a /boot/firmware/config.txt
   sudo systemctl disable hciuart
   sudo raspi-config nonint do_serial_cons 1    # консоль на UART вимкнено
   sudo raspi-config nonint do_serial_hw 0      # апаратний UART увімкнено
   sudo reboot
   ```
2. Проводи (вимкнувши живлення обох плат):
   | Pi 4 | Польотник (TELEM2) |
   |---|---|
   | пін 8 (GPIO14, TX) | RX |
   | пін 10 (GPIO15, RX) | TX |
   | пін 6 (GND) | GND |

   **Не з'єднуйте 5 В**: Pi і польотник живляться кожен від свого джерела. Логіка 3.3 В.
3. Параметри ArduRover (Mission Planner → Config → Full Parameter List), для порту TELEM2 = SERIAL2:
   `SERIAL2_PROTOCOL = 2`, `SERIAL2_BAUD = 115`.
   Канал перемикача (наприклад, 7): `RC7_OPTION = 0`, і переконайтеся, що `MODE_CH` ≠ 7.
4. На сторінці, вкладка **MAVLink**: `MAVLink увімкнено` = так, `Підключення` = `/dev/serial0`,
   `Швидкість UART` = 115200 → **Зберегти** → **⋯ → Перезапустити програму**.
5. У заголовку сторінки має з'явитися режим ровера (наприклад, `MANUAL`), а в панелі
   «Канали пульта» смуги мають рухатися разом зі стіками.

**Через Pi #1 (якщо UART зайнятий):** див. README → «Фаза 2», варіант Б.

## Крок 10. Перевірити перемикач (колеса в повітрі!)

1. Вкладка **MAVLink** → `Дозволити керування` = так → Зберегти → Перезапустити.
2. Вкладка **Перемикач і режими** → канал перемикача і спосіб (`guided`, якщо є GPS-фікс;
   `rc_override`, якщо GPS немає).
3. Заармте ровер у MANUAL, підніміть перемикач. У заголовку має бути `Автопілот: ACTIVE`, а
   колеса мають крутитися і повертати за дорогою на відео.
4. Перевірте кожен пункт: опустити перемикач (→ MANUAL), HOLD з хмари, вимкнути пульт (→ HOLD),
   закрити камеру рукою (→ зупинка → HOLD), вимкнути живлення Pi #2 (ровер має зупинитися).

## Корисні команди

```bash
journalctl -u road-follow -f              # живі логи
sudo systemctl restart road-follow        # перезапуск
sudo systemctl stop road-follow           # зупинити
cd ~/road-follow-pi && .venv/bin/python main.py   # запуск вручну (спершу stop)
vcgencmd measure_temp                     # температура
```

**Оновлення до нової версії:**
```bash
cd ~/road-follow-pi && git pull && ./install.sh
```
Ваші налаштування (`config.local.yaml`) при оновленні зберігаються.

## Якщо щось не так

| Симптом | Що перевірити |
|---|---|
| Сторінка не відкривається | `systemctl status road-follow`; правильний IP; Pi і телефон в одній мережі |
| «немає камери» | `ffprobe` з кроку 7; адреса у вкладці «Камера»; логи `journalctl -u road-follow` |
| Відео з затримкою 1–3 с | саб-потік замість основного; H.264; менший GOP; декодер gstreamer |
| «немає зв'язку з ровером» | проводи TX↔RX; `SERIAL2_PROTOCOL=2`; швидкість; Bluetooth вимкнено (крок 9.1); `ls -l /dev/serial0` |
| Канали пульта «—» | ровер не шле RC_CHANNELS: перевірте зв'язок; Pi сама просить їх кожні 10 с |
| `RF BLOCKED cannot enter GUIDED` | немає GPS-фіксу / EKF: чекайте фікс або `method: rc_override` |
| `RF BLOCKED not armed` | заармте ровер, опустіть і знову підніміть перемикач |
