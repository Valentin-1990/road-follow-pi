# ArduRover + VESC по CAN (Flipsky / VESC 75200) на Matek H743

Тут лежить патч до **ArduRover 4.7.3**: він додає драйвер `AP_VESC`, тобто рідний протокол VESC на шині CAN. Також є скрипт збірки і готова прошивка для Matek H743.
Разом із мостом `road_follow/vesc_bridge.py` це дає три можливості:

1. **Керування моторами по CAN.** Виходи SERVOn (газ або ліва/права гусениця) йдуть на VESC пакетами SET_DUTY, SET_CURRENT або SET_RPM. Проводи PWM не потрібні.
2. **Телеметрія VESC в ArduPilot.** Напруга, струм, температури FET і мотора, обороти, мА·год. Вона видна в Mission Planner (ESC telemetry), її можна використати як батарею (`BATT_MONITOR=9`), і вона пишеться в лог.
3. **Ліміти АКБ віддалено.** Їх можна міняти двома способами:
   - **параметрами ArduPilot** `VESC_BCUT_S`, `VESC_BCUT_E`, `VESC_IIN_MAX` — це один PARAM_SET через будь-який MAVLink-лінк, хмару теж;
   - **повноцінним VESC Tool** через MAVLink: CAN forwarding (`CAN_FRAME`) плюс міст на Pi.

> ⚠ Протестовано лише в симуляторі: SITL ArduRover і програмний «VESC», який відповідає за протоколом прошивки vedderb/bldc.
> На реальному VESC 75200 і Matek H743 Slim ще не перевірялось. Перший запуск робіть **колесами в повітрі**.

## Файли

| Файл | Що це |
|---|---|
| `AP_VESC-Rover-4.7.3.patch` | патч до тегу `Rover-4.7.3` (новий `libraries/AP_VESC/` + 7 невеликих правок) |
| `build.sh` | клон ArduPilot, накладання патча, збірка (`./build.sh MatekH743`) |
| `firmware/MatekH743/ardurover.apj` | готова прошивка для Mission Planner → Install Firmware → **Load custom firmware** |

Ціль `MatekH743` — це офіційна прошивка ArduPilot для H743-WING, H743-MINI і H743-SLIM.
Для Slim V3 IMU прописані в hwdef (ICM42688P + ICM42605).
Для **Slim V4** не перевірено. Якщо після прошивки Mission Planner показує «No INS» або «Accels inconsistent», напишіть, що саме показує, і я доберу hwdef.

Повернутися на стокову прошивку можна будь-коли звичайним Install Firmware → Rover.
Параметри `VESC_*` стокова прошивка просто ігнорує.

## Підключення

```
Matek H743 CAN (CANH, CANL, GND) ──── VESC 75200 #1 (CANH, CANL, GND) ──── VESC 75200 #2 ...
```

- **Терминатори 120 Ω** потрібні на обох кінцях шини.
  Перевірка: живлення вимкнене, між CANH і CANL має бути **≈60 Ω**.
  120 Ω означає, що стоїть тільки один терминатор. Майже 0 Ω означає коротке замикання.
- Спільний GND обов'язковий. Довгі проводи CANH і CANL скручуйте в пару.

## Налаштування VESC (VESC Tool, по USB, один раз для кожного)

**App Settings → General:**

| Параметр | Значення | Пояснення |
|---|---|---|
| Controller ID | 10, 11, … | Унікальний для кожного VESC. Не 126: це id мосту. |
| CAN Mode | **VESC** | |
| CAN Baud Rate | **500K** | Тоді на ArduPilot `CAN_P1_BITRATE=500000`. Або 1M на всіх VESC і 1000000 в ArduPilot. |
| CAN Status Message Mode | CAN_STATUS_1_2_3_4_5 | Достатньо 1, 4, 5. |
| CAN Status Rate | 50 Hz | |
| Timeout | 500 ms | Якщо команди по CAN зникнуть, мотор зупиниться сам. |
| App to Use | No App | Або PPM, якщо ще лишаєте PWM, але тоді не підключайте обидва одночасно. |

Напрям обертання краще міняти в VESC Tool (Motor Settings → **Invert Motor Direction**) або через `SERVOn_REVERSED`.

## Параметри ArduPilot

| Параметр | Значення | Пояснення |
|---|---|---|
| `CAN_P1_DRIVER` | 1 | увімкнути CAN1 (після цього перезавантаження) |
| `CAN_P1_BITRATE` | 500000 | як CAN Baud Rate у VESC |
| `CAN_D1_PROTOCOL` | **15** (VESC) | перезавантаження. Після нього з'являться `VESC_*`. |
| `VESC_ID1` / `VESC_OUT1` | 10 / 1 | VESC з Controller ID 10 бере значення з SERVO1 |
| `VESC_ID2` / `VESC_OUT2` | 11 / 3 | другий VESC бере SERVO3 (до 4 VESC) |
| `VESC_MODE` | 0 | 0 Duty — як звичайний регулятор; 1 Current — момент; 2 RPM — швидкість (потрібен налаштований PID у VESC) |
| `VESC_DUTY_MAX` | 0.95 | duty при повному газі |
| `VESC_CUR_MAX` | 40 | А мотора при повному газі (режим Current) |
| `VESC_ERPM_MAX` | 20000 | ERPM при повному газі (режим RPM) |
| `VESC_BRK_CUR` | 0 | гальмівний струм на нулі (Current/RPM); 0 — накат |
| `VESC_POLES` | 14 | полюсів мотора, для RPM у телеметрії |
| `VESC_BCUT_S` / `VESC_BCUT_E` | 0 / 0 | **відсічка АКБ**, В (див. нижче). 0 — не чіпати налаштування VESC. |
| `VESC_IIN_MAX` / `VESC_IIN_MIN` | 0 / -10 | ліміт струму АКБ, А; 0 — не чіпати |
| `VESC_OPTIONS` | 1 | біт 0: не армитись без статусу від кожного VESC; біт 1: записувати ліміти у flash VESC |
| `VESC_RATE` | 50 | Гц команд |

**Skid-steer** (гусениці або ліва/права сторона): `SERVO1_FUNCTION=73` (ThrottleLeft), `SERVO3_FUNCTION=74` (ThrottleRight), `VESC_OUT1=1`, `VESC_OUT2=3`.
**Звичайний ровер:** `SERVO3_FUNCTION=70` (Throttle), `VESC_OUT1=3`.

Як працює керування:
- Значення виходу −1…1 рахується від `SERVOn_MIN`, `SERVOn_TRIM` і `SERVOn_MAX`, тому `SERVOn_REVERSED` теж діє.
- Команди йдуть лише коли ровер **армлений** і ще 0.5 с нулями після дизарму.
- Потім ArduPilot замовкає, і VESC сам зупиняє мотор по своєму Timeout.

**Батарея з телеметрії VESC:** `BATT_MONITOR=9` (ESC). Напруга й струм тоді беруться з VESC, а струм сумується по всіх контролерах.

У SITL перевірено:
- `VESC: id 10 found -> SERVO1` у повідомленнях;
- на газ іде duty 0.54 на обидва VESC, на поворот +0.55 і −0.55;
- телеметрія в `ESC_TELEMETRY_1_TO_4` (48.2 В, 35 °C, RPM, струм);
- зміна `VESC_BCUT_E` доходить до VESC протягом секунди;
- команди припиняються через 0.52 с після дизарму;
- без VESC на шині армування блокується: `PreArm: VESC id 10: no CAN status`.

## Аварійно змінити ліміти АКБ, щоб довезти борт

**Варіант 1, найнадійніший: параметри ArduPilot.**

1. Mission Planner → Config → Full Parameter List (через хмару теж).
2. Наприклад: `VESC_BCUT_S=38`, `VESC_BCUT_E=33`, а якщо просідає під навантаженням, ще `VESC_IIN_MAX=20`.

Як це працює:
- ArduPilot надсилає ці значення **всім** VESC_ID кожну секунду. Нове значення діє ≤1 с після запису параметра.
- Після перезавантаження VESC ArduPilot відновить значення сам.
- Без біта 1 в `VESC_OPTIONS` значення **не записуються у flash VESC**: діють до вимкнення живлення, а потім їх знову ставить ArduPilot.
- Повернути як було: поставте 0. Тоді ArduPilot перестає їх слати, а VESC повертається до своїх налаштувань після перезавантаження.
- Поки `VESC_BCUT_S>0`, ArduPilot **перезаписує** battery cut, виставлений у VESC Tool.

**Варіант 2: повний VESC Tool через MAVLink.** Можна змінити будь-яке налаштування.

```
VESC Tool ──TCP 65102──► міст (Pi) ──MAVLink CAN_FRAME──► польотник ──CAN──► VESC 10, 11
          ◄──────────────            ◄──────────────────            ◄──────
```

ArduPilot уміє пересилати CAN-кадри в MAVLink (`MAV_CMD_CAN_FORWARD`).
VESC Tool про MAVLink нічого не знає, тому міст на Pi перетворює пакети VESC Tool на CAN-буферні кадри VESC і назад.

Як увімкнути:
- **На Pi #2 (road-follow):** веб-сторінка → «VESC Tool через MAVLink» → увімкнути → перезапуск (потрібен MAVLink). Для запуску на Pi #1 або без road-follow є окремий скрипт:
  ```
  python3 tools/vesc_bridge.py --mavlink udpin:0.0.0.0:14570   # вихід mavlink-router / MAVProxy
  ```
- **У VESC Tool:** Connection → **TCP** → адреса Pi, порт 65102 → Connect. Відкриється VESC з найменшим id (налаштування `gateway_id`). **CAN Scan** покаже всі VESC, і їх можна вибирати, як при звичайному підключенні по USB.
- **Якщо ви віддалено** (Starlink або хмара), VESC Tool має дістати TCP-порт Pi, наприклад через VPN (Tailscale, ZeroTier). Інший варіант — запустити `tools/vesc_bridge.py` на своєму ноутбуці на MAVLink-потоці з хмари (`--mavlink udpin:0.0.0.0:14570`, у MAVProxy `output add 127.0.0.1:14570`) і в VESC Tool підключатись до `127.0.0.1:65102`.
- **Швидкість UART між польотником і Pi:** бажано **921600** (`SERIALx_BAUD=921600`, або USB). Читання повної конфігурації VESC — це ~100 CAN-кадрів підряд, і на 115200 частина губиться: VESC Tool покаже таймаут (повторіть читання), а на сторінці моста видно «втрачених відповідей N».
- **Через повільний лінк** читання і запис конфігурації займають секунди. Для аварійної зміни лімітів надійніший варіант 1.
- ⚠ **Не робіть віддалено:** оновлення прошивки VESC, детект мотора (FOC detect), калібровки. Обрив зв'язку посередині може залишити VESC непрацездатним або без руху.

Міст перевірений у SITL (симульований VESC Tool): CAN Scan → [10, 11], FW version обох, 600-байтний пакет туди-назад без помилок, ~0.15 с на запит.

## Технічні деталі

- Кадри extended: `id = (packet << 8) | controller_id`.
  - Команди: SET_DUTY (0), SET_CURRENT (1), SET_CURRENT_BRAKE (2), SET_RPM (3).
  - Ліміти: CONF_(STORE_)BATTERY_CUT (29/30), CONF_(STORE_)CURRENT_LIMITS_IN (23/24).
  - Телеметрія: STATUS 1/2/4/5 (9/14/16/27).
- Міст:
  - буферний протокол FILL_RX_BUFFER(_LONG), PROCESS_RX_BUFFER, PROCESS_SHORT_BUFFER (5–8), CRC16 XMODEM; PING/PONG (17/18) для CAN Scan;
  - CAN id мосту 126;
  - фільтр пересилки ArduPilot `[5,6,7,8,18]`, тож статуси 50 Гц у MAVLink не йдуть.
- `MAV_CMD_CAN_FORWARD` міст повторює кожні 2 с. Без цього ArduPilot зупиняє пересилку через 5 с.
