"""Опис усіх налаштувань для веб-сторінки: назва, підказка, тип, межі і як застосовується.

apply:
  live     — застосовується одразу, на ходу (можна крутити під час руху)
  capture  — камера перепідключиться автоматично
  restart  — потрібен перезапуск програми (кнопка на сторінці)
lock: True — не можна змінювати, поки Pi керує ровером (стан ACTIVE)
show_if: {"шлях": [значення]} — поле показується тільки коли інший параметр має одне з цих значень
"""

ROVER_MODES = ["MANUAL", "ACRO", "STEERING", "HOLD", "LOITER", "GUIDED", "SMART_RTL", "RTL"]


def F(key, kind, label, help="", apply="live", lock=False, **kw):
    d = dict(key=key, kind=kind, label=label, help=help, apply=apply, lock=lock)
    d.update(kw)
    return d


RTSP = {"capture.source": ["rtsp"]}
LOCAL = {"capture.source": ["usb", "csi"]}
OVR = {"switch.method": ["rc_override"]}
THERM = {"thermal.enabled": [True]}
OBS = {"obstacles.enabled": [True]}
VB = {"vesc_bridge.enabled": [True]}

SECTIONS = [
    dict(id="capture", title="Камера", fields=[
        F("capture.source", "choice", "Джерело відео",
          "rtsp — IP-камера; usb — USB-камера; csi — камера Pi на шлейфі; file — відеофайл для тестів. "
          "Кнопка «Знайти камери» вгорі показує, що підключено.",
          apply="capture", lock=True, choices=["rtsp", "usb", "csi", "file"]),
        F("capture.url", "str", "RTSP адреса",
          "rtsp://логін:пароль@IP:554/... — краще саб-потік 640x360, 10–15 fps, H.264.",
          apply="capture", lock=True, secret=True, show_if=RTSP),
        F("capture.backend", "choice", "Декодер", "ffmpeg — програмний; gstreamer — апаратний декодер Pi 4.",
          apply="capture", lock=True, choices=["ffmpeg", "gstreamer"], show_if=RTSP),
        F("capture.gst_pipeline", "text", "GStreamer pipeline", "{url} підставляється автоматично.",
          apply="capture", lock=True, show_if={"capture.source": ["rtsp"], "capture.backend": ["gstreamer"]}),
        F("capture.usb_device", "str", "USB пристрій",
          "/dev/video0 або стабільний /dev/v4l/by-id/... (не міняється після перезавантаження).",
          apply="capture", lock=True, show_if={"capture.source": ["usb"]}),
        F("capture.usb_fourcc", "choice", "Формат USB",
          "MJPG — стиснений, дозволяє більше fps і роздільність; YUYV — без стиснення; auto — як дасть камера.",
          apply="capture", lock=True, choices=["MJPG", "YUYV", "auto"], show_if={"capture.source": ["usb"]}),
        F("capture.csi_camera", "int", "Номер CSI камери", "На Pi 4 один роз'єм — 0.",
          apply="capture", lock=True, min=0, max=3, step=1, show_if={"capture.source": ["csi"]}),
        F("capture.width", "int", "Ширина кадру, px",
          "Для обробки достатньо 640. Камера може підібрати найближчий підтримуваний розмір.",
          apply="capture", lock=True, min=160, max=1920, step=16, show_if=LOCAL),
        F("capture.height", "int", "Висота кадру, px", apply="capture", lock=True,
          min=120, max=1080, step=8, show_if=LOCAL),
        F("capture.fps", "float", "Кадрів/с", "10–15 достатньо; більше — більше навантаження.",
          apply="capture", lock=True, min=1, max=60, step=1, show_if=LOCAL),
        F("capture.file", "str", "Відеофайл", "Шлях до файлу на Pi (крутиться по колу).",
          apply="capture", lock=True, show_if={"capture.source": ["file"]}),
        F("capture.rotate", "choice", "Поворот, °", "Якщо камера встановлена догори дриґом або набік.",
          apply="capture", choices=[0, 90, 180, 270]),
        F("capture.flip", "choice", "Дзеркало", apply="capture", choices=["none", "horizontal", "vertical"]),
        F("capture.swap_rb", "bool", "Поміняти червоний і синій",
          "Якщо на відео дорога синювата, а трава фіолетова.", apply="capture"),
        F("capture.max_frame_age_s", "float", "Макс. вік кадру, с",
          "Старший кадр вважається «дороги не бачу».", min=0.1, max=3, step=0.05),
    ]),
    dict(id="thermal", title="Тепловізор", fields=[
        F("thermal.enabled", "bool", "Тепловізор",
          "Увімкнути обробку тепловізійного кадру (автоконтраст, CLAHE). Джерело вибирається у вкладці «Камера».",
          apply="capture", lock=True),
        F("thermal.format", "choice", "Формат даних",
          "palette — камера віддає готову картинку (IP-тепловізори, більшість USB); "
          "y16 — 16-бітні сирі дані (FLIR Lepton/PureThermal); tc001 — InfiRay P2 Pro / TOPDON TC001 та клони.",
          apply="capture", lock=True, choices=["palette", "y16", "tc001"], show_if=THERM),
        F("thermal.agc_low_pct", "float", "Автоконтраст: нижня межа, %", min=0, max=20, step=0.5, show_if=THERM),
        F("thermal.agc_high_pct", "float", "Автоконтраст: верхня межа, %", min=80, max=100, step=0.5, show_if=THERM),
        F("thermal.agc_min_span", "float", "Мін. діапазон",
          "Не дає розтягувати шум на весь контраст на рівній сцені (у сирих одиницях).",
          min=1, max=2000, step=1, show_if=THERM),
        F("thermal.agc_smooth", "float", "Згладжування контрасту", "Менше — стабільніше, без мерехтіння.",
          min=0.01, max=1, step=0.01, show_if=THERM),
        F("thermal.clahe", "bool", "Підсилення локального контрасту (CLAHE)", show_if=THERM),
        F("thermal.clahe_clip", "float", "CLAHE сила", min=0.5, max=8, step=0.1, show_if=THERM),
        F("thermal.invert", "bool", "Black-hot (тепле темне)", show_if=THERM),
        F("thermal.denoise", "bool", "Шумозаглушення", show_if=THERM),
        F("thermal.palette", "choice", "Палітра для показу",
          "Тільки для сторінки і стріму; детектор і трекер працюють із сірим.",
          choices=["gray", "inferno", "iron", "jet", "magma", "bone", "turbo"], show_if=THERM),
    ]),
    dict(id="detector", title="Детектор дороги", fields=[
        F("detector.horizon_frac", "float", "Горизонт",
          "Частка висоти кадру зверху, яка ігнорується (небо, ліс). Блакитна лінія. Можна клікнути по відео.",
          min=0.0, max=0.9, step=0.01),
        F("detector.hfov_deg", "float", "Кут огляду камери, °", "Горизонтальний FOV з даташиту камери.",
          min=20, max=180, step=1),
        F("detector.camera_center_offset_px", "int", "Зміщення камери від осі, px",
          "Якщо камера стоїть не по центру платформи (+ = вправо), у px обробленого кадру.", min=-100, max=100, step=1),
        F("detector.proc_width", "int", "Ширина обробки, px",
          "Кадр зменшується до цієї ширини. Більше — точніше, але повільніше.", min=160, max=640, step=16),
        F("detector.seed_width_frac", "float", "Зразок дороги: ширина",
          "Бірюзовий прямокутник має бути тільки на дорозі.", min=0.05, max=0.8, step=0.01),
        F("detector.seed_height_frac", "float", "Зразок дороги: висота", min=0.03, max=0.4, step=0.01),
        F("detector.mahal_thresh", "float", "Поріг маски",
          "Більше — маска «жирніша» (може протікати в траву); менше — «дірява».", min=2, max=40, step=0.5),
        F("detector.l_std_floor", "float", "Допуск яскравості",
          "Більше — стійкіше до тіней/відблисків; менше — краще відділяє світлий пісок від сухої трави.",
          min=1, max=80, step=1),
        F("detector.chroma_std_floor", "float", "Допуск кольору", min=0.5, max=30, step=0.5),
        F("detector.texture_std_floor", "float", "Допуск текстури", min=0.5, max=40, step=0.5),
        F("detector.model_alpha", "float", "Швидкість адаптації моделі",
          "Як швидко модель дороги підлаштовується під зміну покриття.", min=0.0, max=0.5, step=0.01),
        F("detector.rows", "int", "Рядків сканування", min=8, max=60, step=1),
        F("detector.min_valid_rows", "int", "Мін. знайдених рядків", min=3, max=40, step=1),
        F("detector.min_road_width_frac", "float", "Мін. ширина дороги", "Частка ширини кадру біля платформи.",
          min=0.02, max=0.6, step=0.01),
        F("detector.lookahead_frac", "float", "Точка прицілювання",
          "Наскільки далеко дивитися вперед (частка висоти зони дороги). Більше — плавніше, але різкі повороти зрізає.",
          min=0.1, max=0.95, step=0.01),
        F("detector.poly_degree", "choice", "Форма лінії", "1 — пряма, 2 — дуга (повороти).", choices=[1, 2]),
        F("detector.vanish_k", "float", "Модель перспективи", "Де сходиться дорога над зоною обробки.",
          min=0.0, max=1.0, step=0.01),
        F("detector.smooth_alpha", "float", "Згладжування",
          "1 — без згладжування, менше — плавніше, але з запізненням.", min=0.05, max=1.0, step=0.05),
    ]),
    dict(id="target", title="Їзда до точки", fields=[
        F("target.cruise_thrust", "float", "Швидкість до цілі", "Як «Швидкість руху» в регуляторі.",
          min=0, max=1, step=0.01),
        F("target.slow_near", "float", "Сповільнення біля цілі", "0 — ні; 1 — майже до нуля перед ціллю.",
          min=0, max=1, step=0.05),
        F("target.box_frac", "float", "Розмір рамки", "Частка ширини кадру. Якщо мало деталей — збільшиться сама.",
          min=0.03, max=0.3, step=0.01),
        F("target.min_texture", "float", "Мін. деталей у рамці", min=1, max=30, step=1),
        F("target.min_confidence", "float", "Мін. впевненість", min=0, max=1, step=0.05),
        F("target.match_thresh", "float", "Поріг збігу (ціль видно)", min=0.3, max=0.95, step=0.01),
        F("target.reacquire_thresh", "float", "Поріг повторного захоплення",
          "Після втрати (перекриття гілкою тощо). Вище — менше хибних захоплень схожих об'єктів.",
          min=0.4, max=0.98, step=0.01),
        F("target.reacquire_growth_px", "float", "Ріст радіуса пошуку, px/с", min=5, max=200, step=5),
        F("target.verify_thresh", "float", "Поріг перевірки", min=0.2, max=0.9, step=0.01),
        F("target.template_update", "float", "Оновлення шаблону", min=0, max=0.3, step=0.01),
        F("target.lost_timeout_s", "float", "Втрачено -> стоп через, с", min=0.3, max=10, step=0.1),
        F("target.arrive_y_frac", "float", "Прибуття: ціль внизу кадру на",
          "Частка висоти кадру. Ціль на землі опускається вниз при наближенні.", min=0.5, max=1.0, step=0.01),
        F("target.arrive_scale", "float", "Прибуття: збільшення рамки, разів", min=1.5, max=10, step=0.1),
        F("target.max_time_s", "float", "Макс. час до цілі, с", min=10, max=3600, step=10),
    ]),
    dict(id="control", title="Регулятор", fields=[
        F("control.k_angle", "float", "Kп кута", "рад/с повороту на рад кута до точки прицілювання.",
          min=0, max=5, step=0.05),
        F("control.k_angle_d", "float", "Kд кута", "Гасить виляння.", min=0, max=2, step=0.01),
        F("control.k_offset", "float", "K зсуву", "Тягне до центру дороги.", min=0, max=3, step=0.05),
        F("control.max_yaw_rate", "float", "Макс. швидкість повороту, рад/с", min=0.05, max=3, step=0.05),
        F("control.max_yaw_accel", "float", "Макс. прискорення повороту, рад/с²", min=0.1, max=10, step=0.1),
        F("control.cruise_thrust", "float", "Швидкість руху",
          "guided: частка від WP_SPEED; rc_override: частка ходу газу.", min=0, max=1, step=0.01),
        F("control.min_thrust_frac", "float", "Мін. швидкість на поворотах", "Частка від крейсерської.",
          min=0, max=1, step=0.05),
        F("control.slowdown_per_rad", "float", "Гальмування на поворотах", min=0, max=5, step=0.1),
        F("control.min_confidence", "float", "Мін. впевненість", "Нижче — дорога вважається втраченою.",
          min=0, max=1, step=0.01),
        F("control.lost_timeout_s", "float", "Час до зупинки без дороги, с", min=0.1, max=5, step=0.1),
    ]),
    dict(id="switch", title="Перемикач і режими", fields=[
        F("switch.channel", "int", "RC-канал перемикача",
          "У ArduRover цей канал має бути вільним: RCx_OPTION = 0 і не MODE_CH. Рух каналів видно зліва.",
          lock=True, min=1, max=18, step=1),
        F("switch.on_pwm", "int", "PWM «увімкнено» (вище)", lock=True, min=900, max=2100, step=10),
        F("switch.off_pwm", "int", "PWM «вимкнено» (нижче)", lock=True, min=900, max=2100, step=10),
        F("switch.method", "choice", "Спосіб керування",
          "guided — GUIDED + SET_ATTITUDE_TARGET (потрібен GPS); rc_override — MANUAL + підміна каналів (без GPS).",
          lock=True, choices=["guided", "rc_override"]),
        F("switch.auto_mode", "choice", "Режим автопілота (guided)", lock=True, choices=["GUIDED"],
          show_if={"switch.method": ["guided"]}),
        F("switch.release_mode", "choice", "Режим при вимкненні", lock=True, choices=ROVER_MODES),
        F("switch.rc_loss_mode", "choice", "Режим при втраті пульта", lock=True, choices=ROVER_MODES),
        F("switch.require_armed", "bool", "Вмикати тільки якщо armed", lock=True),
        F("switch.engage_timeout_s", "float", "Тайм-аут перемикання режиму, с", lock=True, min=0.5, max=10, step=0.5),
        F("switch.road_lost_hold_s", "float", "Без дороги -> HOLD через, с", min=0.5, max=20, step=0.5),
        F("switch.allow_web_engage", "bool", "Дозволити старт зі сторінки",
          "Кнопка «▶ Їхати» без перемикача на пульті. Кнопка «■ СТОП» працює завжди.", lock=True),
        F("switch.stop_mode", "choice", "Режим кнопки «СТОП»", lock=True, choices=["HOLD", "MANUAL"]),
        F("switch.rc_loss_in_target", "choice", "Втрата пульта під час їзди до точки",
          "hold — зупинитись; continue — їхати до цілі далі (під кронами, у тунелі). "
          "Failsafe самого ArduRover теж треба налаштувати — див. INSTALL.md.",
          lock=True, choices=["hold", "continue"]),
        F("switch.rc_override.steer_ch", "int", "rc_override: канал керма", lock=True, min=1, max=18, step=1, show_if=OVR),
        F("switch.rc_override.steer_trim", "int", "rc_override: кермо центр, PWM", lock=True, min=900, max=2100, step=5, show_if=OVR),
        F("switch.rc_override.steer_span", "int", "rc_override: кермо хід, PWM", lock=True, min=0, max=600, step=5, show_if=OVR),
        F("switch.rc_override.steer_reversed", "bool", "rc_override: реверс керма", lock=True, show_if=OVR),
        F("switch.rc_override.throttle_ch", "int", "rc_override: канал газу", lock=True, min=1, max=18, step=1, show_if=OVR),
        F("switch.rc_override.throttle_trim", "int", "rc_override: газ нуль, PWM",
          "1500 для реверсивного газу, 1000 без реверсу.", lock=True, min=900, max=2100, step=5, show_if=OVR),
        F("switch.rc_override.throttle_span", "int", "rc_override: газ хід, PWM",
          "PWM при повному газі = нуль + хід. Газ від Pi = нуль + «Швидкість руху» × хід. "
          "Реверсивний: RC3_MAX − RC3_TRIM (≈500); без реверсу: RC3_MAX − RC3_MIN (≈1000).", lock=True, min=0, max=1000, step=5, show_if=OVR),
        F("switch.rc_override.throttle_reversed", "bool", "rc_override: реверс газу", lock=True, show_if=OVR),
    ]),
    dict(id="mavlink", title="MAVLink", fields=[
        F("mavlink.enabled", "bool", "MAVLink увімкнено", "Вимкнено — тільки бачення, без зв'язку з ровером.",
          apply="restart", lock=True),
        F("mavlink.control_enabled", "bool", "Дозволити керування",
          "Вмикає реакцію на перемикач пульта. Вимкнено — тільки телеметрія.", apply="restart", lock=True),
        F("mavlink.url", "str", "Підключення",
          "/dev/serial0 (UART напряму), /dev/ttyACM0 (USB) або udpin:0.0.0.0:14560 (через Pi #1).",
          apply="restart", lock=True),
        F("mavlink.baud", "choice", "Швидкість UART", "Має збігатися з SERIALx_BAUD.", apply="restart", lock=True,
          choices=[0, 57600, 115200, 230400, 460800, 921600]),
        F("mavlink.source_system", "int", "SYSID", "Такий самий, як SYSID_THISMAV ровера.",
          apply="restart", lock=True, min=1, max=255, step=1),
        F("mavlink.source_component", "int", "Компонент", "191 = onboard computer.",
          apply="restart", lock=True, min=1, max=255, step=1),
        F("mavlink.rate_hz", "float", "Частота команд, Гц", min=2, max=30, step=1),
        F("mavlink.rc_timeout_s", "float", "Тайм-аут пульта, с",
          "Стільки без RC_CHANNELS = пульт втрачено.", lock=True, min=0.2, max=3, step=0.1),
        F("mavlink.send_telemetry", "bool", "Слати rf_conf/rf_ang/rf_off у GCS"),
    ]),
    dict(id="vesc_bridge", title="VESC Tool через MAVLink", fields=[
        F("vesc_bridge.enabled", "bool", "Міст для VESC Tool",
          "VESC Tool підключається по TCP до цієї Pi, а пакети йдуть на CAN польотника через MAVLink "
          "(CAN_FRAME). Потрібен MAVLink і CAN_P1_DRIVER=1 на польотнику.", apply="restart"),
        F("vesc_bridge.port", "int", "TCP порт", "У VESC Tool: Connection -> TCP.", apply="restart",
          min=1024, max=65535, step=1, show_if=VB),
        F("vesc_bridge.bus", "int", "Шина CAN", "1 = CAN1.", apply="restart", min=1, max=2, step=1, show_if=VB),
        F("vesc_bridge.bridge_id", "int", "CAN id мосту", "Менше 128 і не зайнятий жодним VESC.",
          apply="restart", min=0, max=127, step=1, show_if=VB),
        F("vesc_bridge.gateway_id", "str", "VESC за замовчуванням",
          "Номер VESC, з яким VESC Tool говорить «як по USB»; auto — найменший знайдений.",
          apply="restart", show_if=VB),
        F("vesc_bridge.frame_interval_ms", "float", "Пауза між кадрами, мс",
          "UART 115200 — 3 мс, 921600 або USB — 1 мс.", apply="restart", min=0.5, max=20, step=0.5,
          show_if=VB),
    ]),
    dict(id="obstacles", title="Перешкоди", fields=[
        F("obstacles.enabled", "bool", "Виявляти перешкоди (нейромережа)",
          "Модель шукає перешкоди в коридорі перед ровером: далеко — об'їзд, близько — стоп. "
          "Стандартна модель знає людей, тварин, техніку; ями, рови, колоди — тільки своя навчена модель.",
          apply="restart", lock=True),
        F("obstacles.model", "str", "Файл моделі (ONNX)", "Відносно папки програми, напр. models/yolo11n_320.onnx.",
          apply="restart", lock=True, show_if=OBS),
        F("obstacles.input_size", "int", "Розмір входу", "Менше — швидше, але гірше бачить дрібне/далеке.",
          apply="restart", lock=True, min=160, max=640, step=32, show_if=OBS),
        F("obstacles.threads", "int", "Потоків процесора", apply="restart", lock=True, min=1, max=4, step=1,
          show_if=OBS),
        F("obstacles.rate_hz", "float", "Частота моделі, Гц", min=0.5, max=15, step=0.5, show_if=OBS),
        F("obstacles.conf", "float", "Мін. впевненість", min=0.1, max=0.9, step=0.05, show_if=OBS),
        F("obstacles.classes", "str", "Класи-перешкоди",
          "Через кому, як у моделі (англ. для стандартної). Порожньо — всі.", show_if=OBS),
        F("obstacles.corridor_width", "float", "Ширина коридору",
          "Ширина ровера з запасом біля низу кадру, частка ширини кадру (біла трапеція на відео).",
          min=0.1, max=1.0, step=0.02, show_if=OBS),
        F("obstacles.bottom_dist_m", "float", "Відстань до низу кадру, м",
          "Поставте ровер на рівному і виміряйте рулеткою від камери до точки на землі, яку видно в самому "
          "низу кадру. Від цього рахуються всі відстані.", min=0.2, max=10, step=0.05, show_if=OBS),
        F("obstacles.horizon_frac", "float", "Горизонт для відстаней",
          "Фіолетовий пунктир: де рівна земля сходиться з небом (на рівному місці). Вище — далекі відстані "
          "більші. Не те саме, що «Горизонт» детектора дороги.", min=0.05, max=0.9, step=0.01, show_if=OBS),
        F("obstacles.warn_dist_m", "float", "Об'їзд ближче за, м",
          "Помаранчева позначка на коридорі. Якщо об'їхати ніде — тут же і стоп.", min=1, max=40, step=0.5,
          show_if=OBS),
        F("obstacles.stop_dist_m", "float", "Стоп ближче за, м",
          "Червона позначка. Має бути більше за шлях зупинки: швидкість × реакція (панель «Перешкоди») + "
          "гальмування + запас.", min=0.2, max=20, step=0.1, show_if=OBS),
        F("obstacles.avoid_zone", "float", "Зона пошуку проїзду, разів", min=1.0, max=6, step=0.25, show_if=OBS),
        F("obstacles.stay_on_road", "bool", "Об'їжджати тільки по дорозі", show_if=OBS),
        F("obstacles.pass_margin", "float", "Запас при об'їзді", "У півширинах коридору від краю перешкоди.",
          min=1.0, max=3.0, step=0.1, show_if=OBS),
        F("obstacles.k_avoid", "float", "Сила об'їзду", "рад/с повороту на рад кута до точки проїзду.",
          min=0, max=5, step=0.1, show_if=OBS),
        F("obstacles.return_zone", "float", "Не повертати, поки перешкода ближче",
          "У півширинах коридору збоку від центру.", min=1.0, max=5, step=0.1, show_if=OBS),
        F("obstacles.pass_s", "float", "Після об'їзду не повертати, с",
          "Камера не бачить перешкоду збоку. Збільште для довгих перешкод (авто ~4.5 м) або повільного руху.", min=0, max=5, step=0.1, show_if=OBS),
        F("obstacles.avoid_max_yaw_frac", "float", "Макс. поворот об'їзду", "Частка від макс. швидкості повороту.",
          min=0, max=1, step=0.05, show_if=OBS),
        F("obstacles.avoid_slow", "float", "Газ під час об'їзду", min=0, max=1, step=0.05, show_if=OBS),
        F("obstacles.confirm_n", "int", "Підтвердження, результатів", min=1, max=5, step=1, show_if=OBS),
        F("obstacles.clear_s", "float", "Після зникнення чекати, с", min=0, max=10, step=0.5, show_if=OBS),
        F("obstacles.max_age_s", "float", "Макс. вік результату, с", min=0.3, max=5, step=0.1, show_if=OBS),
        F("obstacles.no_data_action", "choice", "Якщо модель не працює",
          "stop — стояти (безпечніше); ignore — їхати без перевірки перешкод.",
          choices=["stop", "ignore"], show_if=OBS),
        F("obstacles.on_block", "choice", "При перешкоді на шляху",
          "wait — стояти і чекати, поки звільниться; hold — одразу HOLD.", choices=["wait", "hold"], show_if=OBS),
        F("obstacles.block_timeout_s", "float", "Чекати до HOLD, с", min=1, max=300, step=1,
          show_if={"obstacles.enabled": [True], "obstacles.on_block": ["wait"]}),
    ]),
    dict(id="stream", title="RTSP стрім", fields=[
        F("stream.enabled", "bool", "RTSP-стрім у локальну мережу",
          "Адреса: rtsp://IP-Pi:порт/шлях (показана в «Стан»). Кодування йде, тільки коли хтось дивиться.",
          apply="restart"),
        F("stream.content", "choice", "Що транслювати", "overlay — з розміткою; raw — чисте відео.",
          choices=["overlay", "raw"]),
        F("stream.port", "int", "Порт", apply="restart", min=1, max=65535, step=1),
        F("stream.path", "str", "Шлях", "Остання частина адреси, напр. road.", apply="restart"),
        F("stream.width", "int", "Ширина", apply="restart", min=160, max=1920, step=16),
        F("stream.height", "int", "Висота", apply="restart", min=120, max=1080, step=8),
        F("stream.fps", "int", "Кадрів/с", apply="restart", min=1, max=30, step=1),
        F("stream.bitrate_kbps", "int", "Бітрейт, кбіт/с", apply="restart", min=100, max=8000, step=100),
        F("stream.encoder", "choice", "Кодер",
          "x264 — програмний; v4l2h264enc — апаратний Pi 4 (менше CPU); openh264 — програмний.",
          apply="restart", choices=["x264", "v4l2h264enc", "openh264"]),
        F("stream.user", "str", "Логін для перегляду", "Порожньо — без пароля.", apply="restart"),
        F("stream.password", "str", "Пароль для перегляду", apply="restart", secret=True),
    ]),
    dict(id="debug", title="Веб і запис", fields=[
        F("debug.view", "choice", "Що показувати", "overlay — з розміткою, raw — як є, mask — тільки маска.",
          choices=["overlay", "raw", "mask"]),
        F("debug.web_fps", "float", "Кадрів/с у браузері", min=1, max=30, step=1),
        F("debug.jpeg_quality", "int", "Якість JPEG", min=20, max=95, step=5),
        F("debug.web_password", "str", "Пароль сторінки",
          "Порожньо — без пароля. Логін будь-який. Діє одразу.", secret=True),
        F("debug.web_port", "int", "Порт веб-сервера", apply="restart", min=1, max=65535, step=1),
        F("debug.record_every_n", "int", "Запис кадрів: кожен N-й", "0 — не записувати.", min=0, max=300, step=1),
        F("debug.record_dir", "str", "Папка запису"),
    ]),
]

FIELDS = {f["key"]: f for s in SECTIONS for f in s["fields"]}


def coerce(field, raw):
    """Перетворити значення з браузера у правильний тип; ValueError, якщо не можна."""
    k = field["kind"]
    if k == "bool":
        if isinstance(raw, str):
            return raw.lower() in ("1", "true", "yes", "on")
        return bool(raw)
    if k in ("int", "float"):
        v = float(raw)
        if v != v:
            raise ValueError("NaN")
        if "min" in field and v < field["min"]:
            raise ValueError(f"менше за {field['min']}")
        if "max" in field and v > field["max"]:
            raise ValueError(f"більше за {field['max']}")
        return int(round(v)) if k == "int" else v
    if k == "choice":
        for c in field["choices"]:
            if str(c) == str(raw):
                return c
        raise ValueError(f"допустимо: {field['choices']}")
    return str(raw)
