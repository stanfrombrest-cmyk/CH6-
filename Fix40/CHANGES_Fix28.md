# CH6-Fix28 — исправление краша и сохранения Wi-Fi

Дата: 2026-12-16. База: CH6-Fix27.

## Симптомы, которые были у пользователя

1. **Падение устройства**: `Guru Meditation Error: Core 0 panic'ed (IllegalInstruction)`,
   ПК в `httpd_parse_req` (httpd_parse.c:690-691, IDF v6.0), backtrace `CORRUPTED`,
   дамп при каждом падении одинаковый. Падало после нескольких быстрых запросов
   `POST /api/gpio` (переключение реле) — и в любой момент при работе SPA-страницы.
2. **На вкладке «Настройки» не сохраняются логин и пароль Wi-Fi**: после перезагрузки
   в логе `WIFI_MANAGER: No WiFi credentials in NVS - starting AP only`.
   (Сам NVS исправен: состояние реле, настройки RS485 и флаги переживают перезагрузку.)
3. Ошибка в логе загрузки: `E temperature_sensor: temperature_sensor_install(135): Invalid argument`.

## Причина краша (найдена точно)

`CONFIG_LWIP_MAX_SOCKETS=10`, у esp_http_server `max_open_sockets=7` (жёстко в
`HTTPD_DEFAULT_CONFIG` IDF v6.0) + в Fix27 было включено `lru_purge_enable = true`.

Раскладка сокетов: httpd = 7 сессий + 3 служебных = 10, плюс mDNS 2 (UDP),
SNTP 1, DNS 1 — суммарно **14 > 10**. Как только браузер держал 6 keep-alive
соединений (SPA опрашивает `/api/status` раз в секунду, а при быстрых кликах по
реле шлёт `/api/gpio` подряд), сокеты lwIP кончались и сервер при новом accept
ставил в очередь **асинхронное закрытие наименее давней (LRU) сессии**
(`httpd_sess_close_lru` через control-очередь, httpd_main.c:51-70 IDF v6.0).
Сессия удалялась прямо во время разбора следующего запроса на этом же
keep-alive-соединении: парсер продолжал работать с уже освобождённой памятью
(scratch-буфер сессии в IDF v6.0 лежит в куче, httpd_parse.c:508), управление
уходило по испорченным указателям — IllegalInstruction с порчей кадров.

Тот же краш убивал `POST /setup` (форму Wi-Fi) до выполнения обработчика —
поэтому креды «не сохранялись»: NVS не получал запись вовсе.

## Исправления

### 1. Краш: сокеты и LRU-purge (главное)
- `sdkconfig`, `sdkconfig.defaults`: `CONFIG_LWIP_MAX_SOCKETS 10 -> 20`.
- `main/webserver.c` (`webserver_start`): `max_open_sockets = 8` явно
  (httpd 8+3=11 сокетов; mDNS 2 + SNTP 1 + DNS 1 = 15..16 из 20, есть запас
  на net_sync в режиме STA); `lru_purge_enable = false` — при 8 сессиях
  (браузер держит максимум 6 на хост) пурж не нужен; когда сессий нет,
  сервер просто перестаёт слушать accept (`httpd_server` ставит listen_fd в
  select только при `httpd_is_sess_available`) — соединение подождёт и
  подключится позже, БЕЗ гонки закрытия. Стек 16384 из Fix27 сохранён.

### 2. Wi-Fi: честное сохранение с диагностикой
- `main/wifi_manager.c`: `wifi_save_credentials` теперь возвращает
  `esp_err_t`, проверяет каждую операцию NVS (`nvs_open/set_str/commit`),
  валидирует SSID (не пусто, ≤31) и пароль (≤63), пишет в лог результат
  («Креды Wi-Fi сохранены в NVS: SSID ...» или точную ошибку).
- `wifi_apply_credentials` возвращает `bool` (результат NVS-записи) и в
  режиме AP-only не дёргает `esp_wifi_disconnect/connect` безуспешно
  (проверяется код `esp_wifi_set_config`).
- `main/webserver.c` (`setup_post_handler`): при неудаче сохранения
  интерфейсу отдаётся `{"status":"error","error":"..."}` (тост с текстом
  ошибки), при успехе — прежний `{"status":"ok"}` (+`reboot:true` через
  AP-портал); в лог пишется SSID, длина пароля и размер тела.
- `main/webserver_pages.h`: тост формы Wi-Fi показывает текст ошибки,
  сообщение о предстоящей перезагрузке и статус «Wi-Fi выключен».

### 3. Wi-Fi: AP-портал поднимается всегда (AP-ALWAYS)
- `main/wifi_manager.c` (`wifi_manager_start`): снятый чекбокс «Включить
  Wi-Fi» больше не оставляет устройство без сети (раньше был ранний
  return). Радио включается всегда: чекбокс снят → только AP `Relay6_Setup`
  (STA не подключается); чекбокс включён и креды есть → APSTA.

### 4. temperature_sensor: ошибка «Invalid argument»
- В IDF v6.0 `temperature_sensor_install(NULL, ...)` запрещён
  (`ESP_RETURN_ON_FALSE(tsens_config && ret_tsens)` в temperature_sensor.c:135).
  Передаём `TEMPERATURE_SENSOR_CONFIG_DEFAULT(-10, 80)` — точное попадание в
  штатный интервал ESP32-S3 (-10..80). Ошибка из лога загрузки уходит,
  температура чипа на вкладке Log появится.

### 5. Flash 8MB и версия прошивки
- `sdkconfig`: `CONFIG_ESPTOOLPY_FLASHSIZE` 16MB -> **8MB** (у платы 8 МБ,
  таблица разделов занимает 4 МБ; Fix27 нес 16MB в sdkconfig при
  8MB в sdkconfig.defaults).
- Версия прошивки поднята: `ESP32-S3 Relay 6CH 1.1 Fix28` (видна в
  Настройки -> Log), чтобы точно знать, что устройство работает с этой сборкой.

## Что проверить после прошивки
1. В логе загрузки больше нет `temperature_sensor: Invalid argument`.
2. Вкладка Log показывает температуру чипа и версию `1.1 Fix28`.
3. Быстрое переключение реле (несколько кликов подряд) — без Guru Meditation.
4. Настройки -> Wi-Fi: ввести SSID/пароль -> «Wi-Fi сохранён. Устройство
   перезагрузится» -> после перезагрузки STA подключается к роутеру, поле SSID
   заполнено; в логе строка `Креды Wi-Fi сохранены в NVS: SSID '...'`.
