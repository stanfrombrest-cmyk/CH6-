#pragma once
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "esp_err.h"
#include "esp_timer.h"
#include "webserver.h"   // <-- ДОБАВЛЕНО: определение dm4_status_t

// Плата Waveshare ESP32-S3-Relay-6CH: изолированный RS485 на
// GPIO17 (TXD) и GPIO18 (RXD); терминатор 120R включается джампером.
#define RS485_TX_GPIO           17
#define RS485_RX_GPIO           18

#define RS485_DEFAULT_BAUD      9600
#define RS485_DEFAULT_ADDR      1
#define RS485_DEFAULT_TIMEOUT   100

// Карта slave-регистров (Modbus Poll)
//   48     Wi-Fi (0/1)                        R
//   64..69 реле 1..6 (0/1, ШИМ — яркость x10 %) RW
//   240    число правил автоматизации         R
//   256..259 IP-адрес: 4 октета (256=октет1 .. 259=октет4) R
//   1000+  регистры правил автоматизации      R

// Fix7: результат эхо-теста удалён (тест убран из интерфейса по решению владельца)

typedef enum {
    RS485_MODE_SLAVE = 0,
    RS485_MODE_MASTER = 1
} rs485_mode_t;

// Fix3: два протокола шины RS485 — Modbus RTU и XYE (Midea, 4800 8N1)
typedef enum {
    RS485_PROTO_MODBUS = 0,
    RS485_PROTO_XYE    = 1
} rs485_proto_t;

typedef struct {
    rs485_mode_t  mode;
    uint32_t      baud_rate;
    uint8_t       slave_address;
    uint16_t      timeout_ms;
    rs485_proto_t proto;        // Fix3: протокол шины (сохраняется в NVS)
} rs485_config_t;

// ============================================
// Fix3: протокол XYE (адаптация сниффера/эмулятора vl4d/xye)
// ============================================
#define XYE_MAX_IDS     0x3F     // id устройств 0..63
#define XYE_BROADCAST   0xFF
#define XYE_EMU_MAX     8        // максимум эмулируемых устройств
#define XYE_MAX_TASKS   8        // максимум заданий опроса
#define XYE_MAX_DEVICES 64       // хранилище статусов устройств шины
#define XYE_LOG_MAX     24       // строк журнала кадров для веб-интерфейса

// Команды XYE
#define XYE_C_QUERY     0xC0     // опрос статуса
#define XYE_C_SET       0xC3     // запись настроек
#define XYE_C_LOCK      0xCC     // блокировка пульта
#define XYE_C_UNLOCK    0xCD     // разблокировка

// Состояние устройства XYE — 24 байта статуса в кадре-ответе (32 байта).
// Раскладка как в serialize_state/1 Erlang-эмулятора vl4d/xye.
typedef struct {
    uint8_t  id;        // адрес устройства 0..0x3F
    uint8_t  cap1;      // возможности 1
    uint8_t  cap2;      // возможности 2
    uint8_t  oper;      // режим: 0x00 выкл, 0x80 авто, 0x88 охл, 0x82 осуш, 0x84 нагрев, 0x81 вент
    uint8_t  fan;       // вентилятор: 0x80 авто, 0x01 высок, 0x02 сред, 0x03/0x04 низк
    uint8_t  temp;      // уставка, °C (0xFF — не задано)
    uint8_t  t1;        // T1 raw: °C = (raw-40)/2 при 40..238
    uint8_t  t2a;       // T2A raw
    uint8_t  t2b;       // T2B raw
    uint8_t  t3;        // T3 raw
    uint8_t  current;   // ток, А (0xFF — нет данных)
    uint8_t  ff03;      // частота (0xFF — нет данных)
    uint8_t  on;        // таймер включения (биты 15мин/30мин/1ч/2ч/4ч/8ч/16ч, 0x80 — недейств.)
    uint8_t  off;       // таймер выключения
    uint8_t  run;       // признак работы (1 — работает)
    uint8_t  mode;      // флаги режима: 0x01 ECO, 0x02 turbo, 0x04 swing, 0x88 vent
    uint8_t  water;     // бит 0x04 — водяной насос работает
    bool     locked;    // пульт заблокирован (бит 0x80 байта water в кадре)
    uint16_t err;       // маска ошибок (биты -> E0..E15)
    uint16_t protect;   // маска защит (биты -> P0..P15)
    uint8_t  ccm;       // связь CCM
    uint8_t  l1, l2, l3; // резерв
} xye_state_t;

// Задание активного опроса (мастер XYE)
typedef struct {
    bool     used;
    bool     paused;
    uint8_t  id;             // 0..0x3F; id=0 — режим «скан 0-63» (перебор всех адресов)
    uint8_t  scan_id;        // Fix35: текущий адрес перебора для задания id=0
    uint32_t interval_ms;    // пауза между опросами
    uint32_t timeout_ms;     // таймаут ожидания ответа
    uint32_t req;            // отправлено запросов
    uint32_t resp;           // получено ответов
    uint32_t err;            // ошибок (таймаут)
    int64_t  next_us;        // время следующего опроса (внутреннее)
} xye_task_t;

// Строка журнала кадров (для веб-интерфейса)
typedef struct {
    uint32_t seq;                    // сквозной номер
    char     ts[16];                 // "ЧЧ:ММ:СС.ммм" (uptime)
    char     dir[14];                // ЗАПРОС / ЗАПРОС (ШИР) / ОТВЕТ / ЭХО / КАДР ?
    int      id;                     // id устройства или -1
    uint8_t  cmd;                    // команда 0xC0/0xC3/0xCC/0xCD
    char     info[100];              // название команды + расшифровка
    char     hex[104];               // hex-дамп кадра
    bool     crc_ok;
} xye_log_t;

// Конфигурация эмулятора устройства XYE
typedef struct {
    bool     enabled;
    uint8_t  first_id;       // id первого эмулируемого устройства
    uint8_t  count;          // количество (first_id..first_id+count-1)
} xye_emu_cfg_t;

// Устройство, услышанное на шине (последний статус)
typedef struct {
    bool        used;
    uint8_t     id;
    xye_state_t st;
    int64_t     updated_us;  // время последнего обновления (esp_timer)
    uint32_t    count;       // сколько ответов принято
} xye_dev_t;

// Инициализация и настройка
void         rs485_init(void);
void         rs485_get_config(rs485_config_t *config);
esp_err_t    rs485_set_config(const rs485_config_t *config);
bool         rs485_is_initialized(void);

// Это вызывается из main.c, чтобы модуль знал текущее состояние устройства
void         rs485_set_status_ptr(dm4_status_t *status);   // <-- ИСПРАВЛЕНО

// API для режима MASTER Modbus (синхронные вызовы)
// Fix7: единые функции для всех типов данных Modbus:
//   fc_read:  1=Coils, 2=Discrete Inputs, 3=Holding Registers, 4=Input Registers
//             (для 1/2 в values[] возвращаются 0/1)
//   fc_write: 5=Write Single Coil (value 0/1), 6=Write Single Holding Register
esp_err_t    rs485_master_read(uint8_t slave_addr, uint8_t fc_read,
                               uint16_t reg_addr, uint16_t count, uint16_t *values);
esp_err_t    rs485_master_write(uint8_t slave_addr, uint8_t fc_write,
                                uint16_t reg_addr, uint16_t value);

// Статистика (для веба)
uint32_t     rs485_get_frame_count(void);
uint32_t     rs485_get_error_count(void);

// Диагностика шины упрощена: эхо-тест удалён.
uint32_t     rs485_get_rx_total(void);             // всего байт принято UART (с старта)
uint32_t     rs485_get_tx_total(void);             // всего байт отправлено UART

// ============================================
// Fix8: Modbus-объекты — сохранённые регистры с именами и флагом MQTT.
// Создаются значком сохранения в таблице чтения (RS485 -> Входы/IO),
// опрашиваются polling-задачей, публикуются в Home Assistant как sensor.
// Хранятся в NVS (namespace "mbmap"), переживают перезагрузку.
// ============================================
#define RS485_ENTITY_MAX        32     // максимум объектов
#define RS485_ENTITY_NAME_LEN   24     // длина имени объекта

typedef struct {
    bool     used;
    uint8_t  slave;                  // адрес slave (1..247)
    uint8_t  fc;                     // 1=Coils, 2=Discrete Inputs, 3=Holding, 4=Input
    uint16_t reg;                    // адрес регистра
    char     name[RS485_ENTITY_NAME_LEN];  // имя (friendly_name в HA)
    bool     mqtt;                   // публикация в HA включена
    uint16_t value;                  // последнее прочитанное значение
    bool     ok;                     // последний опрос успешен
    bool     net;                    // Fix11: публикация в локальную сеть (значок NET).
                                     // Встаёт в паддинг структуры — размер blob'а
                                     // не меняется, старые записи NVS совместимы.
    int64_t  last_ms;                // время последнего успешного опроса (esp_timer, мс)
} rs485_entity_t;

int          rs485_entity_add(uint8_t slave, uint8_t fc, uint16_t reg, const char *name); // -> индекс или -1
int          rs485_entity_count(void);       // число used-объектов
bool         rs485_entity_get(int idx, rs485_entity_t *out);
bool         rs485_entity_set_name(int idx, const char *name);
bool         rs485_entity_set_mqtt(int idx, bool en);
bool         rs485_entity_set_net(int idx, bool en);   // Fix11: значок NET
bool         rs485_entity_delete(int idx);
void         rs485_entities_save(void);      // принудительно сохранить список в NVS
void         rs485_config_save(void);        // Fix10: сохранить конфиг RS485 (baud/mode/addr/timeout/proto)
void         rs485_poll_cfg_save(void);      // Fix10: сохранить таблицу постоянного опроса

// ============================================
// Fix8: постоянный опрос (реальное время) текущей таблицы чтения +
// всех Modbus-объектов. Запускается кнопкой «Чтение» (СТОП — остановка),
// конфигурация и автостарт сохраняются в NVS (namespace "rs485", ключи mbp_*).
// ============================================
typedef struct {
    uint8_t  slave;            // адрес slave таблицы
    uint8_t  fc;               // тип регистров таблицы (1..4)
    uint16_t reg;              // начальный адрес таблицы
    uint16_t count;            // число регистров таблицы
    uint32_t interval_ms;      // частота опроса (между циклами)
    bool     running;          // опрос идёт
    bool     autostart;        // запускать опрос после перезагрузки
} rs485_poll_cfg_t;

void         rs485_poll_apply(const rs485_poll_cfg_t *cfg, bool save_nvs); // старт/стоп (+autostart в NVS)
void         rs485_poll_get_cfg(rs485_poll_cfg_t *out);      // running + autostart
void         rs485_poll_start(void);
void         rs485_poll_stop(void);
bool         rs485_poll_is_running(void);

// ============================================
// Fix14: «Master Modbus» — несколько slave-устройств (задания опроса).
// Каждое задание = диапазон регистров одного slave; опрашивается в общем
// цикле постоянного опроса (rs485_poll_start/stop), значения выдаются
// на вкладку RS485 (GET /api/rs485/entities → tasks[]).
// Миграция со старой одиночной таблицы (Fix8: ключи mbp_sl/mbp_fc/...) —
// при первом запуске старая конфигурация становится заданием №0.
// ============================================
#define RS485_DIAG_MAX      8    // максимум одновременных заданий
#define RS485_DIAG_MAX_CNT  125  // максимум регистров на задание

typedef struct {
    uint8_t  slave;          // адрес slave (1..247)
    uint8_t  fc;             // 1=Coils, 2=Discrete Inputs, 3=Holding, 4=Input
    uint16_t reg;            // начальный адрес
    uint16_t count;          // число регистров (1..125)
    uint32_t interval_ms;    // пауза между циклами задания
    bool     paused;         // задание на паузе
    uint32_t req, resp, err; // статистика: запросы / ответы / ошибки
    bool     ok;             // последний цикл успешен
    int64_t  last_ms;        // время последнего цикла (esp_timer, мс)
} rs485_diag_cfg_t;

int          rs485_diag_add(uint8_t slave, uint8_t fc, uint16_t reg, uint16_t count, uint32_t interval_ms); // -> idx | -1
bool         rs485_diag_delete(int idx);
bool         rs485_diag_set_paused(int idx, bool paused);
void         rs485_diag_clear(void);
int          rs485_diag_count(void);                     // активных заданий
void         rs485_diag_save(void);                      // задания -> NVS
// cfg + до max_vals последних значений; -> число значений или -1 (нет задания)
int          rs485_diag_get(int idx, rs485_diag_cfg_t *out, uint16_t *vals, int max_vals);

// ============================================
// Fix21: Сканер slave-устройств Modbus RTU.
// Отдельная задача перебирает адреса диапазона; каждому адресу — запрос
// FC03 (регистр 0), при тишине — FC04. Отвечало что-то (значение ИЛИ
// Modbus-исключение с валидным CRC) — устройство есть на шине.
// Скорость/формат — из настроек блока RS485, таймаут — параметр скана.
// Работает только в режиме Master, протокол Modbus RTU. Транзакции
// сериализуются общим мьютексом с постоянным опросом.
// ============================================
#define RS485_SCAN_MAX_FOUND 64     // максимум устройств в списке результатов

typedef struct {
    uint8_t  slave;                 // адрес устройства (1..247)
    uint8_t  fc;                    // какой функцией ответило: 3 или 4
    uint8_t  exc;                   // 1 — Modbus-исключение (жив, но рег. 0 не читается); value = код исключения
    uint16_t value;                 // значение регистра 0 (или код исключения при exc=1)
    uint16_t ms;                    // время ответа, мс
} rs485_scan_item_t;

typedef struct {
    bool     active;                // сканирование идёт
    bool     finished;              // последний скан завершился (до конца или по «Остановить»)
    uint8_t  from, to;              // диапазон
    uint8_t  cur;                   // текущий проверяемый адрес
    uint32_t timeout_ms;            // таймаут одного запроса
    int      found_n;               // найдено устройств
} rs485_scan_state_t;

bool rs485_scan_start(uint8_t from, uint8_t to, uint32_t timeout_ms); // -> false: неверный диапазон/режим/уже идёт
bool rs485_scan_stop(void);                         // запрос остановки (завершит текущий адрес)
void rs485_scan_clear(void);                        // очистить результаты
bool rs485_scan_active(void);
// снимок состояния + до max результатов; -> число найденных
int  rs485_scan_status(rs485_scan_state_t *st, rs485_scan_item_t *out, int max);

// ============================================
// Fix14: «Карта slave-регистров DM4» — динамическая (строки создаются
// значком RS485 рядом со значками MQTT/NET у объекта).
// Регистры в прошивке-slave всегда доступны внешнему мастеру;
// карта = какие строки показывать во вкладке RS485 и живые значения.
// Адреса: GPIO-реле 64..69 (0/1, ШИМ — яркость x10 %, R/W).
// ============================================
#define RS485_MAP_MAX       24
#define RS485_MAP_KIND_CH   1
#define RS485_MAP_KIND_GPIO 2
#define RS485_MAP_KIND_AIN  3
#define RS485_MAP_KIND_BTN  4
#define RS485_MAP_KIND_OW   5

typedef struct {
    uint8_t kind;            // RS485_MAP_KIND_*
    uint8_t index;           // ch/gpio/ain/btn: номер; ow: шина
    uint8_t dev;             // ow: индекс датчика в шине (иначе 0)
} rs485_map_item_t;

bool         rs485_map_add(uint8_t kind, uint8_t index, uint8_t dev);
bool         rs485_map_del(uint8_t kind, uint8_t index, uint8_t dev);
int          rs485_map_get(rs485_map_item_t *out, int max);   // -> число записей
uint16_t     rs485_map_addr(const rs485_map_item_t *it);      // адрес регистра в карте DM4

// ============================================
// Fix3: API протокола XYE
// ============================================

// Однократный обмен: отправить команду (0xC0/0xC3/0xCC/0xCD) устройству id.
// payload — 7 байт (для 0xC0 — нули). При ответе out_state заполняется.
// Вызов БЛОКИРУЮЩИЙ (выполняется в задаче XYE), безопасен из HTTP-обработчиков.
esp_err_t    xye_exchange(uint8_t cmd, uint8_t unit_id, const uint8_t payload[7],
                          uint32_t timeout_ms, xye_state_t *out_state, bool *answered);

// Задания опроса (мастер XYE)
int          xye_task_add(uint8_t id, uint32_t interval_ms, uint32_t timeout_ms);  // -> индекс или -1
bool         xye_task_delete(int idx);
bool         xye_task_set_paused(int idx, bool paused);
void         xye_task_clear(void);
int          xye_task_count(void);
bool         xye_task_get(int idx, xye_task_t *out);

// Данные для веб-интерфейса
void         xye_stats_get(uint32_t *frames, uint32_t *req, uint32_t *resp, uint32_t *crc_err);
int          xye_log_get(xye_log_t *out, int max);         // -> сколько записей (в хронологическом порядке)
int          xye_devices_get(xye_dev_t *out, int max);     // -> сколько устройств
bool         xye_device_state(uint8_t id, xye_state_t *out);

// Эмулятор устройства XYE
esp_err_t    xye_emu_configure(bool enabled, uint8_t first_id, uint8_t count);
void         xye_emu_get_cfg(xye_emu_cfg_t *cfg);
bool         xye_emu_get_state(uint8_t unit_id, xye_state_t *out);
// field: oper|fan|temp|t1|t2a|t2b|t3|current|ff03|run|mode|water|err|protect|ccm|l1|l2|l3|lock
// unit_id 0xFF — применить ко всем эмулируемым устройствам
esp_err_t    xye_emu_set_field(uint8_t unit_id, const char *field, int value);
bool         xye_emu_is_monitored(uint8_t unit_id);        // устройство "замолчало" (реальное устройство на шине)
