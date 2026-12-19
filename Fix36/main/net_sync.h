// ============================================
// net_sync.h — Fix11 (этап 2): СЕТЕВЫЕ ОБЪЕКТЫ (обмен между устройствами)
//
// Идея: каждый контроллер публикует объекты, у которых включён значок NET
// (рядом со значком MQTT), по HTTP GET /api/net/objects. Соседей находит
// mDNS (сервис _kincony._tcp, см. mdns_manager.h). Каждое устройство
// фоново опрашивает соседей и держит копии их объектов в памяти:
// вкладка «Сетевые объекты» показывает И СВОИ NET-объекты, И ЧУЖИЕ.
//
// Почему HTTP-опрос, а не WebSocket:
//  - httpd держит ограниченное число сокетов; N постоянных WS-соединений
//    к каждому соседу съедают RAM и ломаются при обрывах Wi-Fi;
//  - опрос с ?since=<rev> (rev = хеш набора объектов) почти ничего не
//    передаёт, пока объекты не изменились (ответ ~30 байт);
//  - задержка отображения = NET_POLL_MS (2 с) — достаточно для сценариев
//    автоматизации; сервер и клиент уже есть (esp_http_server + client).
//
// ID объекта: "<hostname>:<тип><индекс>" — уникален в рамках сети mDNS,
// например "dm4-a1b2c3:ch0" (диммер CH1), "dm4-a1b2c3:ow<base32-адрес>".
// Типы: ch (выход 0-10В), gpi (GPIO-реле), ain (аналоговый вход),
//       btn (кнопка/сухой контакт), ow (датчик DS18B20), mb (Modbus-объект).
// ============================================

#ifndef NET_SYNC_H
#define NET_SYNC_H

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include "cJSON.h"

#ifdef __cplusplus
extern "C" {
#endif

// hostname до 63 символов + ':' + "ow" + 13 симв. base32 + '\0'
#define NET_OBJ_ID_MAX   84
#define NET_NAME_MAX     32   // имя объекта (friendly)
#define NET_UNIT_MAX     8
#define NET_PEER_MAX     8    // максимум соседних устройств
#define NET_REMOTE_MAX   64   // максимум чужих объектов в таблице
#define NET_POLL_MS      2000 // период опроса соседей
#define NET_DISCOVER_MS  20000 // период mDNS-поиска соседей
#define NET_HTTP_TIMEOUT_MS 2500 // опрос объектов соседа
/* Fix33: команда «ТО» соседу — короткий таймаут и один повтор. Раньше команда
   ждала столько же, сколько опрос (2.5 с), и если сосед в этот момент был
   занят (например, mDNS-поиск в его веб-сервере) — нажатие «задумывалось»
   на 2.5-5 с. Теперь: 1.5 с + повтор через 250 мс — быстрые нажатия идут
   подряд без многосекундных пауз, действие не теряется. */
#define NET_CMD_TIMEOUT_MS  1500
// Fix33: защитная пауза опроса. Сосед, не ответивший NET_PEER_FAIL_LIMIT
// опросов подряд, опрашивается раз в NET_PEER_BACKOFF_MS (его объекты остаются
// в таблице со статусом связи, команды ему доставляются как раньше — очередь
// команд не зависит от этой паузы). Экономит таймауты в цикле опроса.
#define NET_PEER_FAIL_LIMIT  3
#define NET_PEER_BACKOFF_MS  (30u * 1000u)
// Fix30: сколько миллисекунд сосед считается «известным», даже если не
// отвечает (Wi-Fi в энергосбережении, перезагрузка соседа и т.п.). Раньше
// было 3 * NET_DISCOVER_MS = 60 с — объекты соседа удалялись целиком и
// «исчезали» из вкладки. Теперь объекты остаются на месте (со значком
// «нет связи») до 15 минут и возвращаются сами, как только сосед ответит.
#define NET_PEER_FORGET_MS (15u * 60u * 1000u)
#define NET_PEER_OFFLINE_MS 15000 // дольше — объекты считаем недействительными
#define NET_KINDS_COUNT  6

// тип сетевого объекта
typedef enum {
    NET_T_CH = 0,   // выход-диммер 0-10В (CH1..4), значение 0..100 %
    NET_T_GPIO,     // GPIO-реле 13/14/21, 0/1
    NET_T_AIN,      // аналоговый вход AIN1..4, инженерное значение
    NET_T_BTN,      // кнопка BTN1..4, 0/1 (нажата)
    NET_T_OW,       // датчик DS18B20, °C
    NET_T_MB        // Modbus-объект RS485, значение регистра
} net_kind_t;

typedef struct {
    bool    used;
    char    id[NET_OBJ_ID_MAX];   // "<hostname>:<kind><idx>"
    uint8_t kind;                 // net_kind_t
    uint8_t index;                // канал/индекс (для ow — не используется)
    char    name[NET_NAME_MAX];
    char    unit[NET_UNIT_MAX];
    float   value;                // текущее значение
    bool    on;                   // бинарное состояние (для кнопок/реле)
    bool    valid;                // значение актуально
    bool    writable;             // Fix30: объект можно переключать (реле/диммер/Modbus Coils-Holding);
                                  // false — «только чтение» (входы, датчики, Discrete/Input)
    char    peer_ip[16];          // IP устройства-источника (для локальных — свой IP)
    char    peer_name[32];        // instance-имя источника
    bool    local;                // true — объект этого устройства
    uint32_t updated_s;           // время обновления (uptime, с)
} net_object_t;

typedef struct {
    bool    used;
    char    ip[16];
    char    hostname[64];
    char    name[32];             // instance-имя (для показа)
    uint32_t last_seen_ms;        // uptime-мс последнего успешного опроса
    uint16_t objects;             // сколько объектов отдал сосед
    uint32_t rev;                 // последняя версия соседа (?since=)
    /* Fix33: защитная пауза опроса (не влияет на команды и на объекты) */
    uint8_t  fail_streak;         // неудачных опросов подряд
    uint32_t next_try_ms;         // 0 — опрашивать обычным порядком;
                                  // иначе — не раньше этого времени (uptime-мс)
} net_peer_t;

// Запуск задачи синхронизации. Вызывать из app_main ПОСЛЕ mdns_manager_init()
// (нужны hostname и сервис _kincony._tcp).
void net_sync_init(void);

// Общее число объектов для вкладки «Сетевые объекты» (свои NET + чужие)
int  net_sync_total(void);
bool net_sync_get(int i, net_object_t *out);

// Значение сетевого объекта по ID (для автоматизаций, SENSOR_TYPE_NETOBJ).
// Ищет и среди своих NET-объектов, и среди полученных по сети.
bool net_sync_value_by_id(const char *id, float *value, bool *valid);

// Хеш текущего набора СВОИХ NET-объектов (?since= у /api/net/objects)
uint32_t net_sync_local_rev(void);

// Пересобрать кэш своих NET-объектов (вызывается задачей и после
// включения/выключения значка NET в /api/net/publish)
void net_sync_refresh_local(void);

// JSON для GET /api/net/objects (обработчик в webserver.c).
// full=false — короткий ответ {"rev":N,"full":0}; heap, освободить cJSON_Delete().
cJSON *net_sync_build_local_json(bool full);

// Соседи (для /api/net/list): сколько устройств отвечает
int  net_sync_peer_count(void);
bool net_sync_peer_get(int i, net_peer_t *out);

// ============================================
// Fix29/Fix31/Fix33: КОМАНДЫ СЕТЕВЫМ ОБЪЕКТАМ (управление реле/выходами между
// устройствами — логика единая на CH6 и DM4, прошивки парные).
//   - net_sync_send_command() — поставить команду в очередь (не блокирует:
//     вызывается из HTTP-обработчика /api/net/toggle, тика автоматизации
//     и функциональных блоков). value: 0..100 = уровень/ВКЛ,
//     0 = ВЫКЛ, <0 = «Переключить» (toggle).
//   - Fix33: доставка — отдельная задача-отправитель, новое HTTP-соединение
//     на каждую команду (без «протухшего» keep-alive), таймаут 1.5 с и один
//     повтор: частые нажатия подряд без 3-5-секундных задумчивостей.
//   - net_sync_find() — найти объект по ID (свой или соседа).
//   - net_sync_execute() — ВЫПОЛНИТЬ команду на ЭТОМ устройстве
//     (вызывается HTTP-обработчиком POST /api/net/cmd, когда команду
//     присылает сосед). gpi — реле этого устройства (CH6: GPIO1/2/41/42/45/46,
//     DM4: GPIO13/14/21), ch — диммеры 0-10В (DM4), mb — запись регистра
//     slave на шине RS485 этого устройства (Coils -> FC05, Holding -> FC06;
//     Disc.In/Input — только чтение). Чужие ID не выполняются и дальше
//     по цепочке не пересылаются.
// ============================================
bool net_sync_find(const char *id, net_object_t *out);
bool net_sync_send_command(const char *id, float value);
bool net_sync_execute(const char *id, float value);

#ifdef __cplusplus
}
#endif
#endif // NET_SYNC_H
