// ============================================
// net_sync.c — Fix11 (этап 2): СЕТЕВЫЕ ОБЪЕКТЫ (обмен между устройствами)
//
// Публикация: GET /api/net/objects?since=<rev> (обработчик в webserver.c)
//   rev — хеш набора СВОИХ NET-объектов (значение + имена + флаги).
//   Если since совпал — короткий ответ {"rev":N,"full":0}.
//
// Приём: задача net_sync каждые NET_POLL_MS опрашивает соседей, найденных
// через mDNS (_kincony._tcp), и обновляет таблицу чужих объектов (RAM).
// Таблица читается из обработчиков web (вкладка «Сетевые объекты») и из
// automation_process (SENSOR_TYPE_NETOBJ) — доступ через мьютекс.
// ============================================

#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdarg.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "freertos/queue.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_http_client.h"
#include "cJSON.h"
#include "mdns_manager.h"
#include "modules.h"
#include "gpio_outputs.h"
#include "rs485_manager.h"
#include "wifi_manager.h"
#include "webserver.h"
#include "net_sync.h"

static const char *TAG = "NETSYNC";

#define NET_LOCAL_MAX   64    // 6 реле + 32 Modbus-объекта — максимум своих NET-объектов
#define NET_RX_BUF      (16u * 1024u)   // буфер ответа соседа

static net_object_t s_local[NET_LOCAL_MAX];    // кэш своих NET-объектов
static int          s_local_count = 0;
static uint32_t     s_local_rev = 0;

static net_object_t s_remote[NET_REMOTE_MAX];  // объекты соседей
static net_peer_t   s_peers[NET_PEER_MAX];     // соседи (из mDNS)

static SemaphoreHandle_t s_lock = NULL;
static volatile bool s_running = false;

static int remote_count_locked(void);   // вперед-объявление (определение ниже)

static uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000LL);
}

static uint32_t now_s(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000000LL);
}

// ------------------- свои NET-объекты -------------------

// Перечисление своих NET-объектов (значок NET включён). Выполняется в
// контексте задачи net_sync / httpd-обработчика; NVS-чтения флагов —
// допустимая цена раз в 2 с.
static int local_build(net_object_t *out, int max)
{
    mdns_cfg_t mc;
    mdns_manager_get_cfg(&mc);
    char host[64];
    strncpy(host, mc.hostname, sizeof(host) - 1);
    host[sizeof(host) - 1] = '\0';

    int n = 0;
    net_object_t *o;

    // Реле 1..6
    for (int i = 0; i < GPIO_OUT_COUNT && n < max; i++) {
        if (!modules_gpio_net_enabled(i)) continue;
        if (!gpio_outputs_present(i)) continue;   // Fix26: удалённый канал в сеть не публикуется
        o = &out[n];
        memset(o, 0, sizeof(*o));
        o->used = true;
        snprintf(o->id, sizeof(o->id), "%s:gpi%d", host, i);
        o->kind = NET_T_GPIO;
        o->index = (uint8_t)i;
        modules_gpio_name_get(i, o->name, sizeof(o->name));
        if (o->name[0] == '\0')
            snprintf(o->name, sizeof(o->name), "Реле %d (GPIO%d)", i + 1, gpio_outputs_pin(i));
        o->value = gpio_outputs_get(i) ? 1.0f : 0.0f;
        o->on = gpio_outputs_get(i);
        o->valid = true;
        o->local = true;
        o->updated_s = now_s();
        n++;
    }

    // Modbus-объекты RS485
    for (int i = 0; i < RS485_ENTITY_MAX && n < max; i++) {
        rs485_entity_t e;
        if (!rs485_entity_get(i, &e) || !e.used) continue;
        if (!e.net) continue;
        o = &out[n];
        memset(o, 0, sizeof(*o));
        o->used = true;
        snprintf(o->id, sizeof(o->id), "%s:mb%d", host, i);
        o->kind = NET_T_MB;
        o->index = (uint8_t)i;
        if (e.name[0] != '\0') strncpy(o->name, e.name, sizeof(o->name) - 1);
        else snprintf(o->name, sizeof(o->name), "MB S%d R%d", e.slave, e.reg);
        o->value = (float)e.value;
        o->on = (e.value != 0);
        o->valid = e.ok;
        o->local = true;
        o->updated_s = now_s();
        n++;
    }

    // Fix30: флаг «объект можно переключать» — реле/диммеры управляемы,
    // Modbus Coils (FC1)/Holding (FC3) — управляемы (FC05/FC06),
    // аналоговые входы, кнопки, датчики и Modbus Discrete/Input (FC2/FC4) —
    // «только чтение» (у них на вкладке не будет кнопки управления).
    for (int i = 0; i < n; i++) {
        switch (out[i].kind) {
            case NET_T_CH:
            case NET_T_GPIO:
                out[i].writable = true;
                break;
            case NET_T_MB: {
                rs485_entity_t e;
                out[i].writable = rs485_entity_get(out[i].index, &e) && e.used &&
                                  (e.fc == 1 || e.fc == 3);
                break;
            }
            default:
                out[i].writable = false;
                break;
        }
    }

    return n;
}

static void refresh_local_locked(void)
{
    int n = local_build(s_local, NET_LOCAL_MAX);

    // хеш набора (FNV-1a 32) — rev для ?since=
    uint32_t h = 2166136261u;
    for (int i = 0; i < n; i++) {
        const char *id = s_local[i].id;
        while (*id) { h ^= (uint8_t)*id++; h *= 16777619u; }
        uint32_t bits;
        float v = s_local[i].value;
        memcpy(&bits, &v, sizeof(bits));
        h ^= bits;                 h *= 16777619u;
        h ^= (uint32_t)s_local[i].on;    h *= 16777619u;
        h ^= (uint32_t)s_local[i].valid; h *= 16777619u;
        h ^= (uint32_t)s_local[i].kind;  h *= 16777619u;
        h ^= (uint32_t)s_local[i].writable; h *= 16777619u;   // Fix30
        const char *nm = s_local[i].name;
        while (*nm) { h ^= (uint8_t)*nm++; h *= 16777619u; }
    }
    s_local_count = n;
    s_local_rev = h;
}

void net_sync_refresh_local(void)
{
    if (!s_lock) {
        refresh_local_locked();
        return;
    }
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(500)) == pdTRUE) {
        refresh_local_locked();
        xSemaphoreGive(s_lock);
    }
}

uint32_t net_sync_local_rev(void)
{
    uint32_t r = 0;
    if (s_lock && xSemaphoreTake(s_lock, pdMS_TO_TICKS(200)) == pdTRUE) {
        r = s_local_rev;
        xSemaphoreGive(s_lock);
    } else {
        r = s_local_rev;   // до создания мьютекса — только чтение
    }
    return r;
}

// ------------------- JSON /api/net/objects -------------------

cJSON *net_sync_build_local_json(bool full)
{
    cJSON *root = cJSON_CreateObject();
    if (!root) return NULL;

    mdns_cfg_t mc;
    mdns_manager_get_cfg(&mc);

    cJSON_AddNumberToObject(root, "rev", (double)s_local_rev);
    cJSON_AddBoolToObject(root, "full", full);
    if (!full) return root;

    cJSON_AddStringToObject(root, "name", mc.instance);
    cJSON_AddStringToObject(root, "hostname", mc.hostname);

    cJSON *arr = cJSON_AddArrayToObject(root, "objs");
    if (s_lock) xSemaphoreTake(s_lock, pdMS_TO_TICKS(500));
    for (int i = 0; i < s_local_count; i++) {
        net_object_t o = s_local[i];   // копия под блокировкой
        cJSON *jo = cJSON_CreateObject();
        if (!jo) break;
        cJSON_AddStringToObject(jo, "id", o.id);
        cJSON_AddNumberToObject(jo, "kind", o.kind);
        cJSON_AddNumberToObject(jo, "index", o.index);
        cJSON_AddStringToObject(jo, "name", o.name);
        cJSON_AddStringToObject(jo, "unit", o.unit);
        cJSON_AddNumberToObject(jo, "value", (double)o.value);
        cJSON_AddBoolToObject(jo, "on", o.on);
        cJSON_AddBoolToObject(jo, "valid", o.valid);
        cJSON_AddBoolToObject(jo, "w", o.writable);   // Fix30: управляемый / только чтение
        cJSON_AddItemToArray(arr, jo);
    }
    if (s_lock) xSemaphoreGive(s_lock);
    return root;
}

// ------------------- чтение таблиц -------------------

int net_sync_total(void)
{
    int n = s_local_count;
    n += remote_count_locked();
    return n;
}

bool net_sync_get(int i, net_object_t *out)
{
    if (!out) return false;
    if (i < 0) return false;
    if (!s_lock) return false;
    bool ok = false;
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(200)) == pdTRUE) {
        if (i < s_local_count) { *out = s_local[i]; ok = true; }
        else {
            int rc = 0;
            for (int k = 0; k < NET_REMOTE_MAX; k++) {
                if (!s_remote[k].used) continue;
                if (rc == i - s_local_count) { *out = s_remote[k]; ok = true; break; }
                rc++;
            }
        }
        xSemaphoreGive(s_lock);
    }
    return ok;
}

bool net_sync_value_by_id(const char *id, float *value, bool *valid)
{
    if (!id || id[0] == '\0') return false;

    bool found = false;
    if (!s_lock) return false;
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(200)) == pdTRUE) {
        // 1) свои объекты (кэш, пересобирается каждые NET_POLL_MS)
        for (int i = 0; i < s_local_count; i++) {
            if (strcmp(s_local[i].id, id) == 0) {
                if (value) *value = s_local[i].value;
                if (valid) *valid = s_local[i].valid;
                found = true;
                break;
            }
        }
        // 2) объекты соседей
        if (!found) {
            for (int k = 0; k < NET_REMOTE_MAX; k++) {
                if (!s_remote[k].used) continue;
                if (strcmp(s_remote[k].id, id) == 0) {
                    if (value) *value = s_remote[k].value;
                    if (valid) *valid = s_remote[k].valid;
                    found = true;
                    break;
                }
            }
        }
        xSemaphoreGive(s_lock);
    }
    return found;
}

// ------------------- соседи -------------------

// Fix29: найти объект по ID (свои NET-объекты + объекты соседей)
bool net_sync_find(const char *id, net_object_t *out)
{
    if (!id || id[0] == '\0' || !out || !s_lock) return false;
    bool found = false;
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(200)) == pdTRUE) {
        for (int i = 0; i < s_local_count && !found; i++) {
            if (strcmp(s_local[i].id, id) == 0) { *out = s_local[i]; found = true; }
        }
        for (int k = 0; k < NET_REMOTE_MAX && !found; k++) {
            if (s_remote[k].used && strcmp(s_remote[k].id, id) == 0) {
                *out = s_remote[k]; found = true;
            }
        }
        xSemaphoreGive(s_lock);
    }
    return found;
}

// ==============================
// Fix29: исполнитель команд «ТО» на ЭТОМ устройстве.
// Вызывается: (а) из очереди команд, если объект свой;
//             (б) из HTTP-обработчика /api/net/cmd (команда от соседа —
//                 например DM4 переключает наши реле/выходы).
// value: >0 = уровень/ВКЛ, 0 = ВЫКЛ, <0 = toggle.
// ==============================
static bool exec_local_object(const net_object_t *o, float value)
{
    switch (o->kind) {
        case NET_T_GPIO:   // реле 1..6 (GPIO1/2/41/42/45/46)
            if (o->index >= GPIO_OUT_COUNT || !gpio_outputs_present(o->index)) return false;
            /* Fix41: в первые 10 с после загрузки команды соседа не гасят
               восстановленные реле (приоритет «как до перезагрузки») */
            if (gpio_outputs_boot_grace_active()) {
                ESP_LOGW(TAG, "Сеть: команда реле %d в первые 10 с после загрузки отклонена (приоритет восстановления)", o->index + 1);
                return true;
            }
            if (value < 0.0f) gpio_outputs_toggle(o->index);
            else if (value <= 0.0f) gpio_outputs_set(o->index, false);
            else gpio_outputs_set_duty(o->index, (int)(value + 0.5f));   // Fix27: >0 = ВКЛ
            return true;
        case NET_T_MB: {   // Modbus-объект RS485 — запись регистра slave
            rs485_entity_t e;
            if (!rs485_entity_get(o->index, &e) || !e.used) return false;
            uint16_t wval;
            uint8_t fc_w;
            if (e.fc == 1) {          // Coils -> Write Single Coil (FC05)
                fc_w = 5;
                wval = (value < 0.0f) ? (e.value ? 0u : 1u) : (value > 0.5f ? 1u : 0u);
            } else if (e.fc == 3) {   // Holding -> Write Single Register (FC06)
                fc_w = 6;
                wval = (value < 0.0f) ? (uint16_t)(e.value ? 0u : 1u) : (uint16_t)(value + 0.5f);
            } else {
                ESP_LOGW(TAG, "mb%d (%s): регистр только для чтения (FC%u) — запись невозможна",
                         o->index, o->name, e.fc);
                return false;
            }
            esp_err_t err = rs485_master_write(e.slave, fc_w, e.reg, wval);
            if (err != ESP_OK) {
                ESP_LOGW(TAG, "mb%d: запись slave %u reg %u не удалась (%s)",
                         o->index, e.slave, e.reg, esp_err_to_name(err));
                return false;
            }
            ESP_LOGI(TAG, "mb%d (%s): записано %u в slave %u reg %u (FC%u)",
                     o->index, o->name, wval, e.slave, e.reg, fc_w);
            return true;
        }
        default:   // прочие виды объектов — не управляемые
            ESP_LOGW(TAG, "объект %s (kind %u) не является выходом — команда пропущена",
                     o->id, o->kind);
            return false;
    }
}

// HTTP POST JSON соседу (команда /api/net/cmd). Возвращает true при HTTP 200.
// Fix33: timeout_ms — параметр: команды шлём с коротким NET_CMD_TIMEOUT_MS
// (опрос объектов по-прежнему NET_HTTP_TIMEOUT_MS). На каждую команду —
// новое соединение: keep-alive не «протухает» между редкими нажатиями
// (именно протухший keep-alive давал «Connection timed out before data
// was ready» и потерю нажатия в логе Fix32).
static bool http_post_json(const char *ip, const char *path, const char *body, int timeout_ms)
{
    char url[112];
    snprintf(url, sizeof(url), "http://%s%s", ip, path);

    esp_http_client_config_t cfg = {
        .url = url,
        .timeout_ms = timeout_ms,
        .buffer_size = 1024,
        .disable_auto_redirect = true,
    };
    esp_http_client_handle_t c = esp_http_client_init(&cfg);
    if (!c) return false;

    bool ok = false;
    esp_http_client_set_method(c, HTTP_METHOD_POST);
    esp_http_client_set_header(c, "Content-Type", "application/json");
    esp_err_t err = esp_http_client_open(c, (int)strlen(body));
    if (err == ESP_OK) {
        esp_http_client_write(c, body, (int)strlen(body));
        esp_http_client_fetch_headers(c);
        int status = esp_http_client_get_status_code(c);
        char tmp[96] = {0};
        int total = 0;
        while (total < (int)sizeof(tmp) - 1) {
            int r = esp_http_client_read(c, tmp + total, sizeof(tmp) - 1 - total);
            if (r <= 0) break;
            total += r;
        }
        esp_http_client_close(c);
        if (status == 200) ok = true;
        else ESP_LOGW(TAG, "POST %s: http %d %.80s", url, status, tmp);
    } else {
        ESP_LOGW(TAG, "POST %s: open failed %s", url, esp_err_to_name(err));
    }
    esp_http_client_cleanup(c);
    return ok;
}

// ------------------- очередь команд «ТО» (Fix29) -------------------

typedef struct {
    char  id[NET_OBJ_ID_MAX];
    float value;    // 0..100 — уровень/ВКЛ; 0 — ВЫКЛ; <0 — toggle
} net_cmd_t;

#define NET_CMD_QUEUE_LEN 8
static QueueHandle_t s_cmd_queue = NULL;

bool net_sync_send_command(const char *id, float value)
{
    if (!id || id[0] == '\0') return false;
    if (!s_cmd_queue) {
        ESP_LOGW(TAG, "очередь команд ещё не создана — команда пропущена");
        return false;
    }
    net_cmd_t cmd = {0};
    strncpy(cmd.id, id, sizeof(cmd.id) - 1);
    cmd.value = value;
    if (xQueueSend(s_cmd_queue, &cmd, 0) != pdTRUE) {
        ESP_LOGW(TAG, "очередь команд полна — команда для %s пропущена", id);
        return false;
    }
    ESP_LOGI(TAG, "команда ТО: %s = %.1f", id, (double)value);
    return true;
}

// Выполнить команду на этом устройстве (для HTTP-обработчика /api/net/cmd)
bool net_sync_execute(const char *id, float value)
{
    net_object_t o;
    if (!net_sync_find(id, &o)) {
        ESP_LOGW(TAG, "cmd: объект '%s' не найден среди своих NET-объектов", id ? id : "");
        return false;
    }
    if (!o.local) {
        ESP_LOGW(TAG, "cmd: '%s' не является объектом этого устройства", id);
        return false;
    }
    return exec_local_object(&o, value);
}

// Задача-обработчик очереди команд: свои объекты — сразу, чужие — HTTP соседу
static void net_cmd_task(void *pv)
{
    net_cmd_t cmd;
    while (1) {
        if (xQueueReceive(s_cmd_queue, &cmd, portMAX_DELAY) != pdTRUE) continue;

        net_object_t o;
        if (!net_sync_find(cmd.id, &o)) {
            ESP_LOGW(TAG, "cmd: объект '%s' не найден (удалён? сосед пропал?)", cmd.id);
            continue;
        }
        if (o.local) {
            exec_local_object(&o, cmd.value);
            continue;
        }
        // чужой объект — команда по сети владельцу объекта.
        // Fix33: короткий таймаут (1.5 с) + один повтор через 250 мс:
        // кратковременная занятость соседа (mDNS-скан, сохранение настроек)
        // больше не растягивает серию нажатий на 3-5 с и не теряет нажатия.
        char body[160];
        snprintf(body, sizeof(body), "{\"id\":\"%s\",\"value\":%.2f}", cmd.id, (double)cmd.value);
        bool done = http_post_json(o.peer_ip, "/api/net/cmd", body, NET_CMD_TIMEOUT_MS);
        if (!done) {
            vTaskDelay(pdMS_TO_TICKS(250));
            done = http_post_json(o.peer_ip, "/api/net/cmd", body, NET_CMD_TIMEOUT_MS);
        }
        if (done) {
            ESP_LOGI(TAG, "cmd: '%s' = %.1f -> %s выполнено", cmd.id, (double)cmd.value, o.peer_ip);
        } else {
            ESP_LOGW(TAG, "cmd: '%s' -> %s НЕ выполнено (2 попытки, устройство недоступно?)", cmd.id, o.peer_ip);
        }
    }
}

int net_sync_peer_count(void)
{
    int n = 0;
    if (s_lock) {
        if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(200)) == pdTRUE) {
            for (int i = 0; i < NET_PEER_MAX; i++) if (s_peers[i].used) n++;
            xSemaphoreGive(s_lock);
        }
    }
    return n;
}

bool net_sync_peer_get(int i, net_peer_t *out)
{
    if (!out || i < 0 || !s_lock) return false;
    bool ok = false;
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(200)) == pdTRUE) {
        int rc = 0;
        for (int k = 0; k < NET_PEER_MAX; k++) {
            if (!s_peers[k].used) continue;
            if (rc == i) { *out = s_peers[k]; ok = true; break; }
            rc++;
        }
        xSemaphoreGive(s_lock);
    }
    return ok;
}

static int remote_count_locked(void)
{
    int n = 0;
    for (int i = 0; i < NET_REMOTE_MAX; i++) if (s_remote[i].used) n++;
    return n;
}

// ------------------- приём объектов соседа -------------------

// Обновить/создать запись чужого объекта. Вызывается под мьютексом.
static void remote_upsert_locked(const cJSON *jo, const char *ip, const char *inst, uint32_t ts)
{
    cJSON *jid = cJSON_GetObjectItem(jo, "id");
    if (!jid || !cJSON_IsString(jid) || !jid->valuestring[0]) return;
    const char *id = jid->valuestring;

    int free_slot = -1, slot = -1;
    for (int k = 0; k < NET_REMOTE_MAX; k++) {
        if (s_remote[k].used && strcmp(s_remote[k].id, id) == 0) { slot = k; break; }
        if (free_slot < 0 && !s_remote[k].used) free_slot = k;
    }
    if (slot < 0) slot = free_slot;
    if (slot < 0) return;   // таблица полна — игнорируем лишние объекты

    net_object_t *o = &s_remote[slot];
    if (!o->used) {
        memset(o, 0, sizeof(*o));
        o->used = true;
        strncpy(o->id, id, sizeof(o->id) - 1);
        o->local = false;
        strncpy(o->peer_ip, ip, sizeof(o->peer_ip) - 1);
        strncpy(o->peer_name, inst, sizeof(o->peer_name) - 1);
    }

    cJSON *j;
    j = cJSON_GetObjectItem(jo, "kind");  if (j && cJSON_IsNumber(j)) o->kind  = (uint8_t)j->valueint;
    j = cJSON_GetObjectItem(jo, "index"); if (j && cJSON_IsNumber(j)) o->index = (uint8_t)j->valueint;
    j = cJSON_GetObjectItem(jo, "name");
    if (j && cJSON_IsString(j) && j->valuestring) strncpy(o->name, j->valuestring, sizeof(o->name) - 1);
    j = cJSON_GetObjectItem(jo, "unit");
    if (j && cJSON_IsString(j) && j->valuestring) strncpy(o->unit, j->valuestring, sizeof(o->unit) - 1);
    j = cJSON_GetObjectItem(jo, "value"); if (j && cJSON_IsNumber(j)) o->value = (float)j->valuedouble;
    j = cJSON_GetObjectItem(jo, "on");    if (j && cJSON_IsBool(j))   o->on    = cJSON_IsTrue(j);
    j = cJSON_GetObjectItem(jo, "valid"); if (j && cJSON_IsBool(j))   o->valid = cJSON_IsTrue(j);
    // Fix30: флаг «только чтение» от соседа; если сосед на старой прошивке
    // и флага нет — считаем управляемыми реле/диммеры/Modbus, остальное нет
    j = cJSON_GetObjectItem(jo, "w");
    if (j && cJSON_IsBool(j)) o->writable = cJSON_IsTrue(j);
    else o->writable = (o->kind == NET_T_CH || o->kind == NET_T_GPIO || o->kind == NET_T_MB);
    o->updated_s = ts;
}

// Отметить/убрать записи соседа не требуется: полный список пришёл —
// записи, не обновлённые в этом цикле, удаляются в peer_handle_response.

// Обработка ответа соседа /api/net/objects
static void peer_handle_response(const char *body, const char *ip)
{
    cJSON *root = cJSON_Parse(body);
    if (!root) return;

    cJSON *jrev = cJSON_GetObjectItem(root, "rev");
    uint32_t rev = (jrev && cJSON_IsNumber(jrev)) ? (uint32_t)jrev->valuedouble : 0;

    cJSON *jname = cJSON_GetObjectItem(root, "name");
    const char *inst = (jname && cJSON_IsString(jname) && jname->valuestring) ? jname->valuestring : "";
    cJSON *jfull = cJSON_GetObjectItem(root, "full");
    bool full = (jfull && cJSON_IsTrue(jfull));

    uint32_t ts = now_s();

    if (s_lock && xSemaphoreTake(s_lock, pdMS_TO_TICKS(1000)) == pdTRUE) {
        // запись о соседе
        int pslot = -1;
        for (int i = 0; i < NET_PEER_MAX; i++) {
            if (s_peers[i].used && strcmp(s_peers[i].ip, ip) == 0) { pslot = i; break; }
        }
        if (pslot < 0) {
            for (int i = 0; i < NET_PEER_MAX; i++) {
                if (!s_peers[i].used) { pslot = i; break; }
            }
        }
        if (pslot >= 0) {
            if (!s_peers[pslot].used) {
                memset(&s_peers[pslot], 0, sizeof(s_peers[pslot]));
                s_peers[pslot].used = true;
                strncpy(s_peers[pslot].ip, ip, sizeof(s_peers[pslot].ip) - 1);
            }
            strncpy(s_peers[pslot].name, inst, sizeof(s_peers[pslot].name) - 1);
            s_peers[pslot].last_seen_ms = now_ms();
            s_peers[pslot].rev = rev;
        }

        if (full) {
            cJSON *objs = cJSON_GetObjectItem(root, "objs");
            int count = 0;
            if (objs && cJSON_IsArray(objs)) {
                cJSON *jo;
                cJSON_ArrayForEach(jo, objs) {
                    remote_upsert_locked(jo, ip, inst, ts);
                    count++;
                }
            }
            if (pslot >= 0) s_peers[pslot].objects = (uint16_t)count;
            // удалить записи этого соседа, не обновлённые сейчас (ts старый)
            for (int k = 0; k < NET_REMOTE_MAX; k++) {
                if (!s_remote[k].used) continue;
                if (strcmp(s_remote[k].peer_ip, ip) != 0) continue;
                if (s_remote[k].updated_s != ts) {
                    memset(&s_remote[k], 0, sizeof(s_remote[k]));   // объект исчез у соседа
                }
            }
        }
        xSemaphoreGive(s_lock);
    }

    cJSON_Delete(root);
}

// ------------------- опрос одного соседа -------------------

static char s_rxbuf[NET_RX_BUF];   // используется только задачей net_sync

// Fix33: ошибка опроса соседа — в журнал не чаще 1 раза в 30 с на один IP.
// Раньше неудачные опросы молчали (LOGD), а в журнале сыпались сырые строки
// esp-tls/HTTP_CLIENT без адреса — было непонятно, КТО не отвечает.
static void poll_warn(const char *ip, const char *fmt, ...)
{
    static char    last_ip[16] = {0};
    static int64_t last_us = 0;
    static bool    have_last = false;
    int64_t now = esp_timer_get_time();
    if (have_last && strcmp(last_ip, ip) == 0 &&
        (now - last_us) < 30000000LL) return;
    strncpy(last_ip, ip, sizeof(last_ip) - 1);
    last_ip[sizeof(last_ip) - 1] = '\0';
    last_us = now;
    have_last = true;
    char msg[128];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(msg, sizeof(msg), fmt, ap);
    va_end(ap);
    ESP_LOGW(TAG, "peer %s: %s (объекты сохранены; при повторах опрос раз в %d с)",
             ip, msg, (int)(NET_PEER_BACKOFF_MS / 1000));
}

// Опрос одного соседа. true — ответ получен и обработан.
static bool peer_poll(const char *ip, uint32_t since_rev)
{
    char url[96];
    snprintf(url, sizeof(url), "http://%s/api/net/objects?since=%u", ip, (unsigned)since_rev);

    esp_http_client_config_t cfg = {
        .url = url,
        .timeout_ms = NET_HTTP_TIMEOUT_MS,
        .buffer_size = 2048,
        .disable_auto_redirect = true,
    };
    esp_http_client_handle_t c = esp_http_client_init(&cfg);
    if (!c) return false;

    bool ok = false;
    esp_err_t err = esp_http_client_open(c, 0);
    if (err == ESP_OK) {
        esp_http_client_fetch_headers(c);
        int total = 0;
        while (total < (int)sizeof(s_rxbuf) - 1) {
            int r = esp_http_client_read(c, s_rxbuf + total, sizeof(s_rxbuf) - 1 - total);
            if (r <= 0) break;
            total += r;
        }
        s_rxbuf[total] = '\0';
        int status = esp_http_client_get_status_code(c);
        esp_http_client_close(c);
        if (status == 200 && total > 0) {
            peer_handle_response(s_rxbuf, ip);
            ok = true;
        } else {
            poll_warn(ip, "http %d, %d байт", status, total);
        }
    } else {
        poll_warn(ip, "нет связи: %s", esp_err_to_name(err));
    }
    esp_http_client_cleanup(c);
    return ok;
}

// Соседи, чьи записи/объекты устарели: сосед пропал из mDNS или не отвечает
static void offline_sweep(void)
{
    uint32_t now = now_ms();
    if (s_lock && xSemaphoreTake(s_lock, pdMS_TO_TICKS(500)) == pdTRUE) {
        // 1) соседи, пропавшие из сети
        for (int i = 0; i < NET_PEER_MAX; i++) {
            if (!s_peers[i].used) continue;
            if (now - s_peers[i].last_seen_ms > NET_PEER_FORGET_MS) {
                // Fix30: сосед не отвечает дольше 15 минут — забываем его и его
                // объекты. Раньше окно было 60 с (3 цикла поиска) — объекты
                // «исчезали» из вкладки при любой кратковременной потере связи
                // (энергосбережение Wi-Fi, перезагрузка соседа).
                for (int k = 0; k < NET_REMOTE_MAX; k++) {
                    if (s_remote[k].used && strcmp(s_remote[k].peer_ip, s_peers[i].ip) == 0) {
                        memset(&s_remote[k], 0, sizeof(s_remote[k]));
                    }
                }
                memset(&s_peers[i], 0, sizeof(s_peers[i]));
            }
        }
        // 2) объекты соседей, которые есть, но не отвечают — помечаем недействительными
        for (int k = 0; k < NET_REMOTE_MAX; k++) {
            if (!s_remote[k].used) continue;
            bool peer_alive = false;
            for (int i = 0; i < NET_PEER_MAX; i++) {
                if (s_peers[i].used && strcmp(s_peers[i].ip, s_remote[k].peer_ip) == 0) {
                    peer_alive = (now - s_peers[i].last_seen_ms) <= NET_PEER_OFFLINE_MS;
                    break;
                }
            }
            if (!peer_alive && s_remote[k].valid) s_remote[k].valid = false;
        }
        xSemaphoreGive(s_lock);
    }
}

// ------------------- задача -------------------

static bool net_up(void)
{
    // объекты по сети имеют смысл, когда есть сеть; mDNS-соседей находим,
    // только если служба mDNS включена (в ней же и hostname)
    if (!mdns_manager_is_running()) return false;
    if (!wifi_is_connected()) return false;
    return true;
}

static void net_sync_task(void *pv)
{
    uint32_t last_discover = 0;
    ESP_LOGI(TAG, "Задача синхронизации запущена (опрос %d мс, поиск %d мс)",
             NET_POLL_MS, NET_DISCOVER_MS);

    while (s_running) {
        if (!net_up()) {
            vTaskDelay(pdMS_TO_TICKS(2000));
            continue;
        }

        uint32_t now = now_ms();

        // mDNS-список соседей (каждые NET_DISCOVER_MS). Fix33: сам поиск делает
        // фоновая задача в mdns_manager.c (mdns_query_ptr блокирует 2.5 с —
        // раньше он выполнялся прямо здесь и тормозил цикл опроса) — теперь
        // мы только забираем готовый кэш и просим обновить его.
        if (now - last_discover >= NET_DISCOVER_MS) {
            last_discover = now;
            mdns_cfg_t mc;
            mdns_manager_get_cfg(&mc);
            cJSON *arr = mdns_manager_discover();
            if (arr) {
                if (s_lock && xSemaphoreTake(s_lock, pdMS_TO_TICKS(1000)) == pdTRUE) {
                    cJSON *dev;
                    cJSON_ArrayForEach(dev, arr) {
                        cJSON *jself = cJSON_GetObjectItem(dev, "self");
                        if (jself && cJSON_IsTrue(jself)) continue;      // это устройство
                        cJSON *jip = cJSON_GetObjectItem(dev, "ip");
                        cJSON *jhost = cJSON_GetObjectItem(dev, "hostname");
                        cJSON *jinst = cJSON_GetObjectItem(dev, "instance");
                        if (!jip || !cJSON_IsString(jip) || !jip->valuestring[0]) continue;
                        const char *ip = jip->valuestring;
                        // Fix30: дедупликация по hostname — одно устройство, один слот,
                        // НО если устройство сменило IP (DHCP выдал другой адрес),
                        // запись обновляется: иначе сосед «залипал» на старом IP,
                        // опрос шёл в пустоту и объекты удалялись навсегда.
                        const char *hn = (jhost && cJSON_IsString(jhost) && jhost->valuestring) ? jhost->valuestring : "";
                        int existing = -1;
                        if (hn[0]) {
                            for (int i = 0; i < NET_PEER_MAX; i++) {
                                if (s_peers[i].used && s_peers[i].hostname[0] &&
                                    strcmp(s_peers[i].hostname, hn) == 0) { existing = i; break; }
                            }
                        }
                        if (existing >= 0) {
                            if (strcmp(s_peers[existing].ip, ip) != 0) {
                                char old_ip[16];
                                strncpy(old_ip, s_peers[existing].ip, sizeof(old_ip) - 1);
                                old_ip[sizeof(old_ip) - 1] = '\0';
                                strncpy(s_peers[existing].ip, ip, sizeof(s_peers[existing].ip) - 1);
                                s_peers[existing].ip[sizeof(s_peers[existing].ip) - 1] = '\0';
                                // объекты этого соседа переезжают на новый IP
                                for (int k = 0; k < NET_REMOTE_MAX; k++) {
                                    if (s_remote[k].used && strcmp(s_remote[k].peer_ip, old_ip) == 0) {
                                        strncpy(s_remote[k].peer_ip, ip, sizeof(s_remote[k].peer_ip) - 1);
                                        s_remote[k].peer_ip[sizeof(s_remote[k].peer_ip) - 1] = '\0';
                                    }
                                }
                                ESP_LOGI(TAG, "сосед %s сменил IP: %s -> %s", hn, old_ip, ip);
                            }
                            if (jinst && cJSON_IsString(jinst) && jinst->valuestring) {
                                strncpy(s_peers[existing].name, jinst->valuestring, sizeof(s_peers[existing].name) - 1);
                            }
                            continue;
                        }
                        int slot = -1;
                        for (int i = 0; i < NET_PEER_MAX; i++) {
                            if (s_peers[i].used && strcmp(s_peers[i].ip, ip) == 0) { slot = i; break; }
                            if (slot < 0 && !s_peers[i].used) slot = i;
                        }
                        if (slot < 0) break;   // NET_PEER_MAX исчерпан
                        if (!s_peers[slot].used) {
                            memset(&s_peers[slot], 0, sizeof(s_peers[slot]));
                            s_peers[slot].used = true;
                            strncpy(s_peers[slot].ip, ip, sizeof(s_peers[slot].ip) - 1);
                            strncpy(s_peers[slot].hostname, hn, sizeof(s_peers[slot].hostname) - 1);
                        }
                        if (jinst && cJSON_IsString(jinst) && jinst->valuestring) {
                            strncpy(s_peers[slot].name, jinst->valuestring, sizeof(s_peers[slot].name) - 1);
                        }
                    }
                    xSemaphoreGive(s_lock);
                }
                cJSON_Delete(arr);
            }
        }

        // опрос всех известных соседей (по очереди, HTTP GET ?since=rev).
        // Fix33: сосед после NET_PEER_FAIL_LIMIT неудачных опросов подряд
        // опрашивается раз в NET_PEER_BACKOFF_MS — «мёртвый» адрес не тормозит
        // цикл опроса остальных. Объекты соседа остаются в таблице (valid=0
        // проставит offline_sweep), команды ему доставляются как раньше:
        // очередь команд от этой паузы не зависит.
        net_peer_t snapshot[NET_PEER_MAX];
        int np = 0;
        if (s_lock && xSemaphoreTake(s_lock, pdMS_TO_TICKS(500)) == pdTRUE) {
            for (int i = 0; i < NET_PEER_MAX && np < NET_PEER_MAX; i++) {
                if (!s_peers[i].used) continue;
                if (s_peers[i].next_try_ms != 0 &&
                    (int32_t)(now - s_peers[i].next_try_ms) < 0) continue;   // ещё пауза
                snapshot[np++] = s_peers[i];
            }
            xSemaphoreGive(s_lock);
        }
        for (int i = 0; i < np; i++) {
            if (!s_running) break;
            bool ok = peer_poll(snapshot[i].ip, snapshot[i].rev);
            if (s_lock && xSemaphoreTake(s_lock, pdMS_TO_TICKS(500)) == pdTRUE) {
                int slot = -1;
                for (int k = 0; k < NET_PEER_MAX; k++) {
                    if (s_peers[k].used && strcmp(s_peers[k].ip, snapshot[i].ip) == 0) { slot = k; break; }
                }
                if (slot >= 0) {
                    if (ok) {
                        s_peers[slot].fail_streak = 0;
                        s_peers[slot].next_try_ms = 0;
                    } else if (++s_peers[slot].fail_streak >= NET_PEER_FAIL_LIMIT) {
                        s_peers[slot].fail_streak = 0;
                        s_peers[slot].next_try_ms = now + NET_PEER_BACKOFF_MS;
                        ESP_LOGW(TAG, "peer %s: %d опросов без ответа — пауза %d с",
                                 snapshot[i].ip, NET_PEER_FAIL_LIMIT,
                                 (int)(NET_PEER_BACKOFF_MS / 1000));
                    }
                }
                xSemaphoreGive(s_lock);
            }
        }

        offline_sweep();

        // пересборка своих NET-объектов (значения + флаги)
        net_sync_refresh_local();

        vTaskDelay(pdMS_TO_TICKS(NET_POLL_MS));
    }
    vTaskDelete(NULL);
}

// ------------------- инициализация -------------------

void net_sync_init(void)
{
    if (s_running) return;
    if (!s_lock) {
        s_lock = xSemaphoreCreateMutex();
        if (!s_lock) {
            ESP_LOGE(TAG, "mutex create failed");
            return;
        }
    }
    // Fix29: очередь команд «ТО» сетевым объектам + задача-исполнитель
    if (!s_cmd_queue) {
        s_cmd_queue = xQueueCreate(NET_CMD_QUEUE_LEN, sizeof(net_cmd_t));
        if (!s_cmd_queue) {
            ESP_LOGE(TAG, "cmd queue create failed");
        }
    }
    refresh_local_locked();
    s_running = true;
    if (xTaskCreatePinnedToCore(net_sync_task, "net_sync", 12288, NULL, 3, NULL, 0) != pdPASS) {
        s_running = false;
        ESP_LOGE(TAG, "task create failed");
        return;
    }
    if (s_cmd_queue &&
        xTaskCreatePinnedToCore(net_cmd_task, "net_cmd", 8192, NULL, 3, NULL, 0) != pdPASS) {
        // стек 8192, как на DM4 Fix28: esp_http_client в задаче-исполнителе
        // работал впритык к границе при активных командах и опросе соседей
        ESP_LOGE(TAG, "net_cmd task create failed (команды ТО не будут выполняться)");
    }
    ESP_LOGI(TAG, "Сетевые объекты: публикация + опрос соседей + команды ТО (Fix33) включены");
}
