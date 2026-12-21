// ============================================
// autoblock.c — Fix22: пользовательские функциональные блоки (ФБ)
//
// Модель: блок = имя + 1..4 условий + логика И/ИЛИ + «держать N секунд».
// Условие: источник (Modbus-объект / сетевой объект / время суток) + условие
// (диапазон/больше/меньше/равно/вне диапазона/изменился на) + гистерезис.
// Итог блока: ВЫПОЛНЕН / НЕ ВЫПОЛНЕН — читается движком правил
// (SENSOR_TYPE_BLOCK) и веб-интерфейсом.
//
// NVS: namespace "automation", ключ "blocks_json" (свой JSON, не мешает
// ключу "rules_json" движка правил). Сохранение при add/update/delete
// и при automation_save_all («Сохранить всё»).
// ============================================

#include "autoblock.h"
#include "rs485_manager.h"
#include "net_sync.h"
#include "time_manager.h"      // Fix24: условие «Время суток» в блоках
#include "gpio_outputs.h"      // Fix23: set/toggle реле действием «ТОГДА»
#include "nvs.h"
#include "nvs_flash.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "cJSON.h"
#include <math.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include "modules.h"

static const char *TAG = "AUTOBLOCK";

static autoblock_t      s_blocks[MAX_AUTO_BLOCKS];
static autoblock_state_t s_states[MAX_AUTO_BLOCKS];
static uint8_t          s_count = 0;
static uint8_t          s_next_id = 0;

static const char *nvs_ns = "automation";
static const char *nvs_key = "blocks_json";

// Гистерезис по умолчанию для нового условия (как в правилах)
#define AB_DEFAULT_HYST 0.2f

// ==============================
// Fix23: действие «ТОГДА» — исполнитель.
// Семантика как у веток правил (automation.c):
//   0=ВКЛ(100%) 1=ВЫКЛ 2=Яркость 3=Переключить 4=Импульс (esp_timer).
// Автоматизация тикает раз в 500 мс — короткий импульс (10 мс по умолчанию)
// гасится одноразовым esp_timer на блок, как в правилах.
// ==============================
// Действие на выход (реле 1..6): как set_output в automation.c
static void ab_set_output(uint8_t ch, float pct)
{
    if (ch >= GPIO_OUT_COUNT) return;
    if (pct <= 0.0f) {
        gpio_outputs_set(ch, false);
    } else {
        gpio_outputs_set_duty(ch, (int)(pct + 0.5f));
        gpio_outputs_set(ch, true);
    }
}

// ==============================
// Fix29: действие «ТОГДА» с учётом цели (как target_apply в automation.c):
//   action_target 0 — реле этого устройства (1..6);
//   action_target 1 — сетевой объект: команда в очередь net_sync
//   (свой объект выполнится локально, чужой уйдёт владельцу по сети).
// ==============================
static void ab_target_apply(const autoblock_t *b, float pct)
{
    if (b->action_target == 1) {
        if (b->action_out_id[0]) net_sync_send_command(b->action_out_id, pct);
        return;
    }
    ab_set_output(b->action_channel, pct);
}

static void ab_target_toggle(const autoblock_t *b)
{
    if (b->action_target == 1) {
        if (b->action_out_id[0]) net_sync_send_command(b->action_out_id, -1.0f);   // -1 = toggle
        return;
    }
    if (b->action_channel < GPIO_OUT_COUNT) gpio_outputs_toggle(b->action_channel);
}

typedef struct { uint8_t idx; } ab_pulse_ctx_t;
static esp_timer_handle_t s_ab_pulse_timers[MAX_AUTO_BLOCKS];
static ab_pulse_ctx_t     s_ab_pulse_ctx[MAX_AUTO_BLOCKS];

static void ab_pulse_timer_cb(void *arg)
{
    ab_pulse_ctx_t *ctx = (ab_pulse_ctx_t *)arg;
    if (ctx->idx >= MAX_AUTO_BLOCKS) return;
    if (!s_states[ctx->idx].pulse_pending) return;   // блок уже обновлён/удалён
    ESP_LOGI(TAG, "Блок %u (%s): конец импульса -> выход ВЫКЛ",
             s_blocks[ctx->idx].id, s_blocks[ctx->idx].name);
    ab_target_apply(&s_blocks[ctx->idx], 0.0f);   /* Fix29: цель блока (реле / сеть) */
    s_states[ctx->idx].pulse_pending = false;
    s_states[ctx->idx].action_active = false;
}

// остановить все таймеры импульсов (при add/update/delete — индексы
// блоков сдвигаются, старые таймеры не должны гасить чужой выход)
static void ab_pulse_timers_stop_all(void)
{
    for (int i = 0; i < MAX_AUTO_BLOCKS; i++) {
        if (s_ab_pulse_timers[i]) esp_timer_stop(s_ab_pulse_timers[i]);
    }
}

static void ab_pulse_start(uint8_t idx, const autoblock_t *b, autoblock_state_t *st)
{
    uint32_t ms = b->action_pulse_ms ? b->action_pulse_ms : 10u;
    ESP_LOGI(TAG, "Блок %u (%s): импульс %u мс -> выход ВКЛ",
             b->id, b->name, (unsigned)ms);
    ab_target_apply(b, 100.0f);   /* Fix29: цель блока (реле / сеть) */
    st->action_active = true;
    st->pulse_pending = true;
    if (s_ab_pulse_timers[idx]) {
        esp_timer_stop(s_ab_pulse_timers[idx]);
        esp_timer_start_once(s_ab_pulse_timers[idx], (uint64_t)ms * 1000ULL);
    }
}

// Применить действие блока (срабатывание «ТОГДА»)
static void ab_apply_action(uint8_t idx, const autoblock_t *b, autoblock_state_t *st)
{
    ESP_LOGI(TAG, "Блок %u (%s): условия выполнены -> ТОГДА (действие %d)",
             b->id, b->name, (int)b->action_type);
    switch (b->action_type) {
        case 0:   // ВКЛ
            ab_target_apply(b, 100.0f);
            st->action_active = true;
            break;
        case 1:   // ВЫКЛ
            ab_target_apply(b, 0.0f);
            st->action_active = false;
            break;
        case 2:   // Яркость
            ab_target_apply(b, (float)b->action_brightness);
            st->action_active = true;
            break;
        case 3:   // Переключить
            ab_target_toggle(b);
            st->action_active = true;
            break;
        case 4:   // Импульс
            ab_pulse_start(idx, b, st);
            break;
        default:
            break;
    }
}

// ==============================
// Оценка одного условия с гистерезисом
// (та же семантика, что evaluate_condition в automation.c)
// ==============================
static bool param_condition_met(const autoblock_param_t *p, float value, bool cur)
{
    float min = p->min_value, max = p->max_value, hyst = p->hysteresis;
    if (hyst < 0.0f) hyst = 0.0f;

    switch (p->condition_type) {
        case CONDITION_RANGE:
            if (cur) return (value >= min - hyst) && (value <= max + hyst);
            else     return (value >= min) && (value <= max);
        case CONDITION_GREATER:
            if (cur) return value > (min - hyst);
            else     return value > min;
        case CONDITION_LESS:
            if (cur) return value < (min + hyst);
            else     return value < min;
        case CONDITION_EQUAL:
            if (cur) return fabsf(value - min) <= (hyst + 0.01f);
            else     return fabsf(value - min) <= hyst;
        case CONDITION_OUT_RANGE:
            if (cur) return (value < min + hyst) || (value > max - hyst);
            else     return (value < min) || (value > max);
        case CONDITION_DELTA:
            return true;   // «изменился на» в блоках вычисляет вызывающий код
        default:
            return false;
    }
}

// ==============================
// Fix24: условие по времени суток (как в automation.c).
// Диапазон может переходить через полночь (min > max).
// ==============================
static bool time_param_met(const autoblock_param_t *p, float v, bool cur)
{
    float h = p->hysteresis;
    if (h < 0.0f) h = 0.0f;

    switch (p->condition_type) {
        case CONDITION_RANGE: {
            float a = p->min_value, b = p->max_value;
            if (a <= b) {
                if (cur) return (v >= a - h) && (v <= b + h);
                return (v >= a) && (v <= b);
            }
            if (cur) return (v >= a - h) || (v <= b + h);   // через полночь
            return (v >= a) || (v <= b);
        }
        case CONDITION_GREATER:
            return cur ? (v > p->min_value - h) : (v > p->min_value);
        case CONDITION_LESS:
            return cur ? (v < p->min_value + h) : (v < p->min_value);
        case CONDITION_EXACT_TIME:                          // Fix30: «Точное время» (как в DM4)
            return (v >= p->min_value) && (v < p->min_value + 1.0f);
        default:
            return false;
    }
}

// Fix30: календарный фильтр условия блока (дни недели / дата) —
// семантика как у веток правил в automation.c (time_days_ok/time_cal_ok)
static bool ab_days_ok(const autoblock_param_t *p)
{
    if (p->days_mask == 0) return true;
    time_t now = time(NULL);
    struct tm tmv;
    localtime_r(&now, &tmv);
    int bit = (tmv.tm_wday == 0) ? 6 : (tmv.tm_wday - 1);
    return (p->days_mask >> bit) & 0x01;
}

static bool ab_cal_ok(const autoblock_param_t *p)
{
    if (p->date_ymd != 0) {
        time_t now = time(NULL);
        struct tm tmv;
        localtime_r(&now, &tmv);
        uint32_t ymd = (uint32_t)((tmv.tm_year + 1900) * 10000
                                + (tmv.tm_mon + 1) * 100
                                + tmv.tm_mday);
        return (ymd == p->date_ymd);
    }
    return ab_days_ok(p);
}

// ==============================
// Чтение значения источника условия.
// Возвращает false, если источник недоступен. Для доступных источников
// записывает текущее значение (*out) и вычисляет выполнение условия (*met):
// обычные условия — с гистерезисом; «Изменился на» — по предыдущему
// показанию (как в ветках правил automation.c).
// ==============================
static bool param_read(const autoblock_param_t *p,
                       bool *met, float *out, autoblock_state_t *st, int pi)
{
    if (p->sensor_type == SENSOR_TYPE_TIME) {
        /* Fix24: минуты от 00:00; времени нет (не синхронизировано) —
           условие «неизвестно», как недоступный источник.
           Fix30: календарный фильтр (дни недели/дата) — вне выбранных
           дней условие считается невыполненным (как в DM4 Fix27). */
        if (!time_manager_minutes_of_day(out)) return false;
        *met = ab_cal_ok(p) && time_param_met(p, *out, st->param_met[pi]);
        return true;
    }
    if (p->sensor_type == SENSOR_TYPE_MODBUS) {
        rs485_entity_t e;
        if (!rs485_entity_get(p->input_channel, &e) || !e.used) return false;
        if (!e.ok) return false;          // последний опрос с ошибкой — условие «неизвестно»
        *out = (float)e.value;
        *met = param_condition_met(p, *out, st->param_met[pi]);
        return true;
    }
    if (p->sensor_type == SENSOR_TYPE_NETOBJ) {
        bool valid = false;
        if (!net_sync_value_by_id(p->net_id, out, &valid)) return false;
        if (!valid) return false;         // сосед недоступен
        *met = param_condition_met(p, *out, st->param_met[pi]);
        return true;
    }
    return false;   // неизвестный источник (кнопки/блоки/AIN не допускаются)
}

// ==============================
// Тик вычисления всех блоков (каждые 500 мс)
// ==============================
void autoblock_process(void)
{
    for (int i = 0; i < s_count; i++) {
        autoblock_t *b = &s_blocks[i];
        autoblock_state_t *st = &s_states[i];

        bool prev_result = st->result;   // Fix23: для фронтов «ТОГДА»
        bool result;
        if (!b->enabled) {
            result = false;
            for (int p = 0; p < MAX_BLOCK_PARAMS; p++) {
                st->param_met[p] = false;
                st->on_timer_running = false;
            }
        } else {
            bool all = true, any = false;
            for (int p = 0; p < b->param_count; p++) {
                bool met = false;
                float value = 0.0f;
                if (!param_read(&b->params[p], &met, &value, st, p)) {
                    // источник недоступен: И — блок точно не выполнен;
                    // ИЛИ — такое условие пропускается
                    st->param_met[p] = false;
                    st->reading[p] = 0.0f;
                    all = false;
                    continue;
                }
                st->param_met[p] = met;
                st->reading[p] = value;
                if (met) any = true;
                else all = false;
            }
            result = (b->logic == 1) ? any : all;

            // «Держать N секунд»: условие должно непрерывно выполняться,
            // прежде чем блок станет ВЫПОЛНЕН. При снятии — таймер сбрасывается.
            if (b->min_on_s > 0) {
                if (result) {
                    if (!st->on_timer_running) {
                        st->on_timer_running = true;
                        st->on_timer_start = esp_timer_get_time();
                    }
                    uint32_t elapsed_ms =
                        (uint32_t)((esp_timer_get_time() - st->on_timer_start) / 1000);
                    if (elapsed_ms < (uint32_t)b->min_on_s * 1000u) {
                        result = false;   // ещё держится недостаточно долго
                    }
                } else {
                    st->on_timer_running = false;
                }
            }
        }

        st->result = result;

        /* Fix23: «ТОГДА» — действие при выполнении условий.
           По фронтам итога блока (как ветки правил в automation_process):
           false -> true — выполнить действие;
           true -> false — по action_off_behavior (выключить / не трогать).
           «Импульс» гаснет сам по своему таймеру — при снятии условий
           выход не трогаем (иначе импульс можно случайно оборвать).
           У ВЫКЛЮЧЕННОГО блока действие не выполняется (как у правил). */
        if (!b->enabled || b->action_type < 0) continue;

        if (result && !prev_result) {
            ab_apply_action((uint8_t)i, b, st);
        } else if (!result && prev_result) {
            if (b->action_type == 4) {
                /* «Импульс» гаснет сам по своему таймеру — при снятии
                   условий выход не трогаем (как у правил в automation.c) */
                ESP_LOGD(TAG, "Блок %u: условия сняты, импульс догорает по таймеру", b->id);
            } else if (b->action_off_behavior == 0) {
                ESP_LOGI(TAG, "Блок %u (%s): условия сняты -> выход ВЫКЛ (поведение «выключить»)",
                         b->id, b->name);
                ab_target_apply(b, 0.0f);   /* Fix29: цель блока (реле / сеть) */
                st->action_active = false;
            } else {
                ESP_LOGD(TAG, "Блок %u: условия сняты, выход не трогаем (off_behavior=nothing)", b->id);
                st->action_active = false;
            }
        }
    }
}

// ==============================
// NVS: сохранить блоки
// ==============================
static void save_to_nvs(void)
{
    nvs_handle_t handle;
    if (nvs_open(nvs_ns, NVS_READWRITE, &handle) != ESP_OK) return;

    cJSON *root = cJSON_CreateObject();
    cJSON *arr = cJSON_AddArrayToObject(root, "blocks");

    for (int i = 0; i < s_count; i++) {
        const autoblock_t *b = &s_blocks[i];
        cJSON *o = cJSON_CreateObject();
        cJSON_AddNumberToObject(o, "id", b->id);
        cJSON_AddStringToObject(o, "name", b->name);
        cJSON_AddBoolToObject(o, "enabled", b->enabled);
        cJSON_AddNumberToObject(o, "logic", b->logic);
        cJSON_AddNumberToObject(o, "min_on_s", b->min_on_s);
        cJSON_AddNumberToObject(o, "param_count", b->param_count);

        /* Fix23: «ТОГДА» — действие блока */
        cJSON_AddNumberToObject(o, "action_type", b->action_type);
        cJSON_AddNumberToObject(o, "action_target", b->action_target);   // Fix29: цель
        cJSON_AddStringToObject(o, "action_out_id", b->action_out_id);   // Fix29: ID сетевого объекта
        cJSON_AddNumberToObject(o, "action_channel", b->action_channel);
        cJSON_AddNumberToObject(o, "action_brightness", b->action_brightness);
        cJSON_AddNumberToObject(o, "action_pulse_ms", b->action_pulse_ms);
        cJSON_AddNumberToObject(o, "action_off_behavior", b->action_off_behavior);

        cJSON *ps = cJSON_AddArrayToObject(o, "params");
        int np = b->param_count;
        if (np < 1) np = 1;
        if (np > MAX_BLOCK_PARAMS) np = MAX_BLOCK_PARAMS;
        for (int p = 0; p < np; p++) {
            const autoblock_param_t *pa = &b->params[p];
            cJSON *q = cJSON_CreateObject();
            cJSON_AddNumberToObject(q, "sensor_type", pa->sensor_type);
            cJSON_AddNumberToObject(q, "input_channel", pa->input_channel);
            cJSON_AddStringToObject(q, "net_id", pa->net_id);
            cJSON_AddNumberToObject(q, "condition_type", pa->condition_type);
            cJSON_AddNumberToObject(q, "min_value", pa->min_value);
            cJSON_AddNumberToObject(q, "max_value", pa->max_value);
            cJSON_AddNumberToObject(q, "hysteresis", pa->hysteresis);
            cJSON_AddNumberToObject(q, "days_mask", pa->days_mask);       // Fix30
            cJSON_AddNumberToObject(q, "date_ymd", (double)pa->date_ymd); // Fix30
            cJSON_AddItemToArray(ps, q);
        }
        cJSON_AddItemToArray(arr, o);
    }

    char *json = cJSON_Print(root);
    cJSON_Delete(root);
    if (json) {
        nvs_set_str(handle, nvs_key, json);
        free(json);
    }
    nvs_commit(handle);
    nvs_close(handle);
}

void autoblock_save_all(void)
{
    save_to_nvs();
}

// ==============================
// Разобрать условие из JSON
// ==============================
static void load_param_json(const cJSON *item, autoblock_param_t *p)
{
    memset(p, 0, sizeof(*p));
    cJSON *f;
    f = cJSON_GetObjectItem(item, "sensor_type");    if (f && cJSON_IsNumber(f)) p->sensor_type = (uint8_t)f->valueint;
    f = cJSON_GetObjectItem(item, "input_channel");  if (f && cJSON_IsNumber(f)) p->input_channel = (uint8_t)f->valueint;
    f = cJSON_GetObjectItem(item, "net_id");
    if (f && cJSON_IsString(f) && f->valuestring) {
        strncpy(p->net_id, f->valuestring, sizeof(p->net_id) - 1);
        p->net_id[sizeof(p->net_id) - 1] = '\0';
    }
    f = cJSON_GetObjectItem(item, "condition_type"); if (f && cJSON_IsNumber(f)) p->condition_type = (uint8_t)f->valueint;
    f = cJSON_GetObjectItem(item, "min_value");      if (f && cJSON_IsNumber(f)) p->min_value = (float)f->valuedouble;
    f = cJSON_GetObjectItem(item, "max_value");      if (f && cJSON_IsNumber(f)) p->max_value = (float)f->valuedouble;
    f = cJSON_GetObjectItem(item, "hysteresis");     if (f && cJSON_IsNumber(f)) p->hysteresis = (float)f->valuedouble;
    // Fix30: календарный фильтр «Времени» (дни недели/дата) — как в DM4 Fix27
    f = cJSON_GetObjectItem(item, "days_mask");      if (f && cJSON_IsNumber(f)) p->days_mask = (uint8_t)(f->valueint & 0x7F);
    f = cJSON_GetObjectItem(item, "date_ymd");       if (f && cJSON_IsNumber(f) && f->valuedouble > 0) p->date_ymd = (uint32_t)f->valuedouble;
    // В блоках допускаются только источники Modbus/сеть/время;
    // типы удалённых модулей (0..2: AIN, 1-Wire, кнопки) и блоки (5)
    // из старых данных переводим в Modbus-объект 0 (безопасное значение).
    if (p->sensor_type != SENSOR_TYPE_MODBUS &&
        p->sensor_type != SENSOR_TYPE_NETOBJ &&
        p->sensor_type != SENSOR_TYPE_TIME) {
        p->sensor_type = SENSOR_TYPE_MODBUS;
    }
}

// ==============================
// NVS: загрузить блоки
// ==============================
static void load_from_nvs(void)
{
    s_count = 0;
    s_next_id = 0;

    nvs_handle_t handle;
    if (nvs_open(nvs_ns, NVS_READONLY, &handle) != ESP_OK) return;

    size_t len = 0;
    if (nvs_get_str(handle, nvs_key, NULL, &len) != ESP_OK) { nvs_close(handle); return; }

    char *json = malloc(len + 1);
    if (!json) { nvs_close(handle); return; }
    if (nvs_get_str(handle, nvs_key, json, &len) != ESP_OK) {
        free(json); nvs_close(handle); return;
    }
    nvs_close(handle);

    cJSON *root = cJSON_Parse(json);
    free(json);
    if (!root) return;

    cJSON *arr = cJSON_GetObjectItem(root, "blocks");
    if (arr && cJSON_IsArray(arr)) {
        int cnt = cJSON_GetArraySize(arr);
        if (cnt > MAX_AUTO_BLOCKS) cnt = MAX_AUTO_BLOCKS;
        for (int i = 0; i < cnt; i++) {
            cJSON *item = cJSON_GetArrayItem(arr, i);
            if (!item) continue;
            autoblock_t *b = &s_blocks[s_count];
            memset(b, 0, sizeof(*b));
            memset(&s_states[s_count], 0, sizeof(autoblock_state_t));

            cJSON *f;
            f = cJSON_GetObjectItem(item, "id");
            if (f && cJSON_IsNumber(f)) b->id = (uint8_t)f->valueint;
            else b->id = (uint8_t)i;
            if (b->id >= s_next_id) s_next_id = (uint8_t)(b->id + 1);

            f = cJSON_GetObjectItem(item, "name");    if (f && cJSON_IsString(f)) strncpy(b->name, f->valuestring, sizeof(b->name) - 1);
            f = cJSON_GetObjectItem(item, "enabled"); if (f && cJSON_IsBool(f))   b->enabled = cJSON_IsTrue(f);
            f = cJSON_GetObjectItem(item, "logic");   if (f && cJSON_IsNumber(f)) b->logic = (f->valueint == 1) ? 1 : 0;
            f = cJSON_GetObjectItem(item, "min_on_s");if (f && cJSON_IsNumber(f)) b->min_on_s = (uint16_t)f->valueint;

            /* Fix23: «ТОГДА». По умолчанию — действия нет (совместимость с
               блоками, сохранёнными до Fix23: у них нет поля action_type,
               и memset(0) дал бы «ВКЛ» — опасно при старте). */
            b->action_type = AUTOBLOCK_ACTION_NONE;
            f = cJSON_GetObjectItem(item, "action_type");
            if (f && cJSON_IsNumber(f)) {
                int at = f->valueint;
                if (at >= AUTOBLOCK_ACTION_NONE && at <= 4) b->action_type = (int8_t)at;
            }
            f = cJSON_GetObjectItem(item, "action_channel");       if (f && cJSON_IsNumber(f)) b->action_channel = (uint8_t)f->valueint;
            /* Fix29: цель «ТОГДА» (у блоков до Fix29 поля нет — memset(0) дал реле 1..6, как раньше) */
            f = cJSON_GetObjectItem(item, "action_target");        if (f && cJSON_IsNumber(f)) b->action_target = (f->valueint == 1) ? 1u : 0u;
            f = cJSON_GetObjectItem(item, "action_out_id");
            if (f && cJSON_IsString(f) && f->valuestring) {
                strncpy(b->action_out_id, f->valuestring, sizeof(b->action_out_id) - 1);
                b->action_out_id[sizeof(b->action_out_id) - 1] = '\0';
            }
            if (b->action_target == 1 && b->action_out_id[0] == '\0') b->action_target = 0;
            f = cJSON_GetObjectItem(item, "action_brightness");    if (f && cJSON_IsNumber(f)) b->action_brightness = (uint8_t)f->valueint;
            f = cJSON_GetObjectItem(item, "action_pulse_ms");      if (f && cJSON_IsNumber(f)) b->action_pulse_ms = (uint16_t)f->valueint;
            f = cJSON_GetObjectItem(item, "action_off_behavior");  if (f && cJSON_IsNumber(f)) b->action_off_behavior = (f->valueint == 1) ? 1 : 0;
            if (b->action_channel >= GPIO_OUT_COUNT) b->action_channel = 0;
            if (b->action_brightness > 100) b->action_brightness = 100;
            if (b->action_off_behavior > 1) b->action_off_behavior = 1;

            f = cJSON_GetObjectItem(item, "param_count");
            int np = (f && cJSON_IsNumber(f)) ? f->valueint : 1;
            if (np < 1) np = 1;
            if (np > MAX_BLOCK_PARAMS) np = MAX_BLOCK_PARAMS;
            b->param_count = (uint8_t)np;

            cJSON *ps = cJSON_GetObjectItem(item, "params");
            if (ps && cJSON_IsArray(ps)) {
                int cntp = cJSON_GetArraySize(ps);
                if (cntp > MAX_BLOCK_PARAMS) cntp = MAX_BLOCK_PARAMS;
                for (int p = 0; p < cntp; p++) {
                    cJSON *pi = cJSON_GetArrayItem(ps, p);
                    if (pi) load_param_json(pi, &b->params[p]);
                }
            }
            s_count++;
        }
    }
    cJSON_Delete(root);
}

// ==============================
// Инициализация
// ==============================
void autoblock_init(void)
{
    load_from_nvs();

    /* Fix23: одноразовые таймеры импульсов «ТОГДА» — по одному на блок
       (создаются заранее; контекст = индекс блока). */
    for (int i = 0; i < MAX_AUTO_BLOCKS; i++) {
        s_ab_pulse_ctx[i].idx = (uint8_t)i;
        esp_timer_create_args_t targs = {
            .callback = ab_pulse_timer_cb,
            .arg = &s_ab_pulse_ctx[i],
            .name = "ab_pulse"
        };
        if (esp_timer_create(&targs, &s_ab_pulse_timers[i]) != ESP_OK) {
            s_ab_pulse_timers[i] = NULL;
            ESP_LOGE(TAG, "pulse timer create failed (block %d)", i);
        }
    }

    ESP_LOGI(TAG, "Загружено функциональных блоков: %u (из %d)", s_count, MAX_AUTO_BLOCKS);
}

// ==============================
// API
// ==============================
uint8_t autoblock_get_count(void) { return s_count; }

bool autoblock_get(uint8_t idx, autoblock_t *out)
{
    if (idx >= s_count || !out) return false;
    *out = s_blocks[idx];
    return true;
}

bool autoblock_get_state(uint8_t idx, autoblock_state_t *out)
{
    if (idx >= s_count || !out) return false;
    *out = s_states[idx];
    return true;
}

bool autoblock_get_result(uint8_t idx)
{
    if (idx >= s_count) return false;
    return s_states[idx].result;
}

bool autoblock_add(const autoblock_t *b, uint8_t *new_idx)
{
    if (!b || s_count >= MAX_AUTO_BLOCKS) return false;
    ab_pulse_timers_stop_all();          // Fix23: индексы не сдвигаются, но на всякий случай
    s_blocks[s_count] = *b;
    s_blocks[s_count].id = s_next_id++;
    s_states[s_count] = (autoblock_state_t){0};
    if (new_idx) *new_idx = s_count;
    s_count++;
    save_to_nvs();
    return true;
}

bool autoblock_update(uint8_t idx, const autoblock_t *b)
{
    if (!b || idx >= s_count) return false;
    ab_pulse_timers_stop_all();          // Fix23: старый импульс этого блока не должен догорать по новому конфигу
    uint8_t old_id = s_blocks[idx].id;     // ID стабильный
    s_blocks[idx] = *b;
    s_blocks[idx].id = old_id;
    s_states[idx] = (autoblock_state_t){0};
    save_to_nvs();
    return true;
}

bool autoblock_delete(uint8_t idx)
{
    if (idx >= s_count) return false;
    ab_pulse_timers_stop_all();          // Fix23: после сдвига таймеры указывали бы на чужие блоки
    for (int i = idx; i < s_count - 1; i++) {
        s_blocks[i] = s_blocks[i + 1];
        s_states[i] = s_states[i + 1];
    }
    s_count--;
    save_to_nvs();
    return true;
}
