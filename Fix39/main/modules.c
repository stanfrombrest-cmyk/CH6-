#include "modules.h"
#include "nvs.h"
#include "esp_log.h"
#include <string.h>
#include <stdio.h>

static const char *TAG = "MODULES";

// Значения кэшируются в RAM; NVS читается один раз при первом обращении.
static bool s_loaded = false;

static bool s_rs485_en = false;   // модуль выключен по умолчанию

// MQTT-автодискавери — по умолчанию ВЫКЛЮЧЕНО для всего.
// Публикация включается значком MQTT в веб-интерфейсе (per-объект).
static bool s_gpiomq[GPIO_OUT_COUNT] = { false };

// Имена выходов (пустое = "Выход N" по умолчанию)
static char s_gpio_names[GPIO_OUT_COUNT][CH_NAME_MAX_LEN];

// Комментарии GPIO-выходов (блокнотик рядом с MQTT)
static char s_gpio_comments[GPIO_OUT_COUNT][MODULES_COMMENT_MAX_LEN];

// NET-иконки (публикация объектов в локальную сеть, mDNS-соседи)
static bool s_gpinet[GPIO_OUT_COUNT] = { false };

// Значок RS485 — показывать регистр объекта в «Карте slave-регистров»
static bool s_gpirs[GPIO_OUT_COUNT] = { false };

static void load_all(void)
{
    if (s_loaded) return;
    s_loaded = true;

    nvs_handle_t h;
    if (nvs_open("modules", NVS_READONLY, &h) == ESP_OK) {
        uint8_t v = 0;
        if (nvs_get_u8(h, "rs485", &v) == ESP_OK) s_rs485_en = (v == 1);
        nvs_close(h);
    }

    if (nvs_open("mqttmap", NVS_READONLY, &h) == ESP_OK) {
        uint8_t v = 0;
        char key[16];
        for (int i = 0; i < GPIO_OUT_COUNT; i++) {
            snprintf(key, sizeof(key), "gpiomq%d", i);
            if (nvs_get_u8(h, key, &v) == ESP_OK) s_gpiomq[i] = (v == 1);
            snprintf(key, sizeof(key), "netgpi%d", i);
            if (nvs_get_u8(h, key, &v) == ESP_OK) s_gpinet[i] = (v == 1);
            snprintf(key, sizeof(key), "rsgpi%d", i);
            if (nvs_get_u8(h, key, &v) == ESP_OK) s_gpirs[i] = (v == 1);
        }
        nvs_close(h);
    }

    // имена и комментарии выходов
    if (nvs_open("chnames", NVS_READONLY, &h) == ESP_OK) {
        char key[8];
        for (int i = 0; i < GPIO_OUT_COUNT; i++) {
            snprintf(key, sizeof(key), "gpn%d", i);
            size_t len = sizeof(s_gpio_names[i]);
            if (nvs_get_str(h, key, s_gpio_names[i], &len) != ESP_OK) {
                s_gpio_names[i][0] = '\0';
            }
            snprintf(key, sizeof(key), "gpc%d", i);
            len = sizeof(s_gpio_comments[i]);
            if (nvs_get_str(h, key, s_gpio_comments[i], &len) != ESP_OK) {
                s_gpio_comments[i][0] = '\0';
            }
        }
        nvs_close(h);
    }
}

// ---------------------------------------------------------
// Модули (RS485)
// ---------------------------------------------------------
bool modules_rs485_enabled(void) { load_all(); return s_rs485_en; }

static void save_module_flag(const char *key, bool en)
{
    nvs_handle_t h;
    if (nvs_open("modules", NVS_READWRITE, &h) != ESP_OK) return;
    nvs_set_u8(h, key, en ? 1 : 0);
    nvs_commit(h);
    nvs_close(h);
}

void modules_set_rs485(bool en)
{
    load_all();
    s_rs485_en = en;
    save_module_flag("rs485", en);
}

// ---------------------------------------------------------
// MQTT-автодискавери (реле)
// ---------------------------------------------------------
static void save_mqtt_flag(const char *key, bool en)
{
    nvs_handle_t h;
    if (nvs_open("mqttmap", NVS_READWRITE, &h) != ESP_OK) return;
    nvs_set_u8(h, key, en ? 1 : 0);
    nvs_commit(h);
    nvs_close(h);
}

bool modules_gpio_mqtt_enabled(int idx)
{
    if (idx < 0 || idx >= GPIO_OUT_COUNT) return false;
    load_all();
    return s_gpiomq[idx];
}

void modules_gpio_mqtt_set(int idx, bool en)
{
    if (idx < 0 || idx >= GPIO_OUT_COUNT) return;
    load_all();
    s_gpiomq[idx] = en;
    char key[16];
    snprintf(key, sizeof(key), "gpiomq%d", idx);
    save_mqtt_flag(key, en);
}

// ---------------------------------------------------------
// Имена выходов (реле)
// ---------------------------------------------------------
void modules_gpio_name_get(int idx, char *out, size_t out_len)
{
    if (idx < 0 || idx >= GPIO_OUT_COUNT || !out || out_len == 0) return;
    load_all();
    snprintf(out, out_len, "%s", s_gpio_names[idx]);
}

void modules_gpio_name_set(int idx, const char *name)
{
    if (idx < 0 || idx >= GPIO_OUT_COUNT) return;
    load_all();
    if (name) {
        strncpy(s_gpio_names[idx], name, CH_NAME_MAX_LEN - 1);
    } else {
        s_gpio_names[idx][0] = '\0';
    }
    s_gpio_names[idx][CH_NAME_MAX_LEN - 1] = '\0';

    nvs_handle_t h;
    if (nvs_open("chnames", NVS_READWRITE, &h) == ESP_OK) {
        char key[8];
        snprintf(key, sizeof(key), "gpn%d", idx);
        nvs_set_str(h, key, s_gpio_names[idx]);
        nvs_commit(h);
        nvs_close(h);
    }
}

// Общая запись/удаление комментария (пустая строка = удалить ключ)
static void comment_set(const char *ns, const char *key, const char *comment,
                        char *cache, size_t cache_sz)
{
    if (comment) {
        strncpy(cache, comment, cache_sz - 1);
    } else {
        cache[0] = '\0';
    }
    cache[cache_sz - 1] = '\0';

    nvs_handle_t h;
    if (nvs_open(ns, NVS_READWRITE, &h) == ESP_OK) {
        if (cache[0]) {
            nvs_set_str(h, key, cache);
        } else {
            nvs_erase_key(h, key);   // пустой комментарий = удалить
        }
        nvs_commit(h);
        nvs_close(h);
    }
}

static void comment_get(const char *ns, const char *key,
                        char *cache, size_t cache_sz, char *out, size_t out_len)
{
    if (!out || out_len == 0) return;
    out[0] = '\0';
    nvs_handle_t h;
    if (nvs_open(ns, NVS_READONLY, &h) != ESP_OK) return;
    size_t len = out_len;
    if (nvs_get_str(h, key, out, &len) != ESP_OK) out[0] = '\0';
    nvs_close(h);
    // синхронизируем кэш с фактическим значением
    if (cache) {
        strncpy(cache, out, cache_sz - 1);
        cache[cache_sz - 1] = '\0';
    }
}

// ---------------------------------------------------------
// Комментарии выходов (значок-блокнотик)
// ---------------------------------------------------------
void modules_gpio_comment_get(int idx, char *out, size_t out_len)
{
    if (idx < 0 || idx >= GPIO_OUT_COUNT) return;
    char key[8];
    snprintf(key, sizeof(key), "gpc%d", idx);
    comment_get("chnames", key, s_gpio_comments[idx], MODULES_COMMENT_MAX_LEN, out, out_len);
}

void modules_gpio_comment_set(int idx, const char *comment)
{
    if (idx < 0 || idx >= GPIO_OUT_COUNT) return;
    char key[8];
    snprintf(key, sizeof(key), "gpc%d", idx);
    comment_set("chnames", key, comment, s_gpio_comments[idx], MODULES_COMMENT_MAX_LEN);
}

// ---------------------------------------------------------
// NET-иконки — публикация объектов в локальную сеть
// (значок NET рядом со значком MQTT; объекты отдаются на
// GET /api/net/objects и забираются соседями по mDNS)
// ---------------------------------------------------------
bool modules_gpio_net_enabled(int idx)
{
    if (idx < 0 || idx >= GPIO_OUT_COUNT) return false;
    load_all();
    return s_gpinet[idx];
}

void modules_gpio_net_set(int idx, bool en)
{
    if (idx < 0 || idx >= GPIO_OUT_COUNT) return;
    load_all();
    s_gpinet[idx] = en;
    char key[16];
    snprintf(key, sizeof(key), "netgpi%d", idx);
    save_mqtt_flag(key, en);
}

// ---------------------------------------------------------
// Значок RS485 — «Карта slave-регистров»
// (показ строки регистра объекта в карте, вкладка RS485)
// ---------------------------------------------------------
bool modules_gpio_rs_enabled(int idx)
{
    if (idx < 0 || idx >= GPIO_OUT_COUNT) return false;
    load_all();
    return s_gpirs[idx];
}

void modules_gpio_rs_set(int idx, bool en)
{
    if (idx < 0 || idx >= GPIO_OUT_COUNT) return;
    load_all();
    s_gpirs[idx] = en;
    char key[16];
    snprintf(key, sizeof(key), "rsgpi%d", idx);
    save_mqtt_flag(key, en);
}
