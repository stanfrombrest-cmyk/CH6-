#include "wifi_manager.h"
#include "esp_log.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "nvs_flash.h"
#include "nvs.h"
#include <string.h>
#include <stdio.h>   // Fix16: snprintf (в IDF приходит транзитивно)

static const char *TAG = "WIFI_MANAGER";

static bool wifi_initialized = false;
static bool wifi_started = false;
static bool wifi_connected = false;
static char ip_addr[16] = "0.0.0.0";
/* Fix16: аварийный AP-портал активен (поднят кнопкой DL) */
static bool s_portal_active = false;

// Значения по умолчанию (используются, если нет сохранённых в NVS)
// ВНИМАНИЕ: раньше здесь были жёстко зашитые SSID/пароль — это утекло в git-историю.
// Теперь креды задаются ТОЛЬКО через веб (/setup) и хранятся в NVS.
// Если в NVS пусто — устройство поднимает только AP "Relay6_Setup".
static char sta_ssid[32] = "";
static char sta_password[64] = "";

// ==========================================
// Чекбокс "Включить Wi-Fi" (NVS "wifi"/"enabled").
// Пока флаг снят — Wi-Fi вообще не запускается.
// ==========================================
static bool s_wifi_enabled = false;
static bool s_wifi_enabled_loaded = false;

static bool wifi_load_enabled(void)
{
    nvs_handle_t handle;
    s_wifi_enabled = true;    // AP-ALWAYS: по умолчанию ВКЛЮЧЕНО
    if (nvs_open("wifi", NVS_READONLY, &handle) == ESP_OK) {
        uint8_t v = 0;
        if (nvs_get_u8(handle, "enabled", &v) == ESP_OK) {
            s_wifi_enabled = (v == 1);
        }
        nvs_close(handle);
    }
    s_wifi_enabled_loaded = true;
    ESP_LOGI(TAG, "Wi-Fi enabled flag from NVS: %d", s_wifi_enabled ? 1 : 0);
    return s_wifi_enabled;
}

bool wifi_is_enabled(void)
{
    if (!s_wifi_enabled_loaded) wifi_load_enabled();
    return s_wifi_enabled;
}

void wifi_set_enabled(bool en)
{
    wifi_is_enabled();   // гарантируем, что текущее значение загружено из NVS
    if (s_wifi_enabled == en) return;

    nvs_handle_t handle;
    if (nvs_open("wifi", NVS_READWRITE, &handle) == ESP_OK) {
        nvs_set_u8(handle, "enabled", en ? 1 : 0);
        nvs_commit(handle);
        nvs_close(handle);
    }

    s_wifi_enabled = en;

    if (en) {
        ESP_LOGI(TAG, "Wi-Fi enabled from web -> starting");
        wifi_manager_start();
    } else {
        ESP_LOGI(TAG, "Wi-Fi disabled from web -> stopping");
        wifi_manager_stop();
    }
}

// ==========================================
// События Wi-Fi
// ==========================================
static void wifi_event_handler(void *arg, esp_event_base_t event_base,
                               int32_t event_id, void *event_data)
{
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
        ESP_LOGI(TAG, "Connecting to SSID: %s", sta_ssid);
    }
    else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        wifi_connected = false;
        ESP_LOGW(TAG, "WiFi disconnected, reconnecting...");
        esp_wifi_connect();
    }
    else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *event = (ip_event_got_ip_t *)event_data;
        snprintf(ip_addr, sizeof(ip_addr), IPSTR, IP2STR(&event->ip_info.ip));
        ESP_LOGI(TAG, "Got IP: %s", ip_addr);
        wifi_connected = true;
    }
}

// ==========================================
// Загрузка / сохранение NVS
// ==========================================
bool wifi_load_credentials(char *ssid, size_t ssid_len,
                           char *pass, size_t pass_len)
{
    nvs_handle_t handle;
    if (nvs_open("wifi", NVS_READONLY, &handle) != ESP_OK) return false;

    size_t len = ssid_len;
    if (nvs_get_str(handle, "ssid", ssid, &len) != ESP_OK) {
        nvs_close(handle);
        return false;
    }

    len = pass_len;
    if (nvs_get_str(handle, "password", pass, &len) != ESP_OK) {
        nvs_close(handle);
        return false;
    }

    nvs_close(handle);
    return true;
}

void wifi_save_credentials(const char *ssid, const char *pass)
{
    nvs_handle_t handle;
    if (nvs_open("wifi", NVS_READWRITE, &handle) != ESP_OK) return;

    nvs_set_str(handle, "ssid", ssid);
    nvs_set_str(handle, "password", pass);
    nvs_commit(handle);
    nvs_close(handle);

    strncpy(sta_ssid, ssid, sizeof(sta_ssid) - 1);
    strncpy(sta_password, pass, sizeof(sta_password) - 1);
}

// ==========================================
// Основные функции
// ==========================================
void wifi_manager_start(void)
{
    // AP-ALWAYS: AP поднимаем всегда при загрузке.
    // Чекбокс «Включить Wi-Fi» больше не блокирует старт радио —
    // он нужен только для ручного вкл/выкл STA (см. wifi_set_enabled).
    if (!wifi_is_enabled()) {
        ESP_LOGW(TAG, "Wi-Fi disabled by checkbox, but AP portal is forced ON (AP-ALWAYS)");
        return;
    }

    if (!wifi_initialized) {
        wifi_initialized = true;

        // Проверяем, есть ли сохранённые креды
        char saved_ssid[32];
        char saved_pass[64];
        if (wifi_load_credentials(saved_ssid, sizeof(saved_ssid),
                                  saved_pass, sizeof(saved_pass))) {
            strncpy(sta_ssid, saved_ssid, sizeof(sta_ssid) - 1);
            strncpy(sta_password, saved_pass, sizeof(sta_password) - 1);
        }

        wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
        esp_err_t err = esp_wifi_init(&cfg);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "esp_wifi_init failed: %s", esp_err_to_name(err));
            return;
        }

        // AP-ALWAYS: AP поднимается всегда, независимо от наличия кредов STA.
        // Нет сохранённых кредов — режим AP (только портал настройки).
        if (sta_ssid[0] == '\0') {
            ESP_LOGW(TAG, "No WiFi credentials in NVS - starting AP only (connect to '%s')", AP_SSID);
            esp_wifi_set_mode(WIFI_MODE_AP);

            wifi_config_t ap_cfg = {};
            strncpy((char *)ap_cfg.ap.ssid, AP_SSID, sizeof(ap_cfg.ap.ssid) - 1);
            strncpy((char *)ap_cfg.ap.password, AP_PASSWORD, sizeof(ap_cfg.ap.password) - 1);
            ap_cfg.ap.max_connection = AP_MAX_CONN;
            ap_cfg.ap.authmode = WIFI_AUTH_WPA2_PSK;
            esp_wifi_set_config(WIFI_IF_AP, &ap_cfg);

            esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL);
            esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL);

            esp_wifi_start();
            wifi_started = true;
            s_portal_active = true;   // AP-ALWAYS: портал активен всегда
            ESP_LOGI(TAG, "WiFi started (AP only)");
            return;
        }

        // AP-ALWAYS: есть креды STA — поднимаем APSTA (портал + подключение к сети)
        esp_wifi_set_mode(WIFI_MODE_APSTA);

        // STA
        wifi_config_t sta_cfg = {};
        strncpy((char *)sta_cfg.sta.ssid, sta_ssid, sizeof(sta_cfg.sta.ssid) - 1);
        strncpy((char *)sta_cfg.sta.password, sta_password, sizeof(sta_cfg.sta.password) - 1);
        sta_cfg.sta.threshold.authmode = WIFI_AUTH_WPA2_PSK;
        esp_wifi_set_config(WIFI_IF_STA, &sta_cfg);

        // AP
        wifi_config_t ap_cfg = {};
        strncpy((char *)ap_cfg.ap.ssid, AP_SSID, sizeof(ap_cfg.ap.ssid) - 1);
        strncpy((char *)ap_cfg.ap.password, AP_PASSWORD, sizeof(ap_cfg.ap.password) - 1);
        ap_cfg.ap.max_connection = AP_MAX_CONN;
        ap_cfg.ap.authmode = WIFI_AUTH_WPA2_PSK;
        esp_wifi_set_config(WIFI_IF_AP, &ap_cfg);

        esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL);
        esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL);

        esp_wifi_start();
        wifi_started = true;
        s_portal_active = true;   // AP-ALWAYS: портал активен всегда
        ESP_LOGI(TAG, "WiFi started (STA + AP)");
    } else {
        esp_wifi_start();
        wifi_started = true;
        s_portal_active = true;   // AP-ALWAYS
        ESP_LOGI(TAG, "WiFi restarted");
    }
}

void wifi_manager_stop(void)
{
    /* AP-ALWAYS: пока активен AP-портал — Wi-Fi не гасим (иначе
       network_fallback_update при Ethernet остановит портал, а он нужен
       пользователю для настройки Wi-Fi до перезагрузки). */
    if (s_portal_active) {
        ESP_LOGI(TAG, "AP-портал активен — Wi-Fi не останавливаем (до перезагрузки)");
        return;
    }
    if (wifi_started) {
        esp_wifi_stop();
        wifi_started = false;
        wifi_connected = false;
        ESP_LOGI(TAG, "WiFi stopped");
    }
}

bool wifi_is_connected(void)
{
    return wifi_connected;
}

const char* wifi_get_ip(void)
{
    return ip_addr;
}

// ==========================================
// AP-ALWAYS: аварийный AP-портал (кнопка DL >= 10 c).
// Оставлен как ручной путь, но при старте AP уже поднята автоматически.
// ==========================================
void wifi_force_ap_start(void)
{
    if (s_portal_active && wifi_started) return;

    if (!wifi_initialized) {
        wifi_initialized = true;

        wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
        esp_err_t err = esp_wifi_init(&cfg);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "esp_wifi_init failed: %s", esp_err_to_name(err));
            return;
        }

        esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL);
        esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL);
    }

    // перезапуск с новой конфигурацией
    if (wifi_started) esp_wifi_stop();

    // STA: если креды сохранены — подключаемся параллельно (APSTA)
    bool have_creds = false;
    char ssid[32] = {0}, pass[64] = {0};
    if (wifi_load_credentials(ssid, sizeof(ssid), pass, sizeof(pass)) && ssid[0]) {
        have_creds = true;
        wifi_config_t sta_cfg = {0};
        strncpy((char *)sta_cfg.sta.ssid, ssid, sizeof(sta_cfg.sta.ssid) - 1);
        strncpy((char *)sta_cfg.sta.password, pass, sizeof(sta_cfg.sta.password) - 1);
        sta_cfg.sta.threshold.authmode = WIFI_AUTH_WPA2_PSK;
        esp_wifi_set_config(WIFI_IF_STA, &sta_cfg);
        strncpy(sta_ssid, ssid, sizeof(sta_ssid) - 1);
        strncpy(sta_password, pass, sizeof(sta_password) - 1);
    }

    // Fix16: режим ставим ДО конфигурации интерфейсов (как в wifi_manager_start)
    esp_wifi_set_mode(have_creds ? WIFI_MODE_APSTA : WIFI_MODE_AP);

    wifi_config_t ap_cfg = {0};
    strncpy((char *)ap_cfg.ap.ssid, AP_SSID, sizeof(ap_cfg.ap.ssid) - 1);
    strncpy((char *)ap_cfg.ap.password, AP_PASSWORD, sizeof(ap_cfg.ap.password) - 1);
    ap_cfg.ap.max_connection = AP_MAX_CONN;
    ap_cfg.ap.authmode = WIFI_AUTH_WPA2_PSK;
    esp_wifi_set_config(WIFI_IF_AP, &ap_cfg);

    esp_wifi_start();
    wifi_started = true;
    s_portal_active = true;

    if (have_creds) esp_wifi_connect();

    ESP_LOGW(TAG, "AP-портал: SSID '%s', пароль '%s', веб: http://192.168.4.1%s",
             AP_SSID, AP_PASSWORD, have_creds ? " (STA подключается к сохранённой сети)" : "");
}

bool wifi_portal_active(void)
{
    return s_portal_active;
}

// ==========================================
// Управление режимами
// ==========================================
void wifi_start_ap(void)
{
    esp_wifi_set_mode(WIFI_MODE_AP);
    esp_wifi_start();
}

void wifi_start_sta(const char *ssid, const char *pass)
{
    strncpy(sta_ssid, ssid, sizeof(sta_ssid) - 1);
    strncpy(sta_password, pass, sizeof(sta_password) - 1);

    if (wifi_initialized) {
        wifi_config_t sta_cfg = {};
        strncpy((char *)sta_cfg.sta.ssid, ssid, sizeof(sta_cfg.sta.ssid) - 1);
        strncpy((char *)sta_cfg.sta.password, pass, sizeof(sta_cfg.sta.password) - 1);
        esp_wifi_set_config(WIFI_IF_STA, &sta_cfg);
        esp_wifi_connect();
    }
}

void wifi_apply_credentials(const char *ssid, const char *pass)
{
    // 1. Сохраняем в NVS, чтобы после перезагрузки тоже работало
    wifi_save_credentials(ssid, pass);

    // 2. Обновляем внутренние переменные
    strncpy(sta_ssid, ssid, sizeof(sta_ssid) - 1);
    strncpy(sta_password, pass, sizeof(sta_password) - 1);

    if (!ssid || !pass) return;

    // 3. Применяем к конфигурации Wi-Fi (даже если Wi-Fi сейчас остановлен)
    if (wifi_initialized) {
        wifi_config_t sta_cfg = {};
        strncpy((char *)sta_cfg.sta.ssid, ssid, sizeof(sta_cfg.sta.ssid) - 1);
        strncpy((char *)sta_cfg.sta.password, pass, sizeof(sta_cfg.sta.password) - 1);
        sta_cfg.sta.threshold.authmode = WIFI_AUTH_WPA2_PSK;
        esp_wifi_set_config(WIFI_IF_STA, &sta_cfg);

        // 4. Если Wi-Fi запущен — переподключаемся к новой сети
        if (wifi_started) {
            esp_wifi_disconnect();
            esp_wifi_connect();
            ESP_LOGI(TAG, "WiFi credentials updated, reconnecting to %s", ssid);
        } else {
            ESP_LOGI(TAG, "WiFi credentials saved, will apply on next start");
        }
    } else {
        ESP_LOGI(TAG, "WiFi credentials saved, will apply on next start");
    }
}