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

/* Fix28: сохранение с ПРОВЕРКОЙ каждой операции NVS и честным результатом.
   Раньше ошибки nvs_set_str/nvs_commit молча игнорировались — креды
   «сохранялись», а на деле нет, и после перезагрузки устройство
   поднимало только AP. Теперь код возврата доходит до HTTP-ответа
   (вкладка «Настройки» покажет ошибку, а не «Wi-Fi сохранён»). */
esp_err_t wifi_save_credentials(const char *ssid, const char *pass)
{
    if (!ssid || !pass) return ESP_ERR_INVALID_ARG;
    if (ssid[0] == '\0') return ESP_ERR_INVALID_ARG;
    if (strlen(ssid) > 31) return ESP_ERR_INVALID_SIZE;   // SSID длиннее 31 байта
    if (pass[0] != '\0' && strlen(pass) > 63) return ESP_ERR_INVALID_SIZE;  // пароль WPA2

    nvs_handle_t handle;
    esp_err_t err = nvs_open("wifi", NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "NVS open failed (%s) — креды Wi-Fi НЕ сохранены",
                 esp_err_to_name(err));
        return err;
    }

    err = nvs_set_str(handle, "ssid", ssid);
    if (err == ESP_OK) err = nvs_set_str(handle, "password", pass);
    if (err == ESP_OK) err = nvs_commit(handle);
    nvs_close(handle);

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "NVS write failed (%s) — креды Wi-Fi НЕ сохранены",
                 esp_err_to_name(err));
        return err;
    }

    strncpy(sta_ssid, ssid, sizeof(sta_ssid) - 1);
    sta_ssid[sizeof(sta_ssid) - 1] = '\0';
    strncpy(sta_password, pass, sizeof(sta_password) - 1);
    sta_password[sizeof(sta_password) - 1] = '\0';

    ESP_LOGI(TAG, "Креды Wi-Fi сохранены в NVS: SSID '%s' (пароль %u симв.)",
             ssid, (unsigned)strlen(pass));
    return ESP_OK;
}

// ==========================================
// Основные функции
// ==========================================
void wifi_manager_start(void)
{
    bool en = wifi_is_enabled();

    // AP-ALWAYS (Fix28): AP-портал поднимается ВСЕГДА. Если чекбокс
    // «Включить Wi-Fi» снят — радио всё равно включается в режиме AP-only
    // (без подключения STA к роутеру), чтобы к устройству всегда можно
    // было подключиться и настроить сеть. Раньше здесь был ранний
    // return — устройство оставалось вообще без сети, а сообщение в
    // логе обещало «портал включён», которого не было.
    if (!en) {
        ESP_LOGW(TAG, "Wi-Fi чекбокс снят — поднимаем ТОЛЬКО AP-портал '%s' (STA не подключается)", AP_SSID);
    }

    if (!wifi_initialized) {
        wifi_initialized = true;

        // Проверяем, есть ли сохранённые креды
        char saved_ssid[32] = {0};
        char saved_pass[64] = {0};
        if (en &&
            wifi_load_credentials(saved_ssid, sizeof(saved_ssid),
                                  saved_pass, sizeof(saved_pass))) {
            strncpy(sta_ssid, saved_ssid, sizeof(sta_ssid) - 1);
            sta_ssid[sizeof(sta_ssid) - 1] = '\0';
            strncpy(sta_password, saved_pass, sizeof(sta_password) - 1);
            sta_password[sizeof(sta_password) - 1] = '\0';
        }

        wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
        esp_err_t err = esp_wifi_init(&cfg);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "esp_wifi_init failed: %s", esp_err_to_name(err));
            return;
        }

        // AP-only: нет кредов STA (или чекбокс снят) — только портал настройки
        if (sta_ssid[0] == '\0' || !en) {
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
            esp_wifi_set_ps(WIFI_PS_NONE);   // Fix30: без энергосбережения Wi-Fi — иначе задержки/потери пакетов ломали опрос соседей и mDNS-поиск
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
        esp_wifi_set_ps(WIFI_PS_NONE);   // Fix30: без энергосбережения Wi-Fi — иначе задержки/потери пакетов ломали опрос соседей и mDNS-поиск
        wifi_started = true;
        s_portal_active = true;   // AP-ALWAYS: портал активен всегда
        ESP_LOGI(TAG, "WiFi started (STA + AP)");
    } else {
        esp_wifi_start();
        esp_wifi_set_ps(WIFI_PS_NONE);   // Fix30: без энергосбережения Wi-Fi — иначе задержки/потери пакетов ломали опрос соседей и mDNS-поиск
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

/* Fix37: факт запуска радио (esp_wifi_start отработал). Нужен сторожу
   сети в main.c — отличить «AP поднята» от «радио вообще не стартовало». */
bool wifi_radio_started(void)
{
    return wifi_started;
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
    esp_wifi_set_ps(WIFI_PS_NONE);   // Fix30: без энергосбережения Wi-Fi — иначе задержки/потери пакетов ломали опрос соседей и mDNS-поиск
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
    esp_wifi_set_ps(WIFI_PS_NONE);   // Fix30: без энергосбережения Wi-Fi — иначе задержки/потери пакетов ломали опрос соседей и mDNS-поиск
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

bool wifi_apply_credentials(const char *ssid, const char *pass)
{
    if (!ssid || !pass) return false;

    // 1. Сохраняем в NVS, чтобы после перезагрузки тоже работало.
    // Fix28: если NVS-запись не удалась — СРАЗУ возвращаем false,
    // чтобы HTTP-ответ сообщил об ошибке (а не «ok»).
    esp_err_t save_err = wifi_save_credentials(ssid, pass);
    if (save_err != ESP_OK) return false;

    // 2. Обновление внутренних переменных уже сделано в wifi_save_credentials

    // 3. Применяем к конфигурации Wi-Fi (даже если Wi-Fi сейчас остановлен)
    if (wifi_initialized) {
        wifi_config_t sta_cfg = {};
        strncpy((char *)sta_cfg.sta.ssid, ssid, sizeof(sta_cfg.sta.ssid) - 1);
        strncpy((char *)sta_cfg.sta.password, pass, sizeof(sta_cfg.sta.password) - 1);
        sta_cfg.sta.threshold.authmode = WIFI_AUTH_WPA2_PSK;

        /* Fix28: в режиме AP-only (нет STA-интерфейса) esp_wifi_set_config
           вернёт ESP_ERR_WIFI_IF — не дёргаем disconnect/connect и не
           заваливаем лог. Применение произойдёт при старте после
           перезагрузки (wifi_manager_start поднимет APSTA). */
        esp_err_t cfg_err = esp_wifi_set_config(WIFI_IF_STA, &sta_cfg);
        if (cfg_err == ESP_OK) {
            // 4. Если Wi-Fi запущен — переподключаемся к новой сети
            if (wifi_started) {
                esp_wifi_disconnect();
                esp_wifi_connect();
                ESP_LOGI(TAG, "WiFi credentials updated, reconnecting to %s", ssid);
            } else {
                ESP_LOGI(TAG, "WiFi credentials saved, will apply on next start");
            }
        } else {
            ESP_LOGI(TAG, "STA-интерфейс не активен (%s) — креды применятся после перезагрузки",
                     esp_err_to_name(cfg_err));
        }
    } else {
        ESP_LOGI(TAG, "WiFi credentials saved, will apply on next start");
    }
    return true;
}