// ============================================
// time_manager.c — источник времени (SNTP / NTP)
//
// Что делает:
//   - хранит в NVS (namespace "time"): сервер NTP, часовой пояс
//     в минутах от UTC;
//   - SNTP-клиент (lwip/esp_sntp): сервер по умолчанию time.nist.gov,
//     запуск до сети — клиент сам повторяет запросы, пока не получит
//     ответ (сеть стартует следом); колбэк синхронизации запоминает
//     время последней успешной синхронизации для интерфейса.
//
// Пересборка под плату Waveshare ESP32-S3-Relay-6CH: RTC DS3231 на
// плате отсутствует (и шины I2C на клеммах нет), поэтому вся
// логика DS3231 удалена — время только по NTP.
//
// Часовой пояс: newlib TZ (setenv("TZ", ...) + tzset()). Формат POSIX:
// знак инвертирован — «UTC-3» = UTC+3 (Москва). Смещение храним в
// минутах «восток +», строку TZ строим сами.
// ============================================

#include "time_manager.h"

#include <string.h>
#include <stdlib.h>
#include <stdio.h>
#include <sys/time.h>

#include "esp_log.h"
#include "esp_sntp.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "TIME";

// --------------------------------------------
// Состояние
// --------------------------------------------
static char           s_ntp_server[64] = TIME_NTP_DEFAULT;
static int16_t        s_tz_min       = 0;          // восток + (Москва = 180)

static const char *NVS_NS   = "time";
static const char *NVS_NTP  = "ntp";
static const char *NVS_TZ   = "tzmin";

// --------------------------------------------
// Часовой пояс: minutes east -> POSIX TZ
//   +180 -> "UTC-3";  -210 -> "UTC+3:30";  0 -> "UTC0"
// --------------------------------------------
static void apply_timezone(void)
{
    char tz[24];
    int16_t m = s_tz_min;
    if (m > 14 * 60)  m = 14 * 60;      // предел реальных поясов
    if (m < -12 * 60) m = -12 * 60;
    if (m == 0) {
        strcpy(tz, "UTC0");
    } else {
        int16_t am = (m < 0) ? -m : m;          // |смещение|
        char sign = (m > 0) ? '-' : '+';        // POSIX: знак инвертирован
        snprintf(tz, sizeof(tz), "UTC%c%d", sign, (int)(am / 60));
        if (am % 60) {
            char tail[8];
            snprintf(tail, sizeof(tail), ":%d", (int)(am % 60));
            strncat(tz, tail, sizeof(tz) - strlen(tz) - 1);
        }
    }
    setenv("TZ", tz, 1);
    tzset();
    ESP_LOGI(TAG, "Часовой пояс: %s (%+d мин от UTC)", tz, (int)m);
}

// --------------------------------------------
// NVS
// --------------------------------------------
static void load_config(void)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READONLY, &h) != ESP_OK) return;

    size_t len = sizeof(s_ntp_server);
    if (nvs_get_str(h, NVS_NTP, s_ntp_server, &len) != ESP_OK ||
        s_ntp_server[0] == '\0') {
        strcpy(s_ntp_server, TIME_NTP_DEFAULT);
    }
    int32_t tz = 0;
    if (nvs_get_i32(h, NVS_TZ, &tz) == ESP_OK) {
        if (tz < -12 * 60) tz = -12 * 60;
        if (tz >  14 * 60) tz =  14 * 60;
        s_tz_min = (int16_t)tz;
    }
    nvs_close(h);
}

static void save_config(void)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) != ESP_OK) return;
    nvs_set_str(h, NVS_NTP, s_ntp_server);
    nvs_set_i32(h, NVS_TZ, (int32_t)s_tz_min);
    nvs_commit(h);
    nvs_close(h);
}

// --------------------------------------------
// Системное время
// --------------------------------------------
bool time_manager_valid(void)
{
    return time(NULL) >= TIME_TS_MIN_REAL;
}

bool time_manager_minutes_of_day(float *out)
{
    if (!out || !time_manager_valid()) return false;
    time_t now = time(NULL);
    struct tm tmv;
    localtime_r(&now, &tmv);
    *out = (float)(tmv.tm_hour * 60 + tmv.tm_min) + (float)tmv.tm_sec / 60.0f;
    return true;
}

void time_manager_string(char *out, size_t len)
{
    if (!out || len == 0) return;
    if (!time_manager_valid()) { strcpy(out, "—"); return; }
    time_t now = time(NULL);
    struct tm tmv;
    localtime_r(&now, &tmv);
    strftime(out, len, "%Y-%m-%d %H:%M:%S", &tmv);
}

// --------------------------------------------
// SNTP
// --------------------------------------------
static bool     sntp_running       = false;
static time_t   s_last_sync        = 0;      // последняя синхр. NTP (epoch)

// Колбэк lwIP SNTP (вызывается в потоке tcpip) — только запомнить время
static void sntp_sync_cb(struct timeval *tv)
{
    s_last_sync = tv ? tv->tv_sec : time(NULL);
    ESP_LOGI(TAG, "SNTP: время синхронизировано с сервером");
}

static void sntp_start(void)
{
    if (sntp_running) esp_sntp_stop();
    esp_sntp_setoperatingmode(ESP_SNTP_OPMODE_POLL);
    esp_sntp_setservername(0, s_ntp_server);
    esp_sntp_set_time_sync_notification_cb(sntp_sync_cb);
    esp_sntp_init();
    sntp_running = true;
    ESP_LOGI(TAG, "SNTP запущен, сервер: %s", s_ntp_server);
}

static void sntp_stop_if_running(void)
{
    if (sntp_running) {
        esp_sntp_stop();
        sntp_running = false;
        ESP_LOGI(TAG, "SNTP остановлен");
    }
}

// --------------------------------------------
// API
// --------------------------------------------
int16_t time_manager_get_tz_min(void) { return s_tz_min; }

void time_manager_get_ntp(char *out, size_t len)
{
    if (!out || len == 0) return;
    strncpy(out, s_ntp_server, len - 1);
    out[len - 1] = '\0';
}

// --- статус синхронизации NTP (для интерфейса) ---
bool time_manager_sntp_synced(void)
{
    return s_last_sync != 0;
}

void time_manager_sntp_string(char *out, size_t len)
{
    if (!out || len == 0) return;
    if (s_last_sync == 0) { strcpy(out, "ожидание синхронизации"); return; }
    time_t t = s_last_sync;
    struct tm tmv;
    localtime_r(&t, &tmv);
    strftime(out, len, "%Y-%m-%d %H:%M:%S", &tmv);
}

esp_err_t time_manager_set(const char *ntp_server, int16_t tz_min)
{
    if (ntp_server && ntp_server[0]) {
        strncpy(s_ntp_server, ntp_server, sizeof(s_ntp_server) - 1);
        s_ntp_server[sizeof(s_ntp_server) - 1] = '\0';
    } else {
        strcpy(s_ntp_server, TIME_NTP_DEFAULT);
    }
    if (tz_min < -12 * 60) tz_min = -12 * 60;
    if (tz_min >  14 * 60) tz_min =  14 * 60;
    s_tz_min = tz_min;

    save_config();
    apply_timezone();
    sntp_start();

    ESP_LOGI(TAG, "Конфиг времени: сервер=%s, пояc=%+d мин",
             s_ntp_server, (int)s_tz_min);
    return ESP_OK;
}

void time_manager_init(void)
{
    load_config();
    apply_timezone();

    // SNTP можно запускать до сети: клиент сам повторяет запросы,
    // пока не получит ответ (сеть стартует следом)
    sntp_start();
}
