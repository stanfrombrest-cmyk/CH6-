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
#include "esp_netif.h"       // Fix38: проверка «сеть поднята?» для диагностики NTP
#include <netdb.h>           // Fix38: getaddrinfo — проверка имени NTP-сервера (DNS)
#include <sys/socket.h>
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

// Fix38: диагностика «почему NTP ещё не ответил». Раз в 2,5 мин (когда
// синхронизации ещё не было) фоновая задача проверяет сеть и имена
// серверов через DNS — интерфейс показывает ЧЕСТНЫЙ статус: нет сети /
// имя не найдено / DNS мёртв / сервер молчит.
typedef enum {
    TIME_DIAG_NONE = 0,        // проверка ещё не выполнялась
    TIME_DIAG_NO_NET,          // Wi-Fi не подключён
    TIME_DIAG_DNS_FAIL,        // DNS недоступен — не резолвится даже pool.ntp.org
    TIME_DIAG_NAME_FAIL,       // имя сервера не найдено (опечатка?); резервные работают
    TIME_DIAG_WAIT_UDP         // имена резолвятся — ждём ответ UDP/123
} time_diag_t;
static volatile time_diag_t s_diag      = TIME_DIAG_NONE;
static char s_diag_server[64] = "";     // имя сервера, которое проверяли последним

// Fix38: поднят ли сетевой интерфейс (Wi-Fi STA получил IP и активен)
static bool net_any_up(void)
{
    esp_netif_t *netif = esp_netif_get_default_netif();
    return (netif && esp_netif_is_netif_up(netif));
}

// Fix38: резолвится ли имя (быстрая проверка DNS, без соединения)
static bool dns_resolve_ok(const char *name)
{
    if (!name || !name[0]) return false;
    struct addrinfo hint;
    struct addrinfo *res = NULL;
    memset(&hint, 0, sizeof(hint));
    hint.ai_family = AF_INET;
    int rc = getaddrinfo(name, NULL, &hint, &res);
    if (rc == 0 && res) {
        freeaddrinfo(res);
        return true;
    }
    return false;
}

// Fix38: обновить диагноз (вызывается из фоновой задачи раз в 2,5 мин,
// пока синхронизации ещё не было)
static void diag_update(void)
{
    snprintf(s_diag_server, sizeof(s_diag_server), "%s", s_ntp_server);

    if (!net_any_up()) {
        s_diag = TIME_DIAG_NO_NET;
        return;
    }
    if (dns_resolve_ok(s_ntp_server)) {
        s_diag = TIME_DIAG_WAIT_UDP;      // имя есть — ждём UDP-ответ
        return;
    }
    /* имя пользователя не резолвится: если резервный тоже нет — это отсутствие
       интернета (DNS мёртв); если резервный есть — опечатка в имени сервера */
    if (dns_resolve_ok(TIME_NTP_FALLBACK1)) {
        s_diag = TIME_DIAG_NAME_FAIL;
        ESP_LOGW(TAG, "DNS: сервер '%s' не найден (проверьте имя). Работает резервный %s",
                 s_ntp_server, TIME_NTP_FALLBACK1);
    } else {
        s_diag = TIME_DIAG_DNS_FAIL;
        ESP_LOGW(TAG, "DNS: не резолвится ни '%s', ни %s — нет доступа к интернету",
                 s_ntp_server, TIME_NTP_FALLBACK1);
    }
}

// Fix38: фоновая задача — обновляет диагноз, пока SNTP не синхронизировался
static void time_diag_task(void *pv)
{
    int tick = 0;
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(30000));
        if (s_last_sync != 0) continue;          // уже синхронизировано
        if (++tick >= 5) {                       // раз в 2,5 мин
            tick = 0;
            diag_update();
        }
    }
}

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
    /* Fix38: сервер пользователя + резервные (CONFIG_LWIP_SNTP_MAX_SERVERS=3).
       SNTP опрашивает ВСЕ назначенные серверы и берёт первый ответ — время
       синхронизируется, даже если имя пользователя с опечаткой или сервер
       лежит. Слоты без имени в lwIP просто пропускаются. */
    int slot = 1;
    esp_sntp_setservername(0, s_ntp_server);
    if (strcmp(s_ntp_server, TIME_NTP_FALLBACK1) != 0) {
        esp_sntp_setservername(slot++, TIME_NTP_FALLBACK1);
    }
    if (strcmp(s_ntp_server, TIME_NTP_FALLBACK2) != 0 && slot <= 2) {
        esp_sntp_setservername(slot++, TIME_NTP_FALLBACK2);
    }
    for (; slot < 3; slot++) {
        esp_sntp_setservername(slot, NULL);   // слоты, не занятые резервами
    }
    esp_sntp_set_time_sync_notification_cb(sntp_sync_cb);
    esp_sntp_init();
    sntp_running = true;
    ESP_LOGI(TAG, "SNTP запущен: сервер %s + резервные %s / %s",
             s_ntp_server, TIME_NTP_FALLBACK1, TIME_NTP_FALLBACK2);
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
    if (s_last_sync != 0) {
        time_t t = s_last_sync;
        struct tm tmv;
        localtime_r(&t, &tmv);
        strftime(out, len, "%Y-%m-%d %H:%M:%S", &tmv);
        return;
    }
    /* Fix38: честный диагноз, почему сервер ещё не ответил */
    switch (s_diag) {
        case TIME_DIAG_NO_NET:
            strcpy(out, "нет сети — запросы начнутся при подключении");
            break;
        case TIME_DIAG_DNS_FAIL:
            strcpy(out, "DNS недоступен — нет выхода в интернет");
            break;
        case TIME_DIAG_NAME_FAIL:
            snprintf(out, len, "сервер '%s' не найден — работает резервный", s_diag_server);
            break;
        case TIME_DIAG_WAIT_UDP:
            strcpy(out, "запросы идут, сервер ещё не ответил (UDP 123)");
            break;
        default:
            strcpy(out, "запросы идут, сервер ещё не ответил");
            break;
    }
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

    /* Fix38: фоновая диагностика DNS — честный статус синхронизации
       в интерфейсе (нет сети / имя не найдено / DNS мёртв / ждёт UDP) */
    if (xTaskCreate(time_diag_task, "time_diag", 4096, NULL, 3, NULL) != pdTRUE) {
        ESP_LOGE(TAG, "time_diag task create failed");
    }
}
