// ============================================
// time_manager.h — источник времени устройства (NTP)
//
// Время нужно трём вещам:
//   1) метки времени у сохранений (вкладка «Сохранить»);
//   2) триггер «Время суток» в автоматизации (правила и блоки);
//   3) отображение текущего времени в интерфейсе.
//
// Пересборка под плату Waveshare ESP32-S3-Relay-6CH: часы RTC DS3231
// на плате отсутствуют, источник времени — только SNTP (NTP-сервер
// задаётся в «Настройках»). Часовой пояс: хранится смещение от UTC
// в минутах (например, Москва = +180). Системное время идёт в локальном
// поясе — триггер «Время суток» и отображения работают в местном времени.
// ============================================

#ifndef TIME_MANAGER_H
#define TIME_MANAGER_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <time.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

// NTP-сервер по умолчанию (задаётся пользователем в «Настройках»)
#define TIME_NTP_DEFAULT    "time.nist.gov"

// Fix38: резервные NTP-серверы. SNTP стучится К ТРЁМ серверам сразу и
// принимает первый ответ: если в имени сервера опечатка (например,
// time.nw.nist.gov вместо time-nw.nist.gov) или сервер недоступен —
// время всё равно синхронизируется с резервного.
#define TIME_NTP_FALLBACK1  "pool.ntp.org"
#define TIME_NTP_FALLBACK2  "time.google.com"

// «Реальное» время: позже 2020-01-01 (до синхронизации эпоха с 1970)
#define TIME_TS_MIN_REAL    1577836800LL

// Инициализация: конфиг из NVS, часовой пояс, старт SNTP.
// SNTP можно запускать до сети — клиент сам повторяет запросы.
void time_manager_init(void);

// --- системное время ---
bool time_manager_valid(void);                 // время синхронизировано (> 2020 г.)
bool time_manager_minutes_of_day(float *out);  // минуты с 00:00 (0..1439.98), false если времени нет
void time_manager_string(char *out, size_t len); // "YYYY-MM-DD HH:MM:SS" или "—"

// --- конфиг (вкладка «Настройки» → «Время») ---
void          time_manager_get_ntp(char *out, size_t len);
int16_t       time_manager_get_tz_min(void);   // смещение от UTC, минут (восток +)

// Применить и сохранить конфиг: сервер NTP, часовой пояс.
// Применяется сразу (SNTP перезапускается с новым сервером).
esp_err_t     time_manager_set(const char *ntp_server, int16_t tz_min);

// --- статус синхронизации NTP (для вкладки «Настройки») ---
bool time_manager_sntp_synced(void);                  // SNTP получал время хотя бы раз
void time_manager_sntp_string(char *out, size_t len); // время последней синхр. или «ожидание синхронизации»

#ifdef __cplusplus
}
#endif
#endif // TIME_MANAGER_H
