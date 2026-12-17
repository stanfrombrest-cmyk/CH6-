// ============================================
// log_capture.c — Fix5: перехват ESP_LOG в кольцевой буфер для веба
// ============================================

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <stdarg.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_log_write.h"
#include "esp_heap_caps.h"   // Fix35: кольцо в PSRAM, если он есть
#include "log_capture.h"

/* Fix35: размер кольца подбирается под плату:
   - платформы с PSRAM (KinCony DM4) — 64 КБ выделяются во внешнюю
     память и внутреннюю кучу не тратят;
   - платформы без PSRAM (Waveshare Relay-6CH, внутренняя куча всего
     ~270 КБ) — 16 КБ: раньше кольцо 64 КБ вместе с Wi-Fi/lwIP/MQTT
     оставляло устройству ~20 КБ свободной памяти, из-за чего выделение
     буфера ответа /api/log падало, а вкладка Log забивалась «no mem». */
#ifdef CONFIG_SPIRAM
#define LOGC_BUF_SIZE  (64u * 1024u)   // кольцо журнала (64 КБ, ~1000 строк)
#else
#define LOGC_BUF_SIZE  (16u * 1024u)   // кольцо журнала (16 КБ, ~250 строк)
#endif
#define LOGC_LINE_MAX  512             // максимум одной строки

static char        *s_buf = NULL;      // кольцевой буфер
static size_t       s_head = 0;        // позиция следующей записи
static size_t       s_fill = 0;        // сколько байт валидно (<= LOGC_BUF_SIZE)
static uint64_t     s_total = 0;       // абсолютный счётчик записанных байт
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static vprintf_like_t s_prev_vprintf = NULL;
static bool         s_installed = false;

// Вычистить ANSI-цвета (ESC '[' ... финальный байт) и '\r'; добавить '\n'.
static size_t logc_clean(const char *src, size_t n, char *dst, size_t dst_max)
{
    size_t o = 0;
    for (size_t i = 0; i < n && o + 1 < dst_max; i++) {
        char c = src[i];
        if (c == '\033') {
            size_t j = i + 1;
            if (j < n && src[j] == '[') {
                j++;
                while (j < n && !(src[j] >= '@' && src[j] <= '~')) j++;
                if (j < n) j++;          // включаем финальную букву
                i = j - 1;               // for() добавит 1
                continue;
            }
            continue;                    // одиночный ESC — выбросить
        }
        if (c == '\r') continue;
        dst[o++] = c;
    }
    if (o == 0) return 0;
    if (dst[o - 1] != '\n') dst[o++] = '\n';
    dst[o] = '\0';
    return o;
}

static void logc_append(const char *data, size_t n)
{
    if (!s_buf || n == 0) return;
    if (n > LOGC_BUF_SIZE) {
        data += (n - LOGC_BUF_SIZE);     // строка длиннее кольца — берём хвост
        n = LOGC_BUF_SIZE;
    }

    portENTER_CRITICAL(&s_mux);
    if (s_head + n <= LOGC_BUF_SIZE) {
        memcpy(s_buf + s_head, data, n);
    } else {
        size_t first = LOGC_BUF_SIZE - s_head;
        memcpy(s_buf + s_head, data, first);
        memcpy(s_buf, data + first, n - first);
    }
    s_head = (s_head + n) % LOGC_BUF_SIZE;
    if (s_fill < LOGC_BUF_SIZE) {
        s_fill += n;
        if (s_fill > LOGC_BUF_SIZE) s_fill = LOGC_BUF_SIZE;
    }
    s_total += n;
    portEXIT_CRITICAL(&s_mux);
}

// Перехватчик: записать копию в буфер, затем отдать оригинальному выводу.
// ВАЖНО: va_list одноразовый — для vsnprintf обязателен va_copy.
static int logc_vprintf(const char *fmt, va_list args)
{
    char raw[LOGC_LINE_MAX];
    char clean[LOGC_LINE_MAX];

    va_list copy;
    va_copy(copy, args);
    int n = vsnprintf(raw, sizeof(raw), fmt, copy);
    va_end(copy);

    if (n > 0) {
        size_t rn = (size_t)n;
        if (rn >= sizeof(raw)) rn = sizeof(raw) - 1;
        size_t cn = logc_clean(raw, rn, clean, sizeof(clean));
        if (cn > 0) logc_append(clean, cn);
    }

    if (s_prev_vprintf) return s_prev_vprintf(fmt, args);
    return n;
}

void log_capture_init(void)
{
    if (s_installed) return;

    /* Fix35: на платах с PSRAM сначала пробуем внешнюю память —
       64 КБ внутренней кучи остаются Wi-Fi/lwIP/веб-серверу.
       Если PSRAM нет или закончился — обычный malloc (внутренняя куча). */
#ifdef CONFIG_SPIRAM
    s_buf = heap_caps_malloc(LOGC_BUF_SIZE, MALLOC_CAP_SPIRAM);
#endif
    if (!s_buf) s_buf = malloc(LOGC_BUF_SIZE);
    if (!s_buf) return;                  // без памяти — работаем как раньше

    // esp_log_set_vprintf возвращает предыдущий обработчик (см. esp_log_write.h)
    s_prev_vprintf = esp_log_set_vprintf(logc_vprintf);
    s_installed = true;
    ESP_LOGI("LOGCAP", "Log capture started: ring %u KB (web tab 'Log')",
             (unsigned)(LOGC_BUF_SIZE / 1024));
}

uint64_t log_capture_total(void)
{
    uint64_t t;
    portENTER_CRITICAL(&s_mux);
    t = s_total;
    portEXIT_CRITICAL(&s_mux);
    return t;
}

// Fix35: размер кольца в байтах — для бейджа вкладки Log (/api/system/stats).
size_t log_capture_size(void)
{
    return LOGC_BUF_SIZE;
}

size_t log_capture_get(uint64_t since, char *out, size_t out_len, bool *gap, uint64_t *next)
{
    if (gap) *gap = false;
    if (next) *next = 0;
    if (!s_buf || !out || out_len < 2) return 0;

    portENTER_CRITICAL(&s_mux);
    uint64_t oldest = s_total - s_fill;          // первый ещё доступный байт
    uint64_t from;
    bool lost = false;

    if (since >= s_total) {
        from = s_total;                          // новых байт нет
    } else if (since >= oldest) {
        from = since;
    } else {
        from = oldest;                           // клиент отстал — отдаём всё
        lost = true;
    }

    uint64_t avail = s_total - from;
    size_t n = (size_t)(avail > (uint64_t)(out_len - 1) ? (out_len - 1) : avail);

    if (n > 0) {
        size_t delta = (size_t)(s_total - from);         // <= s_fill
        size_t start = (s_head + LOGC_BUF_SIZE - delta) % LOGC_BUF_SIZE;
        size_t first = LOGC_BUF_SIZE - start;
        if (first > n) first = n;
        memcpy(out, s_buf + start, first);
        if (n > first) memcpy(out + first, s_buf, n - first);
    }
    portEXIT_CRITICAL(&s_mux);

    out[n] = '\0';
    if (gap) *gap = lost;
    if (next) *next = from + (uint64_t)n;
    return n;
}

void log_capture_clear(void)
{
    if (!s_buf) return;
    portENTER_CRITICAL(&s_mux);
    s_head = 0;
    s_fill = 0;
    s_total = 0;
    portEXIT_CRITICAL(&s_mux);
}
