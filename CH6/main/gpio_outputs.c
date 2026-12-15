// ============================================
// gpio_outputs.c — релейные выходы платы Waveshare ESP32-S3-Relay-6CH
//                  + режим ШИМ (LEDC) с ползунком-диммером
//                  + удаление канала («Удалить»/«Вернуть»)
//
// 6 реле платы (10A 250VAC / 30VDC, оптронная развязка):
//   реле 1 -> GPIO1, реле 2 -> GPIO2, реле 3 -> GPIO41,
//   реле 4 -> GPIO42, реле 5 -> GPIO45, реле 6 -> GPIO46.
//
// Для каждого выхода на вкладке «Выходы» выбирается режим:
//   - «Сухой контакт» — обычный GPIO Вкл/Выкл (штатный режим реле);
//   - «ШИМ (PWM)»     — аппаратный ШИМ LEDC: яркость 0..100 %,
//     частота и разрешение настраиваются отдельно для каждого канала
//     (удобно для SSR-реле / регулировка мощности).
//
// Канал можно удалить — пин переводится в высокоимпедансный
// ввод и освобождается, канал исчезает с вкладки, из Home Assistant
// и из регистра Modbus (читается 0, записи игнорируются). Настройки
// остаются в NVS (ключ e0..e5 = 0), поэтому «Вернуть выход» восстанав-
// ливает канал с прежними режимом/частотой/разрешением/яркостью.
//
// LEDC ESP32-S3: 8 каналов и 4 таймера в low speed mode. Выходы 0..3
// занимают таймеры 0..3; выходы 4 и 5 используют таймеры 0 и 1
// (каналы LEDC у всех шести свои, поэтому ШИМ работает на всех шести
// одновременно; частота общая внутри пар 0/4 и 1/5).
//
// Ограничение LEDC: счётчик считает 2^разрешение тиков за период, поэтому
// частота не может быть выше 80 МГц / 2^разрешение (при 10 битах — 78 кГц,
// при 14 битах — 4.8 кГц). Пара «частота + разрешение» проверяется до
// перенастройки железа — в интерфейс возвращается понятное сообщение.
// ============================================

#include "gpio_outputs.h"
#include "modules.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "nvs.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include <string.h>
#include <stdio.h>

#define TAG "GPIO_OUT"

#define GPIO_NVS_NAMESPACE "gpioout"

// LEDC ESP32-S3: низкоскоростной режим; выход -> свой таймер и канал
#define PWM_SPEED_MODE  LEDC_LOW_SPEED_MODE
static const ledc_timer_t   PWM_TIMER[6]   = { LEDC_TIMER_0, LEDC_TIMER_1, LEDC_TIMER_2, LEDC_TIMER_3, LEDC_TIMER_0, LEDC_TIMER_1 };
static const ledc_channel_t PWM_CHANNEL[6] = { LEDC_CHANNEL_0, LEDC_CHANNEL_1, LEDC_CHANNEL_2, LEDC_CHANNEL_3, LEDC_CHANNEL_4, LEDC_CHANNEL_5 };

static bool            s_on[6]   = { false, false, false, false, false, false };
static gpio_out_mode_t s_mode[6] = { GPIO_OUT_MODE_DRY, GPIO_OUT_MODE_DRY, GPIO_OUT_MODE_DRY,
                                      GPIO_OUT_MODE_DRY, GPIO_OUT_MODE_DRY, GPIO_OUT_MODE_DRY };
static int             s_freq[6] = { GPIO_PWM_FREQ_DEFAULT, GPIO_PWM_FREQ_DEFAULT, GPIO_PWM_FREQ_DEFAULT,
                                      GPIO_PWM_FREQ_DEFAULT, GPIO_PWM_FREQ_DEFAULT, GPIO_PWM_FREQ_DEFAULT };
static int             s_bits[6] = { GPIO_PWM_BITS_DEFAULT, GPIO_PWM_BITS_DEFAULT, GPIO_PWM_BITS_DEFAULT,
                                      GPIO_PWM_BITS_DEFAULT, GPIO_PWM_BITS_DEFAULT, GPIO_PWM_BITS_DEFAULT };
static int             s_duty[6] = { GPIO_PWM_DUTY_DEFAULT, GPIO_PWM_DUTY_DEFAULT, GPIO_PWM_DUTY_DEFAULT,
                                      GPIO_PWM_DUTY_DEFAULT, GPIO_PWM_DUTY_DEFAULT, GPIO_PWM_DUTY_DEFAULT };
// Fix26: канал на месте? удалённый канал не управляется и пин свободен
static bool            s_present[6] = { true, true, true, true, true, true };

static dm4_status_t *s_status = NULL;
static SemaphoreHandle_t s_lock = NULL;

// Отразить состояние в общий статус (для /api/status и slave-регистров)
static void reflect(int idx)
{
    if (!s_status) return;
    s_status->gpio_out[idx]  = s_present[idx] ? s_on[idx] : false;   // Fix26
    s_status->gpio_mode[idx] = (uint8_t)s_mode[idx];
    s_status->gpio_freq[idx] = (uint32_t)s_freq[idx];
    s_status->gpio_bits[idx] = (uint8_t)s_bits[idx];
    s_status->gpio_duty[idx] = (uint8_t)s_duty[idx];
    s_status->gpio_present[idx] = s_present[idx];                    // Fix26
}

// duty в единицах LEDC-счётчика из процентов
static uint32_t duty_counts(int idx, int pct)
{
    if (pct <= 0) return 0;
    if (pct > 100) pct = 100;
    uint32_t max = (1u << s_bits[idx]);           // полная шкала 2^бит
    return (uint32_t)(((uint32_t)pct * (max - 1)) / 100u);
}

// --------------------------------------------
// Железо: сухой контакт
// --------------------------------------------
static void hw_apply_dry(int idx)
{
    // если пин был отдан LEDC — вернуть его обычному GPIO
    ledc_stop(PWM_SPEED_MODE, PWM_CHANNEL[idx], 0);

    gpio_config_t io = {
        .pin_bit_mask = (1ULL << GPIO_OUT_PINS[idx]),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    esp_err_t err = gpio_config(&io);
    gpio_set_level((gpio_num_t)GPIO_OUT_PINS[idx], s_on[idx] ? 1 : 0);
    ESP_LOGI(TAG, "GPIO%d: режим «сухой контакт», уровень %s (%s)",
             GPIO_OUT_PINS[idx], s_on[idx] ? "ON" : "OFF", esp_err_to_name(err));
}

// --------------------------------------------
// Железо: ШИМ (LEDC)
// --------------------------------------------
static esp_err_t hw_apply_pwm(int idx)
{
    ledc_timer_config_t timer_conf = {
        .speed_mode      = PWM_SPEED_MODE,
        .duty_resolution = (ledc_timer_bit_t)s_bits[idx],
        .timer_num       = PWM_TIMER[idx],
        .freq_hz         = (uint32_t)s_freq[idx],
        .clk_cfg         = LEDC_AUTO_CLK,
    };
    esp_err_t err = ledc_timer_config(&timer_conf);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "GPIO%d: LEDC timer %u бит @ %u Гц: %s",
                 GPIO_OUT_PINS[idx], s_bits[idx], s_freq[idx], esp_err_to_name(err));
        return err;
    }

    ledc_channel_config_t ch_conf = {
        .gpio_num   = GPIO_OUT_PINS[idx],
        .speed_mode = PWM_SPEED_MODE,
        .channel    = PWM_CHANNEL[idx],
        .intr_type  = LEDC_INTR_DISABLE,
        .timer_sel  = PWM_TIMER[idx],
        .duty       = s_on[idx] ? duty_counts(idx, s_duty[idx]) : 0,
        .hpoint     = 0,
        .flags.output_invert = 0,
    };
    err = ledc_channel_config(&ch_conf);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "GPIO%d: LEDC channel: %s", GPIO_OUT_PINS[idx], esp_err_to_name(err));
        return err;
    }
    ESP_LOGI(TAG, "GPIO%d: ШИМ %s — %d Гц, %d бит, яркость %d %%",
             GPIO_OUT_PINS[idx], s_on[idx] ? "ВКЛ" : "выкл",
             s_freq[idx], s_bits[idx], s_on[idx] ? s_duty[idx] : 0);
    return ESP_OK;
}

// применить текущий режим канала к железу
static void hw_apply(int idx)
{
    if (s_mode[idx] == GPIO_OUT_MODE_PWM) {
        if (hw_apply_pwm(idx) != ESP_OK) {
            // несовместимая частота/разрешение не должны сюда попадать
            // (проверяются в gpio_outputs_configure), но на всякий случай
            // откатываем канал в безопасные настройки по умолчанию
            s_freq[idx] = GPIO_PWM_FREQ_DEFAULT;
            s_bits[idx] = GPIO_PWM_BITS_DEFAULT;
            hw_apply_pwm(idx);
        }
    } else {
        hw_apply_dry(idx);
    }
}

// --------------------------------------------
// NVS
// --------------------------------------------
static void nvs_save(int idx)
{
    nvs_handle_t h;
    if (nvs_open(GPIO_NVS_NAMESPACE, NVS_READWRITE, &h) != ESP_OK) return;
    char key[8];
    snprintf(key, sizeof(key), "e%d", idx); nvs_set_u8(h, key, s_present[idx] ? 1 : 0);   // Fix26
    snprintf(key, sizeof(key), "g%d", idx); nvs_set_u8(h, key, s_on[idx] ? 1 : 0);
    snprintf(key, sizeof(key), "m%d", idx); nvs_set_u8(h, key, (uint8_t)s_mode[idx]);
    snprintf(key, sizeof(key), "f%d", idx); nvs_set_u32(h, key, (uint32_t)s_freq[idx]);
    snprintf(key, sizeof(key), "r%d", idx); nvs_set_u8(h, key, (uint8_t)s_bits[idx]);
    snprintf(key, sizeof(key), "d%d", idx); nvs_set_u8(h, key, (uint8_t)s_duty[idx]);
    nvs_commit(h);
    nvs_close(h);
}

// --------------------------------------------
// API
// --------------------------------------------
void gpio_outputs_init(dm4_status_t *status)
{
    s_status = status;
    if (s_lock == NULL) s_lock = xSemaphoreCreateMutex();

    // Восстановление последнего состояния и настроек из NVS
    nvs_handle_t h;
    if (nvs_open(GPIO_NVS_NAMESPACE, NVS_READONLY, &h) == ESP_OK) {
        for (int i = 0; i < 6; i++) {
            uint8_t v = 0;
            char key[8];
            // Fix26: канал на месте? ключ отсутствует у обновлений с прошлых
            // версий — считаем канал присутствующим (обратная совместимость)
            snprintf(key, sizeof(key), "e%d", i);
            if (nvs_get_u8(h, key, &v) == ESP_OK) s_present[i] = (v != 0);
            snprintf(key, sizeof(key), "g%d", i);
            if (nvs_get_u8(h, key, &v) == ESP_OK) s_on[i] = (v == 1);
            snprintf(key, sizeof(key), "m%d", i);
            if (nvs_get_u8(h, key, &v) == ESP_OK) s_mode[i] = (v == 1) ? GPIO_OUT_MODE_PWM : GPIO_OUT_MODE_DRY;
            snprintf(key, sizeof(key), "f%d", i);
            uint32_t f = 0;
            if (nvs_get_u32(h, key, &f) == ESP_OK && f >= 1 && f <= GPIO_PWM_FREQ_MAX_HZ) s_freq[i] = (int)f;
            snprintf(key, sizeof(key), "r%d", i);
            if (nvs_get_u8(h, key, &v) == ESP_OK && v >= 1 && v <= GPIO_PWM_BITS_MAX) s_bits[i] = v;
            snprintf(key, sizeof(key), "d%d", i);
            if (nvs_get_u8(h, key, &v) == ESP_OK) s_duty[i] = (v > 100) ? 100 : v;
            // защита от невалидной пары «частота + разрешение» в NVS
            int max_freq = 0;
            if (!gpio_outputs_freq_bits_ok(s_freq[i], s_bits[i], &max_freq)) {
                s_freq[i] = GPIO_PWM_FREQ_DEFAULT;
                s_bits[i] = GPIO_PWM_BITS_DEFAULT;
            }
        }
        nvs_close(h);
    }

    for (int i = 0; i < 6; i++) {
        if (s_present[i]) {
            hw_apply(i);                     // Fix26: удалённый канал железа не трогаем
        }
        reflect(i);
        if (!s_present[i]) {
            ESP_LOGI(TAG, "GPIO%d (idx %d): канал удалён — пин свободен (вернуть: вкладка «Выходы»)",
                     GPIO_OUT_PINS[i], i);
        }
    }
}

void gpio_outputs_set(int idx, bool on)
{
    if (idx < 0 || idx >= 6) return;
    if (s_lock) xSemaphoreTake(s_lock, portMAX_DELAY);
    if (!s_present[idx]) {                   // Fix26: канал удалён — управлять нельзя
        if (s_lock) xSemaphoreGive(s_lock);
        return;
    }
    s_on[idx] = on;
    if (s_mode[idx] == GPIO_OUT_MODE_PWM) {
        // яркость: включён — сохранённый уровень, выключен — 0
        uint32_t d = on ? duty_counts(idx, s_duty[idx]) : 0;
        ledc_set_duty(PWM_SPEED_MODE, PWM_CHANNEL[idx], d);
        ledc_update_duty(PWM_SPEED_MODE, PWM_CHANNEL[idx]);
        ESP_LOGI(TAG, "GPIO%d ШИМ -> %s (яркость %d %%)",
                 GPIO_OUT_PINS[idx], on ? "ON" : "OFF", on ? s_duty[idx] : 0);
    } else {
        gpio_set_level((gpio_num_t)GPIO_OUT_PINS[idx], on ? 1 : 0);
        ESP_LOGI(TAG, "GPIO%d -> %s", GPIO_OUT_PINS[idx], on ? "ON" : "OFF");
    }
    reflect(idx);
    nvs_save(idx);
    if (s_lock) xSemaphoreGive(s_lock);
}

void gpio_outputs_toggle(int idx)
{
    if (idx < 0 || idx >= 6) return;
    gpio_outputs_set(idx, !gpio_outputs_get(idx));
}

bool gpio_outputs_get(int idx)
{
    if (idx < 0 || idx >= 6) return false;
    if (s_lock) xSemaphoreTake(s_lock, portMAX_DELAY);
    bool v = s_on[idx];
    if (s_lock) xSemaphoreGive(s_lock);
    return v;
}

int gpio_outputs_pin(int idx)
{
    if (idx < 0 || idx >= 6) return -1;
    return GPIO_OUT_PINS[idx];
}

// --- Fix25: ШИМ ---

gpio_out_mode_t gpio_outputs_mode(int idx)
{
    if (idx < 0 || idx >= 6) return GPIO_OUT_MODE_DRY;
    if (s_lock) xSemaphoreTake(s_lock, portMAX_DELAY);
    gpio_out_mode_t m = s_mode[idx];
    if (s_lock) xSemaphoreGive(s_lock);
    return m;
}

int gpio_outputs_freq(int idx)
{
    if (idx < 0 || idx >= 6) return GPIO_PWM_FREQ_DEFAULT;
    if (s_lock) xSemaphoreTake(s_lock, portMAX_DELAY);
    int v = s_freq[idx];
    if (s_lock) xSemaphoreGive(s_lock);
    return v;
}

int gpio_outputs_bits(int idx)
{
    if (idx < 0 || idx >= 6) return GPIO_PWM_BITS_DEFAULT;
    if (s_lock) xSemaphoreTake(s_lock, portMAX_DELAY);
    int v = s_bits[idx];
    if (s_lock) xSemaphoreGive(s_lock);
    return v;
}

int gpio_outputs_duty(int idx)
{
    if (idx < 0 || idx >= 6) return 0;
    if (s_lock) xSemaphoreTake(s_lock, portMAX_DELAY);
    int v = s_duty[idx];
    if (s_lock) xSemaphoreGive(s_lock);
    return v;
}

bool gpio_outputs_freq_bits_ok(int freq, int bits, int *max_freq)
{
    if (bits < 1 || bits > GPIO_PWM_BITS_MAX) return false;
    if (freq < 1 || freq > GPIO_PWM_FREQ_MAX_HZ) return false;
    // LEDC: период = 2^бит тиков счётчика при такте 80 МГц
    int max = 80000000 >> bits;
    if (max_freq) *max_freq = max;
    return freq <= max;
}

esp_err_t gpio_outputs_configure(int idx, gpio_out_mode_t mode, int freq, int bits)
{
    if (idx < 0 || idx >= 6) return ESP_ERR_INVALID_ARG;
    if (s_lock) xSemaphoreTake(s_lock, portMAX_DELAY);
    bool present = s_present[idx];           // Fix26: удалённый канал не конфигурируем
    if (s_lock) xSemaphoreGive(s_lock);
    if (!present) return ESP_ERR_INVALID_STATE;
    if (mode != GPIO_OUT_MODE_DRY && mode != GPIO_OUT_MODE_PWM) return ESP_ERR_INVALID_ARG;

    int max_freq = 0;
    if (!gpio_outputs_freq_bits_ok(freq, bits, &max_freq)) {
        ESP_LOGW(TAG, "GPIO%d: отвергнута конфигурация %d Гц / %d бит (макс %d Гц)",
                 GPIO_OUT_PINS[idx], freq, bits, max_freq);
        return ESP_ERR_INVALID_ARG;
    }

    if (s_lock) xSemaphoreTake(s_lock, portMAX_DELAY);
    gpio_out_mode_t old_mode = s_mode[idx];
    s_mode[idx] = mode;
    s_freq[idx] = freq;
    s_bits[idx] = bits;
    hw_apply(idx);
    reflect(idx);
    nvs_save(idx);
    if (s_lock) xSemaphoreGive(s_lock);

    if (old_mode != mode) {
        ESP_LOGI(TAG, "GPIO%d: режим изменён на «%s»",
                 GPIO_OUT_PINS[idx], (mode == GPIO_OUT_MODE_PWM) ? "ШИМ" : "сухой контакт");
    }
    return ESP_OK;
}

void gpio_outputs_set_duty(int idx, int pct)
{
    if (idx < 0 || idx >= 6) return;
    if (pct < 0) pct = 0;
    if (pct > 100) pct = 100;

    if (s_lock) xSemaphoreTake(s_lock, portMAX_DELAY);
    if (s_mode[idx] != GPIO_OUT_MODE_PWM || !s_present[idx]) {   // Fix26: удалённый — тоже нет
        if (s_lock) xSemaphoreGive(s_lock);
        return;                     // сухой контакт яркостью не управляется
    }
    s_duty[idx] = pct;
    s_on[idx] = (pct > 0);          // 0 % = выключен
    uint32_t d = s_on[idx] ? duty_counts(idx, pct) : 0;
    ledc_set_duty(PWM_SPEED_MODE, PWM_CHANNEL[idx], d);
    ledc_update_duty(PWM_SPEED_MODE, PWM_CHANNEL[idx]);
    reflect(idx);
    nvs_save(idx);
    if (s_lock) xSemaphoreGive(s_lock);
    ESP_LOGI(TAG, "GPIO%d ШИМ яркость -> %d %% (%s)", GPIO_OUT_PINS[idx], pct, s_on[idx] ? "ON" : "OFF");
}

// --- Fix26: удаление канала и возврат ---

bool gpio_outputs_present(int idx)
{
    if (idx < 0 || idx >= 6) return false;
    if (s_lock) xSemaphoreTake(s_lock, portMAX_DELAY);
    bool p = s_present[idx];
    if (s_lock) xSemaphoreGive(s_lock);
    return p;
}

void gpio_outputs_remove(int idx)
{
    if (idx < 0 || idx >= 6) return;
    if (s_lock) xSemaphoreTake(s_lock, portMAX_DELAY);
    if (!s_present[idx]) {                       // уже удалён
        if (s_lock) xSemaphoreGive(s_lock);
        return;
    }
    s_on[idx] = false;
    if (s_mode[idx] == GPIO_OUT_MODE_PWM) {
        ledc_stop(PWM_SPEED_MODE, PWM_CHANNEL[idx], 0);   // ШИМ на пине останавливаем
    }
    // Пин -> высокоимпедансный ввод: выход «отстёгнут» от GPIO-матрицы,
    // внешний прибор/провод к пину ничего не получит. gpio_reset_pin
    // возвращает пин в состояние по умолчанию (ввод, без подтяжек).
    gpio_reset_pin((gpio_num_t)GPIO_OUT_PINS[idx]);
    s_present[idx] = false;
    reflect(idx);
    nvs_save(idx);                               // e%d = 0; настройки m/f/r/d сохранены
    if (s_lock) xSemaphoreGive(s_lock);
    ESP_LOGW(TAG, "GPIO%d: выход УДАЛЁН — пин освобождён (вернуть: вкладка «Выходы» → «Вернуть выход»)",
             GPIO_OUT_PINS[idx]);
}

void gpio_outputs_restore(int idx)
{
    if (idx < 0 || idx >= 6) return;
    if (s_lock) xSemaphoreTake(s_lock, portMAX_DELAY);
    if (s_present[idx]) {                        // уже на месте
        if (s_lock) xSemaphoreGive(s_lock);
        return;
    }
    s_present[idx] = true;
    hw_apply(idx);                               // сухой контакт или ШИМ с сохранёнными настройками
    reflect(idx);
    nvs_save(idx);                               // e%d = 1
    if (s_lock) xSemaphoreGive(s_lock);
    ESP_LOGI(TAG, "GPIO%d: выход ВЕРНУТ (%s, %d Гц, %d бит, яркость %d %%)",
             GPIO_OUT_PINS[idx],
             (s_mode[idx] == GPIO_OUT_MODE_PWM) ? "ШИМ" : "сухой контакт",
             s_freq[idx], s_bits[idx], s_duty[idx]);
}
