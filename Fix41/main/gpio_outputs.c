// ============================================
// gpio_outputs.c — релейные выходы платы Waveshare ESP32-S3-Relay-6CH
//                  + удаление канала («Удалить»/«Вернуть»)
//
// 6 реле платы (10A 250VAC / 30VDC, оптронная развязка):
//   реле 1 -> GPIO1, реле 2 -> GPIO2, реле 3 -> GPIO41,
//   реле 4 -> GPIO42, реле 5 -> GPIO45, реле 6 -> GPIO46.
//
// Fix27 (по требованию): ШИМ/LEDC полностью убран — на плате стоят
// только реле, поэтому каждый выход — простой выключатель Вкл/Выкл.
// Режим «ШИМ (PWM)» больше не выбирается на вкладке «Выходы»,
// LEDC-драйвер не инициализируется (убраны ledc_timer/ledc_channel/
// ledc_set_duty/ledc_stop — источник ошибок «LEDC is not initialized»).
//
// Для совместимости внешние модули (автоматизация «Установить яркость»,
// MQTT light, регистры RS485 x10 %) по-прежнему вызывают
// gpio_outputs_set_duty(): 0 % = ВЫКЛ, больше 0 = ВКЛ.
//
// Канал можно удалить — пин переводится в высокоимпедансный
// ввод и освобождается, канал исчезает с вкладки, из Home Assistant
// и из регистра Modbus (читается 0, записи игнорируются). Настройки
// остаются в NVS (ключ e0..e5 = 0), поэтому «Вернуть выход» восстанав-
// ливает канал.
// ============================================

#include "gpio_outputs.h"
#include "modules.h"
#include "driver/gpio.h"
#include "nvs.h"
#include "esp_log.h"
#include "esp_timer.h"   // Fix41: окно приоритета восстановления
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include <string.h>
#include <stdio.h>

#define TAG "GPIO_OUT"

#define GPIO_NVS_NAMESPACE "gpioout"

static bool            s_on[6]   = { false, false, false, false, false, false };
// Fix26: канал на месте? удалённый канал не управляется и пин свободен
static bool            s_present[6] = { true, true, true, true, true, true };

/* Fix39: поведение при перезагрузке (на канал) */
#define GPIO_BOOT_OFF       0           // после перезагрузки выключен
#define GPIO_BOOT_RESTORE   1           // восстановить состояние до перезагрузки
static uint8_t  s_boot_mode[6] = { GPIO_BOOT_RESTORE, GPIO_BOOT_RESTORE, GPIO_BOOT_RESTORE,
                                   GPIO_BOOT_RESTORE, GPIO_BOOT_RESTORE, GPIO_BOOT_RESTORE };

/* Fix41: реле восстановлено при загрузке как ВКЛЮЧЕННОЕ (bt=RESTORE, в NVS
   было g=1). Автосброс правил при старте такие реле не трогает — «как до
   перезагрузки» важнее автосброса. */
static bool     s_boot_restored_on[6] = { false, false, false, false, false, false };

/* Fix41: окно приоритета восстановления: 10 с после загрузки команды реле от
   сети (сосед) и MQTT (retained/автоматика брокера) отклоняются — иначе они
   гасили восстановленное состояние в первые же секунды. Веб и кнопки — нет. */
#define GPIO_BOOT_GRACE_MS  10000
static int64_t  s_boot_ms = 0;

static dm4_status_t *s_status = NULL;
static SemaphoreHandle_t s_lock = NULL;

// Отразить состояние в общий статус (для /api/status и slave-регистров)
static void reflect(int idx)
{
    if (!s_status) return;
    s_status->gpio_out[idx]  = s_present[idx] ? s_on[idx] : false;   // Fix26
    s_status->gpio_mode[idx] = (uint8_t)GPIO_OUT_MODE_DRY;           // Fix27: ШИМ убран
    s_status->gpio_freq[idx] = (uint32_t)GPIO_PWM_FREQ_DEFAULT;
    s_status->gpio_bits[idx] = (uint8_t)GPIO_PWM_BITS_DEFAULT;
    s_status->gpio_duty[idx] = s_on[idx] ? (uint8_t)GPIO_PWM_DUTY_DEFAULT : 0;
    s_status->gpio_present[idx] = s_present[idx];                    // Fix26
}

// --------------------------------------------
// Железо: простой выход (реле Вкл/Выкл)
// --------------------------------------------
static void hw_apply(int idx)
{
    gpio_config_t io = {
        .pin_bit_mask = (1ULL << GPIO_OUT_PINS[idx]),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        /* Fix40: внутренняя подтяжка к GND (~45 кОм): пока плата включена,
           пин реле не «висит в воздухе» при выключенном реле — вход
           транзисторной ступени не подхватывает наводки. */
        .pull_down_en = GPIO_PULLDOWN_ENABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    esp_err_t err = gpio_config(&io);
    gpio_set_level((gpio_num_t)GPIO_OUT_PINS[idx], s_on[idx] ? 1 : 0);
    ESP_LOGI(TAG, "GPIO%d: relay %s (%s)",
             GPIO_OUT_PINS[idx], s_on[idx] ? "ON" : "OFF", esp_err_to_name(err));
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
    snprintf(key, sizeof(key), "m%d", idx); nvs_set_u8(h, key, (uint8_t)GPIO_OUT_MODE_DRY);
    snprintf(key, sizeof(key), "bt%d", idx); nvs_set_u8(h, key, s_boot_mode[idx]);        // Fix39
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
    s_boot_ms = esp_timer_get_time() / 1000;   /* Fix41: старт окна приоритета */

    // Восстановление последнего состояния и настроек из NVS.
    // Ключи m/f/r/d (режим/частота/разрешение/яркость) больше не читаются:
    // ШИМ убран (Fix27), все выходы — простые выключатели.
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
            /* Fix39: поведение при перезагрузке (bt). Ключа может не быть
               у обновлений с прошлых версий — по умолчанию «восстановить»,
               как раньше. */
            snprintf(key, sizeof(key), "bt%d", i);
            if (nvs_get_u8(h, key, &v) == ESP_OK) {
                s_boot_mode[i] = (v == GPIO_BOOT_RESTORE) ? GPIO_BOOT_RESTORE : GPIO_BOOT_OFF;
            }
        }
        nvs_close(h);
    }

    /* Fix39: «после перезагрузки выключен» (bt=0) — состояние из NVS
       игнорируется, реле включается выключенным. По умолчанию (bt=1)
       состояние восстанавливается, как раньше. */
    for (int i = 0; i < 6; i++) {
        s_boot_restored_on[i] = false;   /* Fix41 */
        if (s_boot_mode[i] == GPIO_BOOT_OFF) {
            if (s_on[i]) {
                ESP_LOGI(TAG, "GPIO%d: после перезагрузки выключен (настройка канала)", GPIO_OUT_PINS[i]);
            }
            s_on[i] = false;
        } else if (s_on[i] && s_present[i]) {
            /* Fix41: реле восстановлено как включённое — автосброс правил
               при старте его не погасит */
            s_boot_restored_on[i] = true;
        }
        /* Fix40: понятный лог решения по каждому реле — сразу видно в
           мониторе, какое поведение выбрано в шестерёнке канала */
        if (s_present[i]) {
            ESP_LOGI(TAG, "Реле %d (GPIO%d): при перезагрузке — %s",
                     i + 1, GPIO_OUT_PINS[i],
                     (s_boot_mode[i] == GPIO_BOOT_RESTORE)
                        ? "«восстановить прежнее состояние»"
                        : "«выключен»");
        }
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
    gpio_set_level((gpio_num_t)GPIO_OUT_PINS[idx], on ? 1 : 0);
    ESP_LOGI(TAG, "GPIO%d -> %s", GPIO_OUT_PINS[idx], on ? "ON" : "OFF");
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

// --- Fix27: ШИМ убран; функции оставлены для совместимости вызовов ---

gpio_out_mode_t gpio_outputs_mode(int idx)
{
    (void)idx;
    return GPIO_OUT_MODE_DRY;                // всегда простой выход
}

int gpio_outputs_freq(int idx)
{
    (void)idx;
    return GPIO_PWM_FREQ_DEFAULT;            // фиктивное значение (ШИМ убран)
}

int gpio_outputs_bits(int idx)
{
    (void)idx;
    return GPIO_PWM_BITS_DEFAULT;            // фиктивное значение (ШИМ убран)
}

int gpio_outputs_duty(int idx)
{
    (void)idx;
    return gpio_outputs_get(idx) ? GPIO_PWM_DUTY_DEFAULT : 0;
}

bool gpio_outputs_freq_bits_ok(int freq, int bits, int *max_freq)
{
    // ШИМ убран — проверка не нужна, любая пара считается допустимой
    if (max_freq) *max_freq = GPIO_PWM_FREQ_MAX_HZ;
    (void)freq; (void)bits;
    return true;
}

esp_err_t gpio_outputs_configure(int idx, gpio_out_mode_t mode,
                                int freq, int bits)
{
    if (idx < 0 || idx >= 6) return ESP_ERR_INVALID_ARG;
    (void)mode; (void)freq; (void)bits;      // Fix27: параметры ШИМ игнорируются
    if (s_lock) xSemaphoreTake(s_lock, portMAX_DELAY);
    bool present = s_present[idx];           // Fix26: удалённый канал не конфигурируем
    if (!present) {
        if (s_lock) xSemaphoreGive(s_lock);
        return ESP_ERR_INVALID_STATE;
    }
    hw_apply(idx);
    reflect(idx);
    nvs_save(idx);
    if (s_lock) xSemaphoreGive(s_lock);
    return ESP_OK;
}

void gpio_outputs_set_duty(int idx, int pct)
{
    // Fix27: ШИМ убран — «яркость» трактуется как Вкл/Выкл:
    // 0 % = выключить, больше 0 = включить. Так продолжают работать
    // автоматизация «Установить яркость», MQTT light и регистры RS485 x10 %.
    if (idx < 0 || idx >= 6) return;
    gpio_outputs_set(idx, pct > 0);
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
    // Пин -> высокоимпедансный ввод: выход «отстёгнут» от GPIO-матрицы,
    // внешний прибор/провод к пину ничего не получит. gpio_reset_pin
    // возвращает пин в состояние по умолчанию (ввод, без подтяжек).
    gpio_reset_pin((gpio_num_t)GPIO_OUT_PINS[idx]);
    s_present[idx] = false;
    reflect(idx);
    nvs_save(idx);                               // e%d = 0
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
    hw_apply(idx);                               // простой выход с сохранённым состоянием
    reflect(idx);
    nvs_save(idx);                               // e%d = 1
    if (s_lock) xSemaphoreGive(s_lock);
    ESP_LOGI(TAG, "GPIO%d: выход ВЕРНУТ (выключатель)",
             GPIO_OUT_PINS[idx]);
}

// ============================================
// Fix39: поведение при перезагрузке — на канал (реле 1..6).
// Переходы ВКЛ/ВЫКЛ (ton_s/toff_s) к реле не применимы — переключение
// всегда мгновенное; параметры принимаются для совместимости интерфейса
// и игнорируются.
// boot_mode: 0 = после перезагрузки реле выключено,
//            1 = восстановить состояние до перезагрузки (по умолчанию).
// ============================================
esp_err_t gpio_outputs_conf_set(int idx, float ton_s, float toff_s, int boot_mode)
{
    (void)ton_s;
    (void)toff_s;
    if (idx < 0 || idx >= 6) return ESP_ERR_INVALID_ARG;

    if (s_lock) xSemaphoreTake(s_lock, portMAX_DELAY);
    s_boot_mode[idx] = (boot_mode == 1) ? GPIO_BOOT_RESTORE : GPIO_BOOT_OFF;
    if (s_lock) xSemaphoreGive(s_lock);

    nvs_save(idx);
    ESP_LOGI(TAG, "GPIO%d конфиг: при перезагрузке %s",
             GPIO_OUT_PINS[idx], (boot_mode == 1) ? "восстановить" : "выключен");
    return ESP_OK;
}

void gpio_outputs_conf_get(int idx, float *ton_s, float *toff_s, int *boot_mode)
{
    if (idx < 0 || idx >= 6) return;
    if (ton_s)     *ton_s     = 0.0f;   // реле: переходов нет
    if (toff_s)    *toff_s    = 0.0f;
    if (s_lock) xSemaphoreTake(s_lock, portMAX_DELAY);
    if (boot_mode) *boot_mode = (s_boot_mode[idx] == GPIO_BOOT_RESTORE) ? 1 : 0;
    if (s_lock) xSemaphoreGive(s_lock);
}

// Fix41: реле восстановлено при загрузке как включённое (bt=RESTORE, g=1)?
// Автосброс правил без «восстанавливать состояние» такие реле не гасит —
// иначе сохранённое состояние стиралось бы каждую загрузку и «как до
// перезагрузки» всегда давало бы выключенное реле.
bool gpio_outputs_boot_restored(int idx)
{
    if (idx < 0 || idx >= 6) return false;
    return s_boot_restored_on[idx];
}

// Fix41: идёт ли ещё окно приоритета восстановления (первые 10 с после
// загрузки). Сеть (net_sync) и MQTT гасят восстановленные реле только
// после его окончания; веб и физические действия не ограничены.
bool gpio_outputs_boot_grace_active(void)
{
    return (esp_timer_get_time() / 1000 - s_boot_ms) < GPIO_BOOT_GRACE_MS;
}
