// ============================================
// gpio_outputs.h — релейные выходы платы Waveshare ESP32-S3-Relay-6CH
//
// Плата: Waveshare ESP32-S3-Relay-6CH (6 реле 10A/250VAC, оптронная
// развязка). Реле подключены к пинам:
//   Реле 1 -> GPIO1,  Реле 2 -> GPIO2,  Реле 3 -> GPIO41,
//   Реле 4 -> GPIO42, Реле 5 -> GPIO45, Реле 6 -> GPIO46.
//
// Для каждого выхода — простой выключатель Вкл/Выкл.
// Fix27: ШИМ (LEDC) полностью убран — на плате стоят только реле.
// Для совместимости gpio_outputs_set_duty(): 0 % = ВЫКЛ, > 0 = ВКЛ
// (так продолжают работать «Установить яркость» в автоматизации,
// MQTT light и регистры RS485 x10 %).
//
// Канал можно УДАЛИТЬ (кнопка «Удалить» на вкладке «Выходы») —
// пин освобождается (переводится в высокоимпедансный ввод), карточка
// исчезает с вкладки, сущность удаляется из Home Assistant, регистр
// Modbus читается как 0 и записи игнорируются. Настройки канала при этом
// сохраняются в NVS, поэтому «Вернуть выход» восстанавливает канал
// с прежними режимом/частотой/разрешением/яркостью. Удаление переживает
// перезагрузку.
//
// Состояние хранится в NVS (namespace "gpioout", ключи
// e0..e5 — канал на месте (1) / удалён (0); g0..g5 — вкл/выкл)
// и восстанавливается при старте.
// Публикация в Home Assistant (switch) управляется значком MQTT
// (modules.h, по умолчанию ВЫКЛ).
// Регистры Modbus-slave: 64..69 (чтение и запись FC06; 0/1 — Вкл/Выкл).
// ============================================

#ifndef GPIO_OUTPUTS_H
#define GPIO_OUTPUTS_H

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "webserver.h"   // dm4_status_t

#ifdef __cplusplus
extern "C" {
#endif

// Реле платы Waveshare ESP32-S3-Relay-6CH: индекс -> пин
static const int GPIO_OUT_PINS[6] = { 1, 2, 41, 42, 45, 46 };

// Режим выхода
typedef enum {
    GPIO_OUT_MODE_DRY = 0,      // сухой контакт (реле), обычный GPIO Вкл/Выкл
    GPIO_OUT_MODE_PWM = 1       // ШИМ (LEDC), диммер 0..100 %
} gpio_out_mode_t;

// Настройки ШИМ — оставлены для совместимости вызовов (ШИМ убран, Fix27)
#define GPIO_PWM_FREQ_DEFAULT   1000   // Гц
#define GPIO_PWM_BITS_DEFAULT   10     // бит (при 1000 Гц максимум 12 бит)
#define GPIO_PWM_DUTY_DEFAULT   100    // % яркости при включении «Вкл»

// Пределы LEDC ESP32-S3: разрешение 1..14 бит; частота, Гц, не выше
// 80 МГц / 2^разрешение (аппаратный счётчик считает 2^бит тиков на период)
#define GPIO_PWM_BITS_MAX       14
#define GPIO_PWM_FREQ_MAX_HZ    100000

// idx 0..5 (реле 1..6)
void     gpio_outputs_init(dm4_status_t *status);
void     gpio_outputs_set(int idx, bool on);
void     gpio_outputs_toggle(int idx);
bool     gpio_outputs_get(int idx);
int      gpio_outputs_pin(int idx);   // номер GPIO или -1

// --- удаление канала (освобождение пина) и возврат ---
// Канал на месте? false — канал удалён, пин свободен.
bool     gpio_outputs_present(int idx);
// Удалить канал: LEDC останавливается, пин переводится в высоко-
// импедансный ввод (отдаётся для других целей), канал исчезает с
// вкладки «Выходы», сущность удаляется из Home Assistant. Настройки
// остаются в NVS — «Вернуть» восстанавливает канал как был.
void     gpio_outputs_remove(int idx);
// Вернуть удалённый канал: пин снова настраивается как выход
// (сухой контакт или ШИМ) с прежними сохранёнными настройками.
void     gpio_outputs_restore(int idx);

// --- совместимость (ШИМ убран, Fix27) ---
gpio_out_mode_t gpio_outputs_mode(int idx);   // всегда GPIO_OUT_MODE_DRY
int      gpio_outputs_freq(int idx);          // фиктивное значение
int      gpio_outputs_bits(int idx);          // фиктивное значение
int      gpio_outputs_duty(int idx);          // 100 % если включён, иначе 0

// Всегда true — ШИМ убран, проверка не нужна.
bool     gpio_outputs_freq_bits_ok(int freq, int bits, int *max_freq);

// Применить настройки канала (режим/частота/разрешение игнорируются —
// ШИМ убран; канал работает как обычное реле Вкл/Выкл).
esp_err_t gpio_outputs_configure(int idx, gpio_out_mode_t mode,
                                 int freq, int bits);

// «Яркость», %: 0 = выключить выход, больше 0 = включить.
void     gpio_outputs_set_duty(int idx, int pct);

// --- Fix39: поведение при перезагрузке (на канал) ---
// boot_mode: 0 — после перезагрузки реле выключено,
//            1 — восстановить состояние до перезагрузки (по умолчанию).
// ton_s/toff_s (переходы) к реле не применимы — принимаются и игнорируются
// (совместимость с общим окном настроек интерфейса).
esp_err_t gpio_outputs_conf_set(int idx, float ton_s, float toff_s, int boot_mode);
void      gpio_outputs_conf_get(int idx, float *ton_s, float *toff_s, int *boot_mode);

// Fix41: реле восстановлено при загрузке как ВКЛЮЧЕННОЕ («как до
// перезагрузки», в NVS было g=1). Автосброс правил при старте такие
// реле не гасит — иначе сохранённое состояние стиралось бы каждую
// загрузку и «как до перезагрузки» всегда давало бы выключенное реле.
bool      gpio_outputs_boot_restored(int idx);

// Fix41: идёт ли ещё окно приоритета восстановления (первые 10 с после
// загрузки). Сеть (net_sync) и MQTT в это время не гасят восстановленные
// реле; веб и кнопки работают сразу.
bool      gpio_outputs_boot_grace_active(void);

#ifdef __cplusplus
}
#endif
#endif // GPIO_OUTPUTS_H
